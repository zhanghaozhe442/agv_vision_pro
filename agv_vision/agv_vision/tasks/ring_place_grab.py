#!/usr/bin/env python3
"""粗加工放置与抓回。

按任务顺序逐帧发送 0x35，放置观测使用物理环号，抓回观测使用车上存料槽号。
收到本件 0x43 后推进，由下位机负责对准和抓放。

用法:
    python -m agv_vision.tasks.ring_place_grab
    python -m agv_vision.tasks.ring_place_grab /dev/ttyUSB0
    python -m agv_vision.tasks.ring_place_grab --camera 0 --res 640 --port /dev/ttyUSB0
    python -m agv_vision.tasks.ring_place_grab --timeout 60
    python -m agv_vision.tasks.ring_place_grab --headless  # 强制无窗口

无 DISPLAY 时自动无窗口运行，按键直接在终端输入，无需回车；Ctrl+C 退出。
浏览器预览默认开启: http://<NX_IP>:8080/ (--web-port 0 关闭)，
SSH 登录时可直接查看检测画面与控制阶段状态。
    python -m agv_vision.tasks.ring_place_grab --ros   # 串口收发记录发到ROS话题

调试 (另开终端):
    ros2 topic echo /ring_place_grab/serial_log

按键:
    q        退出
    s        保存原始分辨率 PNG（无框、无文字），默认存到当前目录
    c/空格   串口未连接时: 模拟收到 crane_done (推进流程)
    r        从放置阶段环1重新开始
"""

import argparse
import math
import os
from pathlib import Path
import sys
import time

# 直接运行脚本时，优先从同一份源码加载 agv_vision。
if __package__ in (None, ''):
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

import cv2
import numpy as np

from agv_vision.paths import package_share, snapshot_dir, yolo_model_path
PROJECT_DIR = str(package_share())

from agv_vision.ring_detector import RingDetector
from agv_vision.ring_slot_tracker import RingSlotTracker
from agv_vision.ring_digit_reader import RingDigitReader
from agv_vision.numbered_ring_tracker import NumberedRingTracker
from agv_vision.async_ring_identifier import AsyncRingIdentifier, identify_placed_materials
from agv_vision.material_detector import create_material_detector
from agv_vision.camera_modes import DEFAULT_MAIN_CAMERA_RES, MAIN_CAMERA_SIZES
from agv_vision.coord_converter import CoordConverter, INTRINSICS, calibration_pixel_scale
from agv_vision.detection_filter import DetectionFilter, RingYawFilter, KalmanFilter
from agv_vision.tasks.ring_centering import CENTER_RING, RingCentering
from agv_vision.tasks.target_prediction import TimedKalmanFilter
from agv_vision.tasks.web_view import (
    PREVIEW_WIDTH, TerminalKeyboard, WebViewer, display_available,
    open_preview_window, save_raw_snapshot,
)
from agv_vision.tasks.ring_protocol import RingSTM32Protocol as STM32Protocol

from agv_vision.tasks.camera_utils import (
    open_camera,
    set_camera_resolution,
    list_video_indices,
)


PLACE_ORDER = (1, 2, 3)     # 放置顺序 i=1→2→3
GRAB_ORDER = (1, 2, 3)      # 未指定任务时的默认抓回顺序；实际随本批任务环位
# CRANE_ACTION_PLACE = 0    # 0x44发送停用

SERIAL_RESCAN_INTERVAL = 2.0
SLOT_COLORS = {1: (0, 0, 255), 2: (0, 255, 0), 3: (255, 0, 0)}
CAMERA_FPS = 30
GRAB_PREDICTION_SEC = 0.5


PHASE_PLACE = 'place'
PHASE_GRAB = 'grab'
PHASE_DONE = 'done'


def parse_args(argv):
    p = argparse.ArgumentParser(
        description='按任务码放置和抓回，使用0x35发送观测，收到0x43推进')
    p.add_argument('camera', nargs='?', type=int, default=None,
                   help='摄像头索引 (默认自动)')
    p.add_argument('port', nargs='?', default=None,
                   help='串口设备, 如 /dev/ttyUSB0 (省略则自动搜索)')
    p.add_argument('--port', dest='port_opt', default=None,
                   help='串口设备 (同位置参数)')
    p.add_argument('--manual-step', action='store_true',
                   help='实时相机手动预演，按 c/空格推进，禁用串口')
    p.add_argument('--res', type=int, choices=MAIN_CAMERA_SIZES, default=DEFAULT_MAIN_CAMERA_RES,
                   help='分辨率宽度 (配置默认 %(default)s)')
    p.add_argument('--timeout', type=float, default=0.0,
                   help='首次成功发送当前件坐标后等待 crane_done 的超时秒数, '
                        '0=不限 (默认0)')
    p.add_argument('--colors', nargs=3, type=int, choices=range(1, 7),
                   help='二维码本批的三个物料颜色，按抓取顺序填写')
    p.add_argument('--positions', nargs=3, type=int, choices=(1, 2, 3),
                   help='与 --colors 逐项对应的放置环位')
    p.add_argument('--grab-colors', nargs=3, type=int, choices=range(1, 7),
                   help='抓回的物料顺序及车上槽位1/2/3颜色；默认与放置顺序相同')
    p.add_argument('--ring-id-mode', choices=('digits', 'tracking'), default='digits',
                   help='环号来源：默认识别环内印刷数字；tracking仅保留旧版调试')
    p.add_argument('--ring-ocr-model-dir', default=None,
                   help='离线环号OCR模型目录')
    # NX 上 OCR 单次约2秒，默认放宽确认条件；需要原严格模式时用 --ocr-strict。
    p.add_argument('--ocr-min-conf', type=float, default=0.6,
                   help='OCR数字最低置信度 (默认 %(default)s，原严格值0.92)')
    p.add_argument('--ocr-confirm', type=int, default=1,
                   help='连续几次OCR结果一致才确认环号 (默认 %(default)s，原严格值3)')
    p.add_argument('--ocr-memory-sec', type=float, default=10.0,
                   help='环号识别后保持多少秒 (默认 %(default)s，原严格值1.5)')
    p.add_argument('--ocr-max-age', type=float, default=6.0,
                   help='后台OCR结果最长有效期秒 (默认 %(default)s，原0.8/NX 3.5)')
    p.add_argument('--ocr-threads', type=int, default=0,
                   help='OCR线程数，0=按CPU核数 (默认 %(default)s，原2)')
    p.add_argument('--ocr-all-rotations', action='store_true',
                   help='每次都识别4个方向(慢)；默认先识别正向，读不出才补其他方向')
    p.add_argument('--ocr-strict', action='store_true',
                   help='恢复原严格参数(0.92/3次/1.5秒/4方向/2线程)')
    p.add_argument('--dz-center', '--align-center', type=float, nargs=2, help=argparse.SUPPRESS)
    p.add_argument('--dz-size', type=float, nargs=2, help=argparse.SUPPRESS)
    p.add_argument('--dz-frames', type=int, help=argparse.SUPPRESS)
    p.add_argument('--min-radius', type=int, default=None,
                   help='圆环最小半径px (默认: 320=12, 640=20)')
    p.add_argument('--max-radius', type=int, default=None,
                   help='圆环最大半径px (默认: 320=90, 640=180)')
    p.add_argument('--min-dist', type=int, default=None,
                   help='环间最小距离px (默认: 320=16, 640=30)')
    p.add_argument('--hough-scale', type=float, default=0.5,
                   help='Hough圆检测缩放比例，0.5=320x240提速约5倍 (默认 %(default)s)')
    p.add_argument('--model', default=yolo_model_path(),
                   help='抓取物体的 YOLO ONNX 或 TensorRT engine 模型路径')
    p.add_argument('--conf', type=float, default=0.25,
                   help='YOLO 置信度阈值 (默认0.25)')
    p.add_argument('--iou', type=float, default=0.45,
                   help='YOLO NMS IoU 阈值 (默认0.45)')
    p.add_argument('--ros', action='store_true',
                   help='发布串口收发记录到ROS2话题 (检测到ROS环境会自动开启)')
    p.add_argument('--no-ros', action='store_true',
                   help='禁用ROS2话题发布')
    p.add_argument('--ros-topic', default='/ring_place_grab/serial_log',
                   help='ROS2话题名 (默认 %(default)s)')
    p.add_argument('--web-host', default='0.0.0.0',
                   help='内置浏览器预览监听地址 (默认 %(default)s)')
    p.add_argument('--web-port', type=int, default=8080,
                   help='内置浏览器预览端口，0=关闭 (默认 %(default)s)')
    p.add_argument('--headless', '--no-gui', action='store_true',
                   help='无窗口运行，按键从终端读取；未设置 DISPLAY 时自动开启')
    args = p.parse_args(argv)
    args.headless = args.headless or not display_available()
    if (args.colors is None) != (args.positions is None):
        p.error('--colors 与 --positions 必须同时指定')
    if args.colors is not None and (len(set(args.colors)) != 3 or sorted(args.positions) != [1, 2, 3]):
        p.error('颜色不能重复，位置必须为 1/2/3 的排列')
    if args.grab_colors is not None and (args.colors is None
                                       or sorted(args.grab_colors) != sorted(args.colors)):
        p.error('--grab-colors 必须与 --colors 包含相同的三个物料')
    args.port = args.port or args.port_opt
    if args.manual_step and args.port:
        p.error('--manual-step 与串口参数不能同时使用')
    scale = calibration_pixel_scale(args.res)
    if args.min_radius is None:
        args.min_radius = max(6, int(20 * scale))
    if args.max_radius is None:
        args.max_radius = int(180 * scale)
    if args.min_dist is None:
        args.min_dist = max(8, int(30 * scale))
    return args


def usb_serial_devices():
    import glob
    ports = set()
    for pattern in ('/dev/ttyUSB[0-9]*', '/dev/ttyACM[0-9]*'):
        ports.update(glob.glob(pattern))
    return sorted(ports)


def connect_serial(port):
    """优先指定端口, 否则自动搜索 USB 串口; 失败返回未连接的对象"""
    tried = []
    if port:
        tried.append(port)
        proto = STM32Protocol(port=port, baud=115200, write_timeout=0.1)
        if proto.connect():
            print(f'✅ 串口已连接: {port}')
            return proto
        print(f'⚠️  端口 {port} 连接失败, 自动搜索...')

    devs = usb_serial_devices()
    if devs:
        print(f'🔍 发现 USB 串口: {", ".join(devs)}')
    for dev in devs:
        if dev in tried:
            continue
        proto = STM32Protocol(port=dev, baud=115200, write_timeout=0.1)
        if proto.connect():
            print(f'✅ 串口自动搜索成功: {dev}')
            return proto

    fallback = port or (devs[0] if devs else '/dev/ttyUSB0')
    proto = STM32Protocol(port=fallback, baud=115200, write_timeout=0.1)
    print(f'⚠️  未连接串口 ({fallback}), 可用 c/空格 键模拟 crane_done')
    return proto


def ros_available():
    """检测当前 shell 是否已 source ROS2 环境 (rclpy 可导入)"""
    if not os.environ.get('ROS_DISTRO'):
        return False
    try:
        import rclpy  # noqa: F401
        return True
    except Exception:
        return False


class RosSerialLogPublisher:
    """把串口收发记录发布为 ROS2 话题 (可选)

    默认话题: /ring_place_grab/serial_log  (std_msgs/String)
      TX ...  上位机→STM32 (CIRCLE_CENTRE / RAWDATA)
      RX ...  STM32→上位机 (crane_done / 其他原始帧)
    """

    def __init__(self, topic='/ring_place_grab/serial_log'):
        import rclpy
        import rclpy.node
        from rclpy.executors import SingleThreadedExecutor
        from std_msgs.msg import String

        rclpy.init(args=[])
        self._rclpy = rclpy
        self._t0 = time.time()
        self._count = 0
        self._String = String
        self._node = rclpy.node.Node(f'ring_place_grab_log_{os.getpid()}')
        self._pub = self._node.create_publisher(String, topic, 10)
        self._executor = SingleThreadedExecutor(
            context=self._node.context)
        self._executor.add_node(self._node)
        import threading
        self._spin_thread = threading.Thread(
            target=self._executor.spin, daemon=True)
        self._spin_thread.start()

    def publish(self, text):
        try:
            msg = self._String()
            dt = time.time() - self._t0
            msg.data = f'[{dt:7.2f}s #{self._count}] {text}'
            self._pub.publish(msg)
            self._count += 1
        except Exception as e:
            print(f'⚠️  ROS2 话题发布失败: {e}')

    def shutdown(self):
        try:
            self._executor.shutdown()
        except Exception:
            pass
        try:
            if self._spin_thread.is_alive():
                self._spin_thread.join(timeout=2.0)
        except Exception:
            pass
        try:
            self._node.destroy_node()
        except Exception:
            pass
        try:
            if self._rclpy.ok():
                self._rclpy.shutdown()
        except Exception:
            pass


class RingPlaceGrabTest:
    """使用 0x35 观测目标环和抓回物料。"""

    def __init__(self, args, ros_pub=None, *, protocol=None, frame_size=None):
        self.args = args
        self.ros_pub = ros_pub
        self.web = None
        self.yaw_filter = RingYawFilter()
        self.target_filter = DetectionFilter()
        self.centering = RingCentering()
        self.grab_filter = DetectionFilter(response=1)
        self.grab_kalman = TimedKalmanFilter(
            self.grab_filter.jump_mm, GRAB_PREDICTION_SEC, nominal_fps=CAMERA_FPS)

        # 阶段: 放完本批三个任务色，再按本批任务色顺序逐一抓回。
        self.phase = PHASE_PLACE
        self.place_idx = 0          # i-1 (放置)
        self.grab_idx = 0           # 指向 GRAB_ORDER
        self.place_order = tuple(getattr(args, 'positions', None) or PLACE_ORDER)
        colors = getattr(args, 'colors', None)
        self.ring_colors = dict(zip(self.place_order, colors)) if colors else {r: r for r in PLACE_ORDER}
        self.place_colors = [self.ring_colors[r] for r in self.place_order]
        self.grab_colors = list(getattr(args, 'grab_colors', None) or self.place_colors)
        color_to_ring = {color: ring for ring, color in self.ring_colors.items()}
        self.grab_order = tuple(color_to_ring[color] for color in self.grab_colors)
        self.target_ring = self.place_order[0]
        self._placed_rings = set()
        self.place_count = 0
        self.grab_count = 0
        self.last_mm = None
        self.cc_count = 0
        self._send_t0 = None
        self._reason = ''
        self._last_serial_scan = 0.0
        # 各槽位像素位置/代号 (绘制用)
        self._slot_px = {}
        self._slot_labels = []
        self._materials = []
        self._last_result, self._last_slots = {}, {}
        self._waiting_done = False

        # 集成模式接收 ROS 图像和共享协议；独立测试仍自行打开相机。
        if protocol is not None:
            self.cap, self.cam_idx = None, None
            self.width, self.height = frame_size or MAIN_CAMERA_SIZES[args.res]
            if (self.width, self.height) != MAIN_CAMERA_SIZES[args.res]:
                raise ValueError('frame_size 必须匹配标定分辨率 --res')
        else:
            self.cap, self.cam_idx = open_camera(args.camera)
            if self.cap is None:
                raise SystemExit(
                    f'❌ 找不到能出图的摄像头, 可用: /dev/video{list_video_indices()}'
                )
            # 尽量开启 MJPG 与 30FPS 最小缓冲，避免 USB2.0 YUYV 限制在 ~15FPS
            self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
            self.cap.set(cv2.CAP_PROP_FPS, CAMERA_FPS)
            self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            self.width, self.height = set_camera_resolution(
                self.cap, *MAIN_CAMERA_SIZES[args.res]
            )

        if args.res == 1920 and (self.width, self.height) != MAIN_CAMERA_SIZES[args.res]:
            self.cap.release()
            raise RuntimeError('实际相机分辨率与 1920×1080 标定不匹配')
        k = INTRINSICS.get(self.width) or INTRINSICS[640]
        self.converter = CoordConverter(
            fx=k['fx'], fy=k['fy'], cx=k['cx'], cy=k['cy'],
            dist_coeffs=k['dist'], ring_diameter_mm=50.0,
            material_diameter_mm=50.0,
        )

        hough_scale = max(0.25, min(1.0, float(getattr(args, 'hough_scale', 0.5))))
        self.detector = RingDetector({
            'center_x': self.width // 2,
            'center_y': self.height // 2,
            'min_radius': args.min_radius,
            'max_radius': args.max_radius,
            'hough_param1': 100.0,
            'hough_param2': 0.80 if hough_scale < 1.0 else 0.85,
            'min_dist': args.min_dist,
            'hough_scale': hough_scale,
            'min_group_circles': 2 if hough_scale < 1.0 else 3,
            'stability_frames': 8,
            'stability_threshold': 5.0,
            'color_detect': True,
        })
        self.detector.set_center(self.width // 2, self.height // 2)

        self.material_detector = create_material_detector(
            model_path=args.model, conf=args.conf, iou=args.iou,
            center_x=self.converter.cx, center_y=self.converter.cy,
        )
        self.material_detector.max_area = math.inf

        self.digit_reader = None
        self.identity_worker = None
        if args.ring_id_mode == 'digits':
            if args.ocr_strict:
                self.digit_reader = RingDigitReader(model_dir=args.ring_ocr_model_dir)
                self.slot_tracker = NumberedRingTracker(match_dist=90.0 * calibration_pixel_scale(self.width),
                                                        memory_seconds=1.5)
                self.identity_worker = AsyncRingIdentifier(self.digit_reader, self.material_detector)
            else:
                self.digit_reader = RingDigitReader(
                    model_dir=args.ring_ocr_model_dir, min_confidence=args.ocr_min_conf,
                    upright_first=not args.ocr_all_rotations, rotation_margin=0.0,
                    threads=args.ocr_threads, use_cuda='auto')
                self.slot_tracker = NumberedRingTracker(
                    match_dist=90.0 * calibration_pixel_scale(self.width), confirm_frames=max(1, args.ocr_confirm),
                    min_confidence=args.ocr_min_conf, memory_seconds=args.ocr_memory_sec,
                    strict_revision=False)
                self.identity_worker = AsyncRingIdentifier(
                    self.digit_reader, self.material_detector,
                    interval=0.05, max_age=args.ocr_max_age)
            print(f'✅ 环号OCR: strict={args.ocr_strict} conf>={self.slot_tracker.min_confidence} '
                  f'confirm={self.slot_tracker.confirm_frames} memory={self.slot_tracker.memory_seconds}s '
                  f'max_age={self.identity_worker.max_age}s upright_first={self.digit_reader.upright_first}')
        else:
            self.slot_tracker = RingSlotTracker(
                max_id=3, match_dist=90.0 * calibration_pixel_scale(self.width),
                lost_frames=8, ghost_frames=30,
            )

        self.manual_step = protocol is None and getattr(args, 'manual_step', False)
        if self.manual_step:
            self.stm32 = STM32Protocol()
        else:
            self.stm32 = protocol if protocol is not None else connect_serial(args.port)
        self.stm32.on_rx_data = self._on_rx

    def _ros_log(self, text):
        if self.ros_pub is not None:
            self.ros_pub.publish(text)

    def _on_rx(self, name, raw):
        self._ros_log(f'RX {name} {bytes(raw).hex(" ")}')

    # ---------------- 视觉 ----------------
    # 默认以印刷数字确定物理环号；不要求三环同框，不按左右位置分配编号。

    def _detect_slots(self, result, frame=None):
        if len(result.get('centers_3', [])) == 3:
            centers = result['centers_3']
        elif len(result.get('centers_2', [])) == 2:
            centers = result['centers_2']
        elif result.get('detected'):
            centers = [(result['center_x'], result['center_y'])]
        else:
            centers = []

        dets = [{'cx': float(c[0]), 'cy': float(c[1])} for c in centers]
        reader = getattr(self, 'digit_reader', None)
        worker = getattr(self, 'identity_worker', None)
        if worker is not None:
            # 实时线程只做Hough轨迹关联；OCR/Yolo在后台处理最新快照。
            self.slot_tracker.update(dets, frame=frame)
            placed = getattr(self, '_placed_rings', set())
            context = tuple(sorted((color, ring) for ring, color in self.ring_colors.items() if ring in placed))
            self.slot_tracker.apply_identifications(worker.poll(context))
            tracked = self.slot_tracker.observed_results(dets)
            worker.submit(frame, dets, result, context)
        elif reader is not None:
            reader.annotate(frame, dets, result)
            self._identify_covered_rings(frame, dets, result)
            tracked = self.slot_tracker.update(dets, frame=frame)
        else:
            tracked = self.slot_tracker.update(dets, frame=frame)
        self._slot_tracking_status = self.slot_tracker.status
        slot_mm = {}
        self._slot_depths = {}
        # 槽位像素位置 + 实际代号 (x从左到右, 与 centers_3/centers_2 同序)
        self._slot_px = {}
        labels = {(t['cx'], t['cy']): str(t['slot_id']) for t in tracked}
        self._slot_labels = [labels.get((float(x), float(y)), '?') for x, y in centers]
        for t in tracked:
            self._slot_px[t['slot_id']] = (t['cx'], t['cy'])
            mm = self.converter.ring_offset_to_mm(
                t['cx'] - self.detector.center_x,
                t['cy'] - self.detector.center_y,
                result.get('min_radius', self.args.min_radius),
                reference_px=(self.detector.center_x, self.detector.center_y),
            )
            if mm is not None:
                slot_mm[t['slot_id']] = (mm[0], mm[1])
                self._slot_depths[t['slot_id']] = mm[2]
        return slot_mm

    def _identify_covered_rings(self, frame, detections, result):
        """仅对已反馈放置完成的环，用任务颜色与实测环心交叉验证身份。"""
        placed = getattr(self, '_placed_rings', set())
        if not placed or frame is None or not detections:
            return
        colors_to_ring = {color: ring for ring, color in self.ring_colors.items() if ring in placed}
        material_detections = self.material_detector.detect_all(frame)
        identify_placed_materials(detections, material_detections, colors_to_ring, result)

    def close(self):
        worker = getattr(self, 'identity_worker', None)
        if worker is not None:
            worker.close()

    def _stream_place_target(self, result, slot_mm, ring):
        target = self.target_filter.update(slot_mm.get(ring))
        yaw = self.yaw_filter.update(result)
        self.last_mm = target
        self._reason = f'ring{ring} 0x35 observation={target}'
        identity = getattr(self, 'identity', None)
        if identity is not None:
            rois = identity.rois
        elif ring in self._slot_px:
            x, y = self._slot_px[ring]
            radius = result.get('min_radius', self.args.min_radius)
            rois = [{'label': str(ring), 'box': (x - radius, y - radius, x + radius, y + radius)}]
        else:
            rois = ()
        sent = self.stm32.observe_ring(
            2, self.place_idx + 1, ring, target, yaw, rois,
            depth_mm=getattr(self, '_slot_depths', {}).get(ring),
            reference_px=(self.detector.center_x, self.detector.center_y))
        if sent and target is not None:
            self.cc_count += 1
            self._ros_log(f'TX 0x35 job={self.place_idx + 1} ring={ring} xy={target} yaw={yaw:.2f}')
            return True
        return False

    # ---------------- 阶段 ----------------

    def _consume_step_done(self, tag):
        if not self.stm32.is_crane_done:
            return False
        if not self._waiting_done:
            self.stm32.is_crane_done = False
            self._ros_log(f'忽略当前{tag}尚未开始时的旧0x43')
            return False
        self._ros_log(f'RX crane_done -> {tag}环{self.target_ring} 完毕')
        self._on_step_done(tag)
        return True

    def step_place(self, result, slot_mm):
        """按任务顺序发送当前放置目标并等待 0x43。"""
        if self._consume_step_done('放置'):
            return
        centering = self.place_idx == 0 and self.centering.active
        ring = CENTER_RING if centering else self.target_ring
        target_sent = self._stream_place_target(result, slot_mm, ring)

        if centering:
            point = self._slot_px.get(ring) if target_sent else None
            reference = (self.detector.center_x, self.detector.center_y)
            self._reason = self.centering.update(self.stm32.frame_seq, point, reference)
            self.stm32.is_crane_done = False
            if not self.centering.active and ring != self.target_ring:
                self.target_filter.reset()
            return

        if not self._waiting_done and target_sent:
            self._waiting_done = True
            self._send_t0 = time.time()
            print(f'✅ [放置] 环{self.target_ring} 坐标已发送，等待0x43')

        if self._consume_step_done('放置'):
            return

        self._check_timeout('放置')

    def _grab_candidates(self, color):
        return [item for item in self._materials if item.get('color_id') == color
                and math.isfinite(float(item.get('conf', 0.0)))
                and float(item.get('conf', 0.0)) >= self.args.conf]

    @staticmethod
    def _valid_grab_xyz(xyz):
        return (xyz is not None and len(xyz) == 3 and np.isfinite(xyz).all()
                and xyz[2] > 0 and all(-32768 <= value <= 32767 for value in xyz[:2]))

    def _grab_material(self, frame, color, candidates):
        if len(candidates) != 1:
            self._reason = f'color {color}: waiting for one valid material ({len(candidates)} visible)'
            return None
        box = candidates[0].get('box')
        if (box is None or len(box) != 4 or not np.isfinite(box).all()
                or not (0 < box[0] < box[2] < frame.shape[1] - 1
                        and 0 < box[1] < box[3] < frame.shape[0] - 1)):
            self._reason = f'color {color}: clipped/invalid box'
            return None
        xyz = self.material_detector.box_width_to_mm(box, self.converter)
        if not self._valid_grab_xyz(xyz):
            self._reason = f'color {color}: invalid material coordinates'
            return None
        return box, xyz

    def step_grab(self, frame):
        """观测当前任务颜色，收到 0x43 后换色。"""
        if self._consume_step_done('抓取'):
            return

        self.last_mm = None
        self._materials = self.material_detector.detect_all(frame)
        color = self.ring_colors[self.target_ring]
        candidates = self._grab_candidates(color)
        target = self._grab_material(frame, color, candidates)
        now = time.monotonic()
        if self.grab_kalman.expired(now):
            self.grab_filter.reset()
            self.grab_kalman.reset()
        measurement = self.grab_filter.update(target[1] if target is not None else None)
        xyz = None
        if measurement is not None:
            xyz = self.grab_kalman.observe(measurement, now)
        elif len(candidates) > 1:
            self.grab_kalman.reset()
        elif target is None and (self._waiting_done or self.manual_step):
            xyz = self.grab_kalman.predict(now)
        if not self._valid_grab_xyz(xyz):
            xyz = None
        predicted = measurement is None and xyz is not None
        xy = xyz[:2] if xyz is not None else None
        box = candidates[0].get('box') if candidates and not predicted else None
        slot = self.grab_idx + 1
        sent = self.stm32.observe(3, slot, 3, slot, xy=xy, box=box,
                                  matches=len(candidates), depth_mm=xyz[2] if xyz is not None else None)
        if xy is not None:
            self.last_mm = xy
            source = ' predict' if predicted else ''
            self._reason = f'color {color} 0x35{source} ({xy[0]:.1f},{xy[1]:.1f})mm'
            if sent:
                self._ros_log(f'TX 0x35 job={self.grab_idx + 1} slot={slot} color={color} xy={xy}{source}')
                if not predicted and not self._waiting_done:
                    self._waiting_done = True
                    self._send_t0 = time.time()
                    print(f'✅ [抓取] 物理环{self.target_ring} 坐标已发送，等待0x43')
        elif target is not None:
            self._reason = f'color {color}: confirming position'

        self._check_timeout('抓取')

    def _check_timeout(self, tag):
        if self.args.timeout > 0 and self._send_t0 is not None:
            if time.time() - self._send_t0 > self.args.timeout:
                print(f'❌ [{tag}] 环{self.target_ring} 等待 crane_done 超时')
                self.phase = PHASE_DONE

    def _on_step_done(self, tag):
        """推进当前件；放置和抓回遵循各自配置的环位顺序。"""
        self.stm32.is_crane_done = False
        self._waiting_done = False
        self._send_t0 = None
        place_order = getattr(self, 'place_order', PLACE_ORDER)
        grab_order = getattr(self, 'grab_order', GRAB_ORDER)
        if tag == '放置':
            if not hasattr(self, '_placed_rings'):
                self._placed_rings = set()
            self._placed_rings.add(self.target_ring)
            self.place_count += 1
            self.place_idx += 1          # i++
            if self.place_idx >= len(place_order):
                self.phase = PHASE_GRAB
                self.grab_idx = 0
                self.target_ring = grab_order[0]
                self._reset_ring_state()
                self._reason = 'all placed, waiting for grab target'
                print('🎉 1/2/3 号圆环全部放置完成, 进入抓取阶段 '
                      f'(物理环{self.target_ring})')
                return
            self.target_ring = place_order[self.place_idx]
        else:
            getattr(self, '_placed_rings', set()).discard(self.target_ring)
            self.grab_count += 1
            self.grab_idx += 1
            if self.grab_idx >= len(grab_order):
                self._reset_ring_state()
                self.phase = PHASE_DONE
                self._reason = 'all done'
                print(f'🎉 按任务码顺序抓回完成: {grab_order}')
                return
            self.target_ring = grab_order[self.grab_idx]

        self._reset_ring_state()
        self._reason = f'{tag} done, switch to ring{self.target_ring}'
        next_step = '等待手动推进' if self.manual_step else '发送当前目标坐标并等待0x43'
        print(f'➡️  [{tag}] 切换到物理环{self.target_ring}，{next_step}')

    def simulate_done(self):
        if self.phase in (PHASE_PLACE, PHASE_GRAB):
            tag = '放置' if self.phase == PHASE_PLACE else '抓取'
            message = f'手动推进 {tag} 环{self.target_ring}'
            print(message)
            self._ros_log(message)
            self._on_step_done(tag)

    def _reset_ring_state(self):
        self._display_tracks = []
        self._display_result_source = None
        self.detector.reset_stability()
        self.yaw_filter.reset()
        self.target_filter.reset()
        self.grab_filter.reset()
        self.grab_kalman.reset()
        self._waiting_done = False
        self._send_t0 = None
        self.last_mm = None
        self._materials = []

    def restart(self):
        self._placed_rings = set()
        self.phase = PHASE_PLACE
        self.place_count = self.grab_count = 0
        self.place_idx = 0
        self.grab_idx = 0
        self.target_ring = getattr(self, 'place_order', PLACE_ORDER)[0]
        self.stm32.is_crane_done = False
        self.slot_tracker.reset()
        self._reset_ring_state()
        self.centering.reset()
        self._last_result, self._last_slots = {}, {}
        self._reason = 'restart: centering ring2'
        print('🔄 重新开始: 先对中 2 号环')

    def step_frame(self, frame, frame_seq=None):
        """本文件负责整段粗加工放置与抓回，以及超时/完成判定。"""
        self.stm32.begin_vision_frame((self.width, self.height), frame_seq)
        self._last_result, self._last_slots = {}, {}
        if self.phase == PHASE_PLACE:
            if not self._consume_step_done('放置'):
                self._last_result = self.detector.process_frame(frame)
                self._last_slots = self._detect_slots(self._last_result, frame)
                self.step_place(self._last_result, self._last_slots)
        elif self.phase == PHASE_GRAB:
            self.step_grab(frame)
        self._update_display_centers(self._last_result)
        done = (self.place_count == len(self.place_order)
                and self.grab_count == len(self.grab_order))
        if self.phase == PHASE_DONE and not done:
            raise RuntimeError('粗加工动作超时，未完成全部放置和抓回')
        return done

    # ---------------- 串口自动重连 ----------------

    def _auto_reconnect_serial(self):
        if self.manual_step or self.stm32.is_connected:
            return
        now = time.time()
        if now - self._last_serial_scan < SERIAL_RESCAN_INTERVAL:
            return
        self._last_serial_scan = now
        candidates = (usb_serial_devices()
                      or ['/dev/ttyUSB0', '/dev/ttyUSB1',
                          '/dev/ttyACM0', '/dev/ttyACM1'])
        for port in candidates:
            if self.stm32.is_connected:
                break
            try:
                self.stm32.disconnect()
                self.stm32.port = port
                if self.stm32.connect():
                    print(f'✅ 串口已自动重连: {port}')
                    break
            except Exception:
                continue

    # ---------------- 绘制 ----------------

    def _update_display_centers(self, result):
        """按空间邻近关联像素圆心；显示滤波每个采集帧只更新一次。"""
        tracks = getattr(self, '_display_tracks', [])
        centers = result.get('centers_3') or result.get('centers_2') or (
            [(result['center_x'], result['center_y'])] if result.get('detected') else [])
        # 一对一关联，避免漏掉一个环后把相邻环的滤波状态串用。
        pairs = sorted((math.dist(center, track['filter'].value), i, j)
                       for i, center in enumerate(centers)
                       for j, track in enumerate(tracks))
        matches, used = {}, set()
        gate = 90.0 * calibration_pixel_scale(self.width)
        for distance, i, j in pairs:
            if distance <= gate and i not in matches and j not in used:
                matches[i] = j
                used.add(j)
        current, filtered = [], []
        for i, center in enumerate(centers):
            track = tracks[matches[i]] if i in matches else {'filter': KalmanFilter()}
            track['misses'] = 0
            filtered.append(track['filter'].update(tuple(center)))
            current.append(track)
        for j, track in enumerate(tracks):
            if j not in used:
                track['misses'] = track.get('misses', 0) + 1
                if track['misses'] < 5:
                    current.append(track)
        self._display_tracks = current
        overlay = dict(result)
        if filtered:
            for key in ('centers_3', 'centers_2'):
                if result.get(key):
                    overlay[key] = filtered
            x, y = np.mean(filtered, axis=0)
            dx, dy = x - self.detector.center_x, y - self.detector.center_y
            overlay.update(center_x=float(x), center_y=float(y),
                           offset_x=float(dx), offset_y=float(dy), distance=math.hypot(dx, dy))
            if len(filtered) >= 2:
                left, right = filtered[0], filtered[-1]
                overlay['yaw_angle'] = math.degrees(math.atan2(
                    right[1] - left[1], right[0] - left[0]))
        self._display_result_source = result
        self._display_result = overlay

    def draw(self, frame, result, slot_mm):
        display = frame.copy()
        if result:
            if getattr(self, '_display_result_source', None) is not result:
                self._update_display_centers(result)
            self.detector.draw_overlay(display, self._display_result, labels=self._slot_labels or None)
        if self.phase == PHASE_GRAB:
            self.material_detector.draw_overlay(display, self._materials,
                                                target_color_id=self.ring_colors[self.target_ring])

        tag = {'place': 'PLACE 0x35', 'grab': 'GRAB 0x35', 'done': 'DONE'}[self.phase]
        color = {'place': (0, 255, 255), 'grab': (255, 0, 255),
                 'done': (0, 255, 0)}[self.phase]
        centering = self.phase == PHASE_PLACE and self.place_idx == 0 and self.centering.active
        ring = CENTER_RING if centering else self.target_ring
        cv2.putText(display,
                    f'[{tag}] ring={ring} '
                    f'placed={self.place_count} grabbed={self.grab_count}',
                    (10, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 2)

        for i, rid in enumerate((1, 2, 3)):
            if rid in slot_mm:
                x, y = slot_mm[rid]
                cv2.putText(display, f'ring{rid}=({x:.1f},{y:.1f})mm',
                            (10, 46 + i * 20), cv2.FONT_HERSHEY_SIMPLEX,
                            0.5, SLOT_COLORS[rid], 1)

        if self._reason:
            cv2.putText(display, self._reason, (10, 46 + 3 * 20),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)

        wait_txt = 'waiting 0x43' if self._waiting_done else 'waiting target coordinates'
        cv2.putText(display, wait_txt, (10, 46 + 4 * 20),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 200, 255), 1)

        ser = 'serial:ON' if self.stm32.is_connected else 'serial:OFF'
        cv2.putText(display, f'{ser} CC={self.cc_count} '
                             f'placed={self.place_count} '
                             f'grabbed={self.grab_count}',
                    (self.width - 300, 18), cv2.FONT_HERSHEY_SIMPLEX,
                    0.5, (200, 200, 200), 1)
        cv2.putText(display, getattr(self, '_slot_tracking_status', ''),
                    (10, self.height - 12), cv2.FONT_HERSHEY_SIMPLEX,
                    0.4, (0, 200, 255), 1)
        return display

    # ---------------- 主循环 ----------------

    def run(self):
        print(f'✅ 摄像头: {self.cam_idx} {self.width}x{self.height}')
        print(f'✅ 放置顺序: {self.place_order} | '
              f'抓取物理环位: {self.grab_order}，环号模式={self.args.ring_id_mode} '
              f'(radius {self.args.min_radius}-{self.args.max_radius})')
        if self.manual_step:
            print('手动预演：实时相机，串口关闭。按 c/空格推进一件，r 重置，q 退出')
        else:
            print('放置和抓回均使用 0x35，收到 0x43 推进当前件')
        headless = getattr(self.args, 'headless', not os.environ.get('DISPLAY'))
        if headless and not self.manual_step:
            print('无窗口模式：串口断开时 c/空格模拟完成，r 重置，q/Ctrl+C 退出')
        print(f'按 s 保存无标记原图，目录：{snapshot_dir()}')
        print('-' * 60)

        self._reason = 'waiting for target ring'

        last_status = float('-inf')
        fps_t0 = time.monotonic()
        fps_frames = 0
        fps_val = 0.0
        try:
            window = 'Ring Place+Grab (0x35)'
            if not headless:
                open_preview_window(window, self.width, self.height)
            with TerminalKeyboard(headless) as keyboard:
                fail = 0
                while True:
                    self.frame_stamp_ns = time.time_ns()
                    ret, frame = self.cap.read()
                    if not ret:
                        fail += 1
                        if fail >= 5:
                            print('❌ 连续读取帧失败, 退出')
                            break
                        continue
                    fail = 0
                    fps_frames += 1
                    now_fps = time.monotonic()
                    if now_fps - fps_t0 >= 1.0:
                        fps_val = fps_frames / (now_fps - fps_t0)
                        fps_frames = 0
                        fps_t0 = now_fps

                    self._auto_reconnect_serial()

                    self.step_frame(frame)
                    result, slot_mm = self._last_result, self._last_slots

                    display = None
                    key = 0xFF
                    if headless:
                        key = keyboard.read()
                        now = time.monotonic()
                        if now - last_status >= 2.0:
                            print(f'[状态] fps={fps_val:.1f} phase={self.phase} ring={self.target_ring} '
                                  f'placed={self.place_count} grabbed={self.grab_count} '
                                  f'waiting_0x43={self._waiting_done} '
                                  f'coords={slot_mm} {self._reason}', flush=True)
                            last_status = now
                    else:
                        display = self.draw(frame, result, slot_mm)
                        cv2.imshow(window, display)
                        key = cv2.waitKey(1) & 0xFF
                    if self.web is not None:
                        if display is None:
                            display = self.draw(frame, result, slot_mm)
                        self.web.update(display)
                        web_key = self.web.get_key()
                        if web_key is not None and len(web_key) == 1:
                            key = ord(web_key)
                    if key == ord('q'):
                        break
                    elif key in (ord('s'), ord('S')):
                        save_raw_snapshot(frame, 'ring_place_grab')
                    elif key == ord('r'):
                        self.restart()
                    elif key in (ord('c'), ord(' ')) and not self.stm32.is_connected:
                        self.simulate_done()

        finally:
            self.cap.release()
            self.stm32.disconnect()
            if not headless:
                cv2.destroyAllWindows()
        print('✅ 程序退出')


def main():
    args = parse_args(sys.argv[1:])
    ros_pub = None
    enable_ros = (not args.no_ros) and (args.ros or ros_available())
    if enable_ros:
        try:
            ros_pub = RosSerialLogPublisher(topic=args.ros_topic)
            print(f'✅ ROS2 串口收发记录话题: {args.ros_topic} (TX/RX)')
            print(f'   另开终端查看: ros2 topic echo {args.ros_topic}')
        except Exception as e:
            print(f'⚠️  ROS2 话题初始化失败: {e}')
            ros_pub = None
    else:
        print('ℹ️  未启用 ROS2 话题 (加 --ros 可强制启用)')
    flow = None
    viewer = None
    try:
        if args.headless and args.web_port != 0:
            viewer = WebViewer('Ring Place+Grab',
                               host=args.web_host, port=args.web_port,
                               max_width=PREVIEW_WIDTH, save_raw=True)
            print(f'🌐 浏览器画面: http://<本机IP>:{viewer.port}/ '
                  f'(按钮代替 q/s/r/c/空格)')
        flow = RingPlaceGrabTest(args, ros_pub=ros_pub)
        flow.web = viewer
        flow.run()
    except KeyboardInterrupt:
        print('\n✅ 程序退出')
    finally:
        if flow is not None:
            flow.close()
        if viewer is not None:
            viewer.close()
        if ros_pub is not None:
            ros_pub.shutdown()


if __name__ == '__main__':
    main()
