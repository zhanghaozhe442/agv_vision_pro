#!/usr/bin/env python3
"""粗加工放置与抓回。

按任务顺序逐帧发送 0x35，放置观测使用指令码指定的物理环号；
抓回先锁定 2 号中心环对应物块并发坐标，收到 0x43 后再按任务码顺序使用车上存料槽号抓回。
收到本件 0x43 后推进，由下位机负责对准和抓放。

用法:
    python -m agv_vision.tasks.ring_place_grab --order 412+321+214+312 --batch 2
    python -m agv_vision.tasks.ring_place_grab --port /dev/ttyUSB0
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
    c/空格   手动推进当前件，串口保持连接
    r        重启当前放置或抓回阶段
"""

import argparse
import json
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

from agv_vision.paths import material_engine_path, snapshot_dir

from agv_vision.ring_detector import RingDetector
from agv_vision.ring_slot_tracker import RingSlotTracker
from agv_vision.ring_identity_cache import RingIdentityVision
from agv_vision.runtime_config import get_section
from agv_vision.tasks import parse_order_args
from agv_vision.material_detector import create_material_detector
from agv_vision.camera_modes import DEFAULT_MAIN_CAMERA_RES, MAIN_CAMERA_SIZES
from agv_vision.coord_converter import CoordConverter, INTRINSICS, calibration_pixel_scale
from agv_vision.detection_filter import DetectionFilter, RingYawFilter, KalmanFilter
from agv_vision.tasks.manual_step import RESTART_KEYS, STEP_KEYS, StepGuard
from agv_vision.tasks.ring_feedback import RingFeedback, serialized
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


SERIAL_RESCAN_INTERVAL = 2.0
SLOT_COLORS = {1: (0, 0, 255), 2: (0, 255, 0), 3: (255, 0, 0)}
CAMERA_FPS = 30
GRAB_PREDICTION_SEC = 0.5
GRAB_ENGINE = material_engine_path()


PHASE_PLACE = 'place'
PHASE_GRAB = 'grab'
PHASE_DONE = 'done'
CENTER_RING = 2


def parse_args(argv, *, ros_entry=False):
    p = argparse.ArgumentParser(
        description='按任务码放置和抓回，使用0x35发送观测，收到0x43推进')
    p.add_argument('camera', nargs='?', type=int, default=None,
                   help='摄像头索引 (默认自动)')
    p.add_argument('port', nargs='?', default=None,
                   help='串口设备, 如 /dev/ttyUSB0 (省略则自动搜索)')
    source = p.add_mutually_exclusive_group()
    source.add_argument('--camera', dest='camera_opt', type=int)
    source.add_argument('--image')
    source.add_argument('--video')
    p.add_argument('--phase', choices=(PHASE_PLACE, PHASE_GRAB), default=PHASE_PLACE)
    p.add_argument('--preview', action='store_true', help='仅在内存记录封包，禁用串口')
    p.add_argument('--frames', type=int, default=0, help='最多处理帧数，0 表示不限')
    p.add_argument('--output', help='保存 PNG 和 JSON 报告的路径前缀')
    p.add_argument('--ring-digit-backend', choices=('cnn',), default='cnn')
    p.add_argument('--ring-digit-model-dir', default='')
    p.add_argument('--ring-confirm-readings', type=int, default=3)
    p.add_argument('--ring-change-readings', type=int, default=5)
    p.add_argument('--ring-cache-sec', type=float, default=3.)
    p.add_argument('--ring-digit-interval-sec', type=float, default=.1)
    p.add_argument('--port', '--serial-port', dest='port_opt', default=None,
                   help='串口设备 (同位置参数)')
    p.add_argument('--manual-step', action='store_true',
                   help='实时相机手动预演，按 c/空格推进，禁用串口')
    p.add_argument('--res', type=int, choices=MAIN_CAMERA_SIZES, default=DEFAULT_MAIN_CAMERA_RES,
                   help='分辨率宽度 (配置默认 %(default)s)')
    p.add_argument('--timeout', type=float, default=0.0,
                   help='每件等待 crane_done 的超时秒数，放置首件和抓回各件从首次发送有效坐标起计时, '
                        '0=不限 (默认0)')
    p.add_argument('--ring-id-mode', choices=('digits', 'tracking'), default='digits',
                   help='环号来源：默认识别环内印刷数字；tracking仅保留旧版调试')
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
                   help='Hough 圆检测缩放比例，1080p 默认缩放到 960x540')
    p.add_argument('--model', default=GRAB_ENGINE,
                   help='指定抓回模型，默认固定使用 %(default)s')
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
    if ros_entry:
        p.set_defaults(web_port=0)
    args, order = parse_order_args(p, argv, select_batch=True, default=get_section('task')['task_code'])
    args.colors = order[f'batch{args.batch}_colors']
    args.positions = order[f'batch{args.batch}_positions']
    if args.camera is not None and (args.camera_opt is not None or args.image or args.video):
        p.error('只能指定一个图像来源')
    if args.camera_opt is not None:
        args.camera = args.camera_opt
    if args.frames < 0:
        p.error('--frames 不能为负数')
    args.headless = args.headless or not display_available()
    args.port = args.port or args.port_opt
    if (args.manual_step or args.preview) and args.port:
        p.error('预演模式与串口参数不能同时使用')
    if args.image and args.headless and not args.manual_step and not args.frames:
        args.frames = 30
    args.ros_entry = ros_entry
    if ros_entry:
        if args.camera is None and not (args.image or args.video):
            args.camera = 2
        if not (args.manual_step or args.preview or args.port or args.image or args.video):
            args.port = '/dev/ttyACM0'
    # 回放默认只记录封包，显式指定串口时才对外发送。
    if (args.image or args.video) and not args.port:
        args.preview = True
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


class PreviewSerial:
    """只保留计数和最近一帧，供离线报告使用。"""
    is_open = True
    count = 0
    last_packet = None

    def write(self, data):
        self.count += 1
        self.last_packet = bytes(data).hex(' ')
        return len(data)

    def flush(self):
        pass

    def close(self):
        self.is_open = False


class RingPlaceGrabTest:
    """使用 0x35 观测目标环和抓回物料。"""

    def __init__(self, args, ros_pub=None, *, protocol=None, frame_size=None):
        self.args = args
        self.ros_pub = ros_pub
        self.web = None
        self.yaw_filter = RingYawFilter()
        self.target_filter = DetectionFilter()
        self.feedback = RingFeedback(station=2)
        self.step_guard = StepGuard()
        self.grab_filter = DetectionFilter(response=1)
        self.grab_kalman = TimedKalmanFilter(
            self.grab_filter.jump_mm, GRAB_PREDICTION_SEC, nominal_fps=CAMERA_FPS)

        # 阶段: 放完本批三个任务色，先锁定 2 号中心物块，再按本批任务色顺序逐一抓回。
        self.phase = PHASE_PLACE
        self.place_idx = 0
        self.grab_idx = 0
        self._grab_centering = False
        self.place_order = tuple(args.positions)
        self.place_colors = args.colors
        self.ring_colors = dict(zip(self.place_order, self.place_colors))
        self.grab_colors = list(self.place_colors)
        self.grab_order = self.place_order
        self.center_grab_slot = self.grab_order.index(CENTER_RING) + 1
        self.target_ring = self.place_order[0]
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

        if args.phase == PHASE_GRAB:
            self.place_count = len(self.place_order)
            self._enter_grab_phase()

        # 集成模式接收 ROS 图像和共享协议；独立测试仍自行打开相机。
        if protocol is not None:
            self.cap, self.cam_idx = None, None
            self.width, self.height = frame_size or MAIN_CAMERA_SIZES[args.res]
            if (self.width, self.height) != MAIN_CAMERA_SIZES[args.res]:
                raise ValueError('frame_size 必须匹配标定分辨率 --res')
        elif args.image or args.video:
            self.width, self.height = MAIN_CAMERA_SIZES[args.res]
            self.cam_idx = args.image or args.video
            self.cap = cv2.VideoCapture(args.video) if args.video else None
            if args.image:
                self.still = cv2.imread(args.image)
                if self.still is None:
                    raise RuntimeError(f'无法读取图片 {args.image}')
            elif not self.cap.isOpened():
                raise RuntimeError(f'无法读取视频 {args.video}')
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
            ring_spacing_mm=150.0, material_diameter_mm=50.0,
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
            'track_ring_row': self.width == 1920 and hough_scale == 0.5,
            'min_group_circles': 2 if hough_scale < 1.0 else 3,
            'stability_frames': 8,
            'stability_threshold': 5.0,
            'color_detect': False,
        })
        self.detector.set_center(self.width // 2, self.height // 2)

        self.material_detector = create_material_detector(
            mode='yolo' if str(args.model).lower().endswith('.engine') else None,
            model_path=args.model, conf=args.conf, iou=args.iou,
            center_x=self.converter.cx, center_y=self.converter.cy,
        )
        self.material_detector.max_area = math.inf

        self.identity = None
        if args.ring_id_mode == 'digits':
            self.identity = RingIdentityVision(
                model_dir=args.ring_digit_model_dir, backend=args.ring_digit_backend,
                confirm_readings=args.ring_confirm_readings, change_readings=args.ring_change_readings,
                memory_seconds=args.ring_cache_sec, interval=args.ring_digit_interval_sec,
                match_dist=90.0 * calibration_pixel_scale(self.width))
            self.slot_tracker = self.identity.tracker
        else:
            self.slot_tracker = RingSlotTracker(
                max_id=3, match_dist=90.0 * calibration_pixel_scale(self.width),
                lost_frames=8, ghost_frames=30,
            )

        self.manual_step = protocol is None and getattr(args, 'manual_step', False)
        self.capture = None
        if protocol is None and (args.preview or self.manual_step):
            self.capture = PreviewSerial()
            self.stm32 = STM32Protocol(port='/preview')
            self.stm32._serial = self.capture
            self.stm32._connected = True
            self.stm32.preview_mode = True
        elif protocol is not None:
            self.stm32 = protocol
        elif args.ros_entry or args.image or args.video:
            self.stm32 = STM32Protocol(port=args.port, write_timeout=0.1)
            if not self.stm32.connect():
                self.close()
                if self.cap is not None:
                    self.cap.release()
                raise RuntimeError(f'串口连接失败 {args.port}')
        else:
            self.stm32 = connect_serial(args.port)
        self._serial_link_up = self.stm32.is_connected
        self.stm32.on_rx_data = self._on_rx
        self.stm32.on_mcu_state = self._on_mcu_state
        self.stm32.on_crane_done = self._consume_step_done

    def _ros_log(self, text):
        if self.ros_pub is not None:
            self.ros_pub.publish(text)

    def _on_rx(self, name, raw):
        self._ros_log(f'RX {name} {bytes(raw).hex(" ")}')

    # ---------------- 视觉 ----------------
    # 默认以印刷数字确定物理环号；不要求三环同框，不按左右位置分配编号。

    def _detect_slots(self, result, frame=None):
        if self.identity is not None:
            tracked = self.identity.process(frame, result)
            self._slot_labels = list(self.identity.labels)
            self._slot_tracking_status = self.identity.status
        else:
            centers = RingIdentityVision.centers(result)
            dets = [dict(cx=float(x), cy=float(y)) for x, y in centers]
            tracked = self.slot_tracker.update(dets, frame=frame)
            labels = {(t['cx'], t['cy']): str(t['slot_id']) for t in tracked}
            self._slot_labels = [labels.get((x, y), '?') for x, y in centers]
            self._slot_tracking_status = self.slot_tracker.status
        self._slot_px = {t['slot_id']: (t['cx'], t['cy']) for t in tracked}
        self._slot_depths = {}
        slots = {}
        origin = (self.detector.center_x, self.detector.center_y)
        spacing_z = self.converter.estimate_depth_from_ring_spacing(
            self._slot_px, ordered_centers=result.get('centers_3')
        )
        for ring, (x, y) in self._slot_px.items():
            inner_r = self.converter.ring_inner_radius(result, x, y, self.args.min_radius)
            xyz = self.converter.ring_offset_to_mm(
                x - origin[0], y - origin[1], inner_r,
                reference_px=origin, z_mm=spacing_z)
            if xyz is not None and np.isfinite(xyz[:2]).all():
                slots[ring] = (xyz[0], xyz[1])
                self._slot_depths[ring] = xyz[2]
        return slots

    def close(self):
        if self.identity is not None:
            self.identity.close()

    def _stream_place_target(self, result, slot_mm, ring):
        target = self.target_filter.update(slot_mm.get(ring))
        yaw = self.yaw_filter.update(result)
        self.last_mm = target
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
            if self._send_t0 is None:
                self._send_t0 = time.time()
                self._waiting_done = True
            self.cc_count += 1
            yaw_text = 'invalid(32767)' if yaw is None else f'{yaw:.2f}'
            self._ros_log(f'TX 0x35 job={self.place_idx + 1} ring={ring} xy={target} yaw={yaw_text}')

    # ---------------- 阶段 ----------------

    @serialized
    def _on_mcu_state(self, state):
        if self.phase == PHASE_PLACE:
            self.feedback.record_state(state)

    @serialized
    def _consume_step_done(self):
        if not self.stm32.is_crane_done:
            return False
        self.stm32.is_crane_done = False
        if self.phase == PHASE_PLACE:
            if not self._waiting_done:
                self._ros_log('尚未发送首件坐标，忽略 0x43')
                return False
            if not self.feedback.accept_crane_done(self.place_count):
                self._ros_log('忽略重复的 0x43')
                return False
            if not self.step_guard.accept(manual=False):
                return False
            self._on_step_done('放置')
        elif self.phase == PHASE_GRAB and self._waiting_done:
            if not self.step_guard.accept(manual=False):
                return False
            if self._grab_centering:
                self._finish_grab_centering('RX 0x43')
                return True
            self._on_step_done('抓取')
        else:
            return False
        return True

    def step_place(self, result, slot_mm):
        """按指令码依次发送各环坐标，收到 0x43 后推进一件。"""
        if self._consume_step_done():
            return
        ring = self.target_ring
        self._stream_place_target(result, slot_mm, ring)
        status = 'waiting 0x43' if self._waiting_done else 'waiting for target'
        self._reason = f'ring{ring}: job={self.place_idx + 1} {status}'
        if self._consume_step_done():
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

    def _enter_grab_phase(self):
        self.phase = PHASE_GRAB
        self.grab_idx = 0
        self._grab_centering = True
        self.target_ring = CENTER_RING

    def _finish_grab_centering(self, source):
        self._grab_centering = False
        self.grab_idx = 0
        self.target_ring = self.grab_order[0]
        self._reset_ring_state()
        self._reason = f'grab ring{self.target_ring}: waiting for target'
        self._ros_log(f'{source} 中心物块锁定完成，开始按任务码顺序抓回环{self.target_ring}')
        next_step = '等待手动推进' if self.manual_step else '发送当前目标坐标并等待0x43'
        print(f'✅ [抓回] 中心物块(物理环{CENTER_RING})锁定完成 ({source})，'
              f'开始按任务码顺序抓回物理环{self.target_ring}，{next_step}')

    def step_grab(self, frame):
        """先锁定中心物块(2号环)并发坐标，收到 0x43 后按任务码顺序抓回。"""
        if self._consume_step_done():
            return

        self.last_mm = None
        self._materials = self.material_detector.detect_all(frame)
        ring = CENTER_RING if self._grab_centering else self.target_ring
        color = self.ring_colors[ring]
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
        if self._grab_centering:
            job = 0
            slot = self.center_grab_slot
        else:
            job = self.grab_idx + 1
            slot = job
        sent = self.stm32.observe(3, job, 3, slot, xy=xy, box=box,
                                  matches=len(candidates), depth_mm=xyz[2] if xyz is not None else None)
        if xy is not None:
            self.last_mm = xy
            source = ' predict' if predicted else ''
            prefix = f'center(ring{CENTER_RING}) ' if self._grab_centering else ''
            self._reason = f'{prefix}color {color} 0x35{source} ({xy[0]:.1f},{xy[1]:.1f})mm'
            if sent:
                self._ros_log(f'TX 0x35 job={job} slot={slot} color={color} xy={xy}{source}')
                if not predicted and not self._waiting_done:
                    self._waiting_done = True
                    self._send_t0 = time.time()
                    if self._grab_centering:
                        print(f'✅ [抓回对中] 中心物块(物理环{CENTER_RING}, 槽{slot}) 坐标已发送，等待0x43')
                    else:
                        print(f'✅ [抓取] 物理环{self.target_ring} 坐标已发送，等待0x43')
        elif target is not None:
            self._reason = f'color {color}: confirming position'

        self._check_timeout('抓回对中' if self._grab_centering else '抓取')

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
        if tag == '放置':
            self.place_count += 1
            self.place_idx += 1          # i++
            if self.place_idx >= len(self.place_order):
                self._enter_grab_phase()
                self._reset_ring_state()
                self._reason = f'all placed, locking center ring{CENTER_RING}'
                print('🎉 1/2/3 号圆环全部放置完成, 进入抓回阶段: '
                      f'先锁定中心物块 (物理环{CENTER_RING})')
                return
            self.target_ring = self.place_order[self.place_idx]
            self._reset_ring_state()
            self._waiting_done = True
            self._send_t0 = time.time()
            self._reason = f'ring{self.target_ring}: job={self.place_idx + 1} waiting 0x43'
            print(f'➡️  [放置] 切换到物理环{self.target_ring}，发送坐标并等待0x43')
            return
        else:
            self.grab_count += 1
            self.grab_idx += 1
            if self.grab_idx >= len(self.grab_order):
                self._reset_ring_state()
                self.phase = PHASE_DONE
                self._reason = 'all done'
                print(f'🎉 按任务码顺序抓回完成: {self.grab_order}')
                return
            self.target_ring = self.grab_order[self.grab_idx]

        self._reset_ring_state()
        self._reason = f'{tag} done, switch to ring{self.target_ring}'
        next_step = '等待手动推进' if self.manual_step else '发送当前目标坐标并等待0x43'
        print(f'➡️  [{tag}] 切换到物理环{self.target_ring}，{next_step}')

    @serialized
    def simulate_done(self):
        if self.phase in (PHASE_PLACE, PHASE_GRAB) and self.step_guard.accept(manual=True):
            if self.phase == PHASE_GRAB and self._grab_centering:
                message = f'手动推进 抓回中心物块 环{CENTER_RING}'
                print(message)
                self._ros_log(message)
                self._finish_grab_centering('MANUAL')
                return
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

    @serialized
    def restart(self, *, current_phase=False):
        restart_grab = current_phase and self.phase == PHASE_GRAB
        self.grab_count = self.grab_idx = 0
        if restart_grab:
            self._enter_grab_phase()
        else:
            self.phase = PHASE_PLACE
            self.place_count = self.place_idx = 0
            self._grab_centering = False
            self.target_ring = self.place_order[0]
            self.feedback.reset()
        self.stm32.is_crane_done = False
        if self.identity is not None:
            self.identity.reset()
        else:
            self.slot_tracker.reset()
        self._reset_ring_state()
        self.step_guard = StepGuard()
        self._last_result, self._last_slots = {}, {}
        self._slot_px, self._slot_depths, self._slot_labels = {}, {}, []
        self._slot_tracking_status = ''
        self._reason = f'restart: {self.phase} ring{self.target_ring}'
        label = '抓回中心物块' if restart_grab else '放置第 1 件'
        print(f'🔄 重新开始: {label}，物理环{self.target_ring}')

    @serialized
    def step_frame(self, frame, frame_seq=None):
        """本文件负责整段粗加工放置与抓回，以及超时/完成判定。"""
        self.stm32.begin_vision_frame((self.width, self.height), frame_seq)
        self._last_result, self._last_slots = {}, {}
        if self.phase == PHASE_PLACE:
            if not self._consume_step_done():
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
        if self.capture is not None or self.args.image or self.args.video:
            return
        if self._serial_link_up != self.stm32.is_connected:
            self._serial_link_up = self.stm32.is_connected
            status = 'reconnected' if self._serial_link_up else 'disconnected'
            message = f'serial {status}: {self.stm32.port}'
            print(message, flush=True)
            self._ros_log(message)
        if self._serial_link_up:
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
                    self._serial_link_up = True
                    self._ros_log(f'serial reconnected: {port}')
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

    def draw(self, frame, result=None, slot_mm=None):
        result = self._last_result if result is None else result
        slot_mm = self._last_slots if slot_mm is None else slot_mm
        display = frame.copy()
        if result:
            if getattr(self, '_display_result_source', None) is not result:
                self._update_display_centers(result)
            self.detector.draw_overlay(display, self._display_result, labels=self._slot_labels or None)
        if self.phase == PHASE_GRAB:
            self.material_detector.draw_overlay(display, self._materials,
                                                target_color_id=self.ring_colors[self.target_ring])

        if self.phase == PHASE_GRAB and self._grab_centering:
            tag = 'GRAB CENTER 0x35'
        else:
            tag = {'place': 'PLACE 0x35', 'grab': 'GRAB 0x35', 'done': 'DONE'}[self.phase]
        color = {'place': (0, 255, 255), 'grab': (255, 0, 255),
                 'done': (0, 255, 0)}[self.phase]
        ring = self.target_ring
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
        if self.capture is not None:
            ser = 'PREVIEW'
        cv2.putText(display, f'{ser} CC={self.cc_count} '
                             f'placed={self.place_count} '
                             f'grabbed={self.grab_count}',
                    (self.width - 300, 18), cv2.FONT_HERSHEY_SIMPLEX,
                    0.5, (200, 200, 200), 1)
        cv2.putText(display, getattr(self, '_slot_tracking_status', ''),
                    (10, self.height - 12), cv2.FONT_HERSHEY_SIMPLEX,
                    0.4, (0, 200, 255), 1)
        if self.phase == PHASE_PLACE and self.identity is not None:
            for roi in self.identity.rois:
                left, top, right, bottom = roi['box']
                cv2.rectangle(display, (left, top), (right - 1, bottom - 1), (0, 170, 255), 1)
        return display

    # ---------------- 主循环 ----------------

    def _read_frame(self):
        if self.args.image:
            frame = self.still.copy()
        else:
            ok, frame = self.cap.read()
            if not ok:
                return None
        if frame.shape[:2] == (self.height, self.width):
            return frame
        if self.capture is None:
            raise RuntimeError('实际图像尺寸与标定分辨率不匹配，停止发送坐标')
        ratio = min(self.width / frame.shape[1], self.height / frame.shape[0])
        scaled = cv2.resize(frame, (int(frame.shape[1] * ratio), int(frame.shape[0] * ratio)))
        canvas = np.full((self.height, self.width, 3), 240, np.uint8)
        canvas[:scaled.shape[0], :scaled.shape[1]] = scaled
        return canvas

    def _report(self, count, display):
        report = dict(
            frames=count, phase=self.phase, target_ring=self.target_ring, skipped_grab_rings=[],
            visible_count=self.identity.visible_count if self.identity else len(self._slot_px),
            stable_count=self.identity.stable_count if self.identity else None,
            labels=self._slot_labels, reason=self._reason, preview=self.capture is not None,
            serial_port=None if self.capture else self.stm32.port,
            serial_connected=self.capture is None and bool(self.stm32.is_connected),
            ros_topic=self.args.ros_topic if self.ros_pub is not None else None,
            tx_count=self.capture.count if self.capture else None,
            last_packet=self.capture.last_packet if self.capture else None)
        if self.args.output:
            output = Path(self.args.output)
            output.parent.mkdir(parents=True, exist_ok=True)
            output.with_suffix('.json').write_text(json.dumps(report, ensure_ascii=False, indent=2))
            if display is not None:
                cv2.imwrite(str(output.with_suffix('.png')), display)
        print(json.dumps(report, ensure_ascii=False))

    def run(self):
        print(f'✅ 摄像头: {self.cam_idx} {self.width}x{self.height}')
        print(f'抓回模型 {self.args.model} ({getattr(self.material_detector, "backend", "hsv")})')
        print(f'✅ 放置顺序: {self.place_order} | '
              f'抓取物理环位: 先中心环{CENTER_RING}再 {self.grab_order}，环号模式={self.args.ring_id_mode} '
              f'(radius {self.args.min_radius}-{self.args.max_radius})')
        if self.capture is not None:
            print('预演模式，串口关闭。按 c/空格推进一件，r 重置，q 退出')
        else:
            print('放置和抓回均使用 0x35，收到 0x43 或按 c/空格推进一件')
        print('按 r 重启当前放置或抓回视觉流程')
        headless = getattr(self.args, 'headless', not os.environ.get('DISPLAY'))
        if headless and not self.manual_step:
            print('无窗口模式：c/空格手动推进，r 重置，q/Ctrl+C 退出')
        print(f'按 s 保存无标记原图，目录：{snapshot_dir()}')
        print('-' * 60)

        self._reason = 'waiting for target'
        count, display = 0, None

        last_status = float('-inf')
        fps_t0 = time.monotonic()
        fps_frames = 0
        fps_val = 0.0
        try:
            if self.identity is not None and self.phase == PHASE_PLACE:
                self.identity.reader.load()
            window = 'Ring Place+Grab (0x35)'
            if not headless:
                open_preview_window(window, self.width, self.height)
            with TerminalKeyboard(headless) as keyboard:
                fail = 0
                while not self.args.frames or count < self.args.frames:
                    started = time.monotonic()
                    self.frame_stamp_ns = time.time_ns()
                    frame = self._read_frame()
                    if frame is None:
                        if self.args.video:
                            break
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

                    done = self.step_frame(frame)
                    count += 1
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
                        if self.identity is not None and self.phase == PHASE_PLACE:
                            cv2.imshow('Ring internal ROIs', self.identity.roi_panel())
                        key = cv2.waitKey(1) & 0xFF
                    if self.web is not None:
                        if display is None:
                            display = self.draw(frame, result, slot_mm)
                        self.web.update(display)
                        web_key = self.web.get_key()
                        if web_key is not None and len(web_key) == 1:
                            key = ord(web_key)
                    if self.args.output and display is None:
                        display = self.draw(frame)
                    if key in (ord('q'), 27):
                        break
                    elif key in (ord('s'), ord('S')):
                        save_raw_snapshot(frame, 'ring_place_grab')
                    elif key in RESTART_KEYS:
                        self.restart(current_phase=True)
                        done = False
                    elif key in STEP_KEYS:
                        self.simulate_done()
                    if done and (self.args.ros_entry or self.args.image or self.args.video):
                        break
                    if self.args.image or self.args.video:
                        time.sleep(max(0., 1 / CAMERA_FPS - (time.monotonic() - started)))
            if self.args.output or self.args.ros_entry or self.args.preview:
                self._report(count, display)
        finally:
            if self.cap is not None:
                self.cap.release()
            self.stm32.disconnect()
            if not headless:
                cv2.destroyAllWindows()
        if not (self.args.output or self.args.ros_entry or self.args.preview):
            print('✅ 程序退出')


def cached_main():
    """保留已有 ROS 命令的相机、串口和任务码默认值。"""
    # ROS 生成的启动脚本可能固定使用系统 Python，数字模型依赖在项目环境中。
    python = os.environ.get('AGV_PYTHON_EXECUTABLE')
    if python and os.path.abspath(python) != os.path.abspath(sys.executable):
        os.execv(python, [python, *sys.argv])
    main(ros_entry=True)


def main(argv=None, *, ros_entry=False):
    args = parse_args(argv, ros_entry=ros_entry)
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
                               max_width=PREVIEW_WIDTH, save_raw=True, restart_key=True)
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
