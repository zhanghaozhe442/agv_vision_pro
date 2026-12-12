#!/usr/bin/env python3
"""暂存区按任务顺序放置圆环。

逐帧发送当前目标环的 0x35 观测，由下位机对准和放置。
首次成功发送有效坐标后等待 0x43，并在收到反馈后切换到下一环。

用法:
    python -m agv_vision.tasks.ring_place
    python -m agv_vision.tasks.ring_place /dev/ttyUSB0
    python -m agv_vision.tasks.ring_place --camera 0 --res 640 --port /dev/ttyUSB0
    python -m agv_vision.tasks.ring_place --timeout 60
    python -m agv_vision.tasks.ring_place --ros   # 串口收发记录发到ROS话题
    python -m agv_vision.tasks.ring_place --ring-digit-backend ocr   # 环号改回通用OCR
    python -m agv_vision.tasks.ring_place --ring-digit-model-dir /path/to/model  # 指定CNN模型
    python -m agv_vision.tasks.ring_place --web   # 无桌面/SSH: 浏览器看画面并点按钮

调试 (另开终端):
    ros2 topic echo /ring_place/serial_log
    每帧发送当前环的 0x35 观测

按键:
    q        退出
    s        保存原图
    c/空格   串口未连接时: 模拟收到 crane_done (切下一环)
    r        从 1 号环重新开始
"""

import argparse
import os
from pathlib import Path
import sys
import time

# 直接运行脚本时，优先从同一份源码加载 agv_vision。
if __package__ in (None, ''):
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

import cv2

from agv_vision.paths import package_share
PROJECT_DIR = str(package_share())

from agv_vision.ring_detector import RingDetector
from agv_vision.ring_identity_cache import RingIdentityVision
from agv_vision.camera_modes import DEFAULT_MAIN_CAMERA_RES, MAIN_CAMERA_SIZES
from agv_vision.coord_converter import CoordConverter, INTRINSICS, calibration_pixel_scale
from agv_vision.detection_filter import DetectionFilter, RingYawFilter
from agv_vision.tasks.ring_centering import CENTER_RING, RingCentering
from agv_vision.tasks.ring_protocol import RingSTM32Protocol as STM32Protocol

from agv_vision.tasks.camera_utils import (
    open_camera,
    set_camera_resolution,
    list_video_indices,
)
from agv_vision.tasks.web_view import (
    PREVIEW_WIDTH, TerminalKeyboard, WebViewer, display_available,
    open_preview_window, save_raw_snapshot,
)


RING_SEQUENCE = (1, 2, 3)
SERIAL_RESCAN_INTERVAL = 2.0
SLOT_COLORS = {1: (0, 0, 255), 2: (0, 255, 0), 3: (255, 0, 0)}

PHASE_ALIGN = 'align'
PHASE_DONE = 'done'
PREVIEW_TITLE = 'Ring Place Test (0x35 + crane_done)'


def parse_args(argv):
    p = argparse.ArgumentParser(
        description='摄像头检测圆环, 依次发 1/2/3 坐标并等 crane_done')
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
    p.add_argument('--ring-order', nargs=3, type=int, choices=(1, 2, 3),
                   help='按车上颜色顺序与二维码映射得到的暂存环位顺序')
    p.add_argument('--colors', nargs=3, type=int, choices=range(1, 7),
                   help='第一轮二维码物料颜色')
    p.add_argument('--positions', nargs=3, type=int, choices=(1, 2, 3),
                   help='与 --colors 对应的暂存环位')
    p.add_argument('--slot-colors', nargs=3, type=int, choices=range(1, 7),
                   help='粗加工抓回后车上槽位1/2/3的实际颜色')
    p.add_argument('--timeout', type=float, default=0.0,
                   help='首次成功发送有效0x35后等待 crane_done 的超时秒数, '
                        '0=不限 (默认0)')
    p.add_argument('--dz-center', type=float, nargs=2, help=argparse.SUPPRESS)
    p.add_argument('--dz-size', type=float, nargs=2, help=argparse.SUPPRESS)
    p.add_argument('--dz-frames', type=int, help=argparse.SUPPRESS)
    p.add_argument('--min-radius', type=int, default=None,
                   help='圆环最小半径px (默认: 320=12, 640=20)')
    p.add_argument('--max-radius', type=int, default=None,
                   help='圆环最大半径px (默认: 320=90, 640=180)')
    p.add_argument('--min-dist', type=int, default=None,
                   help='环间最小距离px (默认: 320=16, 640=30)')
    p.add_argument('--hough-scale', type=float, default=0.5,
                   help='Hough 圆检测降采样比例 (0.25~1.0, 默认 0.5 提速)')
    p.add_argument('--ring-digit-backend', choices=('cnn', 'ocr'), default='cnn',
                   help='环号识别后端: cnn=轻量模型(默认v5), ocr=通用OCR')
    p.add_argument('--ring-digit-model-dir', default='',
                   help='环号模型目录；空为所选后端默认模型')
    p.add_argument('--ring-confirm-readings', type=int, default=3,
                   help='首次确认环号所需独立识别次数')
    p.add_argument('--ring-change-readings', type=int, default=5,
                   help='已确认环号改号所需证据数')
    p.add_argument('--ring-cache-sec', type=float, default=3.0,
                   help='无同号有效证据后的身份缓存秒数')
    p.add_argument('--ring-digit-interval-sec', type=float, default=0.1,
                   help='后台环内ROI识别采样间隔秒数')
    p.add_argument('--ros', action='store_true',
                   help='发布串口收发记录到ROS2话题 (检测到ROS环境会自动开启)')
    p.add_argument('--no-ros', action='store_true',
                   help='禁用ROS2话题发布')
    p.add_argument('--ros-topic', default='/ring_place/serial_log',
                   help='ROS2话题名 (默认 /ring_place/serial_log)')
    p.add_argument('--web', action='store_true',
                   help='启用浏览器实时画面 (无DISPLAY时自动启用)')
    p.add_argument('--web-port', type=int, default=8080,
                   help='浏览器端口, 0=关闭 (默认 8080)')
    p.add_argument('--no-window', action='store_true',
                   help='禁用本地窗口, 只保留浏览器画面')
    args = p.parse_args(argv)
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


class RosSerialTxPublisher:
    """把串口收发记录发布为 ROS2 话题 (可选)

    默认话题: /ring_place/serial_log  (std_msgs/String)
      TX ...  上位机→STM32 (CIRCLE_CENTRE 环心 / RING_SHIFT 粗移)
      RX ...  STM32→上位机 (crane_done / 其他原始帧)
    """

    def __init__(self, topic='/ring_place/serial_log'):
        import rclpy
        import rclpy.node
        from rclpy.executors import SingleThreadedExecutor
        from std_msgs.msg import String

        rclpy.init(args=[])
        self._rclpy = rclpy
        self._t0 = time.time()
        self._count = 0
        self._String = String
        self._node = rclpy.node.Node(f'ring_place_serial_log_{os.getpid()}')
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
            self._node.destroy_node()
        except Exception:
            pass
        try:
            if self._rclpy.ok():
                self._rclpy.shutdown()
        except Exception:
            pass


class RingPlaceTest:
    """摄像头检测圆环 → 依次发 1/2/3 坐标 → 等 crane_done"""

    def __init__(self, args, ros_pub=None, *, protocol=None, frame_size=None):
        self.args = args
        self.ros_pub = ros_pub
        self.web = None
        self.show_window = True
        self.yaw_filter = RingYawFilter()
        self.target_filter = DetectionFilter()
        self.centering = RingCentering()
        self.ring_seq = list(getattr(args, 'ring_order', None) or RING_SEQUENCE)
        colors, positions = getattr(args, 'colors', None), getattr(args, 'positions', None)
        slots = getattr(args, 'slot_colors', None)
        if any(v is not None for v in (colors, positions, slots)):
            if (any(v is None for v in (colors, positions, slots))
                    or len(set(colors)) != 3 or sorted(colors) != sorted(slots)
                    or sorted(positions) != [1, 2, 3]):
                raise ValueError('必须提供一致的二维码颜色、环位和车上槽位颜色')
            mapping = dict(zip(colors, positions))
            # 下位机按车上槽位1/2/3顺序取料，按各槽位实际颜色确定目标环位。
            self.ring_seq = [mapping[color] for color in slots]
            self.placement_colors = list(slots)
        else:
            self.placement_colors = []
        if sorted(self.ring_seq) != [1, 2, 3]:
            raise ValueError('暂存环位顺序必须为 1/2/3 的排列')
        self.ring_idx = 0
        self.target_ring = self.ring_seq[0]
        self.phase = PHASE_ALIGN
        self.place_count = 0
        self.cc_count = 0
        self.last_mm = None
        self._send_t0 = None
        self._reason = ''
        self._last_serial_scan = 0.0
        self._slot_labels = []
        self._slot_px = {}
        self._last_result, self._last_slots = {}, {}
        self._place_sent = False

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
            'color_detect': False,
        })
        self.detector.set_center(self.width // 2, self.height // 2)

        self.identity = RingIdentityVision(
            model_dir=getattr(args, 'ring_digit_model_dir', ''),
            backend=getattr(args, 'ring_digit_backend', 'cnn'),
            confirm_readings=getattr(args, 'ring_confirm_readings', 3),
            change_readings=getattr(args, 'ring_change_readings', 5),
            memory_seconds=getattr(args, 'ring_cache_sec', 3.),
            interval=getattr(args, 'ring_digit_interval_sec', .1),
            match_dist=90.0 * calibration_pixel_scale(self.width),
        )
        # 兼容旧属性；环号来自印刷数字，不再按左右位置推断。
        self.slot_tracker = self.identity.tracker
        self.digit_reader = self.identity.reader
        print(f'✅ 环号识别: backend={args.ring_digit_backend} '
              f'model={getattr(self.digit_reader, "model_dir", "-")}')

        self.manual_step = protocol is None and getattr(args, 'manual_step', False)
        if self.manual_step:
            self.stm32 = STM32Protocol()
        else:
            self.stm32 = protocol if protocol is not None else connect_serial(args.port)
        self.stm32.on_rx_data = self._on_rx

    # ---------------- 发送 ----------------

    def _ros_log(self, text):
        """串口收发记录 -> ROS话题 (未启用则忽略)"""
        if self.ros_pub is not None:
            self.ros_pub.publish(text)

    def _on_rx(self, name, raw):
        """每收到一帧下位机数据 -> ROS话题记录"""
        self._ros_log(f'RX {name} {bytes(raw).hex(" ")}')

    def _detect_slots(self, result, frame=None):
        tracked = self.identity.process(frame, result)
        slot_mm = {}
        self._slot_depths = {}
        self._slot_px = {}
        # 槽位像素位置 + 印刷数字识别出的实际环号。
        self._slot_labels = list(self.identity.labels)
        self._slot_tracking_status = self.identity.status
        for t in tracked:
            mm = self.converter.ring_offset_to_mm(
                t['cx'] - self.detector.center_x,
                t['cy'] - self.detector.center_y,
                result.get('min_radius', self.args.min_radius),
                reference_px=(self.detector.center_x, self.detector.center_y),
            )
            if mm is not None:
                slot_mm[t['slot_id']] = (mm[0], mm[1])
                self._slot_depths[t['slot_id']] = mm[2]
                self._slot_px[t['slot_id']] = (t['cx'], t['cy'])
        return slot_mm

    def _consume_place_done(self):
        if not self.stm32.is_crane_done:
            return False
        if not self._place_sent:
            self.stm32.is_crane_done = False
            self._ros_log('忽略当前件尚未发送有效0x35时的旧0x43')
            return False
        self._ros_log(f'RX crane_done -> ring{self.target_ring} done')
        self._on_place_done()
        return True

    def step_align(self, result, slot_mm):
        if self._consume_place_done():
            return
        centering = self.ring_idx == 0 and self.centering.active
        ring = CENTER_RING if centering else self.target_ring
        target = self.target_filter.update(slot_mm.get(ring))
        yaw = self.yaw_filter.update(result)
        reference = (self.detector.center_x, self.detector.center_y)
        self.last_mm = target
        self._reason = f'ring{ring} 0x35 observation={target}'
        sent = self.stm32.observe_ring(
            4, self.ring_idx + 1, ring, target, yaw, self.identity.rois,
            depth_mm=getattr(self, '_slot_depths', {}).get(ring), reference_px=reference)
        if sent and target is not None:
            self.cc_count += 1
            self._ros_log(f'TX 0x35 job={self.ring_idx + 1} ring={ring} xy={target} yaw={yaw:.2f}')

        if centering:
            point = self._slot_px.get(ring) if sent and target is not None else None
            self._reason = self.centering.update(self.stm32.frame_seq, point, reference)
            self.stm32.is_crane_done = False
            if not self.centering.active and ring != self.target_ring:
                self.target_filter.reset()
            return

        if sent and target is not None and not self._place_sent:
            self._place_sent = True
            self._send_t0 = time.time()
            self._ros_log(f'环{self.target_ring} 有效坐标已发送，等待0x43')

        if self._consume_place_done():
            return

        if self.args.timeout > 0 and self._send_t0 is not None:
            if time.time() - self._send_t0 > self.args.timeout:
                print(f'❌ 环{self.target_ring} 等待 crane_done 超时')
                self.phase = PHASE_DONE

    def _on_place_done(self):
        self.stm32.is_crane_done = False
        self._place_sent = False
        self._send_t0 = None
        self.place_count += 1
        print(f'✅ 环{self.target_ring} 放置完成 (#{self.place_count})')

        self.ring_idx += 1
        if self.ring_idx >= len(self.ring_seq):
            self.phase = PHASE_DONE
            self._reason = 'all rings done'
            print('🎉 1/2/3 号圆环全部放置完成')
            return

        self.target_ring = self.ring_seq[self.ring_idx]
        self._ros_log(f'target -> ring{self.target_ring}')
        self.detector.reset_stability()
        self.yaw_filter.reset()
        self.target_filter.reset()
        self._reason = f'switch to ring{self.target_ring}'
        next_step = '等待手动推进' if self.manual_step else '持续发送0x35，收到0x43后切环'
        print(f'➡️  切换到环{self.target_ring} ({next_step})')

    def restart(self):
        self.place_count = 0
        self.ring_idx = 0
        self.target_ring = self.ring_seq[0]
        self.phase = PHASE_ALIGN
        self.stm32.is_crane_done = False
        self.detector.reset_stability()
        self.yaw_filter.reset()
        self.target_filter.reset()
        self.identity.reset()
        self.centering.reset()
        self._last_result, self._last_slots = {}, {}
        self._place_sent = False
        self._send_t0 = None
        self._reason = 'restart: centering ring2'
        print('🔄 重新开始: 先对中 2 号环')

    def step_frame(self, frame, frame_seq=None):
        """按本文件的环位顺序完成整段暂存放置。"""
        self.stm32.begin_vision_frame((self.width, self.height), frame_seq)
        self._last_result, self._last_slots = {}, {}
        if self.phase == PHASE_ALIGN and not self._consume_place_done():
            self._last_result = self.detector.process_frame(frame)
            self._last_slots = self._detect_slots(self._last_result, frame)
            self.step_align(self._last_result, self._last_slots)
        done = self.place_count == len(self.ring_seq)
        if self.phase == PHASE_DONE and not done:
            raise RuntimeError('暂存区动作超时，未完成全部放置')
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

    def draw(self, frame, result, slot_mm):
        display = frame.copy()
        if result:
            self.detector.draw_overlay(display, result, labels=self._slot_labels or None)

        ring = CENTER_RING if self.ring_idx == 0 and self.centering.active else self.target_ring
        cv2.putText(display,
                    f'[PLACE] ring={ring}/3 '
                    f'phase={self.phase} done={self.place_count}',
                    (10, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.55,
                    SLOT_COLORS.get(ring, (255, 255, 255)), 2)

        for i, rid in enumerate((1, 2, 3)):
            if rid in slot_mm:
                x, y = slot_mm[rid]
                cv2.putText(display, f'ring{rid}=({x:.1f},{y:.1f})mm',
                            (10, 46 + i * 20), cv2.FONT_HERSHEY_SIMPLEX,
                            0.5, SLOT_COLORS[rid], 1)

        if self._reason:
            cv2.putText(display, self._reason, (10, 46 + 3 * 20),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)

        text = '0x35'
        if self._place_sent:
            text += '  WAIT 0x43'
        cv2.putText(display, text, (10, 46 + 4 * 20),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                    (0, 255, 0) if self._place_sent else (0, 200, 255), 1)

        ser = 'serial:ON' if self.stm32.is_connected else 'serial:OFF'
        cv2.putText(display, f'{ser} CC={self.cc_count} '
                             f'placed={self.place_count}',
                    (self.width - 260, 18), cv2.FONT_HERSHEY_SIMPLEX,
                    0.5, (200, 200, 200), 1)
        return display

    def close(self):
        self.identity.close()

    def _render(self, display):
        if self.web is not None:
            self.web.update(display)
        if self.show_window:
            cv2.imshow(PREVIEW_TITLE, display)

    def _read_key(self, keyboard=None):
        key = keyboard.read() if keyboard is not None else None
        if self.show_window:
            key = cv2.waitKey(1) & 0xFF
        if self.web is not None:
            web_key = self.web.get_key()
            if web_key is not None:
                key = ord(web_key) if len(web_key) == 1 else 0xFF
        return 0xFF if key is None else key

    # ---------------- 主循环 ----------------

    def run(self, keyboard=None):
        print(f'✅ 摄像头: {self.cam_idx} {self.width}x{self.height}')
        print(f'✅ 圆环序列: {self.ring_seq} '
              f'(radius {self.args.min_radius}-{self.args.max_radius})')
        if self.manual_step:
            print('手动预演：实时相机，串口关闭。按 c/空格推进一件，r 重置，q 退出')
        else:
            print('逐帧发送 0x35 环位观测，首次有效发送后等待 0x43')
            print('等 crane_done 切下一环, 按 q 退出, 按 r 重新开始')
        print('-' * 60)

        self._reason = f'ring{self.target_ring} align'

        fail = 0
        try:
            if self.show_window:
                open_preview_window(PREVIEW_TITLE, self.width, self.height)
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

                self._auto_reconnect_serial()

                self.step_frame(frame)
                display = self.draw(frame, self._last_result, self._last_slots)
                self._render(display)

                key = self._read_key(keyboard)
                if key == ord('q'):
                    break
                elif key in (ord('s'), ord('S')):
                    save_raw_snapshot(frame, 'ring_place_snapshot')
                elif key == ord('r'):
                    self.restart()
                elif key in (ord('c'), ord(' ')):
                    if self.phase == PHASE_ALIGN:
                        print('🔧 模拟收到 crane_done')
                        self.stm32.is_crane_done = True
                        self._on_place_done()
        finally:
            self.cap.release()
            if self.show_window:
                cv2.destroyAllWindows()
            self.stm32.disconnect()
        print('✅ 程序退出')


def main():
    args = parse_args(sys.argv[1:])
    ros_pub = None
    enable_ros = (not args.no_ros) and (args.ros or ros_available())
    if enable_ros:
        try:
            ros_pub = RosSerialTxPublisher(topic=args.ros_topic)
            print(f'✅ ROS2 串口收发记录话题: {args.ros_topic} (TX/RX)')
            print(f'   另开终端查看: ros2 topic echo {args.ros_topic}')
        except Exception as e:
            print(f'⚠️  ROS2 话题初始化失败: {e}')
            ros_pub = None
    else:
        print('ℹ️  未启用 ROS2 话题 (加 --ros 可强制启用)')
    flow = None
    viewer = None
    has_gui = display_available()
    want_web = (args.web or args.no_window or not has_gui) and args.web_port != 0
    try:
        if want_web:
            viewer = WebViewer('Ring Place Test', port=args.web_port,
                               max_width=PREVIEW_WIDTH, save_raw=True)
            print(f'🌐 无桌面/浏览器模式: http://<本机IP>:{viewer.port}/ '
                  f'(按钮代替 q/s/r/c/空格)')
        flow = RingPlaceTest(args, ros_pub=ros_pub)
        flow.web = viewer
        flow.show_window = (not args.no_window) and has_gui and not args.web
        with TerminalKeyboard(args.manual_step and not flow.show_window) as keyboard:
            flow.run(keyboard)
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
