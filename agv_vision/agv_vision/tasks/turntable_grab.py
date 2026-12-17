#!/usr/bin/env python3
"""
转盘顺序抓取，使用 0x35 发送当前目标物料观测。

物块识别: YOLO，NX 默认近距 v2 TensorRT 引擎

YOLO 只处理固定 ROI 区域，微调目标由检测到的物块中心计算。

目标确认后直接报告当前帧实测坐标，漏检时跳过空观测。
按任务色顺序装入车槽 1/2/3，每件等待 0x43。

用法:
  python turntable_grab.py --order 412+321+214+312 --batch 1
  python turntable_grab.py 3 /dev/ttyUSB0 --order 412+321+214+312 --batch 2

常用选项:
  --res 320|640|1920      分辨率宽度 (默认使用配置文件的 camera.main_camera_res)
  --model PATH       指定 YOLO .engine 或 .onnx 模型
  --conf 0.25        YOLO 置信度阈值
  --iou 0.45         YOLO NMS IoU 阈值
  --min-area N       物块检测框等效面积过滤 (默认: 320=200, 640=800)
  --order CODE        四组任务码，按 --batch 选择颜色顺序
  --ros / --no-ros   启用/禁用ROS2串口收发记录话题

洋红十字标出当前帧确认的物块坐标。

按键:
  r 重置本轮
  f    强制推进当前件
  c/空格  手动推进当前件，串口保持连接
  s 保存原图   q 退出
"""

import argparse
import math
import os
from pathlib import Path
import sys
import time
import threading

# 直接运行脚本时，优先从同一份源码加载 agv_vision。
if __package__ in (None, ''):
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

import cv2

from agv_vision.paths import package_share, yolo_model_path
PROJECT_DIR = str(package_share())

from agv_vision.material_detector import COLOR_NAMES, create_material_detector, get_material_detector_mode
from agv_vision.yolo_detector import YoloDetector
from agv_vision.camera_modes import DEFAULT_MAIN_CAMERA_RES, MAIN_CAMERA_SIZES, scale_camera_roi
from agv_vision.coord_converter import CoordConverter, INTRINSICS, calibration_pixel_scale
from agv_vision.runtime_config import get_section
from agv_vision.detection_filter import DetectionFilter
from agv_vision.serial_protocol import STM32Protocol, _validate_rx_frame
from agv_vision.tasks import parse_order_args
from agv_vision.tasks.manual_step import STEP_KEYS, StepGuard
from agv_vision.tasks.camera_utils import (
    open_camera,
    set_camera_resolution,
    list_video_indices,
)
from agv_vision.tasks.web_view import (
    PREVIEW_WIDTH, TerminalKeyboard, WebViewer, display_available,
    open_preview_window, save_raw_snapshot,
)

COLOR_BGR = {
    1: (0, 0, 255),
    2: (0, 255, 255),
    3: (255, 0, 0),
    4: (0, 255, 0),
    5: (50, 50, 50),
    6: (255, 200, 0),
}

# 0x42 SELECT_RING 已停用；保留常量仅为方便恢复。
SELECT_RING_REPEAT = 10

# 一次抓取下位机会连发多帧 0x43, 该时间窗内的重复帧只推进一次 (秒)
CRANE_DONE_DEBOUNCE = 0.050

# 下位机回传帧 -> 日志文字
RX_LABELS = {
    'car_reached': '车体移动到位 (0x39)',
    'rotate_reached': '旋转到位 (0x40)',
    'crane_done': '塔吊动作完成 (0x43)',
    'unknown': '未知数据',
}

SERIAL_RESCAN_INTERVAL = 2.0  # 串口未连接时自动重连的扫描间隔 (秒)
PREVIEW_TITLE = 'Merge Turntable Loop: TUNE -> GRAB'

# 阶段名
PHASE_CRANE = 'crane_wait'      # 0x42已停用, 等 crane_done
PHASE_DONE = 'round_done'       # 一轮完成

# 状态机阶段 -> 画面上状态文字颜色 (BGR)
PHASE_COLORS = {
    PHASE_CRANE: (255, 0, 255),
    PHASE_DONE: (0, 255, 0),
}


def parse_args(argv):
    p = argparse.ArgumentParser(description='微调+抓取闭环循环状态机')
    p.add_argument('camera', nargs='?', type=int, default=None,
                   help='摄像头索引 (默认自动)')
    p.add_argument('port', nargs='?', default=None,
                   help='串口设备, 如 /dev/ttyUSB0 (省略则自动搜索)')
    p.add_argument('--manual-step', action='store_true',
                   help='实时相机手动预演，按 c/空格推进，禁用串口')
    p.add_argument('--res', type=int, choices=MAIN_CAMERA_SIZES, default=DEFAULT_MAIN_CAMERA_RES,
                   help='分辨率宽度 (配置默认 %(default)s)')
    p.add_argument('--model', default=yolo_model_path(),
                   help='原料 YOLO 模型，NX 默认近距 v2 TensorRT 引擎 (默认 %(default)s)')
    p.add_argument('--conf', type=float, default=0.35,
                   help='YOLO 置信度阈值 (默认0.25)')
    p.add_argument('--iou', type=float, default=0.45,
                   help='YOLO NMS IoU 阈值 (默认0.45)')
    p.add_argument('--min-area', type=int, default=None,
                   help='物块检测框等效面积过滤 (默认: 320=200, 640=800)')
    p.add_argument('--only-target', action='store_true', help=argparse.SUPPRESS)
    p.add_argument('--roi', type=int, nargs=4, default=None,
                   help='YOLO ROI "x y w h" (默认读取 agv_runtime.yaml 中的 turntable_vision.roi)')
    # 仅兼容旧命令，原料站始终直通实测坐标。
    p.add_argument('--stable-frames', '--dz-frames', type=int, help=argparse.SUPPRESS)
    p.add_argument('--smooth-alpha', type=float, help=argparse.SUPPRESS)
    p.add_argument('--target-xy', type=float, nargs=2, help=argparse.SUPPRESS)
    p.add_argument('--deadzone', type=float, help=argparse.SUPPRESS)
    # 兼容旧启动命令。
    p.add_argument('--force-settle', type=float, help=argparse.SUPPRESS)
    p.add_argument('--ros', action='store_true',
                   help='发布串口收发记录到ROS2话题 (检测到ROS环境会自动开启)')
    p.add_argument('--no-ros', action='store_true',
                   help='禁用ROS2话题发布')
    p.add_argument('--ros-topic', default='/turntable_tune/serial_log',
                   help='ROS2话题名 (默认 /turntable_tune/serial_log)')
    p.add_argument('--web', action='store_true',
                   help='启用浏览器实时画面 (无DISPLAY时自动启用)')
    p.add_argument('--web-port', type=int, default=8080,
                   help='浏览器端口, 0=关闭 (默认 8080)')
    p.add_argument('--no-window', action='store_true',
                   help='禁用本地窗口, 只保留浏览器画面')
    args, order = parse_order_args(p, argv, select_batch=True)
    args.colors = order[f'batch{args.batch}_colors']
    if args.manual_step and args.port:
        p.error('--manual-step 与串口参数不能同时使用')
    if args.min_area is None:
        args.min_area = round(800 * calibration_pixel_scale(args.res) ** 2)
    return args


def ros_available():
    """检测当前 shell 是否已 source ROS2 环境 (rclpy 可导入)"""
    if not os.environ.get('ROS_DISTRO'):
        return False
    try:
        import rclpy  # noqa: F401
        return True
    except Exception:
        return False


def usb_serial_devices():
    """列出当前可用的 USB 串口设备 (ttyUSB*/ttyACM*, 已排序去重)"""
    import glob
    ports = set()
    for pattern in ('/dev/ttyUSB[0-9]*', '/dev/ttyACM[0-9]*'):
        ports.update(glob.glob(pattern))
    return sorted(ports)


class RosSerialTxPublisher:
    """把串口收发记录发布为 ROS2 话题 (可选)

    默认话题: /turntable_tune/serial_log  (std_msgs/String)
      TX ...  上位机→STM32 (RAWDATA坐标 / SELECT_RING / CRANE_EXECUTE)
      RX ...  STM32→上位机 (car_reached / rotate_reached / crane_done)
    """

    def __init__(self, topic='/turntable_tune/serial_log'):
        import rclpy
        import rclpy.node
        from rclpy.executors import SingleThreadedExecutor
        from std_msgs.msg import String

        rclpy.init(args=[])
        self._rclpy = rclpy
        self._t0 = time.time()
        self._count = 0
        self._String = String
        self._node = rclpy.node.Node(f'merge_turntable_serial_log_{os.getpid()}')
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


class MergeTurntableLoop:
    """先整体微调，再按任务颜色顺序逐件抓取并确认 0x43。"""

    def __init__(self, args, ros_pub=None, *, protocol=None, frame_size=None,
                 detector=None):
        self.args = args
        self.web = None
        self.show_window = True
        self._state_lock = threading.RLock()
        self.step_guard = StepGuard()
        self._closed = False
        self._awaiting_grab_feedback = False
        self.camera_index = args.camera
        self.port = args.port or ''
        self.order = args.colors
        self.total_count = len(self.order)
        self.done_count = 0

        turntable_cfg = get_section('turntable_vision')
        self.verify_points = turntable_cfg.get('verify_points', [None] * 3)
        self.verify_size = turntable_cfg.get('verify_size')
        self.verify_required = self.verify_points != [None] * 3
        self._verify_timer = None
        self.cancel_verify()
        # 摄像头 + 分辨率
        # 集成模式接收 ROS 图像和共享协议；独立测试仍自行打开相机。
        if protocol is not None:
            self.cap, self.cam_idx = None, None
            self.width, self.height = frame_size or MAIN_CAMERA_SIZES[args.res]
            if (self.width, self.height) != MAIN_CAMERA_SIZES[args.res]:
                raise ValueError('frame_size 必须匹配标定分辨率 --res')
        else:
            self.cap, self.cam_idx = open_camera(self.camera_index)
            if self.cap is None:
                raise SystemExit(
                    f'❌ 找不到能出图的摄像头, 可用: /dev/video{list_video_indices()}'
                )
            self.width, self.height = set_camera_resolution(
                self.cap, *MAIN_CAMERA_SIZES[args.res]
            )

        # 命令行 --roi 使用当前画面的像素，配置 ROI 按参考分辨率换算。
        self.detect_roi = scale_camera_roi(turntable_cfg['roi'], (self.width, self.height))
        self.roi_y, self.roi_h = self.detect_roi[1], self.detect_roi[3]
        if args.roi:
            x, y, w, h = args.roi
            if (x >= 0 and y >= 0 and w > 0 and h > 0
                    and x + w <= self.width and y + h <= self.height):
                self.roi_y, self.roi_h = y, h
                self.detect_roi = [x, y, w, h]
            else:
                print(f'⚠️  --roi {args.roi} 超出画面 '
                      f'{self.width}x{self.height}, 使用默认ROI '
                      f'{self.detect_roi}')

        # 像素->mm (按分辨率选内参)
        if args.res == 1920 and (self.width, self.height) != MAIN_CAMERA_SIZES[args.res]:
            self.cap.release()
            raise RuntimeError('实际相机分辨率与 1920×1080 标定不匹配')
        k = INTRINSICS.get(self.width) or INTRINSICS[640]
        self.converter = CoordConverter(
            fx=k['fx'], fy=k['fy'], cx=k['cx'], cy=k['cy'],
            dist_coeffs=k['dist'], material_diameter_mm=50.0,
        )

        if detector is None:
            if get_material_detector_mode() == 'yolo':
                self.detector = YoloDetector(
                    model_path=args.model,
                    conf=args.conf,
                    iou=args.iou,
                    center_x=self.converter.cx,
                    center_y=self.converter.cy,
                    roi=self.detect_roi,
                    min_area=args.min_area,
                    max_area=math.inf,
                )
            else:
                self.detector = create_material_detector(
                    model_path=args.model,
                    conf=args.conf,
                    iou=args.iou,
                    center_x=self.converter.cx,
                    center_y=self.converter.cy,
                    roi=self.detect_roi,
                    min_area=args.min_area,
                )
        else:
            # 任务节点注入已预热模型；独立测试仍自行加载。
            self.detector = detector
            if hasattr(self.detector, 'conf'):
                self.detector.conf, self.detector.iou = args.conf, args.iou
            if getattr(self.detector, 'backend', None) in ('opencv', 'tensorrt'):
                self.detector.max_area = math.inf
            self.detector.min_area = args.min_area
            self.detector.set_center(self.converter.cx, self.converter.cy)
            self.detector.set_roi(self.detect_roi)
        print(f'原料模型 {args.model} '
              f'({getattr(self.detector, "backend", "hsv")}, conf={args.conf}, iou={args.iou})')

        # ---- 串口: 手动指定优先; 未指定 / 打开失败时自动搜索 ----
        self.manual_step = protocol is None and getattr(args, 'manual_step', False)
        if protocol is not None:
            self.stm32 = protocol
        elif self.manual_step:
            self.stm32 = STM32Protocol()
        else:
            self.stm32 = None
            tried = []

            def _try_open(port):
                proto = STM32Protocol(port=port, baud=115200, write_timeout=0.1)
                if proto.connect():
                    return proto
                return None

            if args.port:
                tried.append(args.port)
                proto = _try_open(args.port)
                if proto is not None:
                    self.stm32 = proto
                    self.port = args.port
                    print(f'✅ 串口已连接: {self.port}')
                else:
                    print(f'⚠️  手动端口 {args.port} 连接失败, 自动搜索...')

            if self.stm32 is None:
                devs = usb_serial_devices()
                if devs:
                    print(f'🔍 发现 USB 串口: {", ".join(devs)}')
                for port in devs:
                    if port in tried:
                        continue
                    proto = _try_open(port)
                    if proto is not None:
                        self.stm32 = proto
                        self.port = port
                        print(f'✅ 串口自动搜索成功: {port}')
                        break
                if self.stm32 is None:
                    self.port = args.port or (devs[0] if devs else '')
                    self.stm32 = STM32Protocol(
                        port=self.port or '/dev/ttyUSB0', baud=115200, write_timeout=0.1)
                    if devs:
                        print(f'❌ 无法打开串口: {", ".join(devs)}')
                    print('⚠️  未连接串口 (自动模式可用 c 键模拟 crane_done 调试)')

        self.phase = PHASE_CRANE
        self.last_mm = None
        self.last_dist = 0.0
        self.send_count = 0
        self.select_count = 0
        self.grab_count = 0
        self.start_time = time.time()
        self._stream_reason = ''
        self._cur_target_color = self.order[0]
        self._last_serial_scan = 0.0
        self._materials = []
        # 只确认新目标和位置突变，response=1 不创建 Kalman。
        self._confirmation = DetectionFilter(response=1)
        self._mcu_state = None
        self._state_since_ns = time.monotonic_ns()
        self._last_crane_rx_t = float('-inf')     # 上次接受 0x43 的时刻 (重复帧抑制)

        self.ros_pub = ros_pub
        self._bind_serial_callbacks()

    def _bind_serial_callbacks(self):
        # 将下位机回包发布到 ROS 话题，并处理抓取完成事件。
        self.stm32.on_rx_data = self._on_rx_data
        self.stm32.on_mcu_state = self._on_mcu_state

    def _on_mcu_state(self, state):
        with self._state_lock:
            if self._closed or state.station != 1 or state.error:
                return
            if state.rx_time_ns:
                if state.rx_time_ns <= self._state_since_ns:
                    return
                self._state_since_ns = state.rx_time_ns
            self._mcu_state = state

    def step_frame(self, frame, frame_seq=None):
        """每帧作业与串口完成回调串行，避免换色期间重用旧目标。"""
        with self._state_lock:
            if self._closed:
                return False
            if self.stm32.is_crane_done:
                self._on_crane_done_rx()
            self._materials = []
            self.stm32.begin_vision_frame((self.width, self.height), frame_seq)
            if self.phase == PHASE_CRANE:
                self.step_crane(frame)
            return self.phase == PHASE_DONE and self.done_count == self.total_count

    def _on_rx_data(self, name, raw):
        """收到一帧串口数据后发布到 ROS 话题。"""
        hexs = ' '.join(f'{b:02X}' for b in raw)
        text = f'{RX_LABELS.get(name, name)} [{hexs}]'
        self._pub_rx(text)
        if name == 'grab_verify':
            try:
                request = _validate_rx_frame(raw, 0x2C, 10)
            except ValueError:
                return
            with self._state_lock:
                self._request_verify(request)
        if name == 'crane_done':
            self._on_crane_done_rx()

    def cancel_verify(self):
        with self._state_lock:
            if self._verify_timer:
                self._verify_timer.cancel()
            self._verify_timer = None
            self._verify_request = None
            self._verify_reply = None
            self._verified = False

    def _valid_points(self):
        points = self.verify_points
        return (self.verify_size == [self.width, self.height]
                and isinstance(points, list) and len(points) == 3
                and all(isinstance(p, list) and len(p) == 2
                        and all(type(v) is int for v in p)
                        and 0 <= p[0] < self.width and 0 <= p[1] < self.height
                        for p in points))

    @staticmethod
    def _verify_color_name(color):
        return {1: '红', 2: '黄', 3: '蓝', 4: '绿', 5: '黑', 6: '浅蓝'}.get(color, f'未知({color})')

    def _reject_verify(self, raw, reason):
        sent = self.stm32.grab_verify_send(*raw[2:6], 0, 5)
        print(f'[复核] 未执行检测：{reason}，0x37 result=05 发送{"成功" if sent else "失败"}', flush=True)

    def _request_verify(self, raw):
        if self._closed:
            return
        self.verify_required = True
        seq, batch, job, slot, target, reserved = raw[2:8]
        print(f'[复核] 收到请求 0x2C seq={seq} 批次={batch} 第{job}件 槽={slot} '
              f'目标={self._verify_color_name(target)}({target})', flush=True)
        if (not seq or reserved or not self._awaiting_grab_feedback
                or self.phase != PHASE_CRANE or batch != self.args.batch
                or job != self.done_count + 1 or slot != job
                or target != self._cur_target_color):
            self._reject_verify(raw, '任务或状态不匹配')
            return
        if raw == self._verify_request:
            if self._verify_reply is None:
                print('[复核] 重复请求，正在等待新帧', flush=True)
            else:
                if time.monotonic() - self._reply_time <= 4:
                    print('[复核] 重复请求，重发缓存结果', flush=True)
                    self._send_verify()
                else:
                    self._verified = False
                    self._reject_verify(raw, '缓存已过期，请换序号')
            return
        if self._verify_timer or (self._verify_request and self._verify_request[2] == seq):
            self._reject_verify(raw, '正在复核或序号冲突')
            return
        self.cancel_verify()
        self._verify_request = raw
        self._reset_target()  # 复核前的坐标不能用于重抓
        self._verify_last_frame = self.stm32.frame_seq
        self._deadline = time.monotonic() + 0.8
        if not self._valid_points():
            print('[复核] 检测点无效或配置分辨率不匹配', flush=True)
            self._finish_verify(0, 4)
            return
        self._verify_timer = threading.Timer(0.8, self._expire_verify, args=(raw,))
        self._verify_timer.daemon = True
        self._verify_timer.start()

    def _expire_verify(self, request):
        with self._state_lock:
            if request is self._verify_request and self._verify_timer:
                print('[复核] 等待相机新帧超时', flush=True)
                self._finish_verify(0, 4)

    def _send_verify(self):
        sent = self.stm32.grab_verify_send(*self._verify_request[2:6], *self._verify_reply)
        self._verified = bool(sent and self._verify_reply[1] == 0)
        seen, result = self._verify_reply
        verdict = {0: '抓取成功', 1: '抓取失败，三个点均未检测到目标', 4: '复核失败，无法判定抓取结果'}[result]
        print(f'[复核] {verdict} | 0x37 seq={self._verify_request[2]} seen={seen} '
              f'result={result:02X} 发送{"成功" if sent else "失败"}', flush=True)
        self._pub_tx('GRAB_VERIFY(0x37)', str(self._verify_reply), sent)

    def _finish_verify(self, seen, result):
        if self._verify_timer:
            self._verify_timer.cancel()
        self._verify_timer = None
        self._verify_reply = (seen, result)
        self._reply_time = time.monotonic()
        self._send_verify()
        if result == 1:
            print(f'[复核] 恢复第{self.done_count + 1}件'
                  f'{self._verify_color_name(self._cur_target_color)}色跟踪，重新确认后发送 0x35',
                  flush=True)

    @property
    def verify_blocks_tracking(self):
        # 01 只缓存供同序号重传，下一帧继续跟踪当前物料。
        return self._verify_request is not None and self._verify_reply != (0, 1)

    def _verify_frame(self, frame):
        if not self._verify_timer:
            return
        if self._verify_last_frame == self.stm32.frame_seq:
            return
        self._verify_last_frame = self.stm32.frame_seq
        if frame is None or list(frame.shape[1::-1]) != self.verify_size:
            print('[复核] 空帧或图像尺寸不匹配', flush=True)
            self._finish_verify(0, 4)
            return
        try:
            self.detector.set_roi(None)
            self._materials = self.detector.detect_all(frame)
        except Exception as exc:
            print(f'入槽复核检测失败: {exc}')
            self._finish_verify(0, 4)
            return
        finally:
            self.detector.set_roi(self.detect_roi)
        if time.monotonic() >= self._deadline:
            print('[复核] 检测超时', flush=True)
            self._finish_verify(0, 4)
            return
        target = self._cur_target_color
        labels = []
        found = False
        for idx, (x, y) in enumerate(self.verify_points, 1):
            colors = set()
            for material in self._materials:
                x1, y1, x2, y2 = material['box']
                if x1 <= x <= x2 and y1 <= y <= y2:
                    colors.add(material['color_id'])
            found |= target in colors
            name = '/'.join(self._verify_color_name(c) for c in sorted(colors)) or '未检出'
            labels.append(f'点{idx}({x},{y})={name}')
        print('[复核] 检测车上转盘物料为 ' + '，'.join(labels), flush=True)
        self._finish_verify(target if found else 0, 0 if found else 1)

    def _on_crane_done_rx(self):
        """回调和标志轮询共用一次消费；只确认已经发送坐标的当前目标。"""
        with self._state_lock:
            self.stm32.is_crane_done = False
            if (self._closed or self.done_count >= self.total_count
                    or self.phase != PHASE_CRANE
                    or (self.verify_required and
                        (not self._verified or time.monotonic() - self._reply_time > 4))
                    or not self._awaiting_grab_feedback):
                return False
            now = time.monotonic()
            state = self._mcu_state
            confirmed = (state is not None and state.done == self.done_count + 1
                         and state.job in (self.done_count + 1, self.done_count + 2))
            if not self._verified and not confirmed and now - self._last_crane_rx_t < CRANE_DONE_DEBOUNCE:
                return False
            if not self.step_guard.accept(manual=False):
                return False
            self._last_crane_rx_t = now
            self._on_crane_done()
            return True

    def _auto_reconnect_serial(self):
        if self.manual_step or self.stm32.is_connected:
            return
        self.cancel_verify()
        now = time.time()
        if now - self._last_serial_scan < SERIAL_RESCAN_INTERVAL:
            return
        self._last_serial_scan = now

        candidates = usb_serial_devices()
        if not candidates:
            candidates = ['/dev/ttyUSB0', '/dev/ttyUSB1',
                          '/dev/ttyACM0', '/dev/ttyACM1']
        for port in candidates:
            if self.stm32.is_connected:
                break
            try:
                self.stm32.disconnect()
                self.stm32.port = port
                if self.stm32.connect():
                    self.port = port
                    self._bind_serial_callbacks()
                    print(f'✅ 串口已自动重连: {port}')
                    break
            except Exception:
                continue

    def _pub_tx(self, cmd, detail, ok):
        pub = getattr(self, 'ros_pub', None)
        if pub is None:
            return
        status = 'SENT' if ok else 'SKIP(serial off)'
        pub.publish(f'TX {cmd} {detail} -> {status}')

    def _pub_rx(self, text):
        pub = getattr(self, 'ros_pub', None)
        if pub is None:
            return
        pub.publish(f'RX {text}')

    # ---------------- 发送 ----------------

    def _reset_target(self):
        self._confirmation.reset()
        self.last_mm = None
        self.last_dist = 0.0

    def _mm_to_pixel(self, x, y, z):
        return self.converter.project_target(x, y, z)

    # 0x42 SELECT_RING 已停用；抓取由下位机根据 RAWDATA 坐标流自行处理。
    # def _send_select_ring(self, ring_pos):
    #     """发送 SELECT_RING(0x42) 选环指令"""
    #     ok = False
    #     if self.stm32.is_connected:
    #         self.stm32.select_ring(ring_pos)
    #         self.select_count += 1
    #         ok = True
    #     print(f'📤 SELECT_RING (0x42) ring={ring_pos} '
    #           f'{"SENT" if ok else "SKIP(serial off)"}')
    #     self._pub_tx('SELECT_RING', f'ring={ring_pos} (0x42)', ok)
    #
    # def _send_select_ring_repeat(self, ring_pos):
    #     """连发 SELECT_RING_REPEAT 次 (防丢包)"""
    #     for _ in range(SELECT_RING_REPEAT):
    #         self._send_select_ring(ring_pos)
    #     self._last_select_ring = ring_pos

    # ---------------- 视觉 ----------------

    def _mat_xyz(self, mat):
        """检测框 -> (x,y,z)mm, 无有效框返回 None"""
        if mat is None or mat.get('box') is None:
            return None
        xyz = self.detector.box_width_to_mm(mat['box'], self.converter)
        if xyz is None or not all(math.isfinite(value) for value in xyz) or xyz[2] <= 0:
            return None
        # 物块沿用相机坐标，X 向右、Y 向下。
        return xyz

    def _pick_bottom_from(self, mats):
        """从检测结果列表中取位置最靠下(v 最大)者

        :return: (mat, xyz) 或 (None, None)
        """
        best = None
        best_xyz = None
        best_v = None
        for m in mats:
            xyz = self._mat_xyz(m)
            if xyz is None:
                continue
            v = m['cy']
            if best_v is None or v > best_v:
                best = m
                best_xyz = xyz
                best_v = v
        return best, best_xyz

    def _stream_target(self, frame):
        color = self._cur_target_color
        self._materials = self.detector.detect_all(frame)
        mats = [m for m in self._materials if m['color_id'] == color]
        best, measured = self._pick_bottom_from(mats)
        self.last_mm = self._confirmation.update(measured)
        box = (best or (mats[0] if mats else {})).get('box')
        self.last_dist = math.hypot(*self.last_mm[:2]) if self.last_mm is not None else 0.0
        job = self.done_count + 1
        slot = job  # 车槽 1～3 按本批抓取顺序装料。
        xy = self.last_mm[:2] if self.last_mm is not None else None
        sent = self.stm32.observe(1, job, 1, slot, xy=xy, box=box, matches=len(mats),
                                  roi=self.detect_roi,
                                  depth_mm=self.last_mm[2] if self.last_mm is not None else None)
        if sent and xy is not None:
            self.send_count += 1
            self._awaiting_grab_feedback = True
        if sent is not None:
            self._pub_tx('VISION_OBS(0x35)', f'job={job} slot={slot} color={color} xy={xy}', sent)
        return self.last_mm

    def _start_color_grab(self):
        self._awaiting_grab_feedback = False
        self.stm32.is_crane_done = False
        self._reset_target()
        self.phase = PHASE_CRANE
        color = self._cur_target_color
        self._stream_reason = (f'waiting for {COLOR_NAMES[color]}({color}) '
                               f'[{self.done_count + 1}/{self.total_count}]')

    def step_crane(self, frame):
        """持续发送当前颜色的新坐标，直到收到抓取完成反馈。"""
        if self.verify_blocks_tracking:
            self._verify_frame(frame)
            self._stream_reason = f'grab verify: {self._verify_reply or "checking"}'
            return
        self._stream_target(frame)
        color = self._cur_target_color
        label = f'{COLOR_NAMES[color]}({color}) [{self.done_count + 1}/{self.total_count}]'
        detail = ('waiting crane_done (0x43)' if self._awaiting_grab_feedback
                  else 'waiting for visible target and successful send')
        self._stream_reason = f'{label}: {detail}'

    def _on_crane_done(self):
        """确认当前颜色，切换下一色或结束整轮。"""
        with self._state_lock:
            self.stm32.is_crane_done = False
            if (self._closed or self.done_count >= self.total_count
                    or self.phase != PHASE_CRANE):
                return False
            self._awaiting_grab_feedback = False
            self.cancel_verify()
            self.grab_count += 1

            grabbed = self._cur_target_color
            print(f'🤏 抓取完成 #{self.grab_count}: '
                  f'{COLOR_NAMES.get(grabbed, "?")}({grabbed})')

            self.done_count += 1
            if self.done_count >= self.total_count:
                self._reset_target()
                self.phase = PHASE_DONE
                self._stream_reason = (
                    f'all {self.total_count} objects done')
                print(f'🎉 闭环完成: 已抓取 {self.done_count}/{self.total_count} '
                      f'个物块, 流程 DONE')
                return

            self._cur_target_color = self.order[self.done_count]
            color = self._cur_target_color
            nxt = f'{COLOR_NAMES[color]}({color})'
            self._start_color_grab()
            print(f'➡️  第 {self.done_count + 1}/{self.total_count} 个: '
                  f'开始跟踪目标 {nxt}')

    def draw_verify_points(self, display):
        if self._valid_points():
            for point in self.verify_points:
                cv2.drawMarker(display, tuple(point), (0, 255, 255), cv2.MARKER_CROSS, 18, 2)

    def draw(self, frame):
        display = frame.copy()

        rx, ry, rw, rh = self.detect_roi
        cv2.rectangle(display, (rx, ry), (rx + rw - 1, ry + rh - 1),
                      (0, 180, 0), 1)

        if self._materials:
            self.detector.draw_overlay(display, self._materials, self._cur_target_color)
        self.draw_verify_points(display)
        measured = self.last_mm
        if measured is not None:
            x, y, z = measured
            point = self._mm_to_pixel(x, y, z)
            if point is not None:
                cv2.drawMarker(display, point, (255, 0, 255), cv2.MARKER_CROSS, 16, 2)
            text = f'RAW XY=({x:.1f}, {y:.1f}) mm'
            cv2.putText(display, text, (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 3)
            cv2.putText(display, text, (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 0, 255), 1)

        text = (f'STATE: {self.phase}  '
                f'[{self.done_count}/{self.total_count}]')
        state_color = PHASE_COLORS.get(self.phase, (255, 255, 255))
        cv2.putText(display, text, (10, 68),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 0), 4)
        cv2.putText(display, text, (10, 68),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, state_color, 2)
        return display

    # ---------------- 主循环 ----------------

    def reset_round(self):
        with self._state_lock:
            self.cancel_verify()
            self._awaiting_grab_feedback = False
            self.stm32.is_crane_done = False
            self.phase = PHASE_CRANE
            self._materials = []
            self.done_count = 0
            self._mcu_state = None
            self._state_since_ns = time.monotonic_ns()
            self.step_guard = StepGuard()
            self._last_crane_rx_t = float('-inf')
            self._cur_target_color = self.order[0]
            self._reset_target()
            self._stream_reason = 'waiting target visible...'
            print(f'↺ 已重置，计数归零 [0/{self.total_count}]')

    def simulate_done(self):
        with self._state_lock:
            if (not self._closed and self.phase == PHASE_CRANE
                    and self.step_guard.accept(manual=True)):
                print(f'手动推进原料第 {self.done_count + 1} 件')
                self._on_crane_done()

    def run(self, keyboard=None):
        mode_desc = ' -> '.join(
            f'{COLOR_NAMES[color]}({color}) 入槽{slot}'
            for slot, color in enumerate(self.order, 1))
        print(f'✅ 摄像头: {self.cam_idx} {self.width}x{self.height}')
        print(f'✅ YOLO ROI: y={self.roi_y}..{self.height}px, {mode_desc}')
        print(f'✅ 坐标原点: 相机主点 '
              f'({self.converter.cx:.1f},{self.converter.cy:.1f})px')
        print('原料站每帧仅发送当前物块观测，坐标直通，漏检不预测')
        if self.manual_step:
            print('手动预演：实时相机，串口关闭。按 c/空格推进一件，r 重置，q 退出')
        else:
            print('流程: 0x35 报告当前物料坐标和车上槽号 → 收到 0x43 或按 c/空格换色，抓满 '
                  f'{self.total_count} 个后 DONE, 按 q 退出')
        print('-' * 60)

        if self.show_window:
            open_preview_window(PREVIEW_TITLE, self.width, self.height)
        fail = 0
        while True:
            ret, frame = self.cap.read()
            if not ret:
                fail += 1
                if fail >= 5:
                    print('❌ 连续读取帧失败, 退出')
                    break
                continue
            fail = 0

            self._auto_reconnect_serial()

            if self.step_frame(frame):
                # 抓满目标个数 -> 显示末帧后结束
                display = self.draw(frame)
                self._render(display)
                if self.show_window:
                    cv2.waitKey(300)
                else:
                    time.sleep(0.3)
                break

            display = self.draw(frame)
            self._render(display)

            key = self._read_key(keyboard)
            if key == ord('q'):
                break
            elif key in (ord('s'), ord('S')):
                save_raw_snapshot(frame, 'tt_snapshot')
            elif key == ord('r'):
                self.reset_round()
            elif key in STEP_KEYS or key == ord('f'):
                self.simulate_done()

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

    def close(self):
        """先停止串口回调，再释放相机和窗口；正常退出与异常退出均调用。"""
        with self._state_lock:
            if self._closed:
                return
            self.cancel_verify()
            self._closed = True
            self._awaiting_grab_feedback = False
        self.stm32.on_rx_data = None
        self.stm32.on_mcu_state = None
        self.stm32.disconnect()
        if self.cap is not None:
            self.cap.release()
            self.cap = None
        if self.show_window:
            cv2.destroyAllWindows()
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
            print(f'⚠️  ROS2 话题初始化失败: {e} (忽略, 继续运行)')
            ros_pub = None
    else:
        if args.ros:
            print('⚠️  未检测到 ROS2 环境, 无法发布话题。')
        print('ℹ️  未启用 ROS2 话题 (加 --ros 可强制启用)')

    tuner = None
    viewer = None
    has_gui = display_available()
    want_web = (args.web or args.no_window or not has_gui) and args.web_port != 0
    try:
        if want_web:
            viewer = WebViewer('Merge Turntable Loop', port=args.web_port,
                               max_width=PREVIEW_WIDTH, save_raw=True)
            print(f'🌐 无桌面/浏览器模式: http://<本机IP>:{viewer.port}/ '
                  f'(按钮代替 q/s/r/c/f)')
        tuner = MergeTurntableLoop(args, ros_pub=ros_pub)
        tuner.web = viewer
        tuner.show_window = (not args.no_window) and has_gui and not args.web
        with TerminalKeyboard(not tuner.show_window) as keyboard:
            tuner.run(keyboard)
    except KeyboardInterrupt:
        print('\n✅ 程序退出')
    finally:
        if tuner is not None:
            tuner.close()
        if viewer is not None:
            viewer.close()
        if ros_pub is not None:
            ros_pub.shutdown()


if __name__ == '__main__':
    main()
