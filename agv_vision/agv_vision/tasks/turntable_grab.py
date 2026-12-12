#!/usr/bin/env python3
"""
转盘顺序抓取，使用 0x35 发送物料与转盘圆心观测。

物块识别: YOLO，NX 默认近距 v2 TensorRT 引擎

YOLO 只处理固定 ROI 区域，微调目标由检测到的物块中心计算。

首件同时报告物块和圆心。三料同框时用外接圆，部分可见时用供料轨迹拟合。
按任务色顺序装入车槽 1/2/3，每件等待 0x43。

用法:
  python turntable_grab.py --task "412+321+214+312" --batch 1
  python turntable_grab.py 3 /dev/ttyUSB0 --seq "421+123"
  python turntable_grab.py --order "4 2 1" --web

常用选项:
  --res 320|640|1920      分辨率宽度 (默认使用配置文件的 camera.main_camera_res)
  --model PATH       指定 YOLO .engine 或 .onnx 模型
  --conf 0.25        YOLO 置信度阈值
  --iou 0.45         YOLO NMS IoU 阈值
  --min-area N       物块检测框等效面积过滤 (默认: 320=200, 640=800)
  --task CODE        四组任务码，按 --batch 选择颜色顺序
  --stable-frames 3  圆心需要连续稳定的帧数
  --smooth-alpha 0.4 Kalman 响应系数 (1.0=坐标直通)
  --ros / --no-ros   启用/禁用ROS2串口收发记录话题

画面标注 (抓取阶段, 滤波开启时):
  洋红十字 = 滤波后坐标 (= 实际发送值)   黄点 = 检测框原始坐标
  黄箭头   = 两者偏差, 越长说明滤波滞后越大

按键:
  r 重置本轮   1-6 选择单色模式的目标色
  f    强制推进当前件
  c/空格  手动推进当前件，串口保持连接
  s 保存原图   q 退出
"""

import argparse
from collections import deque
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
import numpy as np

from agv_vision.paths import package_share, yolo_model_path
PROJECT_DIR = str(package_share())

from agv_vision.material_detector import COLOR_NAMES, create_material_detector, get_material_detector_mode
from agv_vision.yolo_detector import YoloDetector
from agv_vision.camera_modes import DEFAULT_MAIN_CAMERA_RES, MAIN_CAMERA_SIZES, scale_camera_roi
from agv_vision.coord_converter import CoordConverter, INTRINSICS, calibration_pixel_scale
from agv_vision.runtime_config import get_section
from agv_vision.detection_filter import DetectionFilter
from agv_vision.serial_protocol import STM32Protocol
from agv_vision.task_code import turntable_task_slots

from agv_vision.tasks.manual_step import STEP_KEYS, StepGuard
from agv_vision.tasks.camera_utils import (
    open_camera,
    set_camera_resolution,
    list_video_indices,
)
from agv_vision.tasks.target_prediction import TimedKalmanFilter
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

# 赛题规定三个供料点沿 Φ200 mm 的圆均布。
FEED_RADIUS_MM = 100.0

CIRCLE_PREVIEW_ANGLES = np.linspace(0.0, 2.0 * np.pi, 64, endpoint=False)
CIRCLE_PREVIEW_POINTS = np.column_stack(
    (np.cos(CIRCLE_PREVIEW_ANGLES), np.sin(CIRCLE_PREVIEW_ANGLES)))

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
# 匀速模型只用于转盘圆弧的很短一段，先累计两个实测时间间隔。
TURNTABLE_PREDICTION_SEC = 0.12
TURNTABLE_PREDICTION_SAMPLES = 3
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
    p.add_argument('color', nargs='?', type=int, default=None,
                   help='目标颜色编号 1-6')
    p.add_argument('--color', dest='color_opt', type=int, default=1,
                   help='目标颜色编号 (默认1=红)')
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
    p.add_argument('--order', default=None,
                   help='自动抓取顺序 "3 1 2" (颜色编号 1-6, 空格分隔)')
    p.add_argument('--seq', default=None,
                   help='顺序抓取 "颜色序列+车上槽位序列", 如 "4 2 1+123" '
                        '(依次抓4、2、1到车槽1、2、3)')
    p.add_argument('--count', type=int, default=3,
                   help='闭环抓取物块个数 (默认3)')
    p.add_argument('--task', default=None,
                   help='四组比赛任务码；两组只用于独立调试的颜色+车槽映射')
    p.add_argument('--batch', type=int, choices=(1, 2), default=1,
                   help='四组任务码选择批次；车槽按该批颜色顺序编号1/2/3')
    p.add_argument('--stable-frames', '--dz-frames', type=int, default=3,
                   help='圆心需要连续稳定的帧数 (默认3)')
    p.add_argument('--target-xy', type=float, nargs=2, help=argparse.SUPPRESS)
    p.add_argument('--deadzone', type=float, help=argparse.SUPPRESS)
    p.add_argument('--smooth-alpha', type=float, default=0.4,
                   help='Kalman 响应系数 (0~1，越大越灵敏，1.0=坐标直通，默认0.4)')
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
    args = p.parse_args(argv)
    if args.manual_step and args.port:
        p.error('--manual-step 与串口参数不能同时使用')
    if args.color is not None:
        args.color_opt = args.color
    if args.color_opt not in COLOR_NAMES:
        print(f'⚠️  无效颜色编号: {args.color_opt}, 使用 1(red)')
        args.color_opt = 1
    if args.min_area is None:
        args.min_area = round(800 * calibration_pixel_scale(args.res) ** 2)
    if args.count < 1:
        print(f'⚠️  无效 --count {args.count} (需>=1), 使用 3')
        args.count = 3
    if args.seq and (args.task or args.order):
        p.error('--seq 与 --task/--order 只能选择一种任务来源')
    if args.order:
        args.order = parse_order(args.order)
        if not args.order:
            p.error('--order 需要明确的颜色顺序')
    args.task_map = parse_task(args.task, batch=args.batch)
    if args.task is not None:
        if args.task_map is None:
            p.error('--task 必须是有效四组比赛码或两组独立调试槽位表')
        colors = list(args.task_map)
        if args.order is not None and args.order != colors:
            p.error('--order 与 --task 颜色顺序冲突')
        args.order = colors
    if args.seq is not None:
        args.order, args.task_map = parse_seq(args.seq)
        if not args.order:
            p.error('--seq 需要颜色顺序和对应车槽，例如 421+123')
    if args.order:
        args.count = len(args.order)
        if args.count > 3 or len(set(args.order)) != args.count:
            p.error('每批需要 1~3 个不同的颜色')
        expected = {color: slot for slot, color in enumerate(args.order, 1)}
        if args.task_map and args.task_map != expected:
            p.error('车槽须按抓取顺序填写 1/2/3，例如 421+123')
        args.task_map = expected
    args.smooth_alpha = check_smooth_alpha(args.smooth_alpha)
    return args


def parse_seq(seq_str):
    """独立脚本使用显式的颜色序列和车槽序列。"""
    parts = ''.join(seq_str.split()).split('+')
    if len(parts) != 2:
        return None, None
    colors, slots = parts
    if (not colors or len(colors) != len(slots)
            or any(c not in '123456' for c in colors)
            or any(c not in '123' for c in slots)):
        return None, None
    order = list(map(int, colors))
    return order, dict(zip(order, map(int, slots)))


def parse_order(order_str):
    """解析 "--order 3 1 2" 为颜色编号列表, 非法输入返回 None"""
    if not order_str:
        return None
    parts = [s for s in str(order_str).replace(',', ' ').split() if s]
    colors = []
    for s in parts:
        if not s.isdigit():
            print(f'⚠️  --order 含非数字: "{s}", 忽略自动顺序')
            return None
        c = int(s)
        if c not in COLOR_NAMES:
            print(f'⚠️  无效颜色编号 {c}, 忽略自动顺序')
            return None
        colors.append(c)
    if not colors:
        return None
    print(f'✅ 自动抓取顺序: '
          f'{" -> ".join(f"{COLOR_NAMES[c]}({c})" for c in colors)}')
    return colors


def check_smooth_alpha(alpha):
    """校验 --smooth-alpha, 非法值回退为默认 0.4"""
    if not 0.0 < alpha <= 1.0:
        print(f'⚠️  无效平滑系数 {alpha} (需 0<alpha<=1), 使用 0.4')
        return 0.4
    if alpha >= 1.0:
        print('ℹ️  Kalman 响应系数=1.0，坐标直通，检测仍需消抖')
    else:
        print(f'✅ Kalman 坐标滤波响应系数: {alpha}')
    return alpha


def parse_task(task_str, batch=1):
    """比赛四组码：车槽按所选批次颜色顺序；两组码：独立调试的显式车槽。"""
    if task_str is None:
        return None
    mapping = turntable_task_slots(task_str, batch)
    if mapping is None:
        print(f'⚠️  --task 格式或规则错误: "{task_str}"')
    else:
        print('✅ 任务映射 (颜色->车上槽位): ' + str(mapping))
    return mapping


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
        self.target_color = args.color_opt
        self.order = args.order              # None=非顺序, list=顺序颜色
        self.seq_mode = self.order is not None   # 顺序抓取: 固定目标色
        self.total_count = (len(self.order) if self.seq_mode
                            else args.count)     # 闭环抓取目标个数
        if not 1 <= self.total_count <= 3:
            raise ValueError('0x35 转盘每批必须包含 1~3 件物料')
        self.done_count = 0                  # 已抓取个数 (=当前顺序下标)
        self.color_to_ring = {color: slot for slot, color in enumerate(self.order or (), 1)}
        if args.task_map and args.task_map != self.color_to_ring:
            raise ValueError('车上槽位与任务顺序不一致')
        if protocol is None and not self.seq_mode and not args.manual_step:
            raise ValueError('独立运行请指定 --task、--seq 或 --order')

        self.stable_frames_required = max(1, args.stable_frames)
        turntable_cfg = get_section('turntable_vision')
        self.max_size_mm = turntable_cfg['MAXSIZE']
        if (type(self.max_size_mm) not in (int, float)
                or not math.isfinite(self.max_size_mm) or self.max_size_mm < 0):
            raise ValueError('turntable_vision.MAXSIZE 必须是非负有限数值 (mm)')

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
        self._cur_target_color = (self.order[0] if self.seq_mode
                                  else self.target_color)
        self._last_serial_scan = 0.0
        self._materials = []
        self._raw_xyz = None
        self._material_filter = DetectionFilter(moving=True, response=args.smooth_alpha)
        self._material_prediction = TimedKalmanFilter(
            self._material_filter.jump_mm, TURNTABLE_PREDICTION_SEC,
            min_samples=TURNTABLE_PREDICTION_SAMPLES)
        self._using_prediction = False
        self._arc_samples = deque(maxlen=180)
        self._mcu_state = None
        self._state_since_ns = time.monotonic_ns()
        self._center_visible = False
        self._center_preview = None
        self._center_filter = DetectionFilter()
        self._center_filter.confirm_frames = max(self._center_filter.confirm_frames,
                                                 self.stable_frames_required)
        self._center_filter.jump_mm = self.max_size_mm
        self._xyz_smooth = None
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
            if state.case != 1:
                self._arc_samples.clear()
            self._mcu_state = state

    def step_frame(self, frame, frame_seq=None):
        """每帧作业与串口完成回调串行，避免换色期间重用旧目标。"""
        with self._state_lock:
            if self._closed:
                return False
            if self.stm32.is_crane_done:
                self._on_crane_done_rx()
            self._materials = []
            self._center_preview = None
            self.stm32.begin_vision_frame((self.width, self.height), frame_seq)
            if self.phase == PHASE_CRANE:
                self.step_crane(frame)
            return self.phase == PHASE_DONE and self.done_count == self.total_count

    def _on_rx_data(self, name, raw):
        """收到一帧串口数据后发布到 ROS 话题。"""
        hexs = ' '.join(f'{b:02X}' for b in raw)
        text = f'{RX_LABELS.get(name, name)} [{hexs}]'
        self._pub_rx(text)
        if name == 'crane_done':
            self._on_crane_done_rx()

    def _on_crane_done_rx(self):
        """回调和标志轮询共用一次消费；只确认已经发送坐标的当前目标。"""
        with self._state_lock:
            self.stm32.is_crane_done = False
            if (self._closed or self.done_count >= self.total_count
                    or self.phase != PHASE_CRANE
                    or not self._awaiting_grab_feedback):
                return False
            now = time.monotonic()
            state = self._mcu_state
            confirmed = (state is not None and state.done == self.done_count + 1
                         and state.job in (self.done_count + 1, self.done_count + 2))
            if not confirmed and now - self._last_crane_rx_t < CRANE_DONE_DEBOUNCE:
                return False
            if not self.step_guard.accept(manual=False):
                return False
            self._last_crane_rx_t = now
            self._on_crane_done()
            return True

    def _auto_reconnect_serial(self):
        if self.manual_step or self.stm32.is_connected:
            return
        with self._state_lock:
            self._material_prediction.reset()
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

    def _reset_smooth(self):
        self._material_filter.reset()
        self._material_prediction.reset()
        self._xyz_smooth = None
        self._using_prediction = False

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
        # 物块与转盘圆心沿用相机坐标，X 向右、Y 向下。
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

    @staticmethod
    def _alignment_center(points):
        if len(points) != 3:
            return None
        x, y, z = points[0]
        ax, ay, az = points[1]
        bx, by, bz = points[2]
        ax, ay = ax - x, ay - y
        bx, by = bx - x, by - y
        a_sq, b_sq = ax * ax + ay * ay, bx * bx + by * by
        cross = ax * by - ay * bx
        # 近共线的三点会产生远离物块、对噪声极敏感的外接圆圆心。
        if abs(cross) <= 0.01 * max(a_sq, b_sq, (ax - bx) ** 2 + (ay - by) ** 2):
            return None
        return (x + (a_sq * by - b_sq * ay) / (2 * cross),
                y + (ax * b_sq - bx * a_sq) / (2 * cross),
                (z + az + bz) / 3)

    def _stream_target(self, frame):
        color = self._cur_target_color
        self._materials = self.detector.detect_all(frame)
        mats = [m for m in self._materials if m['color_id'] == color]
        best, self._raw_xyz = self._pick_bottom_from(mats)
        self._xyz_smooth = self._material_filter.update(self._raw_xyz)
        box = (best or (mats[0] if mats else {})).get('box')
        self._using_prediction = False
        if self.args.smooth_alpha < 1 and (self.stm32.is_connected or self.manual_step):
            now = time.monotonic()
            if not mats and (self._awaiting_grab_feedback or self.manual_step):
                predicted = self._material_prediction.predict(now)
                if (predicted is not None and all(math.isfinite(v) for v in predicted)
                        and predicted[2] > 0 and all(-32768 <= v <= 32767 for v in predicted[:2])):
                    self._xyz_smooth = predicted
                    self._using_prediction = True
            elif len(mats) == 1 and self._xyz_smooth is not None:
                left, top, width, height = self.detect_roi
                x1, y1, x2, y2 = box
                if left < x1 < x2 < left + width - 1 and top < y1 < y2 < top + height - 1:
                    self._material_prediction.observe(self._raw_xyz, now)
                else:
                    self._material_prediction.reset()
            else:
                self._material_prediction.reset()
        else:
            self._material_prediction.reset()
        self.last_mm = self._xyz_smooth
        self.last_dist = math.hypot(*self.last_mm[:2]) if self.last_mm is not None else 0.0
        job = self.done_count + 1
        slot = self.color_to_ring.get(color, job)
        xy = self.last_mm[:2] if self.last_mm is not None else None
        sent = self.stm32.observe(1, job, 1, slot, xy=xy, box=box, matches=len(mats),
                                  roi=self.detect_roi,
                                  depth_mm=self.last_mm[2] if self.last_mm is not None else None)
        if sent and xy is not None:
            self.send_count += 1
            if not self._using_prediction:
                self._awaiting_grab_feedback = True
        if not sent and not self.manual_step:
            self._material_prediction.reset()
        source = ' predict' if self._using_prediction else ''
        self._pub_tx('VISION_OBS(0x35)', f'job={job} slot={slot} color={color} xy={xy}{source}', sent)

        if job == 1:
            fit = self._turntable_center()
            center_xyz = fit[0] if fit is not None else None
            center = self._center_filter.update(center_xyz[:2] if center_xyz is not None else None)
            self._center_visible = center is not None
            depth = center_xyz[2] if center is not None else None
            center_sent = self.stm32.observe(1, job, 6, 0, xy=center, depth_mm=depth)
            if fit is not None:
                sent_xy = (tuple(max(-32768, min(32767, round(value))) for value in center)
                           if center is not None and center_sent else None)
                self._center_preview = (*fit, sent_xy)
            self._pub_tx('VISION_OBS(0x35)', f'job={job} type=6 label=0 xy={center}', center_sent)
        return self.last_mm

    def _turntable_center(self):
        """返回毫米圆心、毫米半径，以及三点拟合用到的像素与角度。"""
        by_color = {}
        for mat in self._materials:
            color = mat['color_id']
            if not self.seq_mode or color in self.order:
                by_color.setdefault(color, []).append(mat)
        points = []
        points_px = []
        for materials in by_color.values():
            if len(materials) == 1:
                material = materials[0]
                xyz = self._mat_xyz(material)
                if xyz is not None:
                    points.append(xyz)
                    x1, y1, x2, y2 = material['box']
                    u = round(material.get('cx', (x1 + x2) / 2))
                    v = round(material.get('cy', (y1 + y2) / 2))
                    points_px.append((u, v))
        if len(points) == 3:
            self._arc_samples.clear()
            # 等高物料共用一个深度，避免不同框宽把三个检测中心分别缩放。
            depth = float(np.median([point[2] for point in points]))
            camera = self.converter
            plane = []
            for pixel in points_px:
                u, v = camera.undistort_point(*pixel)
                x, y = camera.pixel_offset_to_mm(u - camera.cx, v - camera.cy, depth)
                plane.append((x, y, depth))
            center = self._alignment_center(plane)
            if center is None:
                return None
            radius = math.dist(center[:2], plane[0][:2])
            angles = [math.atan2(y - center[1], x - center[0]) for x, y, _ in plane]
            return center, radius, (points_px, angles)
        if self._mcu_state is not None and self._mcu_state.case != 1:
            return None
        if not points or len(points) > 2:
            return None

        # 观察位固定时，同一供料圆上的运动轨迹可补足缺失的物料。
        now = time.monotonic()
        while self._arc_samples and now - self._arc_samples[0][0] > 3.0:
            self._arc_samples.popleft()
        for point in points:
            self._arc_samples.append((now, point))
        if len(self._arc_samples) < 6:
            return None
        samples = np.array([point for _, point in self._arc_samples])
        xy = samples[:, :2]
        # 静止点、短弧和两个固定点不能唯一确定可靠的圆心。
        if np.ptp(samples[:, 2]) > 0.10 * np.median(samples[:, 2]):
            return None
        mean = xy.mean(axis=0)
        offsets = xy - mean
        if np.max(np.linalg.norm(offsets, axis=1)) < FEED_RADIUS_MM / 2:
            return None
        rhs = np.sum(offsets ** 2, axis=1)
        delta, _, rank, singular = np.linalg.lstsq(
            2 * offsets, rhs - rhs.mean(), rcond=None)
        if rank < 2 or singular[1] < 0.1 * singular[0]:
            return None
        center = mean + delta
        radii = np.linalg.norm(xy - center, axis=1)
        radius = float(np.mean(radii))
        if (abs(radius - FEED_RADIUS_MM) > 0.1 * FEED_RADIUS_MM
                or np.std(radii) > self.max_size_mm):
            return None
        xyz = float(center[0]), float(center[1]), float(np.median(samples[:, 2]))
        return xyz, radius, None

    def _start_color_grab(self):
        self._awaiting_grab_feedback = False
        self.stm32.is_crane_done = False
        self._reset_smooth()
        self._raw_xyz = None
        self.phase = PHASE_CRANE
        color = self._cur_target_color
        self._stream_reason = (f'waiting for {COLOR_NAMES[color]}({color}) '
                               f'[{self.done_count + 1}/{self.total_count}]')

    def step_crane(self, frame):
        """持续发送当前颜色的新坐标，直到收到抓取完成反馈。"""
        self._stream_target(frame)
        color = self._cur_target_color
        label = f'{COLOR_NAMES[color]}({color}) [{self.done_count + 1}/{self.total_count}]'
        detail = ('waiting crane_done (0x43)' if self._awaiting_grab_feedback
                  else 'waiting for visible target and successful send')
        if self.done_count == 0 and not self._center_visible:
            detail += ' / waiting for turntable center'
        if self._using_prediction:
            detail += ' predict'
        self._stream_reason = f'{label}: {detail}'

    def _on_crane_done(self):
        """确认当前颜色，切换下一色或结束整轮。"""
        with self._state_lock:
            self.stm32.is_crane_done = False
            if (self._closed or self.done_count >= self.total_count
                    or self.phase != PHASE_CRANE):
                return False
            self._awaiting_grab_feedback = False
            self.grab_count += 1

            grabbed = self._cur_target_color
            print(f'🤏 抓取完成 #{self.grab_count}: '
                  f'{COLOR_NAMES.get(grabbed, "?")}({grabbed})')

            self._reset_smooth()
            self._center_filter.reset()
            self._center_preview = None
            self._arc_samples.clear()
            self._raw_xyz = None

            self.done_count += 1
            if self.done_count >= self.total_count:
                self.phase = PHASE_DONE
                self._stream_reason = (
                    f'all {self.total_count} objects done')
                print(f'🎉 闭环完成: 已抓取 {self.done_count}/{self.total_count} '
                      f'个物块, 流程 DONE')
                return

            if self.seq_mode:
                self._cur_target_color = self.order[self.done_count]
            else:
                self._cur_target_color = self.target_color
            color = self._cur_target_color
            nxt = f'{COLOR_NAMES[color]}({color})'
            self._start_color_grab()
            print(f'➡️  第 {self.done_count + 1}/{self.total_count} 个: '
                  f'开始跟踪目标 {nxt}')

    def _draw_smooth_overlay(self, display):
        """绘制 0x35 坐标可视化

        有平滑值时:
          洋红十字 = 平滑后坐标反投影 (= 实际发给下位机的点)
          黄点     = 当前检测框中心的原始坐标投影
          黄箭头   = 两者偏差, 越长说明滤波滞后越大
        """
        SMOOTH_BGR = (255, 0, 255)      # 洋红: 滤波后 (发送值)
        RAW_BGR = (0, 255, 255)         # 黄: 原始 (检测值)

        xyz_smooth = self._xyz_smooth
        if xyz_smooth is None:
            return

        sx, sy, sz = xyz_smooth
        s_pt = self._mm_to_pixel(sx, sy, sz)
        if s_pt is None:
            return

        # 原始值 = 本帧同色检测框中心换算的 (x,y,z)
        raw_xyz = self._raw_xyz

        # 原始点 + 偏差箭头
        if raw_xyz is not None:
            r_pt = self._mm_to_pixel(*raw_xyz)
            if r_pt is not None:
                cv2.circle(display, r_pt, 3, RAW_BGR, -1)
                cv2.arrowedLine(display, r_pt, s_pt, RAW_BGR, 1,
                                cv2.LINE_AA, tipLength=0.3)
                dev = ((sx - raw_xyz[0]) ** 2
                       + (sy - raw_xyz[1]) ** 2) ** 0.5
            else:
                dev = None
        else:
            dev = None

        # 平滑点十字
        cv2.drawMarker(display, s_pt, SMOOTH_BGR, cv2.MARKER_CROSS, 16, 2)

        # 数值面板 (描边 + 着色, 保证浅色背景下可读)
        cname = COLOR_NAMES.get(self._cur_target_color, '?')
        lines = [
            f'KALMAN({cname}) ({sx:.0f},{sy:.0f},{sz:.0f})mm '
            f'alpha={self.args.smooth_alpha:.2f}',
        ]
        if raw_xyz is not None:
            lines.append(f'RAW   ({raw_xyz[0]:.0f},{raw_xyz[1]:.0f},'
                         f'{raw_xyz[2]:.0f})mm')
        if dev is not None:
            lines.append(f'dev {dev:.1f}mm (滤波滞后)')

        y0 = 92
        for i, line in enumerate(lines):
            y = y0 + i * 20
            cv2.putText(display, line, (10, y),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.42, (0, 0, 0), 3)
            cv2.putText(display, line, (10, y),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.42, SMOOTH_BGR, 1)

    def draw_center_fit(self, display, *, label_y=24, show_sent=True):
        """投影发送算法使用的拟合圆，并标出滤波后的发送值。"""
        fit = self._center_preview
        if fit is None:
            return
        center_mm, radius_mm, anchors, sent_xy = fit
        fit_color = (0, 165, 255)
        sent_color = (255, 230, 60)
        x, y, z = center_mm
        curve_xy = (x, y) + radius_mm * CIRCLE_PREVIEW_POINTS
        curve_xyz = np.column_stack((np.vstack((curve_xy, (x, y))),
                                     np.full(len(curve_xy) + 1, z)))
        projected, _ = cv2.projectPoints(curve_xyz, np.zeros(3), np.zeros(3),
                                          self.converter.K, self.converter.dist_coeffs)
        pixels = projected.reshape(-1, 2)
        curve, center_px = pixels[:-1], pixels[-1]
        name = 'ARC FIT'
        if anchors is not None:
            points_px, angles = anchors
            # 在盘面角度排序，并保留三个原始像素作为顶点。
            order = np.argsort(np.concatenate((CIRCLE_PREVIEW_ANGLES, np.mod(angles, 2 * np.pi))))
            curve = np.vstack((curve, points_px))[order]
            name = 'CIRCLE FIT'
        self._draw_fit_curve(display, curve, center_px, fit_color)
        lines = [(f'{name} ({x:.1f}, {y:.1f}) mm  R={radius_mm:.1f} mm', fit_color)]

        if show_sent and sent_xy is not None:
            sent_px = self._mm_to_pixel(*sent_xy, center_mm[2])
            if sent_px is not None and (0 <= sent_px[0] < display.shape[1]
                                        and 0 <= sent_px[1] < display.shape[0]):
                cv2.drawMarker(display, sent_px, sent_color, cv2.MARKER_CROSS, 14, 2, cv2.LINE_AA)
            lines.append((f'0x35 CENTER ({sent_xy[0]}, {sent_xy[1]}) mm', sent_color))
        for row, (text, color) in enumerate(lines):
            origin = (10, label_y + row * 20)
            cv2.putText(display, text, origin, cv2.FONT_HERSHEY_SIMPLEX,
                        0.48, (0, 0, 0), 3, cv2.LINE_AA)
            cv2.putText(display, text, origin, cv2.FONT_HERSHEY_SIMPLEX,
                        0.48, color, 1, cv2.LINE_AA)

    @staticmethod
    def _draw_fit_curve(display, curve, center_px, color):
        if not np.isfinite(curve).all():
            return
        pixels = np.rint(curve.clip(-(1 << 20), 1 << 20)).astype(np.int32)
        cv2.polylines(display, [pixels], True, color, 2, cv2.LINE_AA)
        if center_px is not None and (0 <= center_px[0] < display.shape[1]
                                      and 0 <= center_px[1] < display.shape[0]):
            cv2.drawMarker(display, tuple(round(value) for value in center_px), color,
                           cv2.MARKER_DIAMOND, 20, 2, cv2.LINE_AA)

    def draw(self, frame):
        display = frame.copy()

        rx, ry, rw, rh = self.detect_roi
        cv2.rectangle(display, (rx, ry), (rx + rw - 1, ry + rh - 1),
                      (0, 180, 0), 1)

        if self._materials:
            self.detector.draw_overlay(display, self._materials, self._cur_target_color)
        self._draw_smooth_overlay(display)

        text = (f'STATE: {self.phase}  '
                f'[{self.done_count}/{self.total_count}]')
        state_color = PHASE_COLORS.get(self.phase, (255, 255, 255))
        cv2.putText(display, text, (10, 68),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 0), 4)
        cv2.putText(display, text, (10, 68),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, state_color, 2)
        self.draw_center_fit(display)
        return display

    # ---------------- 主循环 ----------------

    def reset_round(self):
        with self._state_lock:
            self._awaiting_grab_feedback = False
            self.stm32.is_crane_done = False
            self.phase = PHASE_CRANE
            self._materials = []
            self._raw_xyz = None
            self.last_mm = None
            self.last_dist = 0.0
            self.done_count = 0
            self._mcu_state = None
            self._state_since_ns = time.monotonic_ns()
            self.step_guard = StepGuard()
            self._last_crane_rx_t = float('-inf')
            self._cur_target_color = (self.order[0] if self.seq_mode
                                      else self.target_color)
            self._reset_smooth()
            self._center_filter.reset()
            self._center_preview = None
            self._arc_samples.clear()
            self._stream_reason = 'waiting target visible...'
            print(f'↺ 已重置，计数归零 [0/{self.total_count}]')

    def simulate_done(self):
        with self._state_lock:
            if (not self._closed and self.phase == PHASE_CRANE
                    and self.step_guard.accept(manual=True)):
                print(f'手动推进原料第 {self.done_count + 1} 件')
                self._on_crane_done()

    def run(self, keyboard=None):
        if self.seq_mode:
            seq_desc = ' -> '.join(
                f'{COLOR_NAMES[c]}({c})->环{self.color_to_ring.get(c, "?")}'
                for c in self.order)
            mode_desc = f'顺序抓取 {self.total_count} 个: {seq_desc}'
        else:
            mode_desc = (f'单色抓取 {self.total_count} 个, 目标色: '
                         f'{COLOR_NAMES[self.target_color]}'
                         f'({self.target_color})')
        print(f'✅ 摄像头: {self.cam_idx} {self.width}x{self.height}')
        print(f'✅ YOLO ROI: y={self.roi_y}..{self.height}px, {mode_desc}')
        print(f'✅ 坐标原点: 相机主点 '
              f'({self.converter.cx:.1f},{self.converter.cy:.1f})px')
        print(f'✅ 圆心连续 {self.stable_frames_required} 帧相距 '
              f'≤ {self.max_size_mm:g} mm 时附发圆心')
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
            elif ord('1') <= key <= ord('6') and not self.seq_mode:
                with self._state_lock:
                    color = key - ord('0')
                    self.target_color = color
                    if self.phase == PHASE_CRANE and not self._awaiting_grab_feedback:
                        self._cur_target_color = color
                        self._reset_smooth()
                    label = '当前目标色' if self._cur_target_color == color else '下一目标色'
                    print(f'🎯 {label}: {COLOR_NAMES[color]}({color})')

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
    if not args.order and not args.manual_step:
        raise SystemExit('独立运行请指定 --task、--seq 或 --order，例如 --seq 421+123')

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
                  f'(按钮代替 q/s/r/c/g/f/1-6)')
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
