#!/usr/bin/env python3
"""
微调 + 抓取 闭环顺序版 (seq) 循环状态机 (merge_turntable.py 的闭环版)

物块识别: YOLO (best.onnx, agv_vision/yolo_detector.py)

YOLO 只处理固定 ROI 区域，微调目标由检测到的物块中心计算。

闭环流程 (--seq "1 2 3+321"):
  1) TUNE: 看到一块用该物块中心，两块用中点，三块用外接圆圆心。
     用 RAWDATA 槽号 0 发送微调目标。三块同框且圆心连续三帧稳定在 MAXSIZE 内后进入 CRANE_WAIT。
  2) CRANE_WAIT: 按任务顺序发送当前颜色物块的 RAWDATA(0x33)，同色取最下方。
     当前颜色的坐标发送成功后才接受 crane_done(0x43)，每次完成只推进一件。
  3) 抓完目标序列后进入 DONE，默认顺序抓完三件。

  --seq 格式: "颜色序列+车上槽位序列", 例:
    "1 2 3+321"  先抓1->环3, 再抓2->环2, 最后抓3->环1
    "123+321"    等价 (颜色/车上槽位逐位解析)
  未指定颜色顺序时，持续跟踪 --color 指定的颜色。

用法:
  python turntable_grab.py --seq "1 2 3+321"
  python turntable_grab.py --order "1 2 3" --task "123+321"
  python turntable_grab.py 3 /dev/ttyUSB0 --seq "1 2 3+321"
  python turntable_grab.py --web   # 无桌面/SSH: 浏览器看画面并点按钮

常用选项:
  --seq "1 2 3+321"  顺序抓取: 颜色序列 + 车上槽位序列 (推荐)
  --order "1 2 3"    只给颜色序列 (车上槽位用 --task / 默认映射)
  --count N          闭环抓取物块个数 (默认3; 给 --seq/--order 时=序列长度)
  --res 320|640      分辨率 (默认640, 自动选对应相机内参)
  --model PATH       YOLO onnx 模型路径 (默认项目根目录 best.onnx)
  --conf 0.25        YOLO 置信度阈值
  --iou 0.45         YOLO NMS IoU 阈值
  --min-area N       物块检测框等效面积过滤 (默认: 320=200, 640=800)
  --task "123+321"   任务码, 决定 颜色->车上槽位 映射 (默认 123+321)
  --stable-frames 3  三块同框时，圆心需要连续稳定的帧数
  --smooth-alpha 0.4 RAWDATA坐标一阶EMA平滑系数 (1.0=关闭滤波)
  --ros / --no-ros   启用/禁用ROS2串口收发记录话题

画面标注 (抓取阶段, 滤波开启时):
  洋红十字 = 滤波后坐标 (= 实际发送值)   黄点 = 检测框原始坐标
  黄箭头   = 两者偏差, 越长说明滤波滞后越大

按键:
  r 重置本轮   g 手动抓取   1-6 选择单色模式的目标色
  f    强制推状态 (跳过当前等待进下一阶段)
  c    串口未连接时模拟 crane_done
  s 截图   q 退出
"""

import argparse
import math
import os
import sys
import time
import threading

import cv2
import numpy as np

from agv_vision.paths import package_share, snapshot_dir, yolo_model_path
SCRIPT_DIR = str(snapshot_dir())
PROJECT_DIR = str(package_share())

from agv_vision.material_detector import COLOR_NAMES, create_material_detector, get_material_detector_mode
from agv_vision.yolo_detector import YoloDetector
from agv_vision.coord_converter import CoordConverter
from agv_vision.runtime_config import get_section
from agv_vision.serial_protocol import STM32Protocol
from agv_vision.task_code import parse_task_code, turntable_task_slots

from agv_vision.tasks.camera_utils import (
    open_camera,
    set_camera_resolution,
    list_video_indices,
    clamp_int16,
)
from agv_vision.tasks.web_view import WebViewer, display_available

# 相机内参预设 (与 task_manager_node / camera_utils 保持一致)
INTRINSICS = {
    640: dict(fx=746.69, fy=748.16, cx=329.57, cy=249.59,
              dist=[-0.103, 0.165, 0.0, 0.0, 0.0]),
    320: dict(fx=195.1226, fy=195.0716, cx=160.2750, cy=130.7854,
              dist=[-0.08, 0.13, 0.0, 0.0, 0.0]),
}

COLOR_BGR = {
    1: (0, 0, 255),
    2: (0, 255, 255),
    3: (255, 0, 0),
    4: (0, 255, 0),
    5: (50, 50, 50),
    6: (255, 200, 0),
}

# 颜色编号 -> 目标车上槽位 (123 对应 321): 1红->3, 2黄->2, 3蓝->1
COLOR_TO_RING = {1: 3, 2: 2, 3: 1}

# 0x42 SELECT_RING 已停用；保留常量仅为方便恢复。
SELECT_RING_REPEAT = 10

# 一次抓取下位机会连发多帧 0x43, 该时间窗内的重复帧只推进一次 (秒)
CRANE_DONE_DEBOUNCE = 3.0

# 下位机回传帧 -> 日志文字
RX_LABELS = {
    'car_reached': '车体移动到位 (0x39)',
    'rotate_reached': '旋转到位 (0x40)',
    'crane_done': '塔吊动作完成 (0x43)',
    'unknown': '未知数据',
}

ROI_TOP_RATIO = 1 / 5      # YOLO ROI：切掉画面上方1/5

SERIAL_RESCAN_INTERVAL = 2.0  # 串口未连接时自动重连的扫描间隔 (秒)

# 阶段名
PHASE_TUNE = 'tune'             # 整体微调
PHASE_CRANE = 'crane_wait'      # 0x42已停用, 等 crane_done
PHASE_GRAB = 'grab'             # (手动模式) 等 crane_done 确认抓取完成
PHASE_DONE = 'round_done'       # 一轮完成

# 状态机阶段 -> 画面上状态文字颜色 (BGR)
PHASE_COLORS = {
    PHASE_TUNE: (0, 255, 0),
    PHASE_CRANE: (255, 0, 255),
    PHASE_GRAB: (0, 165, 255),
    PHASE_DONE: (0, 255, 0),
}


def parse_args(argv):
    p = argparse.ArgumentParser(description='微调+抓取闭环循环状态机')
    p.add_argument('camera', nargs='?', type=int, default=None,
                   help='摄像头索引 (默认自动)')
    p.add_argument('port', nargs='?', default=None,
                   help='串口设备, 如 /dev/ttyUSB0 (省略则自动搜索)')
    p.add_argument('color', nargs='?', type=int, default=None,
                   help='目标颜色编号 1-6')
    p.add_argument('--color', dest='color_opt', type=int, default=1,
                   help='目标颜色编号 (默认1=红)')
    p.add_argument('--res', type=int, choices=(320, 640), default=640)
    p.add_argument('--model', default=yolo_model_path(),
                   help='YOLO onnx 模型路径 (默认项目根目录 best.onnx)')
    p.add_argument('--conf', type=float, default=0.35,
                   help='YOLO 置信度阈值 (默认0.25)')
    p.add_argument('--iou', type=float, default=0.45,
                   help='YOLO NMS IoU 阈值 (默认0.45)')
    p.add_argument('--min-area', type=int, default=None,
                   help='物块检测框等效面积过滤 (默认: 320=200, 640=800)')
    p.add_argument('--only-target', action='store_true', help=argparse.SUPPRESS)
    p.add_argument('--roi', type=int, nargs=4, default=None,
                   help='YOLO ROI "x y w h" (默认: 切掉上方1/5)')
    p.add_argument('--order', default=None,
                   help='自动抓取顺序 "3 1 2" (颜色编号 1-6, 空格分隔)')
    p.add_argument('--seq', default=None,
                   help='顺序抓取 "颜色序列+车上槽位序列", 如 "1 2 3+321" '
                        '(先抓1->环3, 再抓2->环2, 最后抓3->环1)')
    p.add_argument('--count', type=int, default=3,
                   help='闭环抓取物块个数 (默认3)')
    p.add_argument('--task', default=None,
                   help='四组比赛任务码；两组只用于独立调试的颜色+车槽映射')
    p.add_argument('--batch', type=int, choices=(1, 2), default=1,
                   help='四组任务码选择批次；车槽按该批颜色顺序编号1/2/3')
    p.add_argument('--stable-frames', '--dz-frames', type=int, default=3,
                   help='三块同框时，圆心需要连续稳定的帧数 (默认3)')
    p.add_argument('--target-xy', type=float, nargs=2, help=argparse.SUPPRESS)
    p.add_argument('--deadzone', type=float, help=argparse.SUPPRESS)
    p.add_argument('--smooth-alpha', type=float, default=0.4,
                   help='RAWDATA坐标一阶EMA平滑系数 (0~1, 越小越平滑; '
                        '1.0=关闭滤波, 默认0.4)')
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
    if args.color is not None:
        args.color_opt = args.color
    if args.color_opt not in COLOR_NAMES:
        print(f'⚠️  无效颜色编号: {args.color_opt}, 使用 1(red)')
        args.color_opt = 1
    if args.min_area is None:
        args.min_area = 200 if args.res == 320 else 800
    if args.count < 1:
        print(f'⚠️  无效 --count {args.count} (需>=1), 使用 3')
        args.count = 3
    args.order = parse_order(args.order)
    args.task_map = parse_task(args.task, batch=args.batch)
    if args.task is not None:
        if args.task_map is None:
            p.error('--task 必须是有效四组比赛码或两组独立调试槽位表')
        parsed_task = parse_task_code(args.task)
        if parsed_task is not None and args.order is None:
            args.order = list(parsed_task[f'batch{args.batch}_colors'])
    if args.seq:
        seq_order, seq_map = parse_seq(args.seq)
        if seq_order:
            args.order = seq_order
            args.count = len(seq_order)
            if seq_map:
                args.task_map = seq_map
    args.smooth_alpha = check_smooth_alpha(args.smooth_alpha)
    return args


def parse_seq(seq_str):
    """解析 "--seq 1 2 3+321" 为 (颜色序列, {颜色:车上槽位})

    格式: "颜色序列+车上槽位序列", 两段都逐位/逐项取 1 位数字:
      "1 2 3+321" -> ([1,2,3], {1:3, 2:2, 3:1})
      "123+321"   -> 同上
    只给颜色段 (无 '+') 时映射为空, 由默认映射/--task 决定。
    非法输入返回 (None, None)。
    """
    cleaned = ''.join(c for c in str(seq_str) if c.isdigit() or c in '+ ')
    parts = [p for p in cleaned.split('+') if p.strip()]
    if not parts:
        print(f'⚠️  --seq 格式错误: "{seq_str}"')
        return None, None

    def _digits(s):
        return [int(ch) for ch in s if ch.isdigit()]

    colors = _digits(parts[0])
    colors = [c for c in colors if c in COLOR_NAMES]
    if not colors:
        print(f'⚠️  --seq 未解析出有效颜色: "{seq_str}"')
        return None, None

    mapping = {}
    if len(parts) >= 2:
        rings = _digits(parts[1])
        for c, r in zip(colors, rings):
            if 1 <= r <= 3:
                mapping[c] = r
            else:
                print(f'⚠️  --seq 忽略无效车上槽位: 颜色{c} 车上槽位{r}')

    desc = ' -> '.join(
        f'{COLOR_NAMES[c]}({c})'
        + (f'[环{mapping[c]}]' if c in mapping else '')
        for c in colors)
    print(f'✅ 顺序抓取: {desc}')
    return colors, mapping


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
        print('ℹ️  平滑系数=1.0, RAWDATA 不做滤波 (发送原始坐标)')
    else:
        print(f'✅ RAWDATA 坐标一阶EMA平滑: alpha={alpha}')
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
        self._closed = False
        self._awaiting_grab_feedback = False
        self.camera_index = args.camera
        self.port = args.port or ''
        self.target_color = args.color_opt
        self.order = args.order              # None=非顺序, list=顺序颜色
        self.seq_mode = self.order is not None   # 顺序抓取: 固定目标色
        self.total_count = (len(self.order) if self.seq_mode
                            else args.count)     # 闭环抓取目标个数
        self.done_count = 0                  # 已抓取个数 (=当前顺序下标)
        self.color_to_ring = args.task_map or COLOR_TO_RING

        self.stable_frames_required = max(1, args.stable_frames)
        self.max_size_mm = get_section('turntable_vision')['MAXSIZE']
        if (type(self.max_size_mm) not in (int, float)
                or not math.isfinite(self.max_size_mm) or self.max_size_mm < 0):
            raise ValueError('turntable_vision.MAXSIZE 必须是非负有限数值 (mm)')

        # 摄像头 + 分辨率
        # 集成模式接收 ROS 图像和共享协议；独立测试仍自行打开相机。
        if protocol is not None:
            self.cap, self.cam_idx = None, None
            self.width, self.height = frame_size or (args.res, args.res * 3 // 4)
            if (self.width, self.height) != (args.res, args.res * 3 // 4):
                raise ValueError('frame_size 必须匹配标定分辨率 --res')
        else:
            self.cap, self.cam_idx = open_camera(self.camera_index)
            if self.cap is None:
                raise SystemExit(
                    f'❌ 找不到能出图的摄像头, 可用: /dev/video{list_video_indices()}'
                )
            self.width, self.height = set_camera_resolution(
                self.cap, args.res, int(args.res * 0.75)
            )

        # 固定 YOLO ROI
        self.roi_y = int(self.height * ROI_TOP_RATIO)
        self.roi_h = self.height - self.roi_y
        self.detect_roi = [0, self.roi_y, self.width, self.roi_h]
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
            self.detector.min_area = args.min_area
            self.detector.set_center(self.converter.cx, self.converter.cy)
            self.detector.set_roi(self.detect_roi)
        print(f'✅ YOLO 模型已加载: {args.model} '
              f'(conf={args.conf}, iou={args.iou})')

        # ---- 串口: 手动指定优先; 未指定 / 打开失败时自动搜索 ----
        if protocol is not None:
            self.stm32 = protocol
        else:
            self.stm32 = None
            tried = []

            def _try_open(port):
                proto = STM32Protocol(port=port, baud=115200)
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
                        port=self.port or '/dev/ttyUSB0', baud=115200)
                    if devs:
                        print(f'❌ 无法打开串口: {", ".join(devs)}')
                    print('⚠️  未连接串口 (自动模式可用 c 键模拟 crane_done 调试)')

        self.station_observations = getattr(self.stm32, 'station_observations', False) is True
        self.phase = PHASE_CRANE if self.station_observations else PHASE_TUNE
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
        self._stable_centers = []
        self._materials = []
        self._raw_xyz = None
        self._last_select_ring = None   # 最近一次发的车上槽位 (显示用)
        self._xyz_smooth = None         # EMA 平滑后的 (x,y,z)mm
        self._smooth_color = None       # _xyz_smooth 对应的颜色 (换目标需清零)
        self._last_crane_rx_t = 0.0     # 上次接受 0x43 的时刻 (重复帧抑制)

        self.ros_pub = ros_pub
        self._bind_serial_callbacks()

    def _bind_serial_callbacks(self):
        # 每收到一帧下位机数据都记录 (终端 + ROS 话题), 含未知数据
        self.stm32.on_rx_data = self._on_rx_data

    def step_frame(self, frame):
        """每帧作业与串口完成回调串行，避免换色期间重用旧目标。"""
        with self._state_lock:
            if self._closed:
                return False
            if self.stm32.is_crane_done:
                self._on_crane_done_rx()
            self._materials = []
            steps = {PHASE_TUNE: self.step_tune,
                     PHASE_CRANE: self.step_crane, PHASE_GRAB: self.step_crane}
            if self.phase in steps:
                steps[self.phase](frame)
            return self.phase == PHASE_DONE and self.done_count == self.total_count

    def _on_rx_data(self, name, raw):
        """收到一帧串口数据 -> 打印并发布到 ROS 话题"""
        hexs = ' '.join(f'{b:02X}' for b in raw)
        text = f'{RX_LABELS.get(name, name)} [{hexs}]'
        print(f'📥 {text}')
        self._pub_rx(text)
        if name == 'crane_done':
            self._on_crane_done_rx()

    def _on_crane_done_rx(self):
        """回调和标志轮询共用一次消费；只确认已经发送坐标的当前目标。"""
        with self._state_lock:
            self.stm32.is_crane_done = False
            if (self._closed or self.done_count >= self.total_count
                    or self.phase not in (PHASE_CRANE, PHASE_GRAB)
                    or not self._awaiting_grab_feedback):
                return False
            now = time.time()
            if now - self._last_crane_rx_t < CRANE_DONE_DEBOUNCE:
                return False
            self._last_crane_rx_t = now
            self._on_crane_done(None)
            return True

    def _auto_reconnect_serial(self):
        if self.stm32.is_connected:
            return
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

    def _send_rawdata(self, x, y, z, target_index=0):
        """发送RAWDATA(0x33)平面坐标与转盘索引，Z仅在上位机使用"""
        x_i, y_i = clamp_int16(x), clamp_int16(y)
        ok = False
        if self.stm32.is_connected:
            ok = bool(self.stm32.rawdata_send(x_i, y_i, target_index))
            if ok:
                self.send_count += 1
                if self.phase in (PHASE_CRANE, PHASE_GRAB) and target_index != 0:
                    self._awaiting_grab_feedback = True
        self._pub_tx('RAWDATA', f'x={x_i} y={y_i} target_index={target_index} (0x33)', ok)
        return ok

    def _smooth_xyz(self, color_id, x, y, z):
        """RAWDATA 坐标一阶 EMA 平滑 (抑制检测框抖动)

        s = s + alpha * (raw - s), alpha=1.0 时等价于不滤波。
        目标色变化 (换物块) 时丢弃旧状态, 从当前值重新起算, 避免跨目标串味;
        目标丢失时由调用方调 _reset_smooth()。
        """
        alpha = self.args.smooth_alpha
        if alpha >= 1.0:
            return x, y, z
        if self._xyz_smooth is None or self._smooth_color != color_id:
            self._xyz_smooth = (x, y, z)
            self._smooth_color = color_id
            return self._xyz_smooth
        sx, sy, sz = self._xyz_smooth
        self._xyz_smooth = (sx + alpha * (x - sx),
                            sy + alpha * (y - sy),
                            sz + alpha * (z - sz))
        return self._xyz_smooth

    def _reset_smooth(self):
        """清空 EMA 平滑状态 (目标丢失 / 换轮次)"""
        self._xyz_smooth = None
        self._smooth_color = None

    def _mm_to_pixel(self, x, y, z):
        """mm 坐标 -> 畸变图像像素坐标 (可视化用)

        与 CoordConverter.material_pixel_to_mm 严格互逆: 用针孔+畸变模型
        正投影 (X/Z, Y/Z, 1), 使平滑坐标落在检测框中心时 marker 重合。
        """
        if z <= 1e-6:
            return None
        obj = np.array([[[x / z, y / z, 1.0]]], dtype=np.float64)
        pt, _ = cv2.projectPoints(obj, np.zeros(3), np.zeros(3),
                                  self.converter.K, self.converter.dist_coeffs)
        return int(round(pt[0, 0, 0])), int(round(pt[0, 0, 1]))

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
        if not points:
            return None
        x, y, z = points[0]
        if len(points) == 1:
            return points[0]
        ax, ay, az = points[1]
        if len(points) == 2:
            return (x + ax) / 2, (y + ay) / 2, (z + az) / 2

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
        """持续发送当前目标物坐标；目标不可见时返回 None。"""
        color = self._cur_target_color
        self._materials = self.detector.detect_all(frame)
        mats = [m for m in self._materials if m['color_id'] == color]
        best, best_xyz = self._pick_bottom_from(mats)
        self._raw_xyz = best_xyz
        if self.station_observations:
            job = self.done_count + 1
            box = (best or (mats[0] if mats else {})).get('box')
            xy = best_xyz[:2] if best_xyz is not None else None
            sent = self.stm32.observe(1, job, 1, color, xy=xy, box=box, matches=len(mats))
            if sent and best_xyz is not None:
                self.send_count += 1
                self._awaiting_grab_feedback = True
            points = self._turntable_points()
            if len(points) == 3:
                center = self._alignment_center(points)
                if center is not None:
                    self.stm32.observe(1, job, 6, 0, xy=center[:2])
            self.last_mm = best_xyz
            if best_xyz is not None:
                self.last_dist = math.hypot(*best_xyz[:2])
            return best_xyz

        if best_xyz is None:
            self._reset_smooth()
            return None

        raw_x, raw_y, raw_z = best_xyz
        x, y, z = self._smooth_xyz(color, raw_x, raw_y, raw_z)
        self._send_rawdata(x, y, z, target_index=self.color_to_ring.get(color, 0))
        self.last_mm = (x, y, z)
        self.last_dist = (x ** 2 + y ** 2) ** 0.5
        return x, y, z

    # ---------------- 各阶段 ----------------

    def _turntable_points(self):
        by_color = {}
        for mat in self._materials:
            color = mat['color_id']
            if not self.seq_mode or color in self.order:
                by_color.setdefault(color, []).append(mat)

        points = {}
        for color, materials in by_color.items():
            _, xyz = self._pick_bottom_from(materials)
            if xyz is not None:
                points[color] = xyz
            if len(points) == 3:
                break
        return [points[color] for color in sorted(points)]

    def step_tune(self, frame):
        """独立调试入口的旧协议微调。"""
        self._materials = self.detector.detect_all(frame)
        points = self._turntable_points()
        self._raw_xyz = self._alignment_center(points)
        self.last_mm = self._raw_xyz
        if self._raw_xyz is None:
            self._stable_centers.clear()
            self._stream_reason = ('tuning: unstable circumcenter' if points else
                                   'tuning: waiting for visible materials')
            return

        x, y, z = self._raw_xyz
        self._send_rawdata(x, y, z, target_index=0)
        self.last_dist = math.hypot(x, y)
        self._stream_reason = f'tuning: {len(points)} visible, target=({x:.0f},{y:.0f})mm'
        if len(points) < 3:
            self._stable_centers.clear()
            return

        # 保留与新圆心相距不超过 MAXSIZE 的最长连续帧，避免小步漂移被判成稳定。
        for index in range(len(self._stable_centers) - 1, -1, -1):
            px, py = self._stable_centers[index]
            if math.hypot(x - px, y - py) > self.max_size_mm:
                del self._stable_centers[:index + 1]
                break
        self._stable_centers.append((x, y))
        stable_frames = len(self._stable_centers)
        self._stream_reason += f' stable {stable_frames}/{self.stable_frames_required}'
        if stable_frames >= self.stable_frames_required:
            print(f'🎯 转盘圆心连续 {stable_frames} 帧稳定，开始按色抓取')
            self._start_color_grab()

    def _start_color_grab(self):
        self._awaiting_grab_feedback = False
        self.stm32.is_crane_done = False
        self._stable_centers.clear()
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
        self._stream_reason = f'{label}: {detail}'

    def _on_crane_done(self, frame):
        """确认当前颜色，切换下一色或结束整轮。"""
        with self._state_lock:
            self.stm32.is_crane_done = False
            if (self._closed or self.done_count >= self.total_count
                    or self.phase not in (PHASE_CRANE, PHASE_GRAB)):
                return False
            self._awaiting_grab_feedback = False
            self.grab_count += 1

            grabbed = self._cur_target_color
            print(f'🤏 抓取完成 #{self.grab_count}: '
                  f'{COLOR_NAMES.get(grabbed, "?")}({grabbed})')

            self._reset_smooth()
            self._raw_xyz = None

            if self.phase == PHASE_GRAB:
                if not self.seq_mode:
                    self._cur_target_color = self.target_color
                self._start_color_grab()
                return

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

    def _do_grab(self, connected):
        """手动模式: 发 crane_execute(1) 抓取指令并进入 GRAB 状态"""
        with self._state_lock:
            if self.phase != PHASE_CRANE:
                print('⏳ 当前阶段无法手动抓取')
                return
            if connected and not self._awaiting_grab_feedback:
                print('⚠️ 当前目标尚未成功发送坐标')
                return
            self.stm32.is_car_reached = False
            self.stm32.is_crane_done = False
            if connected:
                print(f'🔄 发送塔吊抓取 (crane_execute 1), 原因: {self._stream_reason}')
                self.stm32.crane_execute(1)
            else:
                print(f'⚠️  串口未连接, 跳过 crane_execute(1) '
                      f'(原因: {self._stream_reason})')
            self.phase = PHASE_GRAB
            self._stream_reason = 'grab sent, waiting crane_done'
            self._pub_tx('CRANE_EXECUTE', 'action=1 (0x44)', connected)

    # ---------------- 绘制 ----------------

    def _draw_smooth_overlay(self, display):
        """绘制 RAWDATA 坐标可视化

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
        cname = COLOR_NAMES.get(self._smooth_color, '?')
        lines = [
            f'SMOOTH({cname}) ({sx:.0f},{sy:.0f},{sz:.0f})mm '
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

    def draw(self, frame):
        display = frame.copy()

        rx, ry, rw, rh = self.detect_roi
        cv2.rectangle(display, (rx, ry), (rx + rw - 1, ry + rh - 1),
                      (0, 180, 0), 1)

        if self._materials:
            color = None if self.phase == PHASE_TUNE else self._cur_target_color
            self.detector.draw_overlay(display, self._materials, color)

        raw_xyz = self._raw_xyz
        if self.phase == PHASE_TUNE and raw_xyz is not None:
            point = self._mm_to_pixel(*raw_xyz)
            if point is not None:
                cv2.drawMarker(display, point, (255, 0, 255), cv2.MARKER_CROSS, 16, 2)
        self._draw_smooth_overlay(display)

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
            self._awaiting_grab_feedback = False
            self.stm32.is_crane_done = False
            self.phase = PHASE_CRANE if self.station_observations else PHASE_TUNE
            self._stable_centers.clear()
            self._materials = []
            self._raw_xyz = None
            self.last_mm = None
            self.last_dist = 0.0
            self.done_count = 0
            self._cur_target_color = (self.order[0] if self.seq_mode
                                      else self.target_color)
            self._reset_smooth()
            self._stream_reason = 'waiting target visible...'
            print(f'↺ 已重置，计数归零 [0/{self.total_count}]')

    def _force_advance(self):
        """调试时跳过整体微调或模拟本件抓取完成。"""
        with self._state_lock:
            ph = self.phase
            if ph == PHASE_TUNE:
                print('→ [强制] 跳过整体微调，开始按色抓取')
                self._start_color_grab()
            elif ph in (PHASE_CRANE, PHASE_GRAB):
                print(f'→ [强制] {ph} (不等 crane_done, 视为抓取完成)')
                self._pub_rx('crane_done (0x43) [f键强制推进]')
                self.stm32.is_crane_done = True
                self._on_crane_done(None)
            elif ph == PHASE_DONE:
                print('⚠️ [强制] DONE 阶段无下一状态')

    def run(self):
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
        print(f'✅ 三块同框后，圆心连续 {self.stable_frames_required} 帧相距 '
              f'≤ {self.max_size_mm:g} mm 时开始抓取')
        print('流程: 整体微调 → 按颜色抓取 → crane_done 换色，抓满 '
              f'{self.total_count} 个后 DONE, 按 q 退出')
        print('-' * 60)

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

            key = self._read_key()
            if key == ord('q'):
                break
            elif key == ord('s'):
                path = os.path.join(
                    SCRIPT_DIR,
                    f'tt_snapshot_{time.strftime("%H%M%S")}.png')
                cv2.imwrite(path, display)
                print(f'✅ 截图已保存: {path}')
            elif key == ord('r'):
                self.reset_round()
            elif key == ord('g'):
                self._do_grab(self.stm32.is_connected)
            elif key == ord('f'):
                self._force_advance()
            elif key == ord('c') and not self.stm32.is_connected:
                if self.phase in (PHASE_GRAB, PHASE_CRANE):
                    print('🔧 模拟收到 crane_done (串口未连接)')
                    self._pub_rx('crane_done (0x43) [c键模拟, 串口未连接]')
                    self._on_crane_done(None)
            elif ord('1') <= key <= ord('6') and not self.seq_mode:
                with self._state_lock:
                    color = key - ord('0')
                    self.target_color = color
                    if self.phase == PHASE_TUNE and not self._awaiting_grab_feedback:
                        self._cur_target_color = color
                        self._reset_smooth()
                    label = '当前目标色' if self._cur_target_color == color else '下一目标色'
                    print(f'🎯 {label}: {COLOR_NAMES[color]}({color})')

    def _render(self, display):
        if self.web is not None:
            self.web.update(display)
        if self.show_window:
            cv2.imshow('Merge Turntable Loop: TUNE -> GRAB', display)

    def _read_key(self):
        key = None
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
            viewer = WebViewer('Merge Turntable Loop', port=args.web_port, show_space=False)
            print(f'🌐 无桌面/浏览器模式: http://<本机IP>:{viewer.port}/ '
                  f'(按钮代替 q/s/r/c/g/f/1-6)')
        tuner = MergeTurntableLoop(args, ros_pub=ros_pub)
        tuner.web = viewer
        tuner.show_window = (not args.no_window) and has_gui and not args.web
        tuner.run()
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
