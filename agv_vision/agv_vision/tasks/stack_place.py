#!/usr/bin/env python3
"""同色两层码垛。按第一轮实际环色映射，从物理环 1 到 3 逐件码垛。

逐帧发 0x35（station=5，type=4，label 为车上取料槽号），收到本件 0x43 后推进。
由下位机按当前目标完成转盘转位和放置。
--dry-run 预演发送和反馈，--preview-only 只显示相机。
按 s 保存无标记原图，按 q 退出。

ROS2串口日志 (source ROS2环境后自动启用，也可加 --ros):
    ros2 topic echo /stack_place/serial_log
    --ros-topic 可改话题，--no-ros 禁用；预演发送记录标为DRY。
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

from agv_vision.paths import package_share, yolo_model_path
from agv_vision.camera_modes import DEFAULT_MAIN_CAMERA_RES, MAIN_CAMERA_SIZES, scale_camera_roi
from agv_vision.coord_converter import CoordConverter, INTRINSICS, calibration_pixel_scale
from agv_vision.detection_filter import DetectionFilter, RingYawFilter
from agv_vision.runtime_config import get_section
from agv_vision.serial_protocol import STM32Protocol, VisionObservationMixin
from agv_vision.tasks.manual_step import STEP_KEYS, StepGuard
from agv_vision.tasks.ring_centering import CENTER_RING, RingCentering, serialized
from agv_vision.tasks.target_prediction import TimedKalmanFilter
PROJECT_DIR = package_share()
COLORS = {1: 'red', 2: 'yellow', 3: 'blue', 4: 'green',
          5: 'black', 6: 'lightblue'}
VISION_PHASES = ('ALIGN', 'SEND', 'WAIT_DONE')
PREVIEW_TITLE = 'Stack place 1 -> 2 -> 3'


def parse_args(argv=None, *, integrated=False):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('camera', nargs='?', type=int, default=None)
    p.add_argument('--port', help='实机串口，例 /dev/ttyUSB0；实机运行必须指定')
    p.add_argument('--baud', type=int, default=115200)
    p.add_argument('--first-round-colors', nargs=3, type=int, choices=range(1, 7),
                   metavar=('FIRST', 'SECOND', 'THIRD'),
                   help='第一轮实际放置的颜色，用于确认已有同色底层；1红 2黄 3蓝 4绿 5黑 6浅蓝')
    p.add_argument('--order-colors', '--second-round-colors', nargs=3, type=int,
                   choices=range(1, 7), dest='order_colors',
                   help='兼容旧参数，仅校验颜色；实际码垛顺序固定为环号1→2→3')
    p.add_argument('--slot-colors', nargs=3, type=int, choices=range(1, 7),
                   metavar=('SLOT1', 'SLOT2', 'SLOT3'),
                   help='第二轮车上槽位1/2/3颜色；用于匹配当前任务色的车上槽号')
    p.add_argument('--select-by-color', action='store_true',
                   help='兼容旧参数；现在始终按颜色匹配第二轮车上槽位')
    p.add_argument('--res', type=int, choices=MAIN_CAMERA_SIZES, default=DEFAULT_MAIN_CAMERA_RES)
    p.add_argument('--model', default=yolo_model_path(),
                   help='码垛 YOLO 模型，NX 默认近距 v2 TensorRT 引擎 (默认 %(default)s)')
    p.add_argument('--conf', type=float, default=0.35)
    p.add_argument('--iou', type=float, default=0.45)
    p.add_argument('--min-area', type=float, default=None)
    p.add_argument('--roi', nargs=4, type=int, metavar=('X', 'Y', 'W', 'H'),
                   help='暂存区下层物块 ROI，默认使用 agv_runtime.yaml 的 task.tested_stack_roi')
    p.add_argument('--diameter-mm', type=float, default=50.0)
    p.add_argument('--depth-range', nargs=2, type=float, default=[1.0, 32767.0],
                   metavar=('MIN', 'MAX'))
    p.add_argument('--timeout', type=float, default=0.0,
                   help='首次有效0x35发送后等待0x43秒数；0不限；断线等待时间不计入')
    p.add_argument('--dry-run', action='store_true', help='检测/状态机预演，不连接串口')
    p.add_argument('--manual-step', action='store_true',
                   help='实时相机手动预演，按 c/空格推进，禁用串口')
    p.add_argument('--preview-only', action='store_true', help='只看相机，不加载模型/串口')
    p.add_argument('--headless', action='store_true', help='禁用窗口；无DISPLAY时自动启用')
    p.add_argument('--web', action='store_true',
                   help='启用浏览器实时画面 (无DISPLAY时自动启用)')
    p.add_argument('--web-port', type=int, default=8080,
                   help='浏览器端口, 0=关闭 (默认 8080)')
    p.add_argument('--duration', type=float, default=0.0, help='运行秒数；0不限')
    p.add_argument('--hough-scale', type=float, default=0.5,
                   help='Hough 圆检测降采样比例 (0.25~1.0, 默认 0.5 提速)')
    ros = p.add_mutually_exclusive_group()
    ros.add_argument('--ros', action='store_true', help='启用ROS2串口日志；ROS环境下自动启用')
    ros.add_argument('--no-ros', action='store_true', help='禁用ROS2串口日志')
    p.add_argument('--ros-topic', default='/stack_place/serial_log',
                   help='串口收发日志话题，std_msgs/String (默认 %(default)s)')
    p.add_argument('--first-round-positions', nargs=3, type=int, choices=(1,2,3),
                   help='必填：与第一轮实际颜色逐项对应的环号，决定各环底块颜色和码垛顺序')
    args = p.parse_args(argv)
    if args.manual_step and (args.port or args.preview_only):
        p.error('--manual-step 与 --port 或 --preview-only 不能同时使用')
    args.dry_run = args.dry_run or args.manual_step
    if args.roi is None and not integrated and not args.preview_only:
        args.roi = scale_camera_roi(get_section('task')['tested_stack_roi'], MAIN_CAMERA_SIZES[args.res])
    if args.first_round_positions is not None:
        if sorted(args.first_round_positions) != [1,2,3] or args.first_round_colors is None:
            p.error('第一层环位必须与颜色对应且为1/2/3排列')
        args.ring_color_map = dict(zip(args.first_round_colors,args.first_round_positions))
    if not args.preview_only and args.first_round_colors is None:
        p.error('请指定 --first-round-colors，填写第一轮第1/2/3次实际放置的颜色')
    if not args.preview_only:
        if args.first_round_positions is None:
            p.error('请指定 --first-round-positions，不能凭颜色列表猜测第一轮物料所在环号')
        if args.slot_colors is None:
            p.error('请指定 --slot-colors，填写第二轮车上槽位1/2/3的实际颜色')
        if len(set(args.slot_colors)) != 3:
            p.error('按颜色选槽位时，车上三个槽位的颜色必须不同')
        if sorted(args.first_round_colors) != sorted(args.slot_colors):
            p.error('第一轮目标颜色和第二轮车上颜色必须一致，才能按颜色选槽位')
        if args.order_colors is not None and sorted(args.order_colors) != sorted(args.first_round_colors):
            p.error('旧 --order-colors 参数必须包含第一轮的三个颜色各一次')
        args.order_colors = [color for color, ring in sorted(args.ring_color_map.items(),
                                                           key=lambda item: item[1])]
    if not integrated and not args.preview_only and not args.dry_run and not args.port:
        p.error('实机运行需要 --port；预演请用 --dry-run')
    args.min_area = args.min_area if args.min_area is not None else round(800 * calibration_pixel_scale(args.res) ** 2)
    numbers = (args.conf, args.iou, args.min_area, args.diameter_mm,
               args.timeout, args.duration, *args.depth_range)
    if not all(math.isfinite(v) for v in numbers):
        p.error('数值参数必须有限，不能用 nan/inf')
    if not (0 < args.conf <= 1 and 0 < args.iou <= 1):
        p.error('conf、iou 必须在(0,1]')
    if args.diameter_mm <= 0 or args.min_area <= 0:
        p.error('物料直径、min-area 必须为正')
    if min(args.timeout, args.duration) < 0 or args.baud < 1:
        p.error('timeout/duration 不得为负；baud 必须为正')
    lo, hi = args.depth_range
    if not (0 < lo < hi <= 32767):
        p.error('depth-range 必须满足 0<MIN<MAX<=32767')
    if args.roi and (min(args.roi[:2]) < 0 or min(args.roi[2:]) <= 0):
        p.error('ROI X/Y不得为负，W/H必须为正')
    return args


class RosSerialLogPublisher:
    """可选ROS2日志；独立context/executor，退出时释放，不影响其他节点。"""

    def __init__(self, topic='/stack_place/serial_log'):
        import threading
        import rclpy
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from std_msgs.msg import String

        self._rclpy = rclpy
        self._String = String
        self._context = Context()
        self._node = self._executor = self._thread = None
        self._lock = threading.Lock()
        self._started = time.monotonic()
        self._count = 0
        try:
            rclpy.init(args=[], context=self._context)
            self._node = rclpy.create_node('stack_place_serial_log_%d' % os.getpid(),
                                            context=self._context)
            self._pub = self._node.create_publisher(String, topic, 10)
            self._executor = SingleThreadedExecutor(context=self._context)
            self._executor.add_node(self._node)
            self._thread = threading.Thread(target=self._executor.spin, daemon=True)
            self._thread.start()
        except Exception:
            self.shutdown()
            raise

    def publish(self, text):
        try:
            with self._lock:
                msg = self._String()
                msg.data = '[%7.2fs #%d] %s' % (
                    time.monotonic() - self._started, self._count, text)
                self._pub.publish(msg)
                self._count += 1
        except Exception as error:
            print('[ROS2] log publish failed: %s' % error, file=sys.stderr)

    def shutdown(self):
        if self._executor is not None:
            self._executor.shutdown(timeout_sec=1.0)
        if self._thread is not None:
            self._thread.join(timeout=1.0)
        if self._node is not None:
            self._node.destroy_node()
        if self._context.ok():
            self._rclpy.shutdown(context=self._context)


class DryRunProtocol(VisionObservationMixin):
    """只模拟接口，不打开串口，不发机械动作。"""
    is_connected = True
    is_crane_done = False

    def vision_obs_send(self, seq, job, target_type, flags, label, x, y, yaw, station):
        return True

    def disconnect(self):
        pass


class StackPlaceFlow:
    """按物理环 1→2→3 发送底块观测并等待 0x43。"""

    def __init__(self, args, protocol, emit=print, clock=time.monotonic,
                 serial_log=None):
        self.args = args
        self.protocol = protocol
        self.emit = emit
        self.clock = clock
        self.serial_log = serial_log
        color_to_ring = dict(getattr(args, 'ring_color_map', {}))
        if (len(color_to_ring) != 3 or sorted(color_to_ring.values()) != [1, 2, 3]
                or set(color_to_ring) != set(args.slot_colors)
                or set(color_to_ring) != set(args.first_round_colors)):
            raise ValueError('码垛需要第一轮实际颜色→环号1/2/3的完整对应关系及同色车槽')
        self.ring_colors = tuple(color for color, ring in sorted(color_to_ring.items(),
                                                               key=lambda item: item[1]))
        args.order_colors = list(self.ring_colors)
        self.yaw_filter = RingYawFilter()
        self.target_filter = DetectionFilter(response=1)
        self.target_prediction = TimedKalmanFilter(self.target_filter.jump_mm, 0.5)
        self.centering = RingCentering(5)
        self.step_guard = StepGuard()
        width, height = MAIN_CAMERA_SIZES[args.res]
        self.reference_px = (width // 2, height // 2)
        self.yaw_angle = 0.0
        self.index = 0
        self.phase = 'ALIGN'
        self.xyz = None
        self.point = None
        self.sent_at = None
        self.reason = 'waiting for base block on ring2'
        self.raw_count = 0
        self.place_count = 0
        self.resume_phase = None
        self.disconnected_at = None
        self.next_connect_at = None
        self.pending_done = False
        self.protocol.on_mcu_state = self._on_mcu_state
        self.protocol.on_crane_done = self._consume_done

    @serialized
    def _on_mcu_state(self, state):
        if self.phase == 'ALIGN' and self.centering.update(state):
            self._start_teaching()

    def _start_teaching(self):
        self.protocol.is_crane_done = False
        self.phase = 'SEND'
        self.target_filter.reset()
        self.target_prediction.reset()
        self.reject('S1: waiting for ring1 base block')

    @serialized
    def _consume_done(self):
        if self.phase == 'WAIT_DONE' and self.protocol.is_crane_done:
            if not self.step_guard.accept(manual=False):
                self.protocol.is_crane_done = False
                return False
            self._complete_placement('RX 0x43')
            return True
        return False

    @property
    def placement(self):
        return self.index + 1 if self.index < 3 else None

    @property
    def target_ring(self):
        return self.index + 1 if self.index < 3 else None

    @property
    def slot(self):
        if self.index >= 3:
            return None
        return self.args.slot_colors.index(self.color) + 1

    @property
    def color(self):
        return self.ring_colors[self.index] if self.index < 3 else None

    @property
    def detection_color(self):
        return self.ring_colors[CENTER_RING - 1] if self.phase == 'ALIGN' else self.color

    def reject(self, reason):
        self.xyz = self.point = None
        self.reason = reason

    def fail(self, reason):
        self.reject(reason)
        self.phase = 'ERROR'
        self.emit('[STOP] ' + reason)

    def _log_serial(self, text):
        if self.serial_log is not None:
            prefix = 'DRY ' if self.args.dry_run else ''
            try:
                self.serial_log(prefix + text)
            except Exception as error:
                # 观测日志失败不能中断已发送动作的状态更新。
                print('[ROS2] serial log failed: %s' % error, file=sys.stderr)

    def _wait_for_serial(self, reason):
        if self.phase != 'WAIT_SERIAL':
            self.resume_phase = self.phase
            self.disconnected_at = self.clock()
            self.next_connect_at = self.disconnected_at
            self.pending_done = (self.resume_phase == 'WAIT_DONE'
                                 and bool(self.protocol.is_crane_done))
            self.phase = 'WAIT_SERIAL'
            self.reject(reason)
            self.yaw_filter.reset()
            self.target_filter.reset()
            self.target_prediction.reset()
            if self.resume_phase == 'ALIGN':
                self.centering.reset()
            self.yaw_angle = 0.0
            self._log_serial('SERIAL_DISCONNECTED ' + reason)
            self.emit('[WAIT_SERIAL] %s; retry every 2s' % reason)

    def _try_reconnect(self):
        now = self.clock()
        if now < self.next_connect_at:
            return
        self.next_connect_at = now + 2.0
        self.pending_done = (self.pending_done or
                             (self.resume_phase == 'WAIT_DONE'
                              and bool(self.protocol.is_crane_done)))
        try:
            self.protocol.disconnect()
        except OSError as error:
            self._log_serial('SERIAL_CLOSE_FAILED %s' % error)
        try:
            connected = self.protocol.connect()
        except OSError as error:
            connected = False
            self._log_serial('SERIAL_CONNECT_FAILED %s' % error)
        if not connected or not self.protocol.is_connected:
            return
        if self.resume_phase == 'WAIT_DONE' and self.sent_at is not None:
            self.sent_at += self.clock() - self.disconnected_at
        self.protocol.is_crane_done = bool(self.pending_done or
                                         (self.resume_phase == 'WAIT_DONE'
                                          and self.protocol.is_crane_done))
        self.phase = self.resume_phase
        self.reason = 'serial reconnected; waiting fresh detection'
        self._log_serial('SERIAL_RECONNECTED phase=%s target_index=%d' %
                         (self.phase, self.slot))
        self.emit('[SERIAL] reconnected; resume ' + self.phase)

    def _select_base_block(self, same_color, ring):
        if len(same_color) != 1:
            self.reject(('ring=%d: no matching base block' if not same_color else
                         'ring=%d: multiple same-color blocks; restrict --roi') % ring)
            return None
        material, raw = same_color[0]
        point = (material.get('cx'), material.get('cy'))
        if raw is None:
            self.reject(f'ring={ring}: ' + material.get('coordinate_error', 'coordinate conversion failed'))
            return None
        if (raw is None or len(raw) != 3 or
                not all(isinstance(v, (float, int)) and math.isfinite(v) for v in (*raw, *point)) or
                not self.args.depth_range[0] <= raw[2] <= self.args.depth_range[1] or
                any(not -32768 <= v <= 32767 for v in raw)):
            self.reject(f'ring={ring}: invalid XYZ/center/depth')
            return None
        return point, tuple(raw)

    def _complete_placement(self, source):
        self.protocol.is_crane_done = False
        self.emit(f'[{source}] placement={self.placement} color={COLORS[self.color]} '
                  f'slot={self.slot} ring={self.target_ring} complete')
        self.index += 1
        self.place_count += 1
        self.reject('waiting base block on next ring')
        self.yaw_filter.reset()
        self.target_filter.reset()
        self.target_prediction.reset()
        self.yaw_angle = 0.0
        self.sent_at = None
        self.phase = 'DONE' if self.index == 3 else 'SEND'
        if self.phase == 'DONE':
            self.emit('[DONE] stacked on rings 1 -> 2 -> 3')

    @serialized
    def step(self, candidates, ring_result=None, frame_seq=None):
        """candidates为ROI内物块；ring_result为全图圆环检测，用于车体yaw。"""
        if self.phase in ('DONE', 'ERROR'):
            return
        self.protocol.begin_vision_frame(MAIN_CAMERA_SIZES[self.args.res], frame_seq)
        if self.phase == 'WAIT_SERIAL':
            self._try_reconnect()
            return
        if not self.protocol.is_connected:
            self._wait_for_serial('serial disconnected')
            self._try_reconnect()
            return
        if self.phase == 'WAIT_DONE':
            if self._consume_done():
                return
            if (not self.args.manual_step and self.args.timeout
                    and self.clock() - self.sent_at >= self.args.timeout):
                self.fail('0x43 timeout; do not retry automatically')
                return

        waiting = self.phase == 'WAIT_DONE'
        if not waiting:
            self.protocol.is_crane_done = False  # 清除等待阶段以外的旧反馈。

        centering = self.phase == 'ALIGN'
        ring = CENTER_RING if centering else self.target_ring
        color = self.detection_color
        slot = self.args.slot_colors.index(color) + 1
        self.yaw_angle = self.yaw_filter.update(ring_result or {})
        same_color = [(m, xyz) for m, xyz in candidates if m.get('color_id') == color]
        target = self._select_base_block(same_color, ring)
        now = self.clock()
        if self.target_prediction.expired(now):
            self.target_filter.reset()
            self.target_prediction.reset()
        measurement = self.target_filter.update(target[1] if target is not None else None)
        xyz = None
        if measurement is not None:
            xyz = self.target_prediction.observe(measurement, now)
        elif len(same_color) > 1:
            self.target_prediction.reset()
        elif target is None:
            xyz = self.target_prediction.predict(now)
        if xyz is not None and (not all(math.isfinite(v) for v in xyz)
                                or not self.args.depth_range[0] <= xyz[2] <= self.args.depth_range[1]
                                or any(not -32768 <= v <= 32767 for v in xyz)):
            xyz = None
        predicted = xyz is not None and measurement is None
        xy = xyz[:2] if xyz is not None else None
        box = same_color[0][0].get('box') if same_color and not predicted else None
        try:
            sent = self.protocol.observe(5, self.placement, 4, slot, xy=xy,
                                         yaw_deg=self.yaw_angle, box=box, matches=len(same_color),
                                         roi=self.args.roi, depth_mm=xyz[2] if xyz is not None else None,
                                         reference_px=self.reference_px)
        except OSError:
            sent = False
        if not sent:
            self._log_serial(f'TX_FAILED VISION_OBS(0x35) job={self.placement} color={color} xy={xy}')
            self._wait_for_serial('VISION_OBS(0x35) write failed')
            return
        if centering:
            point = target[0] if target is not None and xyz is not None else None
            self.point, self.xyz = point, xyz
            if xyz is not None:
                self.reason = (f'ring2 base color={color}: XY=({xyz[0]:.1f},{xyz[1]:.1f})mm; '
                               f'{"predict; " + self.reason if predicted else "streaming"}, waiting MCU S1')
            elif target is not None:
                self.reason = f'ring2 base color={color}: confirming base block; waiting MCU S1'
            else:
                self.reason += f'; align color={color}, waiting MCU S1'
            self.protocol.is_crane_done = False
            if xyz is not None:
                self.raw_count += 1
                self._log_serial(f'TX VISION_OBS(0x35) align ring={ring} slot={slot} xy={xy}')
            return
        if xyz is None:
            if target is not None:
                self.reject(f'ring={self.target_ring}: confirming base block')
            return

        self.point, self.xyz = target[0] if target is not None else None, xyz
        x, y = map(round, xy)
        self.raw_count += 1
        self._log_serial(f'TX VISION_OBS(0x35) x={x} y={y} mm yaw_angle={self.yaw_angle:.2f}deg '
                         f'job={self.placement} color={COLORS[self.color]}({self.color}) '
                         f'slot={self.slot} ring={self.target_ring}')
        self.reason = (f'ring={self.target_ring} 0x35 XY=({x},{y}) mm '
                       f'yaw={self.yaw_angle:.2f}deg; {"predict; " if predicted else ""}waiting 0x43')
        if waiting:
            return
        # 保留本次发送期间收到的新完成反馈。
        self.phase = 'WAIT_DONE'
        self.sent_at = self.clock()
        prefix = 'DRY ' if self.args.dry_run else ''
        self.emit(f'[{prefix}TX 0x35] placement={self.placement} color={COLORS[self.color]} '
                  f'slot={self.slot} ring={self.target_ring}')

    @serialized
    def simulate_done(self):
        if self.phase == 'ALIGN':
            self.centering.active = False
            self._start_teaching()
            self.emit('[MANUAL] 跳过对中，开始码垛第 1 件')
        elif self.phase in ('SEND', 'WAIT_DONE') and self.step_guard.accept(manual=True):
            self._log_serial(f'MANUAL step ring={self.target_ring}')
            if self.args.dry_run:
                self._log_serial('RX crane_done(0x43) simulated')
            self._complete_placement('MANUAL')


def detect_candidates(detector, converter, frame, roi):
    """排除边界截断框，避免错误的框宽度导致错误深度。"""
    materials = detector.detect_all(frame)
    height, width = frame.shape[:2]
    rx, ry, rw, rh = roi or (0, 0, width, height)
    candidates = []
    for item in materials:
        box = item.get('box')
        if box is None or len(box) != 4 or not all(math.isfinite(v) for v in box):
            continue
        x1, y1, x2, y2 = box
        # 原始检测框保持全图坐标；截断框仍作为同色候选，阻止错误消歧。
        valid = (rx < x1 < x2 < rx + rw - 1 and ry < y1 < y2 < ry + rh - 1)
        material = dict(item, cx=(x1 + x2) / 2, cy=(y1 + y2) / 2)
        raw = None
        if valid and x2 - x1 >= 1:
            # 与地面环使用相同的全图准心，ROI 仅筛选候选框。
            raw = converter.material_pixel_to_mm(
                material['cx'], material['cy'], x2 - x1,
                reference_px=(width // 2, height // 2))
        else:
            material['coordinate_error'] = (
                f'box touches frame/ROI boundary: box={tuple(round(v, 1) for v in box)} '
                f'ROI={(rx, ry, rw, rh)}')
        candidates.append((material, raw))
    return materials, candidates


class StackPlaceTask(StackPlaceFlow):
    """供完整状态机调用；检测、坐标换算和码垛步骤均由本文件管理。"""

    def __init__(self, args, protocol, ros_pub=None):
        from agv_vision.material_detector import create_material_detector
        from agv_vision.ring_detector import RingDetector

        super().__init__(args, protocol, serial_log=ros_pub.publish if ros_pub else None)
        self.width, self.height = MAIN_CAMERA_SIZES[args.res]
        if args.roi and (min(args.roi[:2]) < 0 or min(args.roi[2:]) <= 0
                         or args.roi[0] + args.roi[2] > self.width
                         or args.roi[1] + args.roi[3] > self.height):
            raise ValueError('码垛 ROI 超出图像范围')
        k = INTRINSICS[args.res]
        self.converter = CoordConverter(
            fx=k['fx'], fy=k['fy'], cx=k['cx'], cy=k['cy'], dist_coeffs=k['dist'],
            material_diameter_mm=args.diameter_mm)
        self.detector = create_material_detector(
            model_path=args.model, conf=args.conf, iou=args.iou,
            center_x=self.reference_px[0], center_y=self.reference_px[1],
            roi=args.roi, min_area=args.min_area)
        self.detector.max_area = math.inf
        scale = calibration_pixel_scale(self.width)
        hough_scale = max(0.25, min(1.0, float(getattr(args, 'hough_scale', 0.5))))
        self.ring_detector = RingDetector({
            'center_x': self.width // 2, 'center_y': self.height // 2,
            'min_radius': max(6, int(20 * scale)), 'max_radius': int(180 * scale),
            'min_dist': max(8, int(30 * scale)), 'hough_param1': 100.0,
            'hough_param2': 0.80 if hough_scale < 1.0 else 0.85,
            'hough_scale': hough_scale,
            'min_group_circles': 2 if hough_scale < 1.0 else 3,
            'stability_frames': 8,
            'stability_threshold': 5.0, 'color_detect': False})

    def step_frame(self, frame, frame_seq=None):
        if self.phase in VISION_PHASES:
            _, candidates = detect_candidates(self.detector, self.converter, frame, self.args.roi)
            result = self.ring_detector.process_frame(frame)
        else:
            candidates, result = [], None
        self.step(candidates, result, frame_seq)
        if self.phase == 'ERROR':
            raise RuntimeError(self.reason)
        return self.phase == 'DONE'


def run(args):
    import cv2
    from agv_vision.tasks.web_view import (
        PREVIEW_WIDTH, TerminalKeyboard, WebViewer, display_available,
        open_preview_window, save_raw_snapshot,
    )
    from agv_vision.tasks.camera_utils import open_camera, set_camera_resolution
    has_gui = display_available()
    viewer = None
    want_web = (args.web or not has_gui or (args.manual_step and args.headless)) and args.web_port != 0
    if want_web:
        viewer = WebViewer(PREVIEW_TITLE, port=args.web_port,
                           max_width=PREVIEW_WIDTH, save_raw=True)
        print('浏览器画面: http://<本机IP>:%d/ (按钮代替 q/s/c/空格)' % viewer.port)
    gui = (not args.headless) and has_gui and viewer is None
    cap = protocol = detector = ros_pub = None
    try:
        if (not args.preview_only and not args.no_ros
                and (args.ros or os.environ.get('ROS_DISTRO'))):
            try:
                ros_pub = RosSerialLogPublisher(args.ros_topic)
                print('ROS2 serial log: %s (std_msgs/String)' % args.ros_topic)
                print('查看发送数据: ros2 topic echo %s' % args.ros_topic)
            except Exception as error:
                print('[ROS2] serial log unavailable: %s' % error, file=sys.stderr)
        cap, camera = open_camera(args.camera)
        if cap is None:
            raise RuntimeError('cannot open camera')
        width, height = set_camera_resolution(cap, *MAIN_CAMERA_SIZES[args.res])
        if gui:
            open_preview_window(PREVIEW_TITLE, width, height)
        if not args.preview_only and (width, height) != MAIN_CAMERA_SIZES[args.res]:
            raise RuntimeError('actual camera size differs from calibrated --res')
        if args.roi and (args.roi[0] + args.roi[2] > width or args.roi[1] + args.roi[3] > height):
            raise ValueError('--roi exceeds camera frame')
        flow = None
        if not args.preview_only:
            from agv_vision.material_detector import create_material_detector
            from agv_vision.ring_detector import RingDetector
            k = INTRINSICS[args.res]
            converter = CoordConverter(fx=k['fx'], fy=k['fy'], cx=k['cx'], cy=k['cy'],
                                       dist_coeffs=k['dist'], material_diameter_mm=args.diameter_mm)
            detector = create_material_detector(
                model_path=args.model, conf=args.conf, iou=args.iou,
                center_x=width // 2, center_y=height // 2,
                roi=args.roi, min_area=args.min_area)
            detector.max_area = math.inf
            print(f'码垛模型 {args.model} ({getattr(detector, "backend", "hsv")})', flush=True)
            scale = calibration_pixel_scale(width)
            hough_scale = max(0.25, min(1.0, float(getattr(args, 'hough_scale', 0.5))))
            ring_detector = RingDetector({
                'center_x': width // 2, 'center_y': height // 2,
                'min_radius': max(6, int(20 * scale)),
                'max_radius': int(180 * scale),
                'min_dist': max(8, int(30 * scale)),
                'hough_param1': 100.0,
                'hough_param2': 0.80 if hough_scale < 1.0 else 0.85,
                'hough_scale': hough_scale,
                'min_group_circles': 2 if hough_scale < 1.0 else 3,
                'stability_frames': 8, 'stability_threshold': 5.0,
                'color_detect': False,
            })
            if args.dry_run:
                protocol = DryRunProtocol()
            else:
                protocol = STM32Protocol(port=args.port, baud=args.baud, write_timeout=0.1)

                def on_serial_rx(name, raw):
                    raw_hex = bytes(raw).hex(' ')
                    if ros_pub is not None:
                        ros_pub.publish('RX %s hex=%s' % (name, raw_hex))

                protocol.on_rx_data = on_serial_rx
                # 首次连接和后续重连均由状态机处理，失败时继续相机循环。
            flow = StackPlaceFlow(args, protocol,
                                  serial_log=ros_pub.publish if ros_pub is not None else None)
            print('Stack ring order: 1 -> 2 -> 3; base colors: ' +
                  ' -> '.join(COLORS[c] for c in args.order_colors))
            slot_order = [args.slot_colors.index(c) + 1 for c in args.order_colors]
            print('车上同色槽位顺序: ' + ' -> '.join(map(str, slot_order)))
            if args.manual_step:
                print('手动预演：实时相机，串口关闭。按 c/空格首次跳过对中，之后每次推进一件，q 退出')
            else:
                print('逐帧发送 0x35 底块观测，收到 0x43 推进当前件')
        print('camera=%s %dx%d GUI=%s mode=%s' %
              (camera, width, height, gui, 'preview' if args.preview_only else
               'dry-run' if args.dry_run else 'serial'))
        if not args.manual_step:
            print('q 退出，c/空格在对中时进入 S1，之后每次推进一件')
        started = last_status = time.monotonic()
        with TerminalKeyboard(not gui) as keyboard:
            while not flow or flow.phase not in ('DONE', 'ERROR'):
                if args.duration and time.monotonic() - started >= args.duration:
                    print('[STOP] requested duration reached')
                    break
                captured_ns = time.time_ns()
                ok, frame = cap.read()
                if not ok or frame is None:
                    raise RuntimeError('camera read failed; stop')
                if frame.shape[:2] != (height, width):
                    raise RuntimeError('camera frame size changed; stop')
                materials = []
                if flow:
                    # 等待完成时持续检测；重连期间保持相机和界面运行。
                    ring_result = None
                    if flow.phase in VISION_PHASES:
                        materials, candidates = detect_candidates(detector, converter, frame, args.roi)
                        ring_result = ring_detector.process_frame(frame)
                    else:
                        candidates = []
                    flow.frame_stamp_ns = captured_ns
                    flow.step(candidates, ring_result)
                    if time.monotonic() - last_status >= 1.0:
                        print('%s placement=%s ring=%s color=%s slot=%s %s' %
                              (flow.phase, flow.placement, flow.target_ring, flow.color, flow.slot, flow.reason))
                        last_status = time.monotonic()
                key = keyboard.read()
                if gui or viewer is not None:
                    display = frame.copy()
                    if args.roi:
                        x, y, w, h = args.roi
                        cv2.rectangle(display, (x, y), (x + w, y + h), (0, 200, 200), 1)
                    if flow:
                        detector.draw_overlay(display, materials, target_color_id=flow.detection_color)
                        cv2.putText(display, '%s ring=%s color=%s slot=%s' %
                                    (flow.phase, flow.target_ring, flow.color, flow.slot),
                                    (10, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 200, 255), 2)
                        cv2.putText(display, flow.reason, (10, height - 15),
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 200, 255), 1)
                    if viewer is not None:
                        viewer.update(display)
                    if gui:
                        cv2.imshow(PREVIEW_TITLE, display)
                        key = cv2.waitKey(1) & 0xFF
                    if viewer is not None:
                        web_key = viewer.get_key()
                        if web_key is not None and len(web_key) == 1:
                            key = ord(web_key)
                if key == ord('q'):
                    break
                if key in (ord('s'), ord('S')):
                    save_raw_snapshot(frame, 'stack_place_snapshot')
                if flow and key in STEP_KEYS:
                    flow.simulate_done()
        return 2 if flow and flow.phase == 'ERROR' else 0
    finally:
        if protocol is not None:
            protocol.disconnect()
        if cap is not None:
            cap.release()
        if gui:
            cv2.destroyAllWindows()
        if viewer is not None:
            viewer.close()
        if ros_pub is not None:
            ros_pub.shutdown()


def main():
    args = parse_args()
    try:
        return run(args)
    except KeyboardInterrupt:
        print('[STOP] interrupted')
        return 130
    except (RuntimeError, ValueError, ImportError, OSError) as error:
        print('[ERROR] %s' % error, file=sys.stderr)
        return 2


if __name__ == '__main__':
    sys.exit(main())
