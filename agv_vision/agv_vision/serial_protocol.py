#!/usr/bin/env python3
"""
STM32 串口通信协议 - AGV底盘控制

帧格式说明:

=== 指令帧 (上位机 → STM32) ===

普通指令帧 (固定10字节):
  [0x39] [功能码] [载荷6字节] [XOR校验] [0xFF]
   帧头    1B       6B         1B      帧尾

视觉数据帧 (0x31/0x33 固定14字节; 0x35 固定16字节):
  [0x39] [功能码] [10或12字节载荷] [XOR校验] [0xFF]
  0x31: offset_x(int16) + offset_y(int16) + ring_id(uint16) + yaw(float32)
  0x33: x(int16) + y(int16) + target_index(uint16, 0=未配置) + yaw(float32)
  0x35: seq(uint8) + job(uint8) + type/flags(uint8) + label(uint8) + x(int16, mm) + y(int16, mm) + yaw(int16, 0.01°) + station(uint8) + reserved(uint8)
  全部小端序；XOR覆盖功能码和全部载荷。

二维码任务码帧 (数据15字节，总长20字节):
  [0x3A] [0x81] [数据长度] [数据区] [XOR校验] [0xFF]
   帧头    固定    N字节     1B       1B      帧尾

XOR校验: 从功能码/帧类型到数据区末尾所有字节的异或和

=== 响应帧 (STM32 → 上位机) ===

4字节事件帧:
  移动到位:   [0x39] [0xFF] [0xFF] [0x39]
  旋转到位:   [0x40] [0xFF] [0xFF] [0x40]
  抓取/放置:  [0x43] [0xFF] [0xFF] [0x43]
  屏幕启动:   [0x45] [0xFF] [0xFF] [0x45]

10字节定长帧 (6字节载荷 + XOR + 0xFF):
  0x24: 环间粗移状态
  0x25: 电控心跳

14字节定长帧 (10字节载荷 + XOR + 0xFF):
  0x28: 位姿 (x, y, yaw, flags, seq, node_now, node_next)
  0x29: 系统状态 (phase, station, case, job, done, error, nav, owner, path_id)
  0x2A: 导航应答 (path_id, event, node, index, reason)
  0x2B: 节点坐标 (node, total, x, y, yaw, flags)
"""

from dataclasses import dataclass
import math
import struct
import threading
import time
import serial
from agv_vision.task_code import parse_task_code
from agv_vision.imu_serial import encode_imu_pose
from agv_vision.mcu_heartbeat import McuStatusMonitor, decode_heartbeat
from agv_vision.ring_shift_protocol import (RingShiftProtocolMixin, encode_ring_shift, decode_ring_shift_status)


def _validate_rx_frame(frame, func_code, expected_len):
    raw = bytes(frame)
    if len(raw) != expected_len or raw[0] != 0x39 or raw[1] != func_code or raw[-1] != 0xFF:
        raise ValueError(f'invalid 0x{func_code:02X} frame')
    checksum = 0
    for byte in raw[1:-2]:
        checksum ^= byte
    if checksum != raw[-2]:
        raise ValueError(f'invalid 0x{func_code:02X} checksum')
    return raw


@dataclass(frozen=True)
class McuPose:
    """0x28 全场定位位姿（电控 → 视觉，14字节）"""
    x: int
    y: int
    yaw: int
    flags: int
    seq: int
    node_now: int
    node_next: int
    rx_time_ns: int = 0

    @property
    def yaw_deg(self):
        return self.yaw / 100.0

    @property
    def valid(self):
        return bool(self.flags & 0x01)

    @property
    def loc_source(self):
        return (self.flags >> 1) & 0x01

    @property
    def moving(self):
        return bool(self.flags & 0x04)

    @property
    def turning(self):
        return bool(self.flags & 0x08)


@dataclass(frozen=True)
class McuState:
    """0x29 系统与任务状态（电控 → 视觉，14字节）"""
    phase: int
    station: int
    case: int
    job: int
    done: int
    error: int
    nav: int
    owner: int
    path_id: int
    rx_time_ns: int = 0


@dataclass(frozen=True)
class NavAck:
    """0x2A 导航事件应答（电控 → 视觉，14字节）"""
    path_id: int
    event: int
    node: int
    index: int
    reason: int
    rx_time_ns: int = 0


@dataclass(frozen=True)
class NodeCoord:
    """0x2B 节点坐标（电控 → 视觉，14字节）"""
    node: int
    total: int
    x: int
    y: int
    yaw: int
    flags: int
    rx_time_ns: int = 0

    @property
    def yaw_deg(self):
        return self.yaw / 100.0

    @property
    def measured(self):
        return bool(self.flags & 0x01)

    @property
    def is_station(self):
        return bool(self.flags & 0x02)


def decode_pose(frame, rx_time_ns=0):
    raw = _validate_rx_frame(frame, 0x28, 14)
    x, y, yaw, flags, seq, node_now, node_next = struct.unpack('<hhhBBBB', raw[2:12])
    return McuPose(x, y, yaw, flags, seq, node_now, node_next, rx_time_ns=rx_time_ns)


def decode_mcu_state(frame, rx_time_ns=0):
    raw = _validate_rx_frame(frame, 0x29, 14)
    phase, station, case, job, done, error, nav, owner, path_id = raw[2:11]
    return McuState(phase, station, case, job, done, error, nav, owner, path_id, rx_time_ns=rx_time_ns)


def decode_nav_ack(frame, rx_time_ns=0):
    raw = _validate_rx_frame(frame, 0x2A, 14)
    path_id, event, node, index, reason = raw[2:7]
    return NavAck(path_id, event, node, index, reason, rx_time_ns=rx_time_ns)


def decode_node_coord(frame, rx_time_ns=0):
    raw = _validate_rx_frame(frame, 0x2B, 14)
    node, total, x, y, yaw, flags = struct.unpack('<BBhhhB', raw[2:11])
    return NodeCoord(node, total, x, y, yaw, flags, rx_time_ns=rx_time_ns)


class VisionObservationMixin:
    """组装每帧视觉观测字段，供串口和 ROS 串口桥复用。"""

    INVALID_YAW_CDEG = 32767
    frame_seq = 0
    frame_size = (0, 0)
    _last_observation_seq = None
    _frame_observation_seq = None

    def begin_vision_frame(self, size, sequence=None):
        self.frame_size = size
        self._frame_observation_seq = None
        self.frame_seq = (self.frame_seq + 1 if sequence is None else sequence) & 0xFF

    def observe(self, station, job, target_type, label, xy=None, yaw_deg=0.0, *,
                box=None, matches=1, roi=None, depth_mm=None, reference_px=None):
        """返回 None 表示跳过空观测，布尔值表示实际发送结果。"""
        flags = int(xy is not None)
        left, top, width, height = roi or (0, 0, *self.frame_size)
        if box is not None and len(box) == 4 and width and height:
            x1, y1, x2, y2 = box
            if x1 <= left or y1 <= top or x2 >= left + width - 1 or y2 >= top + height - 1:
                flags |= 0x02
        if matches > 1:
            flags |= 0x04
        if flags == 0:
            return None
        if xy is None:
            x, y, yaw = 0, 0, 0
        else:
            x, y = (max(-32768, min(32767, round(value))) for value in xy)
            if yaw_deg is None:
                yaw = self.INVALID_YAW_CDEG
            elif not math.isfinite(yaw_deg):
                yaw = 0
            else:
                wrapped_yaw = ((yaw_deg + 180.0) % 360.0) - 180.0
                if wrapped_yaw == -180.0 and yaw_deg > 0:
                    wrapped_yaw = 180.0
                yaw = max(-18000, min(18000, round(wrapped_yaw * 100)))
        seq = self._frame_observation_seq
        if seq is None:
            seq = self.frame_seq
            last_seq = self._last_observation_seq
            # 跳过空帧后的序号仍需落在下位机的半周期去重窗口内。
            if last_seq is not None and not 1 <= ((seq - last_seq) & 0xFF) <= 127:
                seq = (last_seq + 1) & 0xFF
        payload = (seq, job, target_type, flags, label, x, y, yaw, station)
        sent = self._send_vision_observation(payload, depth_mm, reference_px)
        if sent:
            self._last_observation_seq = self._frame_observation_seq = seq
        return sent

    def _send_vision_observation(self, payload, depth_mm, reference_px):
        return self.vision_obs_send(*payload)

    def observe_ring(self, station, job, ring, xy, yaw_deg, rois, *,
                     depth_mm=None, reference_px=None):
        box = next((roi['box'] for roi in rois if roi['label'] == str(ring)), None)
        return self.observe(station, job, 2, ring, xy, yaw_deg, box=box,
                            depth_mm=depth_mm, reference_px=reference_px)


class STM32Protocol(VisionObservationMixin, RingShiftProtocolMixin):
    """STM32底盘串口通信"""

    # 帧标识
    FRAME_HEAD = 0x39          # 普通指令帧头
    QR_FRAME_HEAD = 0x3A       # 二维码帧头
    FRAME_TAIL = 0xFF          # 帧尾

    # 功能码
    # CMD_SERVO = 0x41
    CMD_SELECT_RING = 0x42
    CMD_MOVE_ABS = 0x21
    CMD_MOVE_REL = 0x22
    CMD_RING_SHIFT = 0x23
    RESP_RING_SHIFT_STATUS = 0x24
    RESP_GRAB_VERIFY = 0x2C
    RESP_MCU_HEARTBEAT = 0x25
    RESP_POSE = 0x28
    RESP_MCU_STATE = 0x29
    RESP_NAV_ACK = 0x2A
    RESP_NODE_COORD = 0x2B
    CMD_CIRCLE_CENTRE = 0x31
    CMD_POS_CALI = 0x32
    CMD_RAWDATA = 0x33
    CMD_VISION_OBS = 0x35
    CMD_NAV_PATH = 0x36
    CMD_CLEAR_GYRO = 0x51
    CMD_ROTATE = 0x61
    CMD_IMU_POSE = 0x66
    CMD_CRANE_EXECUTE = 0x44
    CMD_FORCE_START = 0x46
    CMD_LOCATION = 0x71
    CMD_QRCODE = 0x81          # 二维码专用功能码

    # 下位机 -> 上位机 定长帧长度表 (含帧头0x39、功能码、载荷、XOR、帧尾0xFF)
    RX_FRAME_LENGTHS = {
        RESP_RING_SHIFT_STATUS: 10,
        RESP_GRAB_VERIFY: 10,
        RESP_MCU_HEARTBEAT: 10,
        RESP_POSE: 14,
        RESP_MCU_STATE: 14,
        RESP_NAV_ACK: 14,
        RESP_NODE_COORD: 14,
    }

    # 接收响应
    RESP_MOVE_DONE = bytes([0x39, 0xFF, 0xFF, 0x39])
    RESP_ROTATE_DONE = bytes([0x40, 0xFF, 0xFF, 0x40])
    RESP_CRANE_DONE = bytes([0x43, 0xFF, 0xFF, 0x43])
    RESP_SCREEN_START = bytes([0x45, 0xFF, 0xFF, 0x45])

    def __init__(self, port='/dev/ttyUSB0', baud=115200, timeout=0.1, *, write_timeout=None):
        """
        :param port: 串口设备路径
        :param baud: 波特率
        :param timeout: 读取超时(秒)
        :param write_timeout: 写入超时(秒)，None 表示阻塞写入
        """
        self.port = port
        self.baud = baud
        self.timeout = timeout
        self.write_timeout = write_timeout

        self._serial = None
        self._connected = False
        self._lock = threading.Lock()

        # 接收线程
        self._rx_thread = None
        self._rx_running = False

        # 状态标志
        self.is_car_reached = False
        self.is_rotate_reached = False
        self.is_crane_done = False
        self.is_screen_start = False

        # 回调
        self.on_car_reached = None
        self.on_rotate_reached = None
        self.on_crane_done = None
        self.on_screen_start = None
        self.on_ring_shift_status = None
        self.on_mcu_heartbeat = None
        self.on_pose = None
        self.on_mcu_state = None
        self.on_nav_ack = None
        self.on_node_coord = None
        self.last_mcu_heartbeat = None
        self.last_pose = None
        self.last_mcu_state = None
        self.last_nav_ack = None
        self.node_coords = {}
        self.init_ring_shift()
        self.mcu_status_monitor = McuStatusMonitor()
        # 每收到一帧下位机数据都回调: f(name, raw_bytes)
        #   name: 'car_reached' / 'rotate_reached' / 'crane_done' / 'unknown'
        self.on_rx_data = None

    def connect(self):
        """连接串口"""
        if self.is_connected:
            return True
        self.disconnect()
        try:
            self._serial = serial.Serial(
                port=self.port,
                baudrate=self.baud,
                timeout=self.timeout,
                write_timeout=self.write_timeout,
                bytesize=serial.EIGHTBITS,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE,
            )
            self._connected = True
            self._start_rx_thread()
            return True
        except serial.SerialException as e:
            print(f"[串口] 连接失败: {e}")
            self._connected = False
            return False

    def disconnect(self):
        """断开串口"""
        self.ring_shift_channel.link_changed()
        self.mcu_status_monitor.disconnect()
        self.last_mcu_heartbeat = None
        self.last_pose = None
        self.last_mcu_state = None
        self.last_nav_ack = None
        self.node_coords.clear()
        self.is_screen_start = False
        self._rx_running = False
        if self._rx_thread and self._rx_thread.is_alive():
            self._rx_thread.join(timeout=1.0)
        if self._serial and self._serial.is_open:
            self._serial.close()
        self._connected = False

    @property
    def is_connected(self):
        return self._connected and self._serial and self._serial.is_open

    @staticmethod
    def _calc_xor(data_bytes):
        """异或校验: 所有字节异或"""
        csum = 0
        for b in data_bytes:
            csum ^= b
        return csum & 0xFF

    def _start_rx_thread(self):
        """启动接收线程"""
        self._rx_running = True
        self._rx_thread = threading.Thread(target=self._rx_loop, daemon=True)
        self._rx_thread.start()

    def _notify_rx(self, name, raw):
        """
        上报收到的下位机数据 (每帧都上报, 供调用方记录/转发)

        :param name: 'car_reached' / 'rotate_reached' / 'crane_done' / 'unknown'
        :param raw: 原始字节, 如 bytearray
        """
        if self.on_rx_data:
            self.on_rx_data(name, bytes(raw))

    def _parse_rx_buffer(self, buffer):
        responses = ((self.RESP_MOVE_DONE, 'is_car_reached', 'car_reached', 'on_car_reached'),
                     (self.RESP_ROTATE_DONE, 'is_rotate_reached', 'rotate_reached', 'on_rotate_reached'),
                     (self.RESP_CRANE_DONE, 'is_crane_done', 'crane_done', 'on_crane_done'),
                     (self.RESP_SCREEN_START, 'is_screen_start', 'screen_start', 'on_screen_start'))
        while buffer:
            if buffer[0] == 0x39 and len(buffer) < 2:
                return
            frame_len = self.RX_FRAME_LENGTHS.get(buffer[1]) if len(buffer) >= 2 and buffer[0] == 0x39 else None
            if frame_len is not None:
                if len(buffer) < frame_len:
                    return
                frame = bytes(buffer[:frame_len])
                func_code = frame[1]
                try:
                    if func_code == self.RESP_GRAB_VERIFY:
                        _validate_rx_frame(frame, func_code, frame_len)
                        del buffer[:frame_len]
                        self._notify_rx('grab_verify', frame)
                        continue
                    if func_code == self.RESP_MCU_HEARTBEAT:
                        heartbeat = decode_heartbeat(frame)
                        del buffer[:frame_len]
                        self.last_mcu_heartbeat = heartbeat
                        self.mcu_status_monitor.observe(heartbeat, link_session=self.ring_shift_session)
                        self._notify_rx('mcu_heartbeat', frame)
                        if self.on_mcu_heartbeat:
                            self.on_mcu_heartbeat(heartbeat)
                        continue
                    if func_code == self.RESP_RING_SHIFT_STATUS:
                        status = decode_ring_shift_status(frame)
                        del buffer[:frame_len]
                        self.ring_shift_channel.push(status, stamp_ns=time.time_ns())
                        self._notify_rx('ring_shift_status', frame)
                        if self.on_ring_shift_status:
                            self.on_ring_shift_status(status)
                        continue
                    rx_time_ns = time.monotonic_ns()
                    if func_code == self.RESP_POSE:
                        pose = decode_pose(frame, rx_time_ns=rx_time_ns)
                        del buffer[:frame_len]
                        self.last_pose = pose
                        self._notify_rx('pose', frame)
                        if self.on_pose:
                            self.on_pose(pose)
                        continue
                    if func_code == self.RESP_MCU_STATE:
                        state = decode_mcu_state(frame, rx_time_ns=rx_time_ns)
                        del buffer[:frame_len]
                        self.last_mcu_state = state
                        self._notify_rx('mcu_state', frame)
                        if self.on_mcu_state:
                            self.on_mcu_state(state)
                        continue
                    if func_code == self.RESP_NAV_ACK:
                        ack = decode_nav_ack(frame, rx_time_ns=rx_time_ns)
                        del buffer[:frame_len]
                        self.last_nav_ack = ack
                        self._notify_rx('nav_ack', frame)
                        if self.on_nav_ack:
                            self.on_nav_ack(ack)
                        continue
                    if func_code == self.RESP_NODE_COORD:
                        coord = decode_node_coord(frame, rx_time_ns=rx_time_ns)
                        del buffer[:frame_len]
                        self.node_coords[coord.node] = coord
                        self._notify_rx('node_coord', frame)
                        if self.on_node_coord:
                            self.on_node_coord(coord)
                        continue
                except ValueError:
                    pass
            prefix = bytes(buffer[:4])
            matched = False
            for response, flag, name, callback in responses:
                if response.startswith(prefix):
                    matched = True
                    if len(buffer) < 4:
                        return
                    del buffer[:4]
                    setattr(self, flag, True)
                    self._notify_rx(name, response)
                    handler = getattr(self, callback)
                    if handler:
                        handler()
                    break
            if not matched:
                self._notify_rx('unknown', bytes(buffer[:1]))
                del buffer[:1]

    def _rx_loop(self):
        """固定长度解析0x24/0x25(10B)与0x28/0x29/0x2A/0x2B(14B)；payload中的0xFF不是帧边界。"""
        buffer = bytearray()
        idle_since = None
        while self._rx_running and self.is_connected:
            try:
                data = self._serial.read(1)
                if not data:
                    if not buffer:
                        idle_since = None
                        continue
                    partial_response = any(frame.startswith(bytes(buffer)) for frame in (
                        self.RESP_MOVE_DONE, self.RESP_ROTATE_DONE, self.RESP_CRANE_DONE, self.RESP_SCREEN_START))
                    if not (partial_response or (buffer[0] == 0x39 and
                            (len(buffer) == 1 or buffer[1] in self.RX_FRAME_LENGTHS))):
                        self._notify_rx('unknown', buffer)
                        buffer.clear()
                        idle_since = None
                    else:
                        now = time.monotonic()
                        if idle_since is None:
                            idle_since = now
                        elif now - idle_since >= 0.3:
                            self._notify_rx('unknown', bytes(buffer[:1]))
                            del buffer[:1]
                            idle_since = now if buffer else None
                            self._parse_rx_buffer(buffer)
                    continue
                idle_since = None
                buffer.extend(data)
                self._parse_rx_buffer(buffer)
            except serial.SerialException:
                self._connected = False
                self.ring_shift_channel.link_changed()
                break
            except Exception:
                continue

    def _send_frame(self, func_code, payload_bytes, *, require_full_write=False):
        """发送带XOR的指令帧；0x35为16字节，0x31/0x33为14字节，其余普通指令10字节。"""
        if not self.is_connected:
            return False
        if func_code in (self.CMD_CIRCLE_CENTRE, self.CMD_RAWDATA) and self.ring_shift_channel.block_visual:
            return False
        if func_code == self.CMD_VISION_OBS:
            payload_len = 12
        elif func_code in (self.CMD_CIRCLE_CENTRE, self.CMD_RAWDATA):
            payload_len = 10
        else:
            payload_len = 6
        if len(payload_bytes) > payload_len:
            return False
        payload = bytes(payload_bytes).ljust(payload_len, b'\x00')
        frame = bytearray(payload_len + 4)
        frame[0] = self.FRAME_HEAD
        frame[1] = func_code
        frame[2:2 + payload_len] = payload
        frame[-2] = self._calc_xor(frame[1:-2])
        frame[-1] = self.FRAME_TAIL
        with self._lock:
            try:
                written = self._serial.write(frame)
                if require_full_write and written != len(frame):
                    self._connected = False
                    return False
                self._serial.flush()
                return True
            except serial.SerialException as e:
                print(f"[串口] 发送失败: {e}")
                self._connected = False
                return False

    def grab_verify_send(self, seq, batch, job, slot, seen, result):
        return self._send_frame(0x37, bytes((seq, batch, job, slot, seen, result)),
                                require_full_write=True)

    def _send_raw(self, data):
        """
        发送原始数据 (不经过帧封装, 仅保留作兼容)

        :param data: bytes 数据
        """
        if not self.is_connected:
            return False
        with self._lock:
            try:
                self._serial.write(data)
                self._serial.flush()
                return True
            except serial.SerialException as e:
                print(f"[串口] 发送原始数据失败: {e}")
                self._connected = False
                return False

    # ========== 高层指令接口 ==========

    def imu_pose_send(self, x_mm, y_mm, yaw_cdeg):
        """0x66：x/y毫米，yaw为0.01度；三个int16，小端序。"""
        return self._send_frame(self.CMD_IMU_POSE, encode_imu_pose(x_mm, y_mm, yaw_cdeg),
                                require_full_write=True)

    def force_start(self):
        """0x46：请求下位机开启本轮任务；固件须实现该新指令。"""
        return self._send_frame(self.CMD_FORCE_START, b'\x01', require_full_write=True)

    @staticmethod
    def _int_field(value, minimum, maximum, name):
        try:
            result = int(value)
        except (TypeError, ValueError, OverflowError) as error:
            raise ValueError(f'{name} must be an integer in {minimum}..{maximum}') from error
        if isinstance(value, bool) or value != result or not minimum <= result <= maximum:
            raise ValueError(f'{name} must be an integer in {minimum}..{maximum}')
        return result

    @staticmethod
    def _mm_field(value, name):
        try:
            if not math.isfinite(value):
                raise ValueError('nonfinite coordinate')
            result = int(value)
        except (TypeError, ValueError, OverflowError) as error:
            raise ValueError(f'{name} must be a finite int16 coordinate') from error
        if not -32768 <= result <= 32767:
            raise ValueError(f'{name} must fit int16')
        return result

    def car_move_abs(self, x_mm, y_mm, yaw_cdeg):
        """0x21：场地 X/Y（mm）、yaw（0.01°），三个小端 int16。"""
        x = self._int_field(x_mm, -32768, 32767, 'x_mm')
        y = self._int_field(y_mm, -32768, 32767, 'y_mm')
        yaw = self._int_field(yaw_cdeg, -18000, 18000, 'yaw_cdeg')
        if x in (0, 4) and y == yaw == 0:
            raise ValueError('coordinate payload is reserved for the legacy zone 0/4 frame')
        self.is_car_reached = False
        return self._send_frame(self.CMD_MOVE_ABS, struct.pack('<hhh', x, y, yaw),
                                require_full_write=True)

    def car_move_rel(self, x_mm, y_mm, time_ds=50):
        """0x22：相对XY(int16 mm) + 时间(uint8，0.1秒)。"""
        x = self._mm_field(x_mm, 'x_mm')
        y = self._mm_field(y_mm, 'y_mm')
        duration = self._int_field(time_ds, 0, 255, 'time_ds')
        self.is_car_reached = False
        return self._send_frame(self.CMD_MOVE_REL, struct.pack('<hhBB', x, y, duration, 0))

    def ring_shift(self, dx_mm, dy_mm, time_ds, request_id):
        frame = encode_ring_shift(dx_mm, dy_mm, time_ds, request_id)
        self.ring_shift_channel.begin(frame)
        return self._send_frame(self.CMD_RING_SHIFT, frame[2:8])

    def circle_centre_send(self, offset_x, offset_y, ring_id=0, yaw_angle=0.0):
        """0x31，14字节：XY int16 + 物理环号 uint16 + yaw float32（度）。"""
        x = self._mm_field(offset_x, 'offset_x')
        y = self._mm_field(offset_y, 'offset_y')
        ring = self._int_field(ring_id, 0, 3, 'ring_id')
        if not math.isfinite(yaw_angle) or abs(yaw_angle) > 3.4028234663852886e38:
            raise ValueError('yaw_angle must be finite and fit float32')
        return self._send_frame(self.CMD_CIRCLE_CENTRE, struct.pack('<hhHf', x, y, ring, yaw_angle))

    def rawdata_send(self, x_mm, y_mm, target_index=0, yaw_angle=0.0):
        """0x33，14字节：XY int16 + 车上槽号 uint16 + yaw float32；不发送Z。"""
        x = self._mm_field(x_mm, 'x_mm')
        y = self._mm_field(y_mm, 'y_mm')
        slot = self._int_field(target_index, 0, 3, 'target_index')
        if not math.isfinite(yaw_angle) or abs(yaw_angle) > 3.4028234663852886e38:
            raise ValueError('yaw_angle must be finite and fit float32')
        return self._send_frame(self.CMD_RAWDATA, struct.pack('<hhHf', x, y, slot, yaw_angle))

    def vision_obs_send(self, seq, job, target_type, flags, label, x_mm, y_mm, yaw_cdeg=0, station=0):
        """0x35，16字节。label 为车上槽号、地面环号或转盘圆心的 0；yaw_cdeg=32767 表示无有效偏航角。"""
        fields = (seq, job, target_type, flags, label, x_mm, y_mm, yaw_cdeg, station)
        if any(type(value) is not int for value in fields):
            return False
        if not (0 <= seq <= 255 and 0 <= job <= 3 and 0 <= station <= 5 and 1 <= flags <= 7):
            return False
        target_ids = range(1, 4)
        labels = {1: target_ids, 2: target_ids, 3: target_ids, 4: target_ids, 6: (0,)}
        if label not in labels.get(target_type, ()):
            return False
        if not flags & 1:
            x_mm = y_mm = yaw_cdeg = 0
        if not (-32768 <= x_mm <= 32767 and -32768 <= y_mm <= 32767
                and ((-18000 <= yaw_cdeg <= 18000) or yaw_cdeg == self.INVALID_YAW_CDEG)):
            return False
        return self._send_frame(
            self.CMD_VISION_OBS,
            struct.pack('<BBBBhhhBB', seq, job, target_type << 4 | flags, label, x_mm, y_mm, yaw_cdeg, station, 0),
            require_full_write=True,
        )

    def select_ring(self, ring_pos):
        """0x42：选择物理环号1/2/3。"""
        ring = self._int_field(ring_pos, 1, 3, 'ring_pos')
        return self._send_frame(self.CMD_SELECT_RING, bytes([ring]) + bytes(5))

    def start_pos_cali(self, enable=True, direction=0):
        """0x32：bool启动标志与0..3校准方向。"""
        if not isinstance(enable, bool):
            raise ValueError('enable must be a bool')
        direction = self._int_field(direction, 0, 3, 'direction')
        return self._send_frame(self.CMD_POS_CALI, bytes([int(enable), direction]) + bytes(4))

    def clear_gyro_error(self, state=1):
        """0x51：校准状态字节。"""
        state = self._int_field(state, 0, 255, 'state')
        return self._send_frame(self.CMD_CLEAR_GYRO, bytes([state]) + bytes(5))

    def car_rotate(self, angle_deg, speed=50):
        """0x61：角度int16（度）、速度uint8。"""
        angle = self._mm_field(angle_deg, 'angle_deg')
        speed = self._int_field(speed, 0, 255, 'speed')
        self.is_rotate_reached = False
        return self._send_frame(self.CMD_ROTATE, struct.pack('<hBBBB', angle, speed, 0, 0, 0))

    def led_control(self, on=True):
        """LED开关"""
        payload = bytes([0x01 if on else 0x00, 0x00, 0x00, 0x00, 0x00, 0x00])
        return self._send_frame(self.CMD_LED, payload)

    def crane_execute(self, action, slot=0):
        """0x44：action=0放置/1抓取，slot=0保留旧行为或1/2/3车上槽号。"""
        action = self._int_field(action, 0, 1, 'action')
        slot = self._int_field(slot, 0, 3, 'slot')
        self.is_crane_done = False
        return self._send_frame(self.CMD_CRANE_EXECUTE, bytes([action, slot]) + bytes(4))

    def car_move_to_zone(self, zone_id):
        """0x21：起点和暂存区仍由 STM32 查表。"""
        zone = self._int_field(zone_id, 0, 4, 'zone_id')
        if zone not in (0, 4):
            raise ValueError('zones 1–3 require absolute field coordinates')
        self.is_car_reached = False
        return self._send_frame(self.CMD_MOVE_ABS, bytes([zone]) + bytes(5))

    def servo_move(self, servo_id, angle):
        """当前协议未启用独立SERVO指令。"""
        raise NotImplementedError('SERVO opcode is not enabled in the current protocol')

    def send_qrcode(self, text):
        """
        发送二维码任务码到STM32屏幕显示

        使用独立的二维码帧格式:
          [0x3A] [0x81] [数据长度] [数据区] [XOR] [0xFF]

        :param text: 二维码原始字符串, 例如 "452+321+254+312"
        """
        parsed = parse_task_code(text)
        if parsed is None or not parsed['parse_ok']:
            raise ValueError('invalid task code: expected 4 valid three-digit groups')
        if not self.is_connected:
            return False
        data_bytes = parsed['code'].encode('ascii')
        data_len = len(data_bytes)

        # 构造二维码帧
        frame = bytearray(5 + data_len)  # 头 + 功能码 + 长度 + 数据 + XOR + 尾
        frame[0] = self.QR_FRAME_HEAD    # 0x3A
        frame[1] = self.CMD_QRCODE       # 0x81
        frame[2] = data_len & 0xFF       # 数据长度
        frame[3:3 + data_len] = data_bytes  # 数据区
        xor_data = frame[1:3 + data_len]  # 功能码 + 长度 + 数据
        frame[3 + data_len] = self._calc_xor(xor_data)  # XOR校验
        frame[4 + data_len] = self.FRAME_TAIL  # 0xFF

        with self._lock:
            try:
                self._serial.write(frame)
                self._serial.flush()
                return True
            except serial.SerialException as e:
                print(f"[串口] 发送二维码数据失败: {e}")
                self._connected = False
                return False

    def wait_for_car(self, timeout=10.0):#无用api
        """阻塞等待移动到位"""
        start = time.time()
        while not self.is_car_reached:
            if time.time() - start > timeout:
                return False
            time.sleep(0.01)
        return True

    def wait_for_rotate(self, timeout=10.0):
        """阻塞等待旋转到位"""
        start = time.time()
        while not self.is_rotate_reached:
            if time.time() - start > timeout:
                return False
            time.sleep(0.01)
        return True

    def wait_for_crane(self, timeout=10.0):
        """阻塞等待抓取/放置完毕"""
        start = time.time()
        while not self.is_crane_done:
            if time.time() - start > timeout:
                return False
            time.sleep(0.01)
        return True
