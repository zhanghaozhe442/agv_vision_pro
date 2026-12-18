#!/usr/bin/env python3
"""
USB摄像头节点 - 发布图像到ROS话题

支持双摄像头:
  - 主摄像头: /camera/image_raw (用于圆环检测)
  - 扫码摄像头: /camera/qr_image_raw (用于二维码扫描)
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import Bool
import cv2
import threading
import time
import sys
from pathlib import Path

if __package__ in (None, ''):
    sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from agv_vision.camera_modes import DEFAULT_MAIN_CAMERA_RES, MAIN_CAMERA_SIZES
from agv_vision.image_bridge import ImageBridge
from agv_vision.camera_discovery import discover_cameras, select_camera_roles


class CameraNode(Node):
    """USB摄像头ROS2节点"""

    def __init__(self):
        super().__init__('camera_node')

        # 参数声明
        self.declare_parameter('main_camera_index', 0)
        self.declare_parameter('qr_camera_index', 1)
        self.declare_parameter('frame_width', 640)
        self.declare_parameter('frame_height', 480)
        self.declare_parameter('main_camera_res', DEFAULT_MAIN_CAMERA_RES)
        self.declare_parameter('fps', 30.0)
        self.declare_parameter('use_qr_camera', True)
        self.declare_parameter('keep_qr_camera_open', False)
        self.declare_parameter('auto_camera_select', False)
        self.declare_parameter('swap_camera_roles', False)

        # 读取参数
        self.main_idx = self.get_parameter('main_camera_index').value
        self.qr_idx = self.get_parameter('qr_camera_index').value
        self.width = self.get_parameter('frame_width').value
        self.height = self.get_parameter('frame_height').value
        main_res = self.get_parameter('main_camera_res').value
        if main_res and main_res not in MAIN_CAMERA_SIZES:
            raise ValueError(f'main_camera_res 必须是 {tuple(MAIN_CAMERA_SIZES)} 或 0（使用 frame_width / frame_height）')
        self.main_frame_size = MAIN_CAMERA_SIZES[main_res] if main_res else (self.width, self.height)
        self.fps = self.get_parameter('fps').value
        self.use_qr_cam = self.get_parameter('use_qr_camera').value
        self.keep_qr_camera_open = self.get_parameter('keep_qr_camera_open').value
        self.auto_camera_select = self.get_parameter('auto_camera_select').value
        self.swap_camera_roles = self.get_parameter('swap_camera_roles').value
        self._camera_keys = {}
        self._auto_sources = {}
        self._last_auto_scan = float('-inf')
        self._last_main_reconnect = self._last_qr_reconnect = float('-inf')

        # 发布者与订阅者
        image_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.pub_main = self.create_publisher(Image, '/camera/image_raw', image_qos)
        self.pub_qr = self.create_publisher(Image, '/camera/qr_image_raw', image_qos)
        self.pub_status = self.create_publisher(Bool, '/camera/status', 10)
        self.sub_qr_trigger = self.create_subscription(
            Bool, '/qr_scan/trigger', self._qr_trigger_callback, 10
        )

        # CV Bridge
        self.bridge = ImageBridge()

        # 摄像头对象
        self.cap_main = None
        self.cap_qr = None
        self._main_frames = 0

        # 线程锁与独立采集线程（避免定时器量化与扫码阻塞主相机出帧）
        self.lock = threading.Lock()
        self._qr_lock = threading.Lock()
        self._stop_event = threading.Event()
        self._qr_thread = None

        # 初始化摄像头
        self._init_cameras()
        self._main_thread = threading.Thread(target=self._main_loop, name='main_camera_loop', daemon=True)
        self._main_thread.start()
        if self.use_qr_cam or self.keep_qr_camera_open:
            self._qr_thread = threading.Thread(target=self._qr_loop, name='qr_camera_loop', daemon=True)
            self._qr_thread.start()

        self.get_logger().info(
            f'摄像头节点启动: 自动检索={self.auto_camera_select}, '
            f'主={self._camera_source("main")}, 扫码={self._camera_source("qr")}, '
            f'主相机分辨率={self.main_frame_size[0]}x{self.main_frame_size[1]}, FPS={self.fps}'
        )

    def _camera_source(self, role):
        if not self.auto_camera_select:
            return self.main_idx if role == 'main' else self.qr_idx
        now = time.monotonic()
        if now - self._last_auto_scan >= 2.0:
            self._last_auto_scan = now
            cameras = discover_cameras()
            sources, self._camera_keys = select_camera_roles(
                cameras, self._camera_keys, self.use_qr_cam,
                swap=getattr(self, 'swap_camera_roles', False))
            if sources != self._auto_sources:
                self.get_logger().info(f'摄像头自动检索: {sources}；设备={cameras}')
            self._auto_sources = sources
        return self._auto_sources.get(role)

    def _open_camera(self, index, size=None, *, buffer_count=1):
        """与已测脚本一致：Linux 使用 V4L2，先设 MJPEG 再设分辨率。"""
        if index is None:
            return None
        backend = cv2.CAP_V4L2 if sys.platform.startswith('linux') else cv2.CAP_ANY
        cap = cv2.VideoCapture(index, backend)
        if cap.isOpened():
            width, height = size if size is not None else (self.width, self.height)
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
            cap.set(cv2.CAP_PROP_FPS, self.fps)
            cap.set(cv2.CAP_PROP_BUFFERSIZE, buffer_count)
        return cap

    def _init_cameras(self):
        """初始化摄像头"""
        self._reconnect_main()
        if self.use_qr_cam:
            self._reconnect_qr()

    def _qr_trigger_callback(self, msg):
        """扫码完成后释放扫码摄像头，避免继续占用 USB 带宽与采集定时器。"""
        if msg.data or self.keep_qr_camera_open:
            return
        with self._qr_lock:
            self.use_qr_cam = False
            if self.cap_qr is not None:
                try:
                    self.cap_qr.release()
                except Exception:
                    pass
                self.cap_qr = None
                self.get_logger().info('扫码已完成，已释放扫码摄像头')

    def _qr_loop(self):
        """独立线程采集扫码摄像头，不阻塞主相机定时器。"""
        period = 1.0 / max(float(self.fps), 1.0)
        while not self._stop_event.is_set():
            started = time.monotonic()
            with self._qr_lock:
                if not self.use_qr_cam and not self.keep_qr_camera_open:
                    break
                if not self.cap_qr or not self.cap_qr.isOpened():
                    self._reconnect_qr()
                if self.cap_qr and self.cap_qr.isOpened():
                    ret_qr, frame_qr = self.cap_qr.read()
                    if ret_qr and frame_qr is not None and frame_qr.size > 0:
                        msg_qr = self.bridge.cv2_to_imgmsg(frame_qr, encoding='bgr8')
                        msg_qr.header.stamp = self.get_clock().now().to_msg()
                        msg_qr.header.frame_id = 'camera_qr'
                        self.pub_qr.publish(msg_qr)
                    else:
                        self.get_logger().warn('扫码摄像头读取失败')
                        self.cap_qr.release()
                        self.cap_qr = None
            elapsed = time.monotonic() - started
            if elapsed < period:
                self._stop_event.wait(period - elapsed)

    def _main_loop(self):
        """独立线程持续采集并发布主摄像头图像，消除定时器量化空等。"""
        while not self._stop_event.is_set():
            self.timer_callback()
            if not (self.cap_main and self.cap_main.isOpened()):
                self._stop_event.wait(0.05)

    def timer_callback(self):
        """定时读取并发布主摄像头图像"""
        status_msg = Bool()
        status_msg.data = False

        with self.lock:
            # 主摄像头
            if not self.cap_main or not self.cap_main.isOpened():
                self._reconnect_main()
            if self.cap_main and self.cap_main.isOpened():
                ret, frame = self.cap_main.read()
                if ret and frame is not None and frame.size > 0:
                    msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
                    msg.header.stamp = self.get_clock().now().to_msg()
                    msg.header.frame_id = 'camera_main'
                    self.pub_main.publish(msg)
                    status_msg.data = True
                    self._main_frames += 1
                    if self._main_frames == 1:
                        h, w = frame.shape[:2]
                        self.get_logger().info(f'主摄像头首帧已发布: {w}x{h}, /camera/image_raw')
                        if (w, h) != self.main_frame_size:
                            expected_w, expected_h = self.main_frame_size
                            self.get_logger().warn(
                                f'实际图像 {w}x{h} 与请求 {expected_w}x{expected_h} 不同')
                    if self._main_frames == 30 and frame.max() == 0:
                        self.get_logger().warn('主摄像头返回全黑帧，请检查相机索引、镜头遮挡或曝光')
                else:
                    self.get_logger().warn('主摄像头读取失败，尝试重连...')
                    self.cap_main.release()
                    self.cap_main = None
                    self._reconnect_main()

        self.pub_status.publish(status_msg)

    def _reconnect_main(self):
        """重连主摄像头"""
        now = time.monotonic()
        if now - self._last_main_reconnect < 2.0:
            return
        self._last_main_reconnect = now
        if self.cap_main:
            self.cap_main.release()
        source = self._camera_source('main')
        self.cap_main = self._open_camera(source, self.main_frame_size, buffer_count=1)
        self._main_frames = 0
        if self.cap_main and self.cap_main.isOpened():
            self.get_logger().info(f'主摄像头已打开: {source}，等待实际图像帧')
        else:
            self.get_logger().warn(f'主摄像头暂不可用: {source}，2 秒后重试')

    def _reconnect_qr(self):
        now = time.monotonic()
        if now - self._last_qr_reconnect < 2.0:
            return
        self._last_qr_reconnect = now
        if self.cap_qr:
            self.cap_qr.release()
        source = self._camera_source('qr')
        self.cap_qr = self._open_camera(source)
        if self.cap_qr and self.cap_qr.isOpened():
            self.get_logger().info(f'扫码摄像头已打开: {source}')
        else:
            self.get_logger().warn(f'扫码摄像头暂不可用: {source}，2 秒后重试')

    def destroy_node(self):
        """释放资源"""
        self._stop_event.set()
        if getattr(self, '_main_thread', None) is not None:
            self._main_thread.join(timeout=1.0)
        if getattr(self, '_qr_thread', None) is not None:
            self._qr_thread.join(timeout=1.0)
        with self.lock:
            if self.cap_main:
                self.cap_main.release()
        with self._qr_lock:
            if self.cap_qr:
                self.cap_qr.release()
        self.get_logger().info('摄像头已释放')
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = CameraNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
