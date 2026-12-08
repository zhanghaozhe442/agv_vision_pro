#!/usr/bin/env python3
"""Run cylinder detection on the QR camera stream and publish a 5×5 field grid."""

from collections import deque
import math
from pathlib import Path
import sys

if __package__ in (None, ''):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import cv2
from geometry_msgs.msg import Point32, PoseStamped
from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import ChannelFloat32, Image, PointCloud

from agv_vision.image_bridge import ImageBridge
from agv_vision.obstacle_mapping import CylinderRanger, GRID_SIZE, ObstacleGrid, PlanarPose
from agv_vision.paths import package_share
from agv_vision.yolo_detector import YoloDetector


def stamp_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


class ObstacleMapNode(Node):
    def __init__(self):
        super().__init__('obstacle_map_node')
        params = self.declare_parameters('', [
            ('model_path', str(package_share() / 'models' / 'black_cylinder_yolo26n.onnx')),
            ('confidence', .15),
            ('nms_iou', .45),
            ('inference_hz', 8.0),
            ('pose_topic', '/rcs_location/pose'),
            ('pose_frame', 'map'),
            ('max_pose_offset_sec', .12),
            ('max_image_age_sec', .35),
            ('start_area', 1),
            ('field_size_m', 2.4),
            ('area1_origin_m', [2.25, 2.25]),
            ('area2_origin_m', [2.25, .15]),
            ('area1_xy_angle_deg', -90.0),
            ('area2_xy_angle_deg', 90.0),
            ('area1_yaw_zero_deg', -90.0),
            ('area2_yaw_zero_deg', 90.0),
            ('calibration_size', [0, 0]),
            ('intrinsics', [0.0, 0.0, 0.0, 0.0]),
            ('distortion', [0.0] * 5),
            ('camera_offset_m', [0.0, 0.0]),
            ('camera_yaw_deg', 0.0),
            ('camera_pitch_deg', 0.0),
            ('max_range_m', 3.5),
            ('confirm_frames', 2),
        ])
        cfg = {param.name: param.value for param in params}
        rate = cfg['inference_hz']
        start_area = cfg['start_area']
        if start_area not in (1, 2) or not all(math.isfinite(x) and x > 0 for x in (
                rate, cfg['max_pose_offset_sec'], cfg['max_image_age_sec'])):
            raise ValueError('启动区必须为 1 或 2，推理频率和时间容差必须为有限正数')

        profile = f'area{start_area}'
        origin_x, origin_y = cfg[f'{profile}_origin_m']
        axes_angle = math.radians(cfg[f'{profile}_xy_angle_deg'])
        self.yaw_zero = math.radians(cfg[f'{profile}_yaw_zero_deg'])
        if not all(map(math.isfinite, (origin_x, origin_y, axes_angle, self.yaw_zero))):
            raise ValueError('场地坐标原点或方向无效')
        self.field_from_location = PlanarPose(origin_x, origin_y, axes_angle)
        self.pose_frame = cfg['pose_frame']
        self.max_pose_offset = int(cfg['max_pose_offset_sec'] * 1e9)
        self.max_image_age = int(cfg['max_image_age_sec'] * 1e9)
        camera_forward, camera_left = cfg['camera_offset_m']
        mount = PlanarPose(camera_forward, camera_left, math.radians(cfg['camera_yaw_deg']))
        self.ranger = CylinderRanger(cfg['calibration_size'], cfg['intrinsics'], cfg['distortion'],
                                    mount, math.radians(cfg['camera_pitch_deg']),
                                    max_range_m=cfg['max_range_m'])
        self.grid = ObstacleGrid(cfg['field_size_m'], cfg['confirm_frames'])
        self.model = YoloDetector(cfg['model_path'], conf=cfg['confidence'], iou=cfg['nms_iou'],
                                  input_size=640, expected_classes=1)
        self.bridge = ImageBridge()
        self.poses = deque(maxlen=64)
        self.latest_image = None
        self.last_image_stamp = None
        self.last_mapped_stamp = None
        self.field_frame = 'obstacle_field'

        self.create_subscription(Image, '/camera/qr_image_raw', self.save_image,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_subscription(PoseStamped, cfg['pose_topic'], self.save_pose, 20)
        self.relative_pub = self.create_publisher(PointCloud, '/obstacle/relative', 5)
        self.field_pub = self.create_publisher(PointCloud, '/obstacle/field', 5)
        self.grid_pub = self.create_publisher(
            OccupancyGrid, '/obstacle/grid',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.map_load_time = self.get_clock().now().to_msg()
        self.publish_grid(self.map_load_time)
        self.create_timer(1.0 / rate, self.process_latest_image)
        self.get_logger().info(f'障碍检测启用：扫码相机、启停区 {start_area}、{rate:g} Hz、{self.model.backend}')

    def save_image(self, msg):
        self.latest_image = msg

    def save_pose(self, msg):
        if msg.header.frame_id != self.pose_frame:
            self.get_logger().warn(f'定位坐标系应为 {self.pose_frame}，收到 {msg.header.frame_id}',
                                   throttle_duration_sec=5.0)
            return
        position, q = msg.pose.position, msg.pose.orientation
        norm = math.hypot(q.x, q.y, q.z, q.w)
        pose_stamp = stamp_ns(msg.header.stamp)
        if not pose_stamp or not all(map(math.isfinite, (position.x, position.y, norm))) or norm < 1e-6:
            return
        x, y, z, w = q.x / norm, q.y / norm, q.z / norm, q.w / norm
        yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
        field_x, field_y = self.field_from_location.transform_point(position.x, position.y)
        self.poses.append((pose_stamp, PlanarPose(field_x, field_y, yaw + self.yaw_zero)))

    def process_latest_image(self):
        msg, self.latest_image = self.latest_image, None
        if msg is None:
            return
        image_stamp = stamp_ns(msg.header.stamp)
        age = self.get_clock().now().nanoseconds - image_stamp
        if not image_stamp or image_stamp == self.last_image_stamp or not 0 <= age <= self.max_image_age:
            return
        self.last_image_stamp = image_stamp
        try:
            frame = self.bridge.imgmsg_to_cv2(msg)
            boxes, _, confidences = self.model.detect_boxes(frame)
            observations = []
            for box, confidence in zip(boxes, confidences):
                xy = self.ranger.locate(box, msg.width, msg.height)
                if xy is not None:
                    observations.append((xy, confidence, math.hypot(*xy)))
        except (cv2.error, ValueError, RuntimeError) as exc:
            self.get_logger().warn(f'障碍检测帧丢弃：{exc}', throttle_duration_sec=5.0)
            self.grid.pending.clear()
            return

        self.publish_points(self.relative_pub, msg.header.stamp, 'base_link', observations)
        nearest = min(self.poses, key=lambda item: abs(item[0] - image_stamp), default=None)
        if nearest is None or abs(nearest[0] - image_stamp) > self.max_pose_offset:
            self.grid.pending.clear()
            self.get_logger().warn('等待与扫码图像同步的全场定位，暂不更新障碍格', throttle_duration_sec=5.0)
            return
        if self.last_mapped_stamp is not None and not 0 < image_stamp - self.last_mapped_stamp <= self.max_image_age:
            self.grid.pending.clear()
        self.last_mapped_stamp = image_stamp

        pose = nearest[1]
        field = [(pose.transform_point(*xy), confidence, distance) for xy, confidence, distance in observations]
        self.publish_points(self.field_pub, msg.header.stamp, self.field_frame, field)
        if self.grid.observe((xy for xy, _, _ in field), self.ranger.radius):
            self.publish_grid(msg.header.stamp)

    @staticmethod
    def publish_points(publisher, stamp, frame_id, observations):
        msg = PointCloud()
        msg.header.stamp = stamp
        msg.header.frame_id = frame_id
        msg.points = [Point32(x=x, y=y) for (x, y), _, _ in observations]
        msg.channels = [
            ChannelFloat32(name='confidence', values=[score for _, score, _ in observations]),
            ChannelFloat32(name='distance_m', values=[distance for _, _, distance in observations]),
        ]
        publisher.publish(msg)

    def publish_grid(self, stamp):
        msg = OccupancyGrid()
        msg.header.stamp = stamp
        msg.header.frame_id = self.field_frame
        msg.info.map_load_time = self.map_load_time
        msg.info.resolution = self.grid.resolution
        msg.info.width = msg.info.height = GRID_SIZE
        msg.info.origin.orientation.w = 1.0
        msg.data = self.grid.data()
        self.grid_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = ObstacleMapNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
