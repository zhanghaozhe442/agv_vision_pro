"""Range black cylinders and record their footprints on the competition grid."""

from dataclasses import dataclass
import math

import cv2
import numpy as np


GRID_SIZE = 5
STATIC_CELLS = {(1, 1), (1, 3), (3, 1), (3, 3)}


@dataclass(frozen=True)
class PlanarPose:
    x: float
    y: float
    yaw: float

    def transform_point(self, x, y):
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return self.x + c * x - s * y, self.y + s * x + c * y


class CylinderRanger:
    """Estimate a cylinder's ground-plane centre from its two silhouette edges."""

    def __init__(self, image_size, intrinsics, distortion, mount, pitch,
                 diameter_m=.05, min_width_px=6.0, max_range_m=3.0):
        width, height = image_size
        fx, fy, cx, cy = intrinsics
        if (min(width, height, fx, fy, diameter_m, min_width_px, max_range_m) <= 0
                or not all(math.isfinite(v) for v in (
                    width, height, fx, fy, cx, cy, *distortion,
                    mount.x, mount.y, mount.yaw, pitch, diameter_m, min_width_px, max_range_m))
                or len(distortion) not in (4, 5, 8, 12, 14) or abs(pitch) >= math.pi / 2):
            raise ValueError('扫码相机标定或圆柱测距参数无效')
        self.image_size = image_size
        self.camera_matrix = np.array(((fx, 0, cx), (0, fy, cy), (0, 0, 1)), dtype=np.float64)
        self.distortion = np.asarray(distortion, dtype=np.float64)
        self.mount = mount
        self.pitch_cos, self.pitch_sin = math.cos(pitch), math.sin(pitch)
        self.radius = diameter_m / 2
        self.min_width_px = min_width_px
        self.max_range_m = max_range_m

    def locate(self, box, width, height):
        """Return forward and left (m) from the robot centre, or None."""
        calib_width, calib_height = self.image_size
        if width * calib_height != height * calib_width:
            raise ValueError('扫码图像宽高比与内参标定不一致')
        left, top, right, bottom = box
        if (left <= 0 or right >= width - 1 or bottom <= top
                or right - left < self.min_width_px
                or not all(math.isfinite(v) for v in box)):
            return None

        # Scale the measured pixels to the calibration dimensions before undistorting.
        sx, sy = calib_width / width, calib_height / height
        centre_y = (top + bottom) * .5 * sy
        edges = np.array([[[left * sx, centre_y]], [[right * sx, centre_y]]], dtype=np.float64)
        rays = cv2.undistortPoints(edges, self.camera_matrix, self.distortion).reshape(-1, 2)
        angles = [math.atan2(-x, self.pitch_cos - y * self.pitch_sin) for x, y in rays]
        half_span = (angles[0] - angles[1]) * .5
        if not 0 < half_span < math.pi / 2:
            return None
        # The two horizontal rays are tangent to a circle of known radius.
        distance = self.radius / math.sin(half_span)
        if distance > self.max_range_m:
            return None
        angle = sum(angles) * .5
        return self.mount.transform_point(distance * math.cos(angle), distance * math.sin(angle))


class ObstacleGrid:
    def __init__(self, field_size_m, confirm_frames=2):
        if not math.isfinite(field_size_m) or field_size_m <= 0 or confirm_frames < 1:
            raise ValueError('场地边长或障碍确认帧数无效')
        self.resolution = field_size_m / GRID_SIZE
        self.confirm_frames = confirm_frames
        self.pending = {}
        self.detected = set()

    def observe(self, centres, radius):
        """Confirm cells seen in consecutive frames. Keep confirmed cells for this run."""
        touched = set()
        for x, y in centres:
            # Only centres on the field can be competition obstacles.
            size = self.resolution * GRID_SIZE
            if not (0 <= x < size and 0 <= y < size):
                continue
            for row in range(GRID_SIZE):
                for col in range(GRID_SIZE):
                    edge_x, edge_y = col * self.resolution, row * self.resolution
                    dx = max(edge_x - x, x - (edge_x + self.resolution), 0.0)
                    dy = max(edge_y - y, y - (edge_y + self.resolution), 0.0)
                    if math.hypot(dx, dy) <= radius:
                        touched.add((row, col))
        self.pending = {cell: self.pending.get(cell, 0) + 1
                        for cell in touched - STATIC_CELLS - self.detected}
        confirmed = {cell for cell, count in self.pending.items() if count >= self.confirm_frames}
        self.detected.update(confirmed)
        return bool(confirmed)

    def data(self):
        blocked = STATIC_CELLS | self.detected
        return [100 if (row, col) in blocked else -1
                for row in range(GRID_SIZE) for col in range(GRID_SIZE)]
