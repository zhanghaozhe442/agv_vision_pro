#!/usr/bin/env python3
"""
像素→毫米坐标转换器

使用相机内参和已知物体尺寸将像素坐标转换为实际毫米坐标。

两种转换模式:
  1. 圆环微调 (2D): 已知最内圈直径(50mm) → 估计深度Z → 像素偏移转mm偏移
  2. 物料检测 (3D): 已知物料直径50mm → 估计深度Z → 像素坐标转mm坐标(x,y,z)

相机模型: 针孔模型 + 去畸变
  Z = f_avg * D_known / d_pixel
  X_mm = (u - cx) * Z / fx
  Y_mm = (v - cy) * Z / fy
"""

import numpy as np
import cv2
import math

from agv_vision.runtime_config import get_section


# 旧配置缺少 camera.intrinsics 时保留原标定。
INTRINSICS = {
    640: dict(fx=746.69, fy=748.16, cx=329.57, cy=249.59,
              dist=[-0.103, 0.165, 0.0, 0.0, 0.0]),
    # 2026-12-09 采集的 2.6 mm 镜头标定，320×240。
    320: dict(fx=219.8405, fy=221.0568, cx=166.0506, cy=124.8607,
              dist=[-0.012977, -0.008466, -0.000407, -0.003271, 0.0]),
    # 主摄像头 1920×1080 原始图像标定。
    1920: dict(fx=789.2011, fy=793.4714, cx=969.8270, cy=516.8512,
               dist=[-0.012266, -0.020335, 0.000004, -0.000702, 0.0]),
}


def _load_intrinsics():
    configured = get_section('camera')['intrinsics']
    if not isinstance(configured, dict):
        raise ValueError('camera.intrinsics 必须按相机宽度分组')
    for width, overrides in configured.items():
        if width not in INTRINSICS or not isinstance(overrides, dict):
            raise ValueError(f'无效的 camera.intrinsics 标定宽度或参数 {width}')
        calibration = {**INTRINSICS[width], **overrides}
        values = [calibration[key] for key in ('fx', 'fy', 'cx', 'cy')]
        dist = calibration['dist']
        if (not isinstance(dist, (tuple, list)) or len(dist) != 5
                or any(type(value) not in (int, float) or not math.isfinite(value)
                       for value in [*values, *dist])
                or values[0] <= 0 or values[1] <= 0):
            raise ValueError(f'camera.intrinsics.{width} 需要有效内参和五项畸变系数')
        INTRINSICS[width] = calibration


_load_intrinsics()


def calibration_pixel_scale(width):
    """Scale 640-mode pixel thresholds by magnification at the same distance."""
    if width != 1920:
        return width / 640.0
    native, base = INTRINSICS[width], INTRINSICS[640]
    return (native['fx'] + native['fy']) / (base['fx'] + base['fy'])


class CoordConverter:
    """像素→毫米坐标转换"""

    # 默认相机内参 (640×480 标定结果)
    DEFAULT_FX = 213.5205
    DEFAULT_FY = 213.2017
    DEFAULT_CX = 168.2384
    DEFAULT_CY = 130.5017

    # 默认畸变系数
    DEFAULT_DIST = [-0.103, 0.165, 0.0, 0.0, 0.0]

    # 已知物体尺寸
    RING_OUTER_DIAMETER_MM = 50.0      # 最内圈圆环直径 (mm), 内圈识别最稳定
    MATERIAL_DIAMETER_MM = 50.0        # 物料回转体直径

    def __init__(self, fx=None, fy=None, cx=None, cy=None,
                 dist_coeffs=None,
                 ring_diameter_mm=None, material_diameter_mm=None):
        """
        :param fx, fy: 焦距 (像素)
        :param cx, cy: 光心 (像素)
        :param dist_coeffs: 畸变系数 [k1, k2, p1, p2, k3]
        :param ring_diameter_mm: 圆环参考外径 (mm)
        :param material_diameter_mm: 物料直径 (mm)
        """
        self.fx = fx or self.DEFAULT_FX
        self.fy = fy or self.DEFAULT_FY
        self.cx = cx or self.DEFAULT_CX
        self.cy = cy or self.DEFAULT_CY

        self.dist_coeffs = np.array(
            dist_coeffs or self.DEFAULT_DIST, dtype=np.float64
        )

        self.ring_diameter_mm = (
            ring_diameter_mm if ring_diameter_mm is not None
            else self.RING_OUTER_DIAMETER_MM
        )
        self.material_diameter_mm = (
            material_diameter_mm if material_diameter_mm is not None
            else self.MATERIAL_DIAMETER_MM
        )

        # 相机内参矩阵
        self.K = np.array([
            [self.fx, 0, self.cx],
            [0, self.fy, self.cy],
            [0, 0, 1]
        ], dtype=np.float64)

        # 平均焦距 (用于深度估算)
        self.f_avg = (self.fx + self.fy) / 2.0

    def undistort_point(self, u, v):
        """
        去畸变: 将畸变图像上的像素点矫正到理想针孔模型坐标

        :param u: 畸变图像x坐标
        :param v: 畸变图像y坐标
        :return: (u_undist, v_undist) 去畸变后坐标
        """
        if not np.any(self.dist_coeffs):
            return float(u), float(v)

        pts = np.array([[[u, v]]], dtype=np.float64)
        undist = cv2.undistortPoints(pts, self.K, self.dist_coeffs, P=self.K)
        return float(undist[0, 0, 0]), float(undist[0, 0, 1])

    def project_target(self, x_mm, y_mm, z_mm, reference_px=None):
        """Return the original image pixel of a target at the measured depth."""
        if z_mm is None or not math.isfinite(z_mm) or z_mm <= 0:
            return None
        x, y = x_mm / z_mm, y_mm / z_mm
        if reference_px is not None:
            u, v = self.undistort_point(*reference_px)
            x += (u - self.cx) / self.fx
            y += (v - self.cy) / self.fy
        points, _ = cv2.projectPoints(
            np.array([[[x, y, 1.0]]], dtype=np.float64),
            np.zeros(3), np.zeros(3), self.K, self.dist_coeffs)
        u, v = points[0, 0]
        if math.isfinite(u) and math.isfinite(v):
            return round(u), round(v)
        return None

    def undistort_span(self, u1, v1, u2, v2):
        """
        去畸变线段长度: 将畸变图像上两个端点的像素距离矫正为理想针孔坐标下的距离

        :param u1, v1: 起点像素坐标
        :param u2, v2: 终点像素坐标
        :return: 去畸变后的像素距离
        """
        if not np.any(self.dist_coeffs):
            return math.hypot(u2 - u1, v2 - v1)

        pts = np.array([[[u1, v1]], [[u2, v2]]], dtype=np.float64)
        undist = cv2.undistortPoints(pts, self.K, self.dist_coeffs, P=self.K)
        du = float(undist[1, 0, 0] - undist[0, 0, 0])
        dv = float(undist[1, 0, 1] - undist[0, 0, 1])
        return math.hypot(du, dv)

    def estimate_depth(self, pixel_size, known_size_mm):
        """
        利用已知物体尺寸估算深度 (相机到物体的Z距离)

        公式: Z = f_avg * D_known / d_pixel

        :param pixel_size: 物体在图像中的尺寸 (像素, 直径或半径)
        :param known_size_mm: 物体实际尺寸 (mm, 与pixel_size对应)
        :return: 深度Z (mm)
        """
        if pixel_size < 1.0:
            return 0.0
        return self.f_avg * known_size_mm / pixel_size

    def pixel_offset_to_mm(self, offset_x_px, offset_y_px, z_mm):
        """
        将像素偏移转换为毫米偏移 (已知深度)

        公式:
          X_mm = offset_x_px * Z / fx
          Y_mm = offset_y_px * Z / fy

        :param offset_x_px: X像素偏移 (相对光心)
        :param offset_y_px: Y像素偏移 (相对光心)
        :param z_mm: 深度 (mm)
        :return: (x_mm, y_mm) 毫米偏移
        """
        if z_mm <= 0:
            return 0.0, 0.0
        x_mm = offset_x_px * z_mm / self.fx
        y_mm = offset_y_px * z_mm / self.fy
        return x_mm, y_mm

    def ring_offset_to_mm(self, offset_x_px, offset_y_px, ring_radius_px, *, reference_px=None):
        """
        圆环微调: 像素偏移 -> 毫米偏移

        利用最内圈圆环直径(50mm)估算深度, 再将偏移量转换为mm。
        最内圈识别最稳定, 用其像素直径反推Z。

        :param offset_x_px: X像素偏移 (质心相对准心)
        :param offset_y_px: Y像素偏移
        :param ring_radius_px: 最内圈圆环半径 (像素)
        :param reference_px: 原图上的准心坐标，默认使用标定光心
        :return: (x_mm, y_mm, z_mm) 毫米偏移 + 估算深度
        """
        ref_x, ref_y = reference_px if reference_px is not None else (self.cx, self.cy)
        px, py = ref_x + offset_x_px, ref_y + offset_y_px
        if ring_radius_px > 0:
            ring_diameter_px = self.undistort_span(
                px - ring_radius_px, py, px + ring_radius_px, py
            )
        else:
            ring_diameter_px = ring_radius_px * 2.0
        z_mm = self.estimate_depth(ring_diameter_px, self.ring_diameter_mm)

        # 去畸变偏移量
        cx_undist, cy_undist = self.undistort_point(ref_x, ref_y)
        px_undist, py_undist = self.undistort_point(px, py)
        dx_undist = px_undist - cx_undist
        dy_undist = py_undist - cy_undist

        x_mm, y_mm = self.pixel_offset_to_mm(dx_undist, dy_undist, z_mm)
        return x_mm, y_mm, z_mm

    def material_pixel_to_mm(self, pixel_cx, pixel_cy, pixel_diameter,
                             size_endpoints=None, *, reference_px=None):
        """
        物料检测: 像素坐标 -> 三维毫米坐标 (相机坐标系)

        利用已知物料直径(50mm)估算深度, 再计算X/Y。
        估算深度前先对尺寸端点做去畸变，避免边缘径向畸变影响直径测量。

        :param pixel_cx: 物料质心X (像素)
        :param pixel_cy: 物料质心Y (像素)
        :param pixel_diameter: 物料在图像中的等效直径 (像素)
        :param size_endpoints: 可选 ((u1, v1), (u2, v2)) 尺寸测量端点;
                               未提供时默认取质心左右对称端点
        :param reference_px: 原图零点像素，默认使用标定光心
        :return: (x_mm, y_mm, z_mm) 相机坐标系下的三维坐标(mm)
        """
        if size_endpoints is not None:
            (u1, v1), (u2, v2) = size_endpoints
            diameter_undist = self.undistort_span(u1, v1, u2, v2)
        elif pixel_diameter >= 1.0:
            half_d = pixel_diameter / 2.0
            diameter_undist = self.undistort_span(
                pixel_cx - half_d, pixel_cy, pixel_cx + half_d, pixel_cy
            )
        else:
            diameter_undist = pixel_diameter

        z_mm = self.estimate_depth(diameter_undist, self.material_diameter_mm)

        # 去畸变
        u_undist, v_undist = self.undistort_point(pixel_cx, pixel_cy)

        # 像素偏移 -> mm偏移
        ref_u, ref_v = (self.undistort_point(*reference_px) if reference_px is not None
                        else (self.cx, self.cy))
        offset_x_px = u_undist - ref_u
        offset_y_px = v_undist - ref_v
        x_mm, y_mm = self.pixel_offset_to_mm(offset_x_px, offset_y_px, z_mm)

        return x_mm, y_mm, z_mm

    def material_contour_to_mm(self, contour, center_x_px, center_y_px):
        """
        从轮廓估算物料三维坐标 (便捷接口)

        使用最小外接圆直径作为尺寸参考。

        :param contour: OpenCV轮廓 (numpy array)
        :param center_x_px: 准心X (像素)
        :param center_y_px: 准心Y (像素)
        :return: (x_mm, y_mm, z_mm) 或 None
        """
        if contour is None or len(contour) < 5:
            return None

        # 最小外接圆 -> 估算直径
        _, radius_px = cv2.minEnclosingCircle(contour)
        pixel_diameter = radius_px * 2.0

        # 质心
        M = cv2.moments(contour)
        if M['m00'] == 0:
            return None
        cx = M['m10'] / M['m00']
        cy = M['m01'] / M['m00']

        return self.material_pixel_to_mm(cx, cy, pixel_diameter)
