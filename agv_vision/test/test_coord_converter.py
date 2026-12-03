import math
import numpy as np
import cv2

from agv_vision.coord_converter import CoordConverter


def test_undistort_span_no_distortion():
    conv = CoordConverter(
        fx=200.0, fy=200.0, cx=160.0, cy=120.0,
        dist_coeffs=[0.0, 0.0, 0.0, 0.0, 0.0],
    )
    assert math.isclose(conv.undistort_span(10.0, 20.0, 40.0, 60.0), 50.0, rel_tol=1e-9)


def test_material_pixel_to_mm_recovers_off_center_3d_with_distortion():
    conv = CoordConverter(
        fx=195.1226, fy=195.0716, cx=160.2750, cy=130.7854,
        dist_coeffs=[-0.08, 0.13, 0.0, 0.0, 0.0],
        material_diameter_mm=50.0,
    )
    true_x, true_y, true_z = 180.0, -110.0, 350.0
    obj_pts = np.array([
        [[true_x, true_y, true_z]],
        [[true_x - 25.0, true_y, true_z]],
        [[true_x + 25.0, true_y, true_z]],
    ], dtype=np.float64)
    img_pts, _ = cv2.projectPoints(
        obj_pts, np.zeros(3), np.zeros(3), conv.K, conv.dist_coeffs
    )
    u_c, v_c = img_pts[0, 0]
    u_l, v_l = img_pts[1, 0]
    u_r, v_r = img_pts[2, 0]
    w_px = math.hypot(u_r - u_l, v_r - v_l)

    x_mm, y_mm, z_mm = conv.material_pixel_to_mm(
        u_c, v_c, w_px, size_endpoints=((u_l, v_l), (u_r, v_r))
    )
    assert math.isclose(x_mm, true_x, abs_tol=0.1)
    assert math.isclose(y_mm, true_y, abs_tol=0.1)
    assert math.isclose(z_mm, true_z, abs_tol=0.2)

    # Without explicit size_endpoints, default horizontal endpoints around (u_c, v_c)
    # should still be close to the true coordinates.
    x_def, y_def, z_def = conv.material_pixel_to_mm(u_c, v_c, w_px)
    assert math.isclose(x_def, true_x, abs_tol=1.0)
    assert math.isclose(y_def, true_y, abs_tol=1.0)
    assert math.isclose(z_def, true_z, abs_tol=1.5)


def test_ring_offset_to_mm_undistorts_radius():
    conv = CoordConverter(
        fx=195.1226, fy=195.0716, cx=160.2750, cy=130.7854,
        dist_coeffs=[-0.08, 0.13, 0.0, 0.0, 0.0],
        ring_diameter_mm=50.0,
    )
    true_x, true_y, true_z = 150.0, 90.0, 320.0
    obj_pts = np.array([
        [[true_x, true_y, true_z]],
        [[true_x - 25.0, true_y, true_z]],
        [[true_x + 25.0, true_y, true_z]],
    ], dtype=np.float64)
    img_pts, _ = cv2.projectPoints(
        obj_pts, np.zeros(3), np.zeros(3), conv.K, conv.dist_coeffs
    )
    u_c, v_c = img_pts[0, 0]
    u_l, v_l = img_pts[1, 0]
    u_r, v_r = img_pts[2, 0]
    ring_r_px = math.hypot(u_r - u_l, v_r - v_l) / 2.0

    x_mm, y_mm, z_mm = conv.ring_offset_to_mm(
        u_c - conv.cx, v_c - conv.cy, ring_r_px
    )
    assert math.isclose(x_mm, true_x, abs_tol=1.0)
    assert math.isclose(y_mm, true_y, abs_tol=1.0)
    assert math.isclose(z_mm, true_z, abs_tol=1.5)
