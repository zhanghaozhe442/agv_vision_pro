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


def test_ring_spacing_150mm_recovers_depth_and_xy_with_distortion_and_yaw():
    conv = CoordConverter(
        fx=789.2011, fy=793.4714, cx=969.8270, cy=516.8512,
        dist_coeffs=[-0.012266, -0.020335, 0.000004, -0.000702, 0.0],
        ring_diameter_mm=50.0, ring_spacing_mm=150.0,
    )
    true_z = 450.0
    yaw = math.radians(12.0)
    ring2 = (35.0, -20.0)
    world_rings = {
        1: (ring2[0] - 150.0 * math.cos(yaw), ring2[1] - 150.0 * math.sin(yaw)),
        2: ring2,
        3: (ring2[0] + 150.0 * math.cos(yaw), ring2[1] + 150.0 * math.sin(yaw)),
    }
    obj_pts = np.array(
        [[[world_rings[i][0], world_rings[i][1], true_z]] for i in (1, 2, 3)],
        dtype=np.float64,
    )
    img_pts, _ = cv2.projectPoints(
        obj_pts, np.zeros(3), np.zeros(3), conv.K, conv.dist_coeffs
    )
    px_by_id = {i: tuple(img_pts[idx, 0]) for idx, i in enumerate((1, 2, 3))}

    # 3 rings by ID
    z3 = conv.estimate_depth_from_ring_spacing(px_by_id)
    assert math.isclose(z3, true_z, abs_tol=0.1)

    # 2 adjacent rings (150mm) and 2 outer rings (300mm)
    for pair in ((1, 2), (2, 3), (1, 3)):
        z_pair = conv.estimate_depth_from_ring_spacing({k: px_by_id[k] for k in pair})
        assert math.isclose(z_pair, true_z, abs_tol=0.1)

    # Unlabeled 3 collinear rings when only 1 ID is confirmed
    z_unlabeled = conv.estimate_depth_from_ring_spacing(
        {2: px_by_id[2]}, ordered_centers=[px_by_id[1], px_by_id[2], px_by_id[3]]
    )
    assert math.isclose(z_unlabeled, true_z, abs_tol=0.1)

    # Using spacing z_mm ignores a corrupted min_radius and recovers exact ring XY
    x_mm, y_mm, z_mm = conv.ring_offset_to_mm(
        px_by_id[3][0] - conv.cx, px_by_id[3][1] - conv.cy, 999.0, z_mm=z3
    )
    assert math.isclose(x_mm, world_rings[3][0], abs_tol=0.1)
    assert math.isclose(y_mm, world_rings[3][1], abs_tol=0.1)
    assert math.isclose(z_mm, true_z, abs_tol=0.1)

    # Non-collinear / inconsistent 3 rings return None so caller falls back to 50mm inner circle
    bad = {1: px_by_id[1], 2: (px_by_id[2][0], px_by_id[2][1] + 250.0), 3: px_by_id[3]}
    assert conv.estimate_depth_from_ring_spacing(bad) is None


def test_ring_inner_radius_picks_target_ring_smallest_circle():
    result = {
        'min_radius': 15.0,
        'circles': [(100, 100, 15), (300, 100, 26), (300, 102, 52)],
    }
    assert CoordConverter.ring_inner_radius(result, 300, 100, 20.0) == 26.0
    assert CoordConverter.ring_inner_radius({'min_radius': 24.0}, 300, 100, 20.0) == 24.0
    assert CoordConverter.ring_inner_radius({}, 300, 100, 20.0) == 20.0
