import math

import pytest

from agv_vision.obstacle_mapping import CylinderRanger, ObstacleGrid, PlanarPose


def test_cylinder_range_recovers_lateral_offset_and_calibration_scale():
    distance = math.hypot(1.0, -.20)
    bearing = math.atan2(.20, 1.0)
    half_span = math.asin(.025 / distance)
    left = 160 + 240 * math.tan(bearing - half_span)
    right = 160 + 240 * math.tan(bearing + half_span)
    ranger = CylinderRanger((320, 240), (240, 240, 160, 120), [0.0] * 5,
                            PlanarPose(.12, .04, math.pi / 2), 0.0)

    assert ranger.locate((left, 106, right, 132), 320, 240) == pytest.approx((.32, 1.04))
    assert ranger.locate((left * 2, 212, right * 2, 264), 640, 480) == pytest.approx((.32, 1.04))
    assert ranger.locate((0, 106, right, 132), 320, 240) is None


def test_grid_confirms_only_repeated_footprints_and_remembers_confirmed_cells():
    grid = ObstacleGrid(2.4)
    assert [i for i, value in enumerate(grid.data()) if value == 100] == [6, 8, 16, 18]

    centres = [(0.96, 0.3), (2.15, 1.05)]
    assert not grid.observe(centres, .025)
    assert not grid.observe([], .025)
    assert not grid.observe(centres, .025)
    assert grid.observe(centres, .025)
    # The first cylinder overlaps two adjacent cells, the second lies inside one cell.
    assert grid.detected == {(0, 1), (0, 2), (2, 4)}
    assert not grid.observe([(-.01, .30), (2.41, 1.05)], .025)
    assert grid.detected == {(0, 1), (0, 2), (2, 4)}
