import math

from nav2_msgs.msg import Costmap
import numpy as np
import pytest

from tracer_navigation.refinement_control import (
    motion_is_clear, ProportionalRefinement, RefinementParameters,
)


def test_approach_uses_forward_projection_and_bearing_instead_of_final_yaw():
    control = ProportionalRefinement(RefinementParameters(max_linear_speed=1.0))
    linear, angular, _, final_error = control.command((0, 0, math.pi / 2), (0.1, 0.2, 0))
    assert linear == pytest.approx(0.3 * 0.2)
    assert angular == pytest.approx(0.3 * (math.atan2(0.2, 0.1) - math.pi / 2))
    assert final_error == pytest.approx(-math.pi / 2)


def test_first_xy_arrival_latches_rotation_and_wraps_the_yaw_error():
    control = ProportionalRefinement(RefinementParameters())
    target = (0, 0, -math.pi + 0.10)
    linear, angular, _, _ = control.command((0, 0, math.pi - 0.10), target)
    assert linear == 0
    assert angular == pytest.approx(0.10)
    assert control.position_reached
    # Odometry or localization may move the reported XY outside the threshold.
    assert control.command((0.03, 0, math.pi - 0.10), target)[:2] == pytest.approx((0, 0.10))
    assert control.command((0.03, 0, -math.pi + 0.095), target)[:2] == (0, 0)


def test_rotation_collision_checks_the_swept_footprint():
    grid = Costmap()
    grid.metadata.size_x = grid.metadata.size_y = 40
    grid.metadata.resolution = 0.1
    grid.metadata.origin.position.x = grid.metadata.origin.position.y = -2.0
    data = np.zeros((40, 40), dtype=np.uint8)
    data[22, 20] = 254
    grid.data = data.ravel().tolist()
    footprint = np.array([[-0.3, -0.15], [0.3, -0.15], [0.3, 0.15], [-0.3, 0.15]])
    assert motion_is_clear(grid, footprint, (0, 0, 0), 0, 0)
    assert not motion_is_clear(grid, footprint, (0, 0, 0), 0, math.pi / 2, horizon=1.0)
