import math
from functools import partial
from types import SimpleNamespace
from unittest.mock import Mock

from nav2_msgs.msg import Costmap
from nav_msgs.msg import Odometry
import numpy as np
import pytest

from tracer_navigation.door_route import DoorLine
from tracer_navigation.goal_refinement import GoalRefinement, RefinementGoal
from tracer_navigation.refinement_control import (
    motion_is_clear, ProportionalRefinement, RefinementParameters, yaw_error,
)


def test_approach_uses_forward_projection_and_bearing_instead_of_final_yaw():
    control = ProportionalRefinement(RefinementParameters(max_linear_speed=1.0))
    linear, angular = control.approach_command((0, 0, math.pi / 2), (0.1, 0.2, 0))
    assert linear == pytest.approx(0.3 * 0.2)
    assert angular == pytest.approx(0.3 * (math.atan2(0.2, 0.1) - math.pi / 2))


def test_rotation_uses_the_shortest_angle_and_has_no_linear_command():
    control = ProportionalRefinement(RefinementParameters())
    linear, angular = control.rotation_command(yaw_error(-math.pi + 0.10, math.pi - 0.10))
    assert linear == 0
    assert angular == pytest.approx(0.10)


def test_terminal_refinement_uses_settled_nav2_xy_and_commands_only_yaw():
    parameters = RefinementParameters()
    handle = SimpleNamespace(request=SimpleNamespace(pose=object()))
    goal = RefinementGoal(handle)
    node = SimpleNamespace(
        parameters=parameters, map_frame='map', odometry=Odometry(), fresh=Mock(return_value=True),
        controller=ProportionalRefinement(parameters),
        robot_pose=Mock(side_effect=[(1.2, 0.0, 0.0), (1.3, 0.0, 0.0),
                                     (1.3, 0.0, 0.0), (1.4, 0.0, 0.1)]),
        goal_in_map=Mock(return_value=(1.5, 0.2, 0.6)), get_logger=Mock(), velocity=Mock(),
        check_motion=Mock(return_value=True),
    )
    node.stopped = partial(GoalRefinement.stopped, node)
    node.command_motion = partial(GoalRefinement.command_motion, node)

    node.odometry.twist.twist.linear.x = 0.05
    GoalRefinement.control(node, goal, 1.0)
    node.odometry.twist.twist.linear.x = 0.0
    GoalRefinement.control(node, goal, 1.1)
    assert goal.target is None
    node.check_motion.assert_not_called()
    GoalRefinement.control(node, goal, 1.35)
    GoalRefinement.control(node, goal, 1.4)

    assert goal.target == (1.3, 0.0, 0.6)
    commands = [call.args[0] for call in node.velocity.publish.call_args_list]
    assert all(command.linear.x == 0.0 for command in commands)
    assert commands[-1].angular.z == pytest.approx(0.25)


def test_door_positioning_stops_at_xy_even_with_a_large_heading_error():
    parameters = RefinementParameters()
    goal = RefinementGoal(object(), positioning=True, target=(0.0, 0.0, math.pi))
    node = SimpleNamespace(
        parameters=parameters, map_frame='map', odometry=Odometry(), fresh=Mock(return_value=True),
        robot_pose=Mock(side_effect=[(-0.03, 0.0, 0.0), (-0.005, 0.0, 0.0),
                                     (-0.005, 0.0, 0.0), (-0.005, 0.0, 0.0)]),
        controller=ProportionalRefinement(parameters),
        check_motion=Mock(return_value=True), finish=Mock(), velocity=Mock(),
    )
    node.stopped = partial(GoalRefinement.stopped, node)
    node.command_motion = partial(GoalRefinement.command_motion, node)

    GoalRefinement.control(node, goal, 1.0)
    assert node.velocity.publish.call_args.args[0].linear.x > 0
    node.odometry.twist.twist.linear.x = 0.05
    GoalRefinement.control(node, goal, 1.1)
    node.odometry.twist.twist.linear.x = 0.0
    GoalRefinement.control(node, goal, 1.2)
    node.finish.assert_not_called()
    GoalRefinement.control(node, goal, 1.45)

    commands = [call.args[0] for call in node.velocity.publish.call_args_list]
    assert all(command.linear.x == command.angular.z == 0.0 for command in commands[1:])
    node.finish.assert_called_once_with(
        goal, 'stopped at the marked door entry with XY error 0.005 m', success=True)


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


@pytest.mark.parametrize(('marked', 'pose', 'publishes'), [
    (True, (0.5, 0, 0), True),
    (False, (0.5, 0, 0), False),
    (True, (1.0, 0, 0.15), False),
])
def test_only_marked_forward_door_tracking_ignores_a_blocked_costmap(marked, pose, publishes):
    line = DoorLine.from_points([(0.0, 0.0), (1.0, 0.0)])
    goal = SimpleNamespace(door=line, waiting_for_stop=False, stopped_since=None,
                           commanded_motion=False)
    node = SimpleNamespace(parameters=RefinementParameters(),
                           marked_door_lines={line} if marked else set(),
                           check_motion=Mock(return_value=False), finish=Mock(), velocity=Mock())
    node.command_motion = partial(GoalRefinement.command_motion, node)

    GoalRefinement.follow_door(node, goal, pose, (0.0, 0.0), 0.0)

    if publishes:
        assert node.velocity.publish.call_args.args[0].linear.x > 0.0
        assert goal.commanded_motion
        node.check_motion.assert_not_called()
        node.finish.assert_not_called()
    else:
        node.check_motion.assert_called_once()
        node.velocity.publish.assert_not_called()
        node.finish.assert_called_once_with(goal, 'local costmap blocks the swept footprint')
