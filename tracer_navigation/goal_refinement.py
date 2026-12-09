"""Share low-speed control between goal refinement and marked doorway tracking."""

from dataclasses import dataclass, field, fields
import math
import time

from action_msgs.msg import GoalStatus, GoalStatusArray
from geometry_msgs.msg import PolygonStamped, Twist
from nav2_msgs.action import FollowPath, NavigateToPose
from nav2_msgs.msg import Costmap
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.action.server import ServerGoalHandle
from rclpy.clock import Clock, ClockType
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_action_status_default
from rclpy.qos import qos_profile_sensor_data
from rclpy.task import Future
from rclpy.time import Time
from tf2_geometry_msgs import do_transform_pose
from tf2_ros import Buffer, TransformException, TransformListener

from .door_route import DoorLine, RoomMap
from .refinement_control import motion_is_clear, ProportionalRefinement, RefinementParameters
from .refinement_control import yaw_error


DOOR_POSITION_TOLERANCE = 0.04
DOOR_YAW_TOLERANCE = 0.12
DOOR_MAX_LATERAL_ERROR = 0.08
DOOR_LOOKAHEAD = 0.25


def planar_pose(position, orientation):
    x, y, z, w = orientation.x, orientation.y, orientation.z, orientation.w
    norm = math.hypot(x, y, z, w)
    if (not math.isfinite(norm) or norm < 1e-6 or
            not all(map(math.isfinite, (position.x, position.y, position.z)))):
        raise ValueError('invalid pose')
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return position.x, position.y, yaw


@dataclass
class RefinementGoal:
    handle: ServerGoalHandle
    positioning: bool = False
    door: DoorLine | None = None
    started: float = field(default_factory=time.monotonic)
    finished: Future = field(default_factory=Future)
    target: tuple[float, float, float] | None = None
    stopped_since: float | None = None
    waiting_for_stop: bool = True
    commanded_motion: bool = False
    parent_ended_at: float | None = None


class GoalRefinement(Node):
    def __init__(self):
        super().__init__('goal_refinement')

        def startup_parameter(name, default):
            return self.declare_parameter(name, default, ParameterDescriptor(read_only=True)).value

        defaults = RefinementParameters()
        self.parameters = RefinementParameters(**{
            entry.name: startup_parameter(entry.name, getattr(defaults, entry.name))
            for entry in fields(defaults)
        })
        self.controller = ProportionalRefinement(self.parameters)
        self.map_frame = startup_parameter('map_frame', 'map')
        self.base_frame = startup_parameter('base_frame', 'base_link')
        odom_topic = startup_parameter('odom_topic', '/odom')
        annotation = startup_parameter('annotation', '')
        map_yaml = startup_parameter('map_yaml', '')
        rooms = RoomMap.load(annotation, map_yaml) if annotation else None
        self.marked_door_lines = set()
        if rooms is not None:
            self.marked_door_lines = {
                DoorLine.from_points(door.points)
                for doors in rooms.outgoing.values() for door in doors
            }
        self.tf_buffer = Buffer(cache_time=Duration(seconds=600.0))
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.velocity = self.create_publisher(Twist, 'cmd_vel', 1)

        self.active = None
        self.navigation_active = False
        self.controller_active = False
        self.odometry = None
        self.costmap = None
        self.footprint = None
        self.base_footprint = None
        self.footprint_frame = None
        self.footprint_stamp = None
        self.create_subscription(GoalStatusArray, 'navigate_to_pose/_action/status',
                                 self.navigation_status, qos_profile_action_status_default)
        self.create_subscription(GoalStatusArray, 'follow_path/_action/status',
                                 self.controller_status, qos_profile_action_status_default)
        self.create_subscription(Odometry, odom_topic,
                                 lambda msg: setattr(self, 'odometry', msg), qos_profile_sensor_data)
        self.create_subscription(Costmap, 'local_costmap/costmap_raw',
                                 lambda msg: setattr(self, 'costmap', msg),
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(PolygonStamped, 'local_costmap/published_footprint',
                                 lambda msg: setattr(self, 'footprint', msg), qos_profile_sensor_data)
        self.action_server = ActionServer(
            self, NavigateToPose, '/tracer_navigation/refine_goal_pose', self.execute,
            goal_callback=self.accept_goal, handle_accepted_callback=self.start_goal,
            cancel_callback=lambda _: CancelResponse.ACCEPT)
        self.entry_server = ActionServer(
            self, NavigateToPose, '/tracer_navigation/position_door_entry', self.execute,
            goal_callback=self.accept_goal,
            handle_accepted_callback=lambda handle: self.start_goal(handle, positioning=True),
            cancel_callback=lambda _: CancelResponse.ACCEPT)
        self.door_server = ActionServer(
            self, FollowPath, '/tracer_navigation/follow_door', self.execute_door,
            goal_callback=self.accept_door, handle_accepted_callback=self.start_door,
            cancel_callback=lambda _: CancelResponse.ACCEPT)
        self.create_timer(1 / self.parameters.control_frequency, self.step,
                          clock=Clock(clock_type=ClockType.STEADY_TIME))

    def navigation_status(self, msg):
        self.navigation_active = any(
            entry.status == GoalStatus.STATUS_EXECUTING for entry in msg.status_list)

    def controller_status(self, msg):
        self.controller_active = any(entry.status in (
            GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING, GoalStatus.STATUS_CANCELING
        ) for entry in msg.status_list)

    def accept_goal(self, request):
        if self.active is not None or not self.navigation_active:
            self.get_logger().warning('Refinement requires an active Nav2 goal and an idle refiner')
            return GoalResponse.REJECT
        try:
            planar_pose(request.pose.pose.position, request.pose.pose.orientation)
            if not request.pose.header.frame_id:
                raise ValueError('pid_pose frame_id is empty')
        except ValueError as error:
            self.get_logger().error(f'Refinement rejected: {error}')
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def start_goal(self, handle, *, positioning=False):
        self.active = RefinementGoal(handle, positioning=positioning)
        handle.execute()

    def door_line(self, path):
        if path.header.frame_id != self.map_frame or any(
                pose.header.frame_id != self.map_frame for pose in path.poses):
            raise ValueError(f'door path must be in {self.map_frame}')
        return DoorLine.from_points([
            planar_pose(pose.pose.position, pose.pose.orientation)[:2] for pose in path.poses
        ])

    def accept_door(self, request):
        if self.active is not None or not self.navigation_active:
            return GoalResponse.REJECT
        try:
            self.door_line(request.path)
        except ValueError as error:
            self.get_logger().error(f'Door path rejected: {error}')
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def start_door(self, handle):
        self.active = RefinementGoal(handle, door=self.door_line(handle.request.path))
        handle.execute()

    async def execute(self, _handle):
        await self.active.finished
        self.active = None
        return NavigateToPose.Result()

    async def execute_door(self, _handle):
        await self.active.finished
        self.active = None
        return FollowPath.Result()

    def finish(self, goal, reason, success=False):
        self.velocity.publish(Twist())
        label = 'Door crossing' if goal.door is not None else 'Refinement'
        if goal.handle.is_cancel_requested:
            goal.handle.canceled()
            self.get_logger().info(f'{label} canceled: {reason}')
        elif success:
            goal.handle.succeed()
            self.get_logger().info(f'{label} succeeded: {reason}')
        else:
            goal.handle.abort()
            self.get_logger().error(f'{label} aborted: {reason}')
        goal.finished.set_result(None)

    def fresh(self, stamp, age):
        stamp = Time.from_msg(stamp)
        delta = (self.get_clock().now() - stamp).nanoseconds / 1e9
        return stamp.nanoseconds > 0 and -0.2 <= delta <= age

    def robot_pose(self, frame):
        transform = self.tf_buffer.lookup_transform(frame, self.base_frame, Time())
        if not self.fresh(transform.header.stamp, 0.75):
            raise ValueError(f'stale {frame} -> {self.base_frame} TF')
        return planar_pose(transform.transform.translation, transform.transform.rotation)

    def goal_in_map(self, pid_pose):
        pose = pid_pose.pose
        if pid_pose.header.frame_id != self.map_frame:
            transform = self.tf_buffer.lookup_transform(
                self.map_frame, pid_pose.header.frame_id, Time.from_msg(pid_pose.header.stamp))
            pose = do_transform_pose(pose, transform)
        return planar_pose(pose.position, pose.orientation)

    def footprint_in_base(self, frame):
        footprint = self.footprint
        if (footprint is None or footprint.header.frame_id != frame or
                not self.fresh(footprint.header.stamp, 0.75)):
            raise ValueError('local costmap footprint is missing or stale')
        stamp = footprint.header.stamp
        if frame != self.footprint_frame or stamp != self.footprint_stamp:
            try:
                transform = self.tf_buffer.lookup_transform(
                    frame, self.base_frame, Time.from_msg(stamp)).transform
            except TransformException:
                # The footprint and its stamped TF can arrive in either order.
                if frame == self.footprint_frame and self.fresh(self.footprint_stamp, 0.75):
                    return self.base_footprint
                raise
            x, y, yaw = planar_pose(transform.translation, transform.rotation)
            points = np.array([(p.x, p.y) for p in footprint.polygon.points])
            if len(points) < 3 or not np.isfinite(points).all():
                raise ValueError('invalid local costmap footprint')
            c, s = math.cos(yaw), math.sin(yaw)
            self.base_footprint = (points - [x, y]) @ np.array([[c, -s], [s, c]])
            self.footprint_frame = frame
            self.footprint_stamp = stamp
        return self.base_footprint

    def check_motion(self, command, measured):
        costmap = self.costmap
        if costmap is None or not self.fresh(costmap.header.stamp, 1.5):
            raise ValueError('local costmap is missing or stale')
        frame = costmap.header.frame_id
        pose = self.robot_pose(frame)
        footprint = self.footprint_in_base(frame)
        return (motion_is_clear(costmap, footprint, pose, *command) and
                motion_is_clear(costmap, footprint, pose, *measured))

    def stopped(self, goal, now):
        twist = self.odometry.twist.twist
        if math.hypot(twist.linear.x, twist.linear.y) > 0.005 or abs(twist.angular.z) > 0.01:
            goal.stopped_since = None
            return False
        if goal.stopped_since is None:
            goal.stopped_since = now
        # Allow the velocity smoother and the measured chassis velocity to settle.
        return now - goal.stopped_since >= 0.2

    def step(self):
        goal = self.active
        if goal is None or goal.finished.done():
            return
        now = time.monotonic()
        elapsed = now - goal.started
        if goal.handle.is_cancel_requested:
            self.finish(goal, 'navigation goal is no longer active')
            return
        if not self.navigation_active or goal.parent_ended_at is not None:
            if goal.door is not None:
                # The parent status can arrive before the forwarded cancellation.
                # Stop now and keep the goal available to acknowledge cancellation.
                self.velocity.publish(Twist())
                if goal.parent_ended_at is None:
                    goal.parent_ended_at = now
                if now - goal.parent_ended_at < 0.5:
                    return
            self.finish(goal, 'navigation goal is no longer active')
            return
        if elapsed >= self.parameters.timeout:
            self.finish(goal, 'time limit exceeded')
            return
        if self.controller_active:
            # FollowPath normally reports its terminal status before the refinement goal
            # arrives. Allow DDS to deliver those events in either order.
            if goal.commanded_motion or elapsed >= 2.0:
                self.finish(goal, 'FollowPath still owns velocity control')
            return

        try:
            self.control(goal, now)
        except (TransformException, ValueError) as error:
            goal.stopped_since = None
            if goal.commanded_motion or elapsed >= 2.0:
                self.finish(goal, str(error))
            else:
                self.velocity.publish(Twist())

    def control(self, goal, now):
        pose = self.robot_pose(self.map_frame)
        if self.odometry is None or not self.fresh(self.odometry.header.stamp, 0.75):
            raise ValueError('wheel odometry is missing or stale')
        twist = self.odometry.twist.twist
        measured = twist.linear.x, twist.angular.z
        if not all(map(math.isfinite, (*measured, twist.linear.y))):
            raise ValueError('invalid wheel odometry velocity')
        if goal.door is not None:
            self.follow_door(goal, pose, measured, now)
            return
        if goal.target is None:
            self.velocity.publish(Twist())
            if not self.stopped(goal, now):
                return
            target = self.goal_in_map(goal.handle.request.pose)
            if goal.positioning:
                self.get_logger().info(f'Positioning at door entry ({target[0]:.3f}, '
                                       f'{target[1]:.3f}) in {self.map_frame}')
            else:
                # Keep Nav2's settled XY and take the requested goal's heading.
                target = (*pose[:2], target[2])
                self.get_logger().info(
                    f'Refinement starting for pid_pose ({target[0]:.3f}, {target[1]:.3f}, '
                    f'yaw {target[2]:.3f}) in {self.map_frame}')
            goal.target = target

        distance = math.dist(pose[:2], goal.target[:2])
        if distance > self.parameters.max_position_error:
            self.finish(goal, f'target is {distance:.3f} m away, outside the control range')
            return
        if goal.positioning:
            tolerance = min(self.parameters.position_tolerance, DOOR_POSITION_TOLERANCE)
            if distance > tolerance:
                self.command_motion(goal, *self.controller.approach_command(pose, goal.target),
                                    measured)
                return
            reason = f'stopped at the marked door entry with XY error {distance:.3f} m'
        else:
            heading_error = yaw_error(goal.target[2], pose[2])
            if abs(heading_error) > self.parameters.yaw_tolerance:
                self.command_motion(goal, *self.controller.rotation_command(heading_error), measured)
                return
            reason = f'final XY error {distance:.3f} m, yaw error {heading_error:.3f} rad'
        if self.stopped(goal, now):
            self.finish(goal, reason, success=True)
        else:
            self.velocity.publish(Twist())

    def follow_door(self, goal, pose, measured, now):
        line = goal.door
        along, lateral = line.project(pose[:2])
        heading_error = yaw_error(line.yaw, pose[2])
        if goal.waiting_for_stop:
            entry_distance = math.dist(pose[:2], line.start)
            if (entry_distance > DOOR_POSITION_TOLERANCE or
                    abs(heading_error) > DOOR_YAW_TOLERANCE):
                self.finish(goal, 'robot is not aligned at the marked door entry '
                            f'(XY error {entry_distance:.3f} m, yaw error {heading_error:.3f} rad)')
                return
            self.velocity.publish(Twist())
            if not self.stopped(goal, now):
                return
            goal.waiting_for_stop = False
            goal.stopped_since = None

        distance = math.dist(pose[:2], line.point(line.length))
        if (abs(lateral) > DOOR_MAX_LATERAL_ERROR or abs(heading_error) > 0.5 or
                (along > line.length and distance > DOOR_POSITION_TOLERANCE)):
            self.finish(goal, 'robot left the marked door trajectory')
            return
        linear = 0.0
        if distance <= DOOR_POSITION_TOLERANCE:
            if abs(heading_error) <= DOOR_YAW_TOLERANCE:
                self.velocity.publish(Twist())
                if self.stopped(goal, now):
                    self.finish(goal, 'stopped at the marked door exit', success=True)
                return
            angular = self.parameters.final_yaw_kp * heading_error
        else:
            lookahead = line.point(min(line.length, max(0.0, along) + DOOR_LOOKAHEAD))
            dx, dy = lookahead[0] - pose[0], lookahead[1] - pose[1]
            alpha = yaw_error(math.atan2(dy, dx), pose[2])
            if abs(alpha) > math.pi / 3:
                self.finish(goal, 'lookahead falls outside the forward tracking angle')
                return
            linear = min(self.parameters.max_linear_speed, 0.10, max(0.02, distance * 0.5))
            angular = 2.0 * linear * math.sin(alpha) / max(0.05, math.hypot(dx, dy))
        limit = self.parameters.max_angular_speed
        crossing = (linear > 0.0 and -DOOR_POSITION_TOLERANCE <= along < line.length and
                    line in self.marked_door_lines)
        self.command_motion(goal, linear, max(-limit, min(limit, angular)), measured,
                            check_costmap=not crossing)

    def command_motion(self, goal, linear, angular, measured, *, check_costmap=True):
        goal.stopped_since = None
        if check_costmap and not self.check_motion((linear, angular), measured):
            self.finish(goal, 'local costmap blocks the swept footprint')
            return
        command = Twist()
        command.linear.x = linear
        command.angular.z = angular
        self.velocity.publish(command)
        goal.commanded_motion = True


def main(args=None):
    rclpy.init(args=args)
    node = GoalRefinement()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node.active is not None and rclpy.ok():
            node.velocity.publish(Twist())
        node.door_server.destroy()
        node.entry_server.destroy()
        node.action_server.destroy()
        node.destroy_node()
        rclpy.try_shutdown()
