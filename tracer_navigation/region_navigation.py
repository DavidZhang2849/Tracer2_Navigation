"""Behavior-tree action that reaches the final goal's room via marked doors."""

from dataclasses import dataclass
import math
import time

from action_msgs.msg import GoalStatus, GoalStatusArray
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose, FollowPath, NavigateToPose
from nav_msgs.msg import Path
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_action_status_default
from rclpy.task import Future
from rclpy.time import Time
from tf2_geometry_msgs import do_transform_pose
from tf2_ros import Buffer, TransformException, TransformListener

from .door_route import RoomMap
from .goal_refinement import DOOR_POSITION_TOLERANCE, DOOR_YAW_TOLERANCE, planar_pose
from .refinement_control import yaw_error


DOOR_ENTRY_ALIGNMENT_ATTEMPTS = 3


class RouteInterrupted(Exception):
    pass


@dataclass
class ChildGoal:
    response: Future
    result: Future | None = None
    cancel_sent: bool = False

    def poll_cancel(self):
        if not self.response.done():
            return False
        accepted = self.response.result()
        if not accepted.accepted:
            return True
        if self.result is None:
            self.result = accepted.get_result_async()
        if self.result.done():
            return True
        if not self.cancel_sent:
            accepted.cancel_goal_async()
            self.cancel_sent = True
        return False


class RegionNavigation(Node):
    def __init__(self):
        super().__init__('region_navigation')
        annotation = self.declare_parameter('annotation', '').value
        map_yaml = self.declare_parameter('map_yaml', '').value
        self.map_frame = self.declare_parameter('map_frame', 'map').value
        self.base_frame = self.declare_parameter('base_frame', 'base_link').value
        self.rooms = RoomMap.load(annotation, map_yaml) if annotation else None

        self.active = False
        self.parent_active = False
        self.child = None
        self.draining = False
        self.next_tick = Future()
        if self.rooms is not None:
            self.buffer = Buffer()
            self.listener = TransformListener(self.buffer, self)
            self.compute = ActionClient(self, ComputePathToPose, 'compute_path_to_pose')
            self.follow = ActionClient(self, FollowPath, 'follow_path')
            self.position = ActionClient(self, NavigateToPose, '/tracer_navigation/position_door_entry')
            self.align = ActionClient(self, NavigateToPose, '/tracer_navigation/refine_goal_pose')
            self.cross = ActionClient(self, FollowPath, '/tracer_navigation/follow_door')
            self.create_subscription(GoalStatusArray, 'navigate_to_pose/_action/status',
                                     self.navigation_status, qos_profile_action_status_default)
            self.create_timer(0.05, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.server = ActionServer(
            self, NavigateToPose, '/tracer_navigation/prepare_region_route', self.execute,
            goal_callback=self.accept, handle_accepted_callback=self.start,
            cancel_callback=lambda _: CancelResponse.ACCEPT)

    def navigation_status(self, msg):
        self.parent_active = any(
            item.status == GoalStatus.STATUS_EXECUTING for item in msg.status_list)

    def accept(self, request):
        if self.active or self.child is not None:
            self.get_logger().warning('Previous doorway route has not released its child action')
            return GoalResponse.REJECT
        if self.rooms is not None and not request.pose.header.frame_id:
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def start(self, handle):
        self.active = True
        handle.execute()

    def tick(self):
        if self.draining and self.child.poll_cancel():
            self.child = None
            self.draining = False
        tick, self.next_tick = self.next_tick, Future()
        tick.set_result(None)

    async def wait(self, handle, check, timeout, description, *, require_parent=True):
        deadline = time.monotonic() + timeout
        while True:
            if handle.is_cancel_requested or (require_parent and not self.parent_active):
                raise RouteInterrupted('parent navigation ended')
            if check():
                return
            if time.monotonic() >= deadline:
                raise ValueError(f'timed out waiting for {description}')
            await self.next_tick

    async def run_child(self, handle, client, goal, timeout, description):
        await self.wait(handle, client.server_is_ready, 3.0, f'{description} action server')
        child = self.child = ChildGoal(client.send_goal_async(goal))
        await self.wait(handle, child.response.done, 3.0, f'{description} goal acceptance')
        accepted = child.response.result()
        if not accepted.accepted:
            self.child = None
            raise ValueError(f'{description} goal rejected')
        child.result = accepted.get_result_async()
        await self.wait(handle, child.result.done, timeout, f'{description} result')
        response = child.result.result()
        self.child = None
        if response.status != GoalStatus.STATUS_SUCCEEDED:
            raise ValueError(f'{description} failed with action status {response.status}')
        return response.result

    def robot_pose(self):
        transform = self.buffer.lookup_transform(self.map_frame, self.base_frame, Time())
        age = (self.get_clock().now() - Time.from_msg(transform.header.stamp)).nanoseconds / 1e9
        if not -0.2 <= age <= 0.75:
            raise ValueError('map-to-base TF is stale')
        return planar_pose(transform.transform.translation, transform.transform.rotation)

    def goal_xy(self, stamped):
        pose = stamped.pose
        if stamped.header.frame_id != self.map_frame:
            transform = self.buffer.lookup_transform(
                self.map_frame, stamped.header.frame_id, Time.from_msg(stamped.header.stamp))
            pose = do_transform_pose(pose, transform)
        return planar_pose(pose.position, pose.orientation)[:2]

    def stamped_pose(self, point, yaw):
        stamped = PoseStamped()
        stamped.header.frame_id = self.map_frame
        stamped.header.stamp = self.get_clock().now().to_msg()
        stamped.pose.position.x, stamped.pose.position.y = point
        stamped.pose.orientation.z = math.sin(yaw / 2)
        stamped.pose.orientation.w = math.cos(yaw / 2)
        return stamped

    async def cross_door(self, handle, pose, door):
        self.get_logger().info(f'Approaching {door.name} from room {door.source}')
        entry = self.stamped_pose(door.points[0], door.yaw)
        if math.dist(pose[:2], door.points[0]) > 0.05:
            plan = (await self.run_child(handle, self.compute, ComputePathToPose.Goal(
                goal=entry, planner_id='GridBased'), 20.0, 'door approach planning')).path
            if not plan.poses or plan.header.frame_id != self.map_frame:
                raise ValueError('invalid door approach path')
            positions = [(p.pose.position.x, p.pose.position.y) for p in plan.poses]
            if math.dist(positions[-1], door.points[0]) > 0.25:
                raise ValueError('planner did not reach the door entry')
            self.rooms.check_approach(door.source, [pose[:2], *positions, door.points[0]])
            await self.run_child(handle, self.follow, FollowPath.Goal(
                path=plan, controller_id='FollowPath'), 120.0, 'door approach tracking')

        pose = self.robot_pose()
        for attempt in range(1, DOOR_ENTRY_ALIGNMENT_ATTEMPTS + 1):
            self.rooms.check_approach(door.source, [pose[:2], door.points[0]])
            await self.run_child(handle, self.position, NavigateToPose.Goal(pose=entry),
                                 65.0, 'door entry positioning')
            pose = self.robot_pose()
            if math.dist(pose[:2], door.points[0]) <= DOOR_POSITION_TOLERANCE:
                self.rooms.check_approach(door.source, [pose[:2], door.points[0]])
                await self.run_child(handle, self.align, NavigateToPose.Goal(pose=entry),
                                     65.0, 'door entry yaw refinement')
                pose = self.robot_pose()
            distance = math.dist(pose[:2], door.points[0])
            heading_error = yaw_error(door.yaw, pose[2])
            if distance <= DOOR_POSITION_TOLERANCE and abs(heading_error) <= DOOR_YAW_TOLERANCE:
                break
            error = (f'{door.name}: door entry XY error {distance:.3f} m, '
                     f'yaw error {heading_error:.3f} rad')
            if attempt == DOOR_ENTRY_ALIGNMENT_ATTEMPTS:
                raise ValueError(f'{error} after {attempt} alignment attempts')
            self.get_logger().warning(f'{error}; retrying entry alignment')

        self.get_logger().info(f'Following marked trajectory {door.name}')
        path = Path(header=entry.header, poses=[
            self.stamped_pose(point, door.yaw) for point in door.points
        ])
        await self.run_child(handle, self.cross, FollowPath.Goal(path=path),
                             65.0, 'door crossing')

    async def route(self, handle):
        await self.wait(handle, lambda: self.parent_active, 2.0, 'active NavigateToPose',
                        require_parent=False)
        # Give the new TF listener a bounded period to receive its first transform.
        await self.wait(handle, lambda: self.buffer.can_transform(
            self.map_frame, self.base_frame, Time()), 2.0, 'map-to-base TF')
        target = self.rooms.room_at(self.goal_xy(handle.request.pose))
        pose = self.robot_pose()
        room = self.rooms.room_at(pose[:2])
        visited = {room}
        while room != target:
            door = self.rooms.next_door(room, target)
            await self.cross_door(handle, pose, door)
            pose = self.robot_pose()
            room = self.rooms.room_at(pose[:2])
            if room != door.destination or room in visited:
                raise ValueError(f'{door.name}: expected exit in {door.destination}, got {room}')
            visited.add(room)
            self.get_logger().info(f'Confirmed door exit in room {room}, target room {target}')

    async def execute(self, handle):
        try:
            if self.rooms is not None:
                await self.route(handle)
        except (RouteInterrupted, TransformException, ValueError) as error:
            self.get_logger().warning(f'Region route ended: {error}')
            if self.child is not None:
                self.draining = True
                deadline = time.monotonic() + 1.5
                while self.child is not None and time.monotonic() < deadline:
                    await self.next_tick
            if handle.is_cancel_requested:
                handle.canceled()
            else:
                handle.abort()
        else:
            if handle.is_cancel_requested:
                handle.canceled()
            else:
                handle.succeed()
        finally:
            self.active = False
        return NavigateToPose.Result()


def main(args=None):
    rclpy.init(args=args)
    node = RegionNavigation()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.server.destroy()
        node.destroy_node()
        rclpy.try_shutdown()
