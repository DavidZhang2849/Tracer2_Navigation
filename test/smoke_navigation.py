#!/usr/bin/env python3
"""Nav2 action-to-velocity acceptance test with an isolated synthetic robot.

Always uses a private localhost ROS domain and starts nav2.launch.py only.
No Tracer CAN node or Livox driver is started.
"""

import argparse
import json
import math
import os
from pathlib import Path
import signal
import struct
import subprocess
import tempfile
import time

import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import TransformStamped, Twist
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from nav2_msgs.msg import BehaviorTreeLog
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, PointCloud2, PointField
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster


SERVERS = ['map_server', 'controller_server', 'smoother_server', 'planner_server',
           'behavior_server', 'bt_navigator', 'waypoint_follower', 'velocity_smoother']


def spin_until(node, predicate, seconds):
    until = time.monotonic() + seconds
    while time.monotonic() < until:
        rclpy.spin_once(node, timeout_sec=0.05)
        if predicate():
            return True
    return False


def stop_process(process):
    if process.poll() is None:
        os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(timeout=10)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait(timeout=5)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--voxel-decay', type=float, default=0.0)
    options = parser.parse_args()
    # Deliberately overrides inherited production ROS settings.
    os.environ['ROS_DOMAIN_ID'] = '173'
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    if os.environ.get('RMW_IMPLEMENTATION') == 'rmw_cyclonedds_cpp':
        os.environ['CYCLONEDDS_URI'] = (
            Path(get_package_share_directory('tracer_navigation')) /
            'config/cyclonedds.xml').as_uri()
    root = Path(tempfile.mkdtemp(prefix='tracer_nav2_smoke_'))
    os.environ['ROS_LOG_DIR'] = str(root / 'logs')
    pixels = bytearray([254] * 400 * 400)
    for i in range(400):
        for x, y in ((i, 0), (i, 399), (0, i), (399, i)):
            pixels[y * 400 + x] = 0
    (root / 'map.pgm').write_bytes(b'P5\n400 400\n255\n' + pixels)
    (root / 'map.yaml').write_text(
        'image: map.pgm\nresolution: 0.05\norigin: [-10.0, -10.0, 0.0]\n'
        'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
    print(f'Synthetic navigation test artifacts: {root}', flush=True)
    log = (root / 'navigation.log').open('w')
    process = subprocess.Popen([
        'ros2', 'launch', 'tracer_navigation', 'nav2.launch.py',
        f'map_yaml:={root / "map.yaml"}',
        f'local_voxel_decay:={options.voxel_decay:g}',
    ], stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    rclpy.init(args=[])
    node = rclpy.create_node('tracer_mock_base')
    odom_pub = node.create_publisher(Odometry, '/odom', 10)
    cloud_pub = node.create_publisher(PointCloud2, '/livox/lidar', qos_profile_sensor_data)
    imu_pub = node.create_publisher(Imu, '/livox/imu', qos_profile_sensor_data)
    broadcaster = TransformBroadcaster(node)
    static = StaticTransformBroadcaster(node)
    transforms = []
    for parent, child, translation in [('map', 'odom', (0.0, 0.0, 0.0)),
                                        ('base_link', 'livox_frame', (0.252, 0.0, 0.236))]:
        transform = TransformStamped()
        transform.header.stamp = node.get_clock().now().to_msg()
        transform.header.frame_id, transform.child_frame_id = parent, child
        transform.transform.translation.x, transform.transform.translation.y, \
            transform.transform.translation.z = translation
        transform.transform.rotation.w = 1.0
        transforms.append(transform)
    static.sendTransform(transforms)
    state = dict(x=0.0, y=0.0, yaw=0.0, v=0.0, w=0.0, commands=0,
                 last_command=0.0, last_tick=time.monotonic())
    smoothed_commands = []

    def on_velocity(msg):
        stamp = node.get_clock().now().nanoseconds / 1e9
        smoothed_commands.append((stamp, msg.linear.x, msg.angular.z))
        state.update(v=msg.linear.x, w=msg.angular.z, last_command=time.monotonic())
        state['commands'] += abs(msg.linear.x) + abs(msg.angular.z) > 0.001

    node.create_subscription(Twist, '/cmd_vel', on_velocity, 10)
    raw_commands = []

    def on_raw_velocity(msg):
        now = node.get_clock().now().nanoseconds / 1e9
        raw_commands.append((now, msg.linear.x, msg.angular.z))

    node.create_subscription(Twist, '/cmd_vel_nav', on_raw_velocity, 10)
    bt_events = []

    def on_tree_log(msg):
        bt_events.extend(msg.event_log)

    def event_times(name, status):
        return [event.timestamp.sec + event.timestamp.nanosec / 1e9 for event in bt_events
                if event.node_name == name and event.current_status == status]

    node.create_subscription(BehaviorTreeLog, '/behavior_tree_log', on_tree_log, 10)

    def tick():
        now = time.monotonic()
        dt, state['last_tick'] = min(now - state['last_tick'], 0.1), now
        if now - state['last_command'] > 0.5:
            state.update(v=0.0, w=0.0)
        state['x'] += state['v'] * math.cos(state['yaw']) * dt
        state['y'] += state['v'] * math.sin(state['yaw']) * dt
        state['yaw'] += state['w'] * dt
        stamp = node.get_clock().now().to_msg()
        odom = Odometry()
        odom.header.stamp, odom.header.frame_id = stamp, 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x, odom.pose.pose.position.y = state['x'], state['y']
        odom.pose.pose.orientation.z = math.sin(state['yaw'] / 2)
        odom.pose.pose.orientation.w = math.cos(state['yaw'] / 2)
        odom.twist.twist.linear.x, odom.twist.twist.angular.z = state['v'], state['w']
        odom_pub.publish(odom)
        tf = TransformStamped()
        tf.header, tf.child_frame_id = odom.header, odom.child_frame_id
        tf.transform.translation.x, tf.transform.translation.y = state['x'], state['y']
        tf.transform.rotation = odom.pose.pose.orientation
        broadcaster.sendTransform(tf)
        cloud = PointCloud2()
        cloud.header.stamp, cloud.header.frame_id = stamp, 'livox_frame'
        cloud.height, cloud.width = 1, 36
        cloud.fields = [PointField(name=name, offset=i * 4, datatype=PointField.FLOAT32, count=1)
                        for i, name in enumerate(('x', 'y', 'z', 'intensity'))]
        cloud.point_step, cloud.row_step, cloud.is_dense = 16, 16 * 36, True
        cloud.data = b''.join(struct.pack('<ffff', 8 * math.cos(i * math.pi / 18),
                                         8 * math.sin(i * math.pi / 18), 0.3, 20.0)
                              for i in range(36))
        cloud_pub.publish(cloud)
        imu = Imu()
        imu.header = cloud.header
        imu.linear_acceleration.z = 9.81
        imu.orientation_covariance[0] = -1.0
        imu_pub.publish(imu)

    timer = node.create_timer(0.05, tick)
    try:
        clients = {name: node.create_client(GetState, f'/{name}/get_state') for name in SERVERS}
        pending, active = {}, set()

        def all_active():
            if process.poll() is not None:
                raise RuntimeError(f'Nav2 launch exited with {process.returncode}; see {root}')
            for name, client in clients.items():
                if name not in pending and client.service_is_ready():
                    pending[name] = client.call_async(GetState.Request())
                elif name in pending and pending[name].done():
                    if pending[name].result().current_state.label == 'active':
                        active.add(name)
                    else:
                        pending.pop(name)
            return len(active) == len(SERVERS)

        assert spin_until(node, all_active, 45), f'Inactive servers: {set(SERVERS) - active}'
        print('All eight lifecycle servers active', flush=True)
        costmap_nodes = {i.node_name for i in
                         node.get_subscriptions_info_by_topic('/navigation/obstacle_cloud')}
        assert 'global_costmap' in costmap_nodes, costmap_nodes
        if options.voxel_decay:
            local_nodes = {i.node_name for i in node.get_subscriptions_info_by_topic(
                '/navigation/local_obstacle_cloud')}
            assert 'local_costmap' in local_nodes, local_nodes
        else:
            assert 'local_costmap' in costmap_nodes, costmap_nodes
        planner = ActionClient(node, ComputePathToPose, '/compute_path_to_pose')
        assert planner.wait_for_server(timeout_sec=5)
        goal = ComputePathToPose.Goal()
        goal.goal.header.frame_id = 'map'
        goal.goal.pose.position.x = 1.5
        goal.goal.pose.orientation.w = 1.0
        future = planner.send_goal_async(goal)
        assert spin_until(node, future.done, 10)
        handle = future.result()
        assert handle.accepted
        result = handle.get_result_async()
        assert spin_until(node, result.done, 15)
        assert result.result().status == 4
        path_size = len(result.result().result.path.poses)
        assert path_size > 2
        print(f'ComputePathToPose succeeded: {path_size} path poses', flush=True)
        navigator = ActionClient(node, NavigateToPose, '/navigate_to_pose')
        assert navigator.wait_for_server(timeout_sec=5)
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.pose.position.x = 2.0
        goal.pose.pose.orientation.w = 1.0
        future = navigator.send_goal_async(goal)
        assert spin_until(node, future.done, 10)
        handle = future.result()
        assert handle.accepted
        assert spin_until(node, lambda: event_times('WaitBeforePlanning', 'RUNNING'), 2)
        result = handle.get_result_async()
        cancel = handle.cancel_goal_async()
        assert spin_until(node, lambda: cancel.done() and result.done(), 5)
        assert result.result().status == 5
        assert not spin_until(node, lambda: event_times('ClearLocalCostmapBeforePlanning', 'SUCCESS'),
                              3.2), 'Canceled goal cleared the local costmap'
        assert not event_times('ComputePathToPose', 'RUNNING') and state['commands'] == 0
        bt_events.clear()

        future = navigator.send_goal_async(goal)
        assert spin_until(node, future.done, 10) and future.result().accepted
        first_result = future.result().get_result_async()
        assert spin_until(node, lambda: event_times('WaitBeforePlanning', 'RUNNING'), 2)
        assert not spin_until(node, lambda: event_times('ClearLocalCostmapBeforePlanning', 'SUCCESS'),
                              1), 'Local costmap cleared before the delay'
        goal.pose.pose.position.x = 1.5
        target_yaw = 0.60
        goal.pose.pose.orientation.z = math.sin(target_yaw / 2)
        goal.pose.pose.orientation.w = math.cos(target_yaw / 2)
        future = navigator.send_goal_async(goal)
        assert spin_until(node, future.done, 10) and future.result().accepted
        assert spin_until(node, lambda: len(event_times('WaitBeforePlanning', 'RUNNING')) == 2, 2)
        assert spin_until(node, first_result.done, 2)
        assert first_result.result().status == 6
        assert not event_times('ClearLocalCostmapBeforePlanning', 'SUCCESS')
        assert not event_times('ComputePathToPose', 'RUNNING') and state['commands'] == 0
        handle = future.result()
        result = handle.get_result_async()
        assert spin_until(node, lambda: event_times('ComputePathToPose', 'RUNNING'), 10)
        _, latest_wait = event_times('WaitBeforePlanning', 'RUNNING')
        clear_complete, = event_times('ClearLocalCostmapBeforePlanning', 'SUCCESS')
        planning_start = event_times('ComputePathToPose', 'RUNNING')[0]
        assert clear_complete - latest_wait >= 2.99
        assert planning_start >= clear_complete
        print(f'Preempting goal waited {clear_complete - latest_wait:.3f}s and '
              'cleared once before planning', flush=True)
        assert spin_until(node, result.done, 75), f'Navigation timed out: {state}'
        assert result.result().status == 4, f'Goal failed: {state}'
        assert len(event_times('ClearLocalCostmapBeforePlanning', 'SUCCESS')) == 1
        refine_start, = event_times('RefineGoalPose', 'RUNNING')
        assert event_times('FollowPath', 'SUCCESS')[-1] <= refine_start
        assert event_times('RefineGoalPose', 'SUCCESS')
        refine_commands = [(t, v, w) for t, v, w in raw_commands if t >= refine_start]
        last_translation = max(t for t, v, _ in refine_commands if abs(v) > 0.001)
        rotation_start = next(t for t, v, w in refine_commands
                              if t > last_translation and v == 0 and abs(w) > 0.01)
        rotation_commands = [(v, w) for t, v, w in smoothed_commands if t >= rotation_start]
        assert any(abs(w) > 0.01 for _, w in rotation_commands)
        assert all(v == 0 for v, _ in rotation_commands), rotation_commands
        final_position = [state['x'], state['y']]
        position_error = math.hypot(state['x'] - 1.5, state['y'])
        yaw_error = abs(math.remainder(state['yaw'] - target_yaw, math.tau))
        assert position_error <= 0.015 and yaw_error <= 0.023, state
        print(f'Fine position and in-place yaw reached: {position_error:.4f} m, '
              f'{yaw_error:.4f} rad', flush=True)

        def start_turn(offset):
            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id = 'map'
            goal.pose.pose.position.x, goal.pose.pose.position.y = state['x'], state['y']
            goal.pose.pose.orientation.z = math.sin((state['yaw'] + offset) / 2)
            goal.pose.pose.orientation.w = math.cos((state['yaw'] + offset) / 2)
            pending = navigator.send_goal_async(goal)
            assert spin_until(node, pending.done, 5) and pending.result().accepted
            return pending.result()

        def refinement_is_turning():
            starts = event_times('RefineGoalPose', 'RUNNING')
            return starts and any(t >= starts[-1] and v == 0 and abs(w) > 0.01
                                  for t, v, w in raw_commands)

        bt_events.clear()
        turning = start_turn(0.18)
        first_result = turning.get_result_async()
        assert spin_until(node, refinement_is_turning, 12), state
        bt_events.clear()
        replacement = start_turn(-0.18)
        assert spin_until(node, first_result.done, 5)
        assert first_result.result().status == 6
        replacement_result = replacement.get_result_async()
        assert spin_until(node, refinement_is_turning, 12), state
        cancel = replacement.cancel_goal_async()
        assert spin_until(node, lambda: cancel.done() and replacement_result.done(), 5)
        assert replacement_result.result().status == 5
        assert spin_until(node, lambda: abs(state['v']) + abs(state['w']) < 1e-6, 3), state
        stop = len(raw_commands)
        assert not spin_until(node, lambda: any(v or w for _, v, w in raw_commands[stop:]), 0.5)
        print('A goal replaced during refinement stopped, and the replacement canceled cleanly',
              flush=True)

        report = {'test': 'synthetic navigation, no CAN hardware', 'active_servers': sorted(active),
                  'path_poses': path_size, 'nonzero_commands': state['commands'],
                  'final_position': final_position, 'position_error_m': position_error,
                  'yaw_error_rad': yaw_error}
        (root / 'result.json').write_text(json.dumps(report, indent=2))
        print(json.dumps(report), flush=True)
    finally:
        stop_process(process)
        log.close()
        node.destroy_timer(timer)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
