"""Observe a running Tracer localization and Nav2 stack without commanding motion."""

import argparse
from collections import Counter, deque
from dataclasses import dataclass
from functools import partial
import math
from pathlib import Path
import time

from ament_index_python.packages import get_package_share_directory
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from geometry_msgs.msg import PoseWithCovarianceStamped
from lifecycle_msgs.srv import GetState
from nav2_msgs.msg import Costmap, VoxelGrid
from nav_msgs.msg import OccupancyGrid, Odometry
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from tf2_ros import Buffer, TransformException, TransformListener

from .configuration import LOCAL_OBSTACLE_CLOUD, load_hardware, obstacle_filter_parameters


ALIGNMENT = '/alignment_status'
POSE = '/localization/pose_with_covariance'
PRIOR = '/initial_map'
LOCAL = '/local_costmap/costmap_raw'
GLOBAL = '/global_costmap/costmap_raw'
VOXEL = '/local_costmap/voxel_grid'
MARKED = '/local_costmap/voxel_marked_cloud'
SERVERS = ('map_server', 'planner_server', 'controller_server', 'bt_navigator',
           'velocity_smoother')


def stamp_ns(stamp):
    return stamp.sec * 10**9 + stamp.nanosec


def yaw(orientation):
    x, y, z, w = orientation.x, orientation.y, orientation.z, orientation.w
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def grid_cell(grid, x, y):
    """Read an XY cell in the grid's own frame, including a rotated map origin."""
    if isinstance(grid, OccupancyGrid):
        metadata = grid.info
        width, height = metadata.width, metadata.height
    else:
        metadata = grid.metadata
        width, height = metadata.size_x, metadata.size_y
    heading = yaw(metadata.origin.orientation)
    dx, dy = x - metadata.origin.position.x, y - metadata.origin.position.y
    column = math.floor((math.cos(heading) * dx + math.sin(heading) * dy) /
                        metadata.resolution)
    row = math.floor((-math.sin(heading) * dx + math.cos(heading) * dy) /
                     metadata.resolution)
    if not (0 <= column < width and 0 <= row < height):
        return 'OUTSIDE', None
    return f'cell=({column},{row})', grid.data[row * width + column]


@dataclass
class Stream:
    count: int = 0
    advances: int = 0
    stamp: int = 0
    message: object = None

    def record(self, msg):
        stamp = stamp_ns(msg.header.stamp)
        if self.count and stamp > self.stamp:
            self.advances += 1
        self.count += 1
        self.stamp = stamp
        self.message = msg


@dataclass
class Report:
    failed: bool = False

    def write(self, level, name, details):
        print(f'[{level}] {name}  {details}')
        self.failed |= level == 'FAIL'


def check_stream(report, topic, stream, frame, elapsed, now, max_age):
    if stream.message is None:
        report.write('FAIL', topic, '未收到消息，核对发布者、类型与 QoS')
        return
    msg = stream.message
    frame_ok = frame is None or msg.header.frame_id == frame
    age = (now - stream.stamp) / 1e9
    live = max_age is None or (
        stream.advances > 0 and stream.stamp > 0 and abs(age) <= max_age)
    timing = '' if max_age is None else (
        f'，约 {stream.count / elapsed:.1f} msg/s，'
        f'时间戳前进 {stream.advances} 次，stamp age={age:.3f}s')
    expected = '' if frame_ok else f'，预期 frame={frame}'
    report.write('OK' if live and frame_ok else 'FAIL', topic,
                 f'{stream.count} 条，frame={msg.header.frame_id}{expected}{timing}')


def check_alignment(report, latest, states, scores):
    if latest is None:
        report.write('FAIL', ALIGNMENT, '未收到 lidar_localization_ros2/alignment 项')
        return
    status, values = latest
    fields = (
        'fitness_score', 'effective_score_threshold', 'score_threshold',
        'has_converged', 'consecutive_rejected_updates', 'accepted_gap_sec',
        'correction_translation_m', 'correction_yaw_deg', 'failure_category',
        'recovery_state', 'reinitialization_request_latched',
    )
    score_range = f'{min(scores):.3f}..{max(scores):.3f}' if scores else '无有限值'
    valid = status.level == DiagnosticStatus.OK and math.isfinite(fitness_score(values))
    report.write('OK' if valid else 'FAIL',
                 'NDT 最新状态',
                 status.message + '，' +
                 ' '.join(f'{key}={values[key]}' for key in fields if key in values))
    report.write('INFO', 'NDT 窗口', f'fitness 范围={score_range}，状态计数={dict(states)}')


def fitness_score(values):
    try:
        return float(values.get('fitness_score', 'nan'))
    except ValueError:
        return math.nan


def check_transforms(report, buffer, frames, scans, now, max_age):
    map_frame, odom, base, lidar = (frames[key] for key in ('map', 'odom', 'base', 'lidar'))
    for parent, child, moving in ((base, lidar, False), (odom, base, True),
                                  (map_frame, odom, True), (map_frame, base, True)):
        label = f'TF {parent} -> {child}'
        if parent == child:
            report.write('OK', label, '同一坐标系')
            continue
        try:
            msg = buffer.lookup_transform(parent, child, Time())
        except TransformException as error:
            report.write('FAIL', label, str(error))
            continue
        age = (now - stamp_ns(msg.header.stamp)) / 1e9
        live = not moving or (stamp_ns(msg.header.stamp) > 0 and abs(age) <= max_age)
        t, q = msg.transform.translation, msg.transform.rotation
        timing = f'，stamp age={age:.3f}s' if moving else ''
        report.write('OK' if live else 'FAIL', label,
                     f'xyz=({t.x:.3f}, {t.y:.3f}, {t.z:.3f}) m，'
                     f'xyzw=({q.x:.4f}, {q.y:.4f}, {q.z:.4f}, {q.w:.4f}){timing}')
    # Give TF callbacks time to cover the scan before asking for its exact stamp.
    end = time.monotonic()
    samples = [(frame, stamp) for received, frame, stamp in scans
               if 0.3 <= end - received <= 2.0 and frame and stamp_ns(stamp) > 0][-10:]
    for target in (base, odom, map_frame):
        available, error = 0, ''
        for frame, stamp in samples:
            try:
                buffer.lookup_transform(target, frame, Time.from_msg(stamp))
                available += 1
            except TransformException as failure:
                error = str(failure)
        label = f'扫描时间戳 -> {target}'
        if not samples:
            report.write('WARN', label, '无可评估样本，先检查原始点云')
        else:
            level = 'OK' if available == len(samples) else ('WARN' if available else 'FAIL')
            report.write(level, label, f'{available}/{len(samples)} 可变换  {error}'.rstrip())


def check_grid(report, topic, grid, buffer, base_frame, goal):
    if grid is None:
        return
    if isinstance(grid, OccupancyGrid):
        size = grid.info.width * grid.info.height
        resolution = grid.info.resolution
        free, caution = 0, 100
    else:
        size = grid.metadata.size_x * grid.metadata.size_y
        resolution = grid.metadata.resolution
        free, caution = 0, 253
    if not size or len(grid.data) != size or not math.isfinite(resolution) or resolution <= 0:
        report.write('FAIL', topic, '地图尺寸、分辨率或数据长度无效')
        return
    frame = grid.header.frame_id
    locations = []
    try:
        tf = buffer.lookup_transform(frame, base_frame, Time())
        t = tf.transform.translation
        locations.append(('车体中心', (t.x, t.y)))
    except TransformException:
        report.write('WARN', topic, '缺少车体在该地图坐标系下的位置')
    if goal is not None:
        locations.append(('候选目标', goal))
    for name, (x, y) in locations:
        cell, value = grid_cell(grid, x, y)
        level = 'WARN' if value is None or value < free or value >= caution else 'INFO'
        report.write(level, f'{topic} {name}',
                     f'{frame} ({x:.3f}, {y:.3f}) m  {cell}  value={value}')


def summarize(node, buffer, hardware, streams, scans, alignment, states, scores,
              requests, options, elapsed):
    frames = hardware['frames']
    obstacle = obstacle_filter_parameters(hardware)
    raw, filtered, odom = obstacle['input_topic'], obstacle['output_topic'], hardware['topics']['odom']
    report = Report()
    now = node.get_clock().now().nanoseconds
    print('\n1. 定位与离线地图')
    check_alignment(report, alignment, states, scores)
    check_stream(report, ALIGNMENT, streams[ALIGNMENT], None, elapsed, now, options.max_age)
    check_stream(report, POSE, streams[POSE], frames['map'], elapsed, now, options.max_age)
    check_stream(report, PRIOR, streams[PRIOR], frames['map'], elapsed, now, None)
    if streams[PRIOR].message is not None and not streams[PRIOR].message.width:
        report.write('FAIL', PRIOR, '离线 PCD 点云为空')
    print('\n2. TF 与时间戳')
    check_stream(report, odom, streams[odom], frames['odom'], elapsed, now, options.max_age)
    if streams[odom].message is not None and streams[odom].message.child_frame_id != frames['base']:
        report.write('FAIL', odom, f'child_frame_id 应为 {frames["base"]}')
    check_transforms(report, buffer, frames, scans, now, options.max_age)
    calibration = hardware['sensor_transform']
    report.write('INFO', '雷达外参预期配置', ' '.join(
        f'{key}={calibration[key]}' for key in ('x', 'y', 'z', 'roll', 'pitch', 'yaw')))
    for topic in ('/tf', '/tf_static'):
        publishers = node.get_publishers_info_by_topic(topic)
        names = sorted(f'{p.node_namespace.rstrip("/")}/{p.node_name}' for p in publishers)
        report.write('INFO', topic, f'话题发布端点={names}')
    print('\n3. 原始点云与高度过滤')
    for topic in (raw, filtered):
        stream = streams[topic]
        check_stream(report, topic, stream, frames['lidar'], elapsed, now, options.max_age)
        if stream.message is not None:
            points = stream.message.width * stream.message.height
            level = 'INFO' if points else ('FAIL' if topic == raw else 'WARN')
            report.write(level, topic, f'最新一帧 {points} 点')
    report.write('INFO', '高度预期配置',
                 f'{obstacle["min_height"]} <= Z({frames["base"]}) <= {obstacle["max_height"]} m')
    local_subscribers = node.get_subscriptions_info_by_topic(LOCAL_OBSTACLE_CLOUD)
    local_name = '/local_costmap/local_costmap'
    temporal_voxels = any(f'{s.node_namespace.rstrip("/")}/{s.node_name}' == local_name
                          for s in local_subscribers)
    expected = {filtered: {'/global_costmap/global_costmap'}}
    expected.setdefault(LOCAL_OBSTACLE_CLOUD if temporal_voxels else filtered, set()).add(local_name)
    if temporal_voxels:
        check_stream(report, LOCAL_OBSTACLE_CLOUD, streams[LOCAL_OBSTACLE_CLOUD],
                     frames['lidar'], elapsed, now, options.max_age)
    for topic, required in expected.items():
        subscribers = node.get_subscriptions_info_by_topic(topic)
        names = {f'{s.node_namespace.rstrip("/")}/{s.node_name}' for s in subscribers}
        report.write('OK' if required <= names else 'FAIL', f'{topic} 代价地图订阅',
                     f'发现={sorted(names)}，缺少={sorted(required - names)}')
    print('\n4. 生命周期、体素与代价地图')
    for name, future in requests.items():
        response = future.result() if future is not None and future.done() else None
        state = response.current_state.label if response else '未收到 get_state 响应'
        report.write('OK' if state == 'active' else 'FAIL', f'/{name}', state)
    voxel_topic = MARKED if temporal_voxels else VOXEL
    for topic, frame in (('/map', frames['map']), (LOCAL, frames['odom']),
                         (GLOBAL, frames['map']), (voxel_topic, frames['odom'])):
        age = None if topic == '/map' else options.max_age
        check_stream(report, topic, streams[topic], frame, elapsed, now, age)
    voxel = streams[VOXEL].message
    if voxel is not None:
        res = voxel.resolutions
        report.write('INFO', VOXEL,
                     f'尺寸={voxel.size_x}×{voxel.size_y}×{voxel.size_z}，'
                     f'分辨率=({res.x:g}, {res.y:g}, {res.z:g}) m，Z 原点={voxel.origin.z:g} m')
    marked = streams[MARKED].message
    if marked is not None:
        report.write('INFO', MARKED, f'最新一帧 {marked.width * marked.height} 点')
    else:
        report.write('INFO', MARKED, '采样窗口无消息，结合 voxel_grid 和 RViz 检查')
    for topic in ('/map', GLOBAL, LOCAL):
        expected_frame = frames['odom'] if topic == LOCAL else frames['map']
        grid = streams[topic].message
        if grid is not None and grid.header.frame_id == expected_frame:
            goal = options.goal if topic != LOCAL else None
            check_grid(report, topic, grid, buffer, frames['base'], goal)
    return int(report.failed)


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--hardware-config', type=Path)
    parser.add_argument('--duration', type=float, default=8.0, help='采样秒数，范围 2–60')
    parser.add_argument('--max-age', type=float, default=2.0, help='允许的时间戳偏差，单位秒')
    parser.add_argument('--use-sim-time', action='store_true')
    parser.add_argument('--goal', type=float, nargs=2, metavar=('X', 'Y'),
                        help='读取 map 坐标系中候选目标的栅格值')
    options = parser.parse_args(args)
    if not 2 <= options.duration <= 60:
        parser.error('--duration 必须在 2 到 60 秒之间')
    if not math.isfinite(options.max_age) or options.max_age <= 0:
        parser.error('--max-age 必须为有限正数')
    if options.goal and not all(math.isfinite(value) for value in options.goal):
        parser.error('--goal 的坐标必须为有限数值')
    path = options.hardware_config or (
        Path(get_package_share_directory('tracer_navigation')) / 'config/hardware.yaml')
    hardware = load_hardware(path)
    obstacle = obstacle_filter_parameters(hardware)
    raw = obstacle['input_topic']
    rclpy.init(args=['--ros-args', '-p', 'use_sim_time:=true'] if options.use_sim_time else [])
    node = rclpy.create_node('tracer_navigation_check')
    buffer = Buffer(node=node)
    listener = TransformListener(buffer, node)
    streams = {}
    scans = deque(maxlen=100)
    states, scores = Counter(), []
    alignment = None

    def record(topic, msg):
        nonlocal alignment
        if topic == ALIGNMENT:
            status = next((entry for entry in msg.status
                           if entry.name == 'lidar_localization_ros2/alignment'), None)
            if status is None:
                return
            values = {item.key: item.value for item in status.values}
            alignment = status, values
            states[status.message] += 1
            score = fitness_score(values)
            if math.isfinite(score):
                scores.append(score)
        if topic == raw:
            scans.append((time.monotonic(), msg.header.frame_id, msg.header.stamp))
        streams[topic].record(msg)

    try:
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for topic, message_type, qos in (
            (raw, PointCloud2, qos_profile_sensor_data),
            (obstacle['output_topic'], PointCloud2, qos_profile_sensor_data),
            (LOCAL_OBSTACLE_CLOUD, PointCloud2, qos_profile_sensor_data),
            (hardware['topics']['odom'], Odometry, qos_profile_sensor_data),
            (ALIGNMENT, DiagnosticArray, qos_profile_sensor_data),
            (POSE, PoseWithCovarianceStamped, qos_profile_sensor_data),
            (PRIOR, PointCloud2, latched),
            ('/map', OccupancyGrid, latched),
            (LOCAL, Costmap, qos_profile_sensor_data),
            (GLOBAL, Costmap, qos_profile_sensor_data),
            (VOXEL, VoxelGrid, qos_profile_sensor_data),
            (MARKED, PointCloud2, qos_profile_sensor_data),
        ):
            streams[topic] = Stream()
            node.create_subscription(message_type, topic, partial(record, topic), qos)
        clients = {name: node.create_client(GetState, f'/{name}/get_state') for name in SERVERS}
        requests = dict.fromkeys(clients)
        start = time.monotonic()
        print(f'采样 {options.duration:g}s，时间戳偏差上限 {options.max_age:g}s', flush=True)
        while time.monotonic() - start < options.duration:
            rclpy.spin_once(node, timeout_sec=0.05)
            for name, client in clients.items():
                if requests[name] is None and client.service_is_ready():
                    requests[name] = client.call_async(GetState.Request())
        return summarize(node, buffer, hardware, streams, scans, alignment, states, scores,
                         requests, options, time.monotonic() - start)
    except KeyboardInterrupt:
        return 130
    finally:
        listener.unregister()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
