"""Launch composition; vendor algorithm code is used without hardware patches."""

import math
from pathlib import Path

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.actions import LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetRemap

from .configuration import enable_voxel_decay, load_hardware, localization_parameters, nav2_parameters
from .configuration import obstacle_filter_parameters
from .configuration import read_yaml, temporary_yaml, validate_map_yaml
from .door_route import RoomMap


def share():
    return Path(get_package_share_directory('tracer_navigation'))


def value(context, key):
    return LaunchConfiguration(key).perform(context)


def boolean(context, key):
    text = value(context, key).lower()
    if text not in ('true', 'false'):
        raise ValueError(f'{key} must be true or false')
    return text == 'true'


def resolve_room_annotation(context, hardware, map_yaml):
    annotation = LaunchConfiguration('room_annotation', default='auto').perform(context)
    if annotation == 'auto':
        maps = hardware['maps']
        if Path(map_yaml) != Path(maps['yaml']).expanduser().resolve():
            return ''
        annotation = maps.get('room_annotation') or ''
    if annotation:
        annotation = str(Path(annotation).expanduser().resolve())
        RoomMap.load(annotation, map_yaml)
    return annotation


def include(name, **arguments):
    return GroupAction(actions=[IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(share() / 'launch' / f'{name}.launch.py')),
        launch_arguments={key: str(val).lower() if isinstance(val, bool) else str(val)
                          for key, val in arguments.items()}.items(),
    )])


def sensor_tf(hardware):
    frames = hardware['frames']
    if frames['base'] == frames['lidar']:
        return []
    arguments = []
    for key, val in hardware['sensor_transform'].items():
        arguments.extend([f'--{key}', str(val)])
    arguments.extend(['--frame-id', frames['base'], '--child-frame-id', frames['lidar']])
    if frames['imu'] != frames['lidar']:
        raise ValueError('MID360 driver IMU header is livox_frame; keep imu/lidar frames equal')
    return [Node(package='tf2_ros', executable='static_transform_publisher',
                 name='tracer_lidar_tf', arguments=arguments, output='screen')]


def robot_model_actions(root, base_frame, use_sim_time, joint_states_topic, rviz):
    import xacro

    model = Path(get_package_share_directory('tcurdf')) / 'urdf' / 'tcurdf.urdf'
    robot_description = xacro.process_file(str(model), mappings={'base_frame': base_frame})
    joint_state_remap = [('joint_states', joint_states_topic or '/tracer/model_joint_states')]
    result = [Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        name='tracer_robot_state_publisher', output='screen',
        parameters=[{'robot_description': robot_description.toxml(),
                     'use_sim_time': use_sim_time}],
        remappings=joint_state_remap,
    )]
    if not joint_states_topic:
        result.append(Node(
            package='joint_state_publisher', executable='joint_state_publisher',
            name='tracer_model_joint_state_publisher', output='screen',
            parameters=[{'use_sim_time': use_sim_time,
                         'zeros.ur_arm_shoulder_lift_joint': -1.57,
                         'zeros.ur_arm_wrist_1_joint': -1.57}],
            remappings=joint_state_remap,
        ))
    if rviz:
        config = read_yaml(root / 'rviz' / 'robot_model.rviz')
        config['Visualization Manager']['Global Options']['Fixed Frame'] = base_frame
        result.append(Node(package='rviz2', executable='rviz2', output='screen',
                           arguments=['-d', temporary_yaml(config, 'tracer_model_rviz_')],
                           parameters=[{'use_sim_time': use_sim_time}]))
    return result


def description(component):
    root = share()
    arguments = {
        'hardware_config': str(root / 'config' / 'hardware.yaml'),
        'use_sim_time': 'false',
    }
    by_component = {
        'mid360': {'livox_config': str(root / 'config' / 'livox_mid360.json'),
                   'xfer_format': '0'},
        'base': {'port_name': ''},
        'robot_model': {'rviz': 'true', 'model_joint_states': ''},
        'mapping': {'start_base': 'false', 'start_lidar': 'true', 'rviz': 'true',
                    'fastlio_config': str(root / 'config' / 'fastlio_mid360.yaml'),
                    'map_output': str(Path.home() / 'maps' / 'fastlio_mapping.pcd')},
        'localization': {'map': '', 'map_yaml': '', 'rviz': 'true',
                         'localization_config': str(root / 'config' / 'localization.yaml'),
                         'auto_initialize': 'true', 'publish_sensor_tf': 'true',
                         'g2_candidate_source': 'ndt_grid',
                         'publish_robot_model': 'true', 'model_joint_states': '',
                         'state_file': ''},
        'nav2': {'map_yaml': '', 'autostart': 'true',
                 'room_annotation': 'auto',
                 'local_voxel_decay': 'auto',
                 'nav2_config': str(root / 'config' / 'nav2_humble.yaml')},
        'navigation': {'map': '', 'map_yaml': '', 'start_base': 'true',
                       'start_lidar': 'true', 'start_localization': 'true',
                       'rviz': 'true', 'autostart': 'true',
                       'auto_initialize': 'true', 'publish_sensor_tf': 'true',
                       'g2_candidate_source': 'ndt_grid',
                       'publish_robot_model': 'true', 'model_joint_states': '',
                       'localization_config': str(root / 'config' / 'localization.yaml'),
                       'nav2_config': str(root / 'config' / 'nav2_humble.yaml'),
                       'room_annotation': 'auto',
                       'local_voxel_decay': 'auto',
                       'state_file': ''},
    }
    arguments.update(by_component[component])
    return LaunchDescription([
        *[DeclareLaunchArgument(key, default_value=val) for key, val in arguments.items()],
        OpaqueFunction(function=actions, args=[component]),
    ])


def actions(context, component):
    hardware_path = value(context, 'hardware_config')
    hardware = load_hardware(hardware_path)
    frames, topics = hardware['frames'], hardware['topics']
    use_sim_time = boolean(context, 'use_sim_time')
    common = {'hardware_config': hardware_path, 'use_sim_time': use_sim_time}
    root = share()
    if component == 'robot_model':
        return robot_model_actions(root, frames['base'], use_sim_time,
                                   value(context, 'model_joint_states'), boolean(context, 'rviz'))
    if component == 'base':
        base = hardware['base']
        return [Node(package='tracer_base', executable='tracer_base_node', name='tracer',
                     parameters=[{
                         'use_sim_time': use_sim_time,
                         'port_name': value(context, 'port_name') or base['port_name'],
                         'is_tracer_mini': bool(base['is_tracer_mini']),
                         'simulated_robot': False, 'control_rate': 50,
                         'odom_frame': frames['odom'], 'base_frame': frames['base'],
                         'odom_topic_name': topics['odom'],
                     }], remappings=[('/cmd_vel', topics['cmd_vel'])], output='screen')]
    if component == 'mid360':
        xfer_format = int(value(context, 'xfer_format'))
        if xfer_format not in (0, 1):
            raise ValueError('xfer_format must be 0 (PointCloud2) or 1 (CustomMsg)')
        if frames['lidar'] != 'livox_frame' or frames['imu'] != 'livox_frame':
            raise ValueError('this driver hardcodes the IMU header frame to livox_frame')
        return [Node(
            package='livox_ros_driver2', executable='livox_ros_driver2_node',
            name='livox_lidar_publisher', output='screen',
            parameters=[{'xfer_format': xfer_format, 'multi_topic': 0, 'data_src': 0,
                         'publish_freq': 10.0, 'output_data_type': 0,
                         'frame_id': frames['lidar'], 'use_sim_time': use_sim_time,
                         'user_config_path': value(context, 'livox_config'),
                         'lvx_file_path': '/home/livox/livox_test.lvx',
                         'cmdline_input_bd_code': 'livox0000000001'}],
            remappings=[('/livox/lidar', topics['cloud']), ('/livox/imu', topics['imu'])],
        )]
    if component == 'mapping':
        result = []
        if boolean(context, 'start_base'):
            result.append(include('base', **common))
        if boolean(context, 'start_lidar'):
            result.append(include('mid360', **common, xfer_format=1))
        result += sensor_tf(hardware)
        result.append(Node(
            package='fast_lio', executable='fastlio_mapping', output='screen',
            parameters=[value(context, 'fastlio_config'), {
                'use_sim_time': use_sim_time, 'common.lid_topic': topics['cloud'],
                'common.imu_topic': topics['imu'], 'preprocess.lidar_type': 1,
                'map_file_path': str(Path(value(context, 'map_output')).expanduser()),
            }],
        ))
        if boolean(context, 'rviz'):
            fastlio_share = Path(get_package_share_directory('fast_lio'))
            result.append(Node(package='rviz2', executable='rviz2',
                               arguments=['-d', str(fastlio_share / 'rviz' / 'fastlio.rviz')],
                               parameters=[{'use_sim_time': use_sim_time}], output='screen'))
        return result
    map_yaml = value(context, 'map_yaml') or hardware['maps']['yaml']
    map_yaml = validate_map_yaml(map_yaml)
    if component == 'localization':
        map_path = value(context, 'map') or hardware['maps']['pcd']
        params = localization_parameters(read_yaml(value(context, 'localization_config')),
                                         hardware, map_path, use_sim_time)
        generated = temporary_yaml(params, 'tracer_localization_')
        vendor_share = Path(get_package_share_directory('lidar_localization_ros2'))
        state_file = value(context, 'state_file') or str(
            Path.home() / '.local' / 'state' / 'tracer_navigation' /
            f'{Path(map_path).stem}.json')
        auto = boolean(context, 'auto_initialize')
        launch_arguments = {
            'profile': 'nav2', 'localization_param_dir': generated,
            'map_path': str(Path(map_path).expanduser().resolve()),
            'occupancy_yaml': map_yaml, 'pose_state_path': state_file,
            'cloud_topic': topics['cloud'], 'imu_topic': topics['imu'],
            'pose_topic': '/localization/pose_with_covariance',
            'global_frame_id': frames['map'], 'odom_frame_id': frames['odom'],
            'base_frame_id': frames['base'], 'lidar_frame_id': frames['lidar'],
            'imu_frame_id': frames['imu'], 'use_sim_time': str(use_sim_time).lower(),
            'publish_lidar_tf': 'false', 'publish_imu_tf': 'false',
            'restore_saved_pose': str(auto).lower(),
            'enable_global_initialization': str(auto).lower(),
            'enable_g3_recovery': str(auto).lower(), 'start_rviz': 'false',
            'g2_candidate_source': value(context, 'g2_candidate_source'),
            'g2_registration_sensor_height_m': str(
                hardware.get('localization', {}).get('global_sensor_height_m', 1.0)),
        }
        result = [GroupAction(actions=[
            # The localizer's optional PointCloud2 map input must not share
            # /map with Nav2's OccupancyGrid map server.
            SetRemap(src='/map', dst='/localization/map_cloud'),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(vendor_share / 'launch' / 'quickstart.launch.py')),
                launch_arguments=launch_arguments.items(),
            ),
        ])]
        if boolean(context, 'publish_sensor_tf'):
            result += sensor_tf(hardware)
        if boolean(context, 'publish_robot_model'):
            result.append(include('robot_model', **common, rviz=False,
                                  model_joint_states=value(context, 'model_joint_states')))
        if boolean(context, 'rviz'):
            rviz = read_yaml(root / 'rviz' / 'navigation.rviz')
            manager = rviz['Visualization Manager']
            manager['Global Options']['Fixed Frame'] = frames['map']
            for display in manager['Displays']:
                if display.get('Name') == 'MID360':
                    display['Topic']['Value'] = topics['cloud']
            result.append(Node(package='rviz2', executable='rviz2', output='screen',
                               arguments=['-d', temporary_yaml(rviz, 'tracer_rviz_')],
                               parameters=[{'use_sim_time': use_sim_time}]))
        return result
    if component == 'nav2':
        annotation = resolve_room_annotation(context, hardware, map_yaml)
        params = nav2_parameters(read_yaml(value(context, 'nav2_config')),
                                 hardware, use_sim_time)
        params['bt_navigator']['ros__parameters'].setdefault(
            'default_nav_to_pose_bt_xml', str(root / 'config' / 'navigate_to_pose.xml'))
        params['map_server']['ros__parameters']['yaml_filename'] = map_yaml
        local_costmap = params['local_costmap']['local_costmap']['ros__parameters']
        voxel = local_costmap.get('voxel_layer', {})
        native_voxel = ('voxel_layer' in local_costmap.get('plugins', []) and
                        voxel.get('plugin') == 'nav2_costmap_2d::VoxelLayer' and
                        voxel.get('enabled', True))
        decay_arg = LaunchConfiguration('local_voxel_decay', default='auto').perform(context)
        decay = 1.5 if decay_arg == 'auto' else float(decay_arg)
        if not math.isfinite(decay) or decay < 0:
            raise ValueError('local_voxel_decay must be auto or a finite nonnegative number')
        decay_log = ''
        if decay and native_voxel:
            try:
                get_package_share_directory('spatio_temporal_voxel_layer')
            except PackageNotFoundError:
                if decay_arg != 'auto':
                    raise ValueError(
                        'local_voxel_decay requires ros-humble-spatio-temporal-voxel-layer') from None
                decay_log = 'STVL package unavailable; retaining local VoxelLayer ray clearing'
                decay = 0.0
        elif not native_voxel:
            decay = 0.0
        if decay:
            min_range = enable_voxel_decay(local_costmap, decay)
            decay_log = f'Local STVL voxel decay={decay:g}s'
        generated = temporary_yaml(params, 'tracer_nav2_')
        # These are the installed Humble lifecycle servers. No AMCL or odom demo.
        servers = [
            ('nav2_map_server', 'map_server'),
            ('nav2_controller', 'controller_server'),
            ('nav2_smoother', 'smoother_server'),
            ('nav2_planner', 'planner_server'),
            ('nav2_behaviors', 'behavior_server'),
            ('nav2_bt_navigator', 'bt_navigator'),
            ('nav2_waypoint_follower', 'waypoint_follower'),
            ('nav2_velocity_smoother', 'velocity_smoother'),
        ]
        filter_params = obstacle_filter_parameters(hardware, use_sim_time)
        result = [
            LogInfo(msg=f'Tracer Nav2 map={map_yaml}, cloud={filter_params["output_topic"]}, '
                        f'odom={topics["odom"]}, cmd_vel={topics["cmd_vel"]}, '
                        f'room_annotation={annotation or "(disabled)"}'),
            Node(package='tracer_navigation', executable='obstacle_height_filter',
                 name='obstacle_height_filter', parameters=[filter_params], output='screen'),
            Node(package='tracer_navigation', executable='region_navigation',
                 name='region_navigation', parameters=[{
                     'annotation': annotation, 'map_yaml': map_yaml, 'map_frame': frames['map'],
                     'base_frame': frames['base'], 'use_sim_time': use_sim_time,
                 }], output='screen'),
            Node(package='tracer_navigation', executable='goal_refinement',
                 name='goal_refinement', parameters=[generated, {
                     'annotation': annotation, 'map_yaml': map_yaml,
                 }],
                 remappings=[('cmd_vel', '/cmd_vel_nav')], output='screen'),
        ]
        if decay_log:
            result.append(LogInfo(msg=decay_log))
        if decay:
            local_filter = dict(filter_params, min_range=min_range,
                                output_topic=local_costmap['voxel_layer']['pointcloud']['topic'])
            result.append(Node(package='tracer_navigation', executable='obstacle_height_filter',
                               name='local_obstacle_height_filter', parameters=[local_filter],
                               output='screen'))
        for package, executable in servers:
            remappings = []
            if executable in ('controller_server', 'behavior_server'):
                remappings = [('cmd_vel', '/cmd_vel_nav')]
                if executable == 'controller_server' and decay:
                    remappings.append(('/local_costmap/voxel_grid',
                                       '/local_costmap/voxel_marked_cloud'))
            elif executable == 'velocity_smoother':
                remappings = [('cmd_vel', '/cmd_vel_nav'),
                              ('cmd_vel_smoothed', topics['cmd_vel'])]
            result.append(Node(package=package, executable=executable, name=executable,
                               parameters=[generated], remappings=remappings, output='screen'))
        if native_voxel and not decay and voxel.get('publish_voxel_map', False):
            # RViz displays PointCloud2; this node decodes nav2_msgs/VoxelGrid.
            result.append(Node(
                package='nav2_costmap_2d', executable='nav2_costmap_2d_cloud',
                namespace='local_costmap', name='voxel_visualizer', output='screen',
                parameters=[{'use_sim_time': use_sim_time}],
            ))
        result.append(Node(
            package='nav2_lifecycle_manager', executable='lifecycle_manager',
            name='lifecycle_manager_navigation', output='screen',
            parameters=[{'use_sim_time': use_sim_time,
                         'autostart': boolean(context, 'autostart'),
                         'node_names': [name for _, name in servers]}],
        ))
        return result
    if component == 'navigation':
        # Check maps before starting any hardware process.
        map_path = value(context, 'map') or hardware['maps']['pcd']
        Path(map_path).expanduser().resolve(strict=True)
        annotation = resolve_room_annotation(context, hardware, map_yaml)
        result = []
        if boolean(context, 'start_base'):
            result.append(include('base', **common))
        if boolean(context, 'start_lidar'):
            result.append(include('mid360', **common, xfer_format=0))
        if boolean(context, 'start_localization'):
            result.append(include(
                'localization', **common, map=map_path, map_yaml=map_yaml,
                rviz=boolean(context, 'rviz'),
                localization_config=value(context, 'localization_config'),
                auto_initialize=boolean(context, 'auto_initialize'),
                g2_candidate_source=value(context, 'g2_candidate_source'),
                publish_sensor_tf=boolean(context, 'publish_sensor_tf'),
                publish_robot_model=boolean(context, 'publish_robot_model'),
                model_joint_states=value(context, 'model_joint_states'),
                state_file=value(context, 'state_file'),
            ))
        result.append(include('nav2', **common, map_yaml=map_yaml,
                              nav2_config=value(context, 'nav2_config'),
                              room_annotation=annotation,
                              local_voxel_decay=value(context, 'local_voxel_decay'),
                              autostart=boolean(context, 'autostart')))
        return result
    raise ValueError(f'unknown component: {component}')
