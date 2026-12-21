#!/usr/bin/env python3
"""3D localization: inverted Mid-360 + Point-LIO + small_gicp relocalization.

This is the 3D counterpart of perception/real_localization.launch.py (which is
kept unchanged as the 2D/AMCL fallback).

Pipeline:
  /livox/lidar,/livox/imu -> Point-LIO -> /aft_mapped_to_init,
      /cloud_registered_body
  /aft_mapped_to_init -> odom_base_bridge -> TF odom->base_link,
      TF base_link->body, /odometry
  /cloud_registered_body -> cloud_to_odom -> /cloud_registered_odom (odom)
  /cloud_registered_odom + prior 3D PCD -> small_gicp -> TF map->odom
  map_2d_from_3d.yaml -> map_server (costmap only; no AMCL)
  /cloud_registered_body -> cloud_to_odom -> /cloud_registered_body_scan
      (base_link) -> pointcloud_to_laserscan -> /scan

The launch only describes the graph; nothing is started unless the operator
runs it explicitly. It never publishes /cmd_vel.
"""

import os

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess,
                            SetEnvironmentVariable)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

HOME = os.path.expanduser('~')
PERCEPTION = os.path.dirname(os.path.abspath(__file__))
LIVOX_INSTALL = os.path.join(HOME, 'livox_ws', 'install')
LIVOX_DRIVER_PREFIX = os.path.join(LIVOX_INSTALL, 'livox_ros_driver2')
POINT_LIO_PREFIX = os.path.join(LIVOX_INSTALL, 'point_lio')
NATIVE_ROOT = os.path.join(HOME, 'nav2027-native-20261201')
NATIVE_DEPS = os.path.join(NATIVE_ROOT, 'deps', 'opt', 'ros', 'humble')
NATIVE_WS = os.path.join(NATIVE_ROOT, 'workspace', 'install')
GICP_INSTALL = os.path.join(HOME, 'nav2027_real', 'gicp_ws', 'install')
GICP_LIB = os.path.join(GICP_INSTALL, 'small_gicp_relocalization', 'lib')
SESSION = os.environ.get(
    'NAV2027_MAP3D_SESSION',
    os.path.join(HOME, 'nav2027_real', 'maps3d',
                 'corridor_20261211_040302'))
DEFAULT_MAP = os.path.join(SESSION, 'map_2d_from_3d.yaml')
DEFAULT_PCD = os.path.join(SESSION, 'map_3d_clean.pcd')
DEFAULT_LIVOX_JSON = os.path.join(
    LIVOX_INSTALL, 'livox_ros_driver2', 'share', 'livox_ros_driver2',
    'config', 'MID360s_config.json')


def _path(*entries):
    return os.pathsep.join([entry for entry in entries if entry])


def generate_launch_description():
    map_yaml = LaunchConfiguration('map')
    prior_pcd = LaunchConfiguration('prior_pcd')
    point_lio_cfg = LaunchConfiguration('point_lio_cfg')
    livox_config = LaunchConfiguration('livox_config')
    sensor_roll = LaunchConfiguration('sensor_roll')
    sensor_pitch = LaunchConfiguration('sensor_pitch')
    sensor_yaw = LaunchConfiguration('sensor_yaw')
    sensor_x = LaunchConfiguration('sensor_x')
    sensor_y = LaunchConfiguration('sensor_y')
    sensor_z = LaunchConfiguration('sensor_z')
    scan_min_height = LaunchConfiguration('scan_min_height')
    scan_max_height = LaunchConfiguration('scan_max_height')
    scan_range_max = LaunchConfiguration('scan_range_max')

    env_actions = [
        SetEnvironmentVariable('ROS_DOMAIN_ID', os.environ.get('ROS_DOMAIN_ID', '0')),
        SetEnvironmentVariable('ROS_LOCALHOST_ONLY', os.environ.get('ROS_LOCALHOST_ONLY', '1')),
        SetEnvironmentVariable(
            'AMENT_PREFIX_PATH',
            _path(GICP_INSTALL, LIVOX_DRIVER_PREFIX, POINT_LIO_PREFIX,
                  NATIVE_WS, NATIVE_DEPS,
                  os.environ.get('AMENT_PREFIX_PATH', ''))),
        SetEnvironmentVariable(
            'LD_LIBRARY_PATH',
            _path(GICP_LIB, os.path.join(GICP_INSTALL, 'lib'),
                  os.path.join(LIVOX_INSTALL, 'lib'),
                  os.path.join(LIVOX_INSTALL, 'point_lio', 'lib'),
                  os.path.join(LIVOX_INSTALL, 'livox_ros_driver2', 'lib'),
                  os.path.join(NATIVE_WS, 'lib'),
                  os.path.join(NATIVE_DEPS, 'lib'),
                  os.path.join(NATIVE_ROOT, 'deps', 'usr', 'lib',
                               'x86_64-linux-gnu'),
                  os.environ.get('LD_LIBRARY_PATH', ''))),
        SetEnvironmentVariable(
            'PYTHONPATH',
            _path(os.path.join(NATIVE_DEPS, 'local', 'lib', 'python3.10',
                               'dist-packages'),
                  os.path.join(NATIVE_DEPS, 'lib', 'python3.10',
                               'site-packages'),
                  os.environ.get('PYTHONPATH', ''))),
    ]

    args = [
        DeclareLaunchArgument(
            'map', default_value=DEFAULT_MAP,
            description='2D map yaml projected from the 3D prior (costmap only)'),
        DeclareLaunchArgument(
            'prior_pcd', default_value=DEFAULT_PCD,
            description='ground-aligned prior PCD for small_gicp'),
        DeclareLaunchArgument(
            'point_lio_cfg',
            default_value=os.path.join(PERCEPTION,
                                       'point_lio_mid360_real.yaml')),
        DeclareLaunchArgument(
            'publish_odometry_without_downsample', default_value='false',
            choices=['true', 'false'],
            description='false publishes odometry at the exact scan end stamp'),
        DeclareLaunchArgument('livox_config', default_value=DEFAULT_LIVOX_JSON),
        DeclareLaunchArgument(
            'sensor_roll', default_value='3.141592653589793',
            description='base_link -> front_mid360 roll; pi = upside down'),
        DeclareLaunchArgument('sensor_pitch', default_value='0.0'),
        DeclareLaunchArgument(
            'sensor_yaw', default_value='-1.5019',
            description='measured lidar yaw offset vs gimbal forward'),
        DeclareLaunchArgument('sensor_x', default_value='0.0',
                              description='lidar x relative to base_link'),
        DeclareLaunchArgument('sensor_y', default_value='0.0',
                              description='lidar y relative to base_link'),
        DeclareLaunchArgument(
            'sensor_z', default_value='0.53',
            description='measured lidar height above base_link'),
        DeclareLaunchArgument('scan_min_height', default_value='0.12'),
        DeclareLaunchArgument('scan_max_height', default_value='1.2'),
        DeclareLaunchArgument('scan_range_max', default_value='10.0'),
    ]

    livox = Node(
        package='livox_ros_driver2',
        executable='livox_ros_driver2_node',
        name='livox_ros_driver2',
        output='screen',
        parameters=[{
            'xfer_format': 1,
            'multi_topic': 0,
            'data_src': 0,
            'publish_freq': 10.0,
            'output_data_type': 0,
            'frame_id': 'front_mid360',
            'user_config_path': ParameterValue(livox_config,
                                               value_type=str),
            'cmdline_input_bd_code': 'livox0000000001',
            'use_sim_time': False,
        }],
    )

    point_lio = Node(
        package='point_lio',
        executable='pointlio_mapping',
        name='pointlio_mapping',
        output='screen',
        # A rate-limited per-point stream can miss the end of a scan.
        # In 3D mode prefer one matching transform per cloud, as in mapping.
        parameters=[point_lio_cfg, {
            'odometry.publish_odometry_without_downsample': ParameterValue(
                LaunchConfiguration('publish_odometry_without_downsample'),
                value_type=bool),
        }],
        remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')],
    )

    static_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_to_front_mid360',
        output='screen',
        arguments=[
            '--x', sensor_x, '--y', sensor_y, '--z', sensor_z,
            '--roll', sensor_roll, '--pitch', sensor_pitch,
            '--yaw', sensor_yaw,
            '--frame-id', 'base_link',
            '--child-frame-id', 'front_mid360',
        ],
    )

    bridge = ExecuteProcess(
        cmd=[
            'python3',
            os.path.join(PERCEPTION, 'odom_base_bridge.py'),
            '--ros-args',
            '-p', ['odom_topic:=', 'aft_mapped_to_init'],
            '-p', ['odom_frame:=', 'odom'],
            '-p', ['base_frame:=', 'base_link'],
            '-p', ['body_frame:=', 'body'],
            '-p', ['sensor_roll:=', sensor_roll],
            '-p', ['sensor_pitch:=', sensor_pitch],
            '-p', ['sensor_yaw:=', sensor_yaw],
            '-p', ['sensor_x:=', sensor_x],
            '-p', ['sensor_y:=', sensor_y],
            '-p', ['sensor_z:=', sensor_z],
        ],
        output='screen',
    )

    raw_cmd = [
        'python3',
        os.path.join(PERCEPTION, 'cloud_to_odom.py'),
        '--ros-args', '-r', '__node:=raw_scan_cloud',
        '-p', 'input_topic:=/cloud_registered_body',
        '-p', 'output_topic:=/raw_scan_unused_odom',
        '-p', 'odom_frame:=odom',
        '-p', 'body_frame:=body',
        '-p', 'base_frame:=base_link',
        '-p', 'scan_output_topic:=/cloud_raw_scan',
        '-p', 'footprint_half_x:=0.30',
        '-p', 'footprint_half_y:=0.30',
        '-p', 'footprint_margin:=0.02',
        '-p', 'min_radius:=0.32',
        '-p', 'max_radius:=15.0',
    ]
    cloud_to_odom_cmd = [
        'python3',
        os.path.join(PERCEPTION, 'cloud_to_odom.py'),
        '--ros-args',
        '-p', 'input_topic:=/cloud_registered_body',
        '-p', 'output_topic:=/cloud_registered_odom',
        '-p', 'odom_frame:=odom',
        '-p', 'body_frame:=body',
        '-p', 'base_frame:=base_link',
        '-p', 'scan_output_topic:=/cloud_registered_body_scan',
        '-p', 'footprint_half_x:=0.33',
        '-p', 'footprint_half_y:=0.33',
        '-p', 'footprint_margin:=0.02',
        '-p', 'min_radius:=0.35',
        '-p', 'max_radius:=15.0',
    ]
    if (os.environ.get('NAV2027_NEAR_MARKING') == '1' and
            os.environ.get('NAV2027_BODY_DIAMETER_CM') == '60'):
        cloud_to_odom_cmd.extend([
            '-p', 'near_output_topic:=/cloud_marking_near',
            '-p', ['near_min_height:=', scan_min_height],
            '-p', ['near_max_height:=', scan_max_height],
        ])
    cloud_to_odom = ExecuteProcess(
        cmd=cloud_to_odom_cmd,
        output='screen',
    )

    # Keep the collision monitor and clearing on the original scan geometry.
    def make_scan(node_name, cloud_topic, scan_topic, minimum):
        return Node(
            package='pointcloud_to_laserscan',
            executable='pointcloud_to_laserscan_node',
            name=node_name,
            output='screen',
            remappings=[
                ('cloud_in', cloud_topic),
                ('scan', scan_topic),
            ],
            parameters=[{
                # The filtered scan cloud is already expressed in base_link.
                'target_frame': '',
                'min_height': ParameterValue(scan_min_height, value_type=float),
                'max_height': ParameterValue(scan_max_height, value_type=float),
                'angle_min': -3.1415926,
                'angle_max': 3.1415926,
                'angle_increment': 0.008726646,
                'scan_time': 0.1,
                'range_min': minimum,
                'range_max': ParameterValue(scan_range_max, value_type=float),
                'use_inf': True,
                'use_sim_time': False,
            }],
        )

    scan = make_scan('pointcloud_to_laserscan', 'cloud_registered_body_scan', '/scan_marking_input', 0.35)
    raw_scan = make_scan('raw_pointcloud_to_laserscan', 'cloud_raw_scan', '/scan', 0.32)

    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[{
            'yaml_filename': ParameterValue(map_yaml, value_type=str),
            'use_sim_time': False,
        }],
    )

    gicp = Node(
        package='small_gicp_relocalization',
        executable='small_gicp_relocalization_node',
        name='small_gicp_relocalization',
        output='screen',
        parameters=[{
            'prior_pcd_file': ParameterValue(prior_pcd, value_type=str),
            'input_cloud_topic': '/cloud_registered_odom',
            'map_frame': 'map',
            'odom_frame': 'odom',
            # The prior PCD and /cloud_registered_odom are already in odom,
            # so the map->lidar_odom lookup is the identity.
            'base_frame': 'odom',
            'lidar_frame': 'odom',
            'robot_base_frame': 'base_link',
            'num_threads': 4,
            'num_neighbors': 15,
            'global_leaf_size': 0.15,
            'registered_leaf_size': 0.15,
            'max_dist_sq': 0.25,
            'registration_period_ms': 500,
            'max_iterations': 60,
            'quality_min_inliers': 150,
            'quality_min_inlier_ratio': 0.55,
            'quality_max_mean_error': 0.12,
            'quality_max_translation_step': 0.35,
            'quality_max_rotation_step': 0.20,
            'quality_max_abs_z': 0.30,
            'quality_max_roll_pitch': 0.15,
            'quality_max_age_wall': 5.0,
            'quality_allow_bounded_recovery': True,
            'use_sim_time': False,
        }],
        remappings=[('cmd_vel_chassis', '/cmd_vel')],
    )

    # No AMCL in 3D mode: map->odom comes from small_gicp.
    lifecycle = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_localization',
        output='screen',
        parameters=[{
            'autostart': True,
            'node_names': ['map_server'],
            'use_sim_time': False,
        }],
    )

    ld = LaunchDescription()
    for action in env_actions + args:
        ld.add_action(action)
    ld.add_action(livox)
    ld.add_action(point_lio)
    ld.add_action(static_tf)
    ld.add_action(bridge)
    ld.add_action(cloud_to_odom)
    ld.add_action(ExecuteProcess(cmd=raw_cmd, output='screen'))
    ld.add_action(raw_scan)
    ld.add_action(scan)
    ld.add_action(map_server)
    ld.add_action(gicp)
    ld.add_action(lifecycle)
    return ld
