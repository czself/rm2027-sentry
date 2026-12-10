#!/usr/bin/env python3
"""Real corridor mapping: inverted Mid-360 + Point-LIO + slam_toolbox.

Launch:
  source /opt/ros/humble/setup.bash
  source ~/livox_ws/install/setup.bash
  ros2 launch ~/nav2027_real/perception/real_mapping.launch.py

Same sensor frontend as real_localization.launch.py, but map->odom is produced
by slam_toolbox instead of AMCL.  Save the map afterwards with the usual
slam_toolbox / map_saver services.

TF:
  map -> odom            (slam_toolbox)
  odom -> base_link      (odom_base_bridge, 2D projection)
  base_link -> body      (odom_base_bridge, dynamic residual)
  base_link -> front_mid360 (static, inverted mounting, default roll=pi)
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
DEFAULT_LIVOX_JSON = os.path.join(
    LIVOX_INSTALL, 'livox_ros_driver2', 'share', 'livox_ros_driver2',
    'config', 'MID360s_config.json')


def _path(*entries):
    return os.pathsep.join(
        [entry for entry in entries if entry])


def generate_launch_description():
    point_lio_cfg = LaunchConfiguration('point_lio_cfg')
    livox_config = LaunchConfiguration('livox_config')
    slam_params = LaunchConfiguration('slam_params')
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
        SetEnvironmentVariable('ROS_DOMAIN_ID', '0'),
        SetEnvironmentVariable(
            'AMENT_PREFIX_PATH',
            _path(LIVOX_DRIVER_PREFIX, POINT_LIO_PREFIX,
                  NATIVE_WS, NATIVE_DEPS,
                  os.environ.get('AMENT_PREFIX_PATH', ''))),
        SetEnvironmentVariable(
            'LD_LIBRARY_PATH',
            _path(os.path.join(LIVOX_INSTALL, 'lib'),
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
            'point_lio_cfg',
            default_value=os.path.join(PERCEPTION,
                                       'point_lio_mid360_real.yaml')),
        DeclareLaunchArgument(
            'livox_config', default_value=DEFAULT_LIVOX_JSON),
        DeclareLaunchArgument(
            'slam_params',
            default_value=os.path.join(PERCEPTION,
                                       'slam_corridor_real.yaml')),
        DeclareLaunchArgument(
            'sensor_roll', default_value='3.141592653589793',
            description='base_link -> front_mid360 roll; pi = upside down'),
        DeclareLaunchArgument('sensor_pitch', default_value='0.0'),
        DeclareLaunchArgument(
            'sensor_yaw', default_value='-1.5019',
            description='measured lidar yaw offset vs gimbal forward'),
        DeclareLaunchArgument(
            'sensor_x', default_value='0.0',
            description='lidar x relative to base_link'),
        DeclareLaunchArgument(
            'sensor_y', default_value='0.0',
            description='lidar y relative to base_link'),
        DeclareLaunchArgument(
            'sensor_z', default_value='0.53',
            description='measured lidar height above base_link'),
        DeclareLaunchArgument('scan_min_height', default_value='0.18'),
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
        parameters=[point_lio_cfg],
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

    scan = Node(
        package='pointcloud_to_laserscan',
        executable='pointcloud_to_laserscan_node',
        name='pointcloud_to_laserscan',
        output='screen',
        remappings=[
            ('cloud_in', 'cloud_registered_body'),
            ('scan', '/scan'),
        ],
        parameters=[{
            'target_frame': 'base_link',
            'min_height': ParameterValue(scan_min_height, value_type=float),
            'max_height': ParameterValue(scan_max_height, value_type=float),
            'angle_min': -3.1415926,
            'angle_max': 3.1415926,
            'angle_increment': 0.008726646,
            'scan_time': 0.1,
            'range_min': 0.35,
            'range_max': ParameterValue(scan_range_max, value_type=float),
            'use_inf': True,
            'use_sim_time': False,
        }],
    )

    slam = Node(
        package='slam_toolbox',
        executable='sync_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[slam_params],
    )

    ld = LaunchDescription()
    for action in env_actions + args:
        ld.add_action(action)
    ld.add_action(livox)
    ld.add_action(point_lio)
    ld.add_action(static_tf)
    ld.add_action(bridge)
    ld.add_action(scan)
    ld.add_action(slam)
    return ld