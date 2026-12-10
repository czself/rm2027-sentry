"""RM2027 真机走廊 Nav2 启动。

只启动导航服务，不启动仿真、不启动感知、不发送目标。
感知侧需提供：TF map->odom->base_link->front_mid360、/odometry、/scan、/map。
速度链路：velocity_smoother -> cmd_vel_smoothed -> collision_monitor -> /cmd_vel。
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    here = os.path.dirname(os.path.realpath(__file__))
    params_file = os.path.join(here, 'nav2_params_corridor_real.yaml')
    bt_xml = os.path.join(here, 'nav2_corridor_bt.xml')

    map_arg = DeclareLaunchArgument(
        'map',
        default_value='',
        description='可选地图 YAML。留空时假设感知/其他节点已发布 /map；'
                    '填写时由 nav2_map_server 读取该文件并发布 /map。')

    def launch_setup(context, *args, **kwargs):
        map_yaml = LaunchConfiguration('map').perform(context)

        nodes: list = [
            Node(
                package='nav2_controller',
                executable='controller_server',
                name='controller_server',
                output='screen',
                parameters=[params_file],
                remappings=[('cmd_vel', 'cmd_vel_nav')],
            ),
            Node(
                package='nav2_smoother',
                executable='smoother_server',
                name='smoother_server',
                output='screen',
                parameters=[params_file],
            ),
            Node(
                package='nav2_planner',
                executable='planner_server',
                name='planner_server',
                output='screen',
                parameters=[params_file],
            ),
            Node(
                package='nav2_behaviors',
                executable='behavior_server',
                name='behavior_server',
                output='screen',
                parameters=[params_file],
                remappings=[('cmd_vel', 'cmd_vel_nav')],
            ),
            Node(
                package='nav2_bt_navigator',
                executable='bt_navigator',
                name='bt_navigator',
                output='screen',
                parameters=[
                    params_file,
                    {'use_sim_time': False,
                     'default_nav_to_pose_bt_xml': bt_xml,
                     'default_nav_through_poses_bt_xml': os.path.join(here, 'nav2_corridor_through_bt.xml')},
                ],
            ),
            Node(
                package='nav2_waypoint_follower',
                executable='waypoint_follower',
                name='waypoint_follower',
                output='screen',
                parameters=[params_file],
            ),
            ExecuteProcess(
                cmd=[
                    'python3',
                    os.path.join(os.path.dirname(here), 'tools', 'spin_cmd_mixer.py'),
                    '--ros-args',
                    '-p', 'input_topic:=cmd_vel_nav',
                    '-p', 'output_topic:=cmd_vel_spin',
                    '-p', 'spin_wz:=0.0',
                ],
                output='screen',
            ),
            Node(
                package='nav2_velocity_smoother',
                executable='velocity_smoother',
                name='velocity_smoother',
                output='screen',
                parameters=[params_file],
                remappings=[
                    ('cmd_vel', 'cmd_vel_spin'),
                    # 只发布 cmd_vel_smoothed，最终 /cmd_vel 由 collision_monitor 输出。
                    ('cmd_vel_smoothed', 'cmd_vel_smoothed'),
                ],
            ),
            Node(
                package='nav2_collision_monitor',
                executable='collision_monitor',
                name='collision_monitor',
                output='screen',
                parameters=[params_file],
            ),
            Node(
                package='nav2_lifecycle_manager',
                executable='lifecycle_manager',
                name='lifecycle_manager_navigation',
                output='screen',
                parameters=[{
                    'autostart': True,
                    'node_names': [
                        'controller_server',
                        'smoother_server',
                        'planner_server',
                        'behavior_server',
                        'bt_navigator',
                        'waypoint_follower',
                        'velocity_smoother',
                        'collision_monitor',
                    ],
                    'use_sim_time': False,
                }],
            ),
        ]

        if map_yaml:
            nodes.extend([
                LogInfo(msg=f'[real_nav2] starting map_server with {map_yaml}'),
                Node(
                    package='nav2_map_server',
                    executable='map_server',
                    name='map_server',
                    output='screen',
                    parameters=[{
                        'yaml_filename': map_yaml,
                        'use_sim_time': False,
                        'topic_name': 'map',
                        'frame_id': 'map',
                    }],
                ),
                Node(
                    package='nav2_lifecycle_manager',
                    executable='lifecycle_manager',
                    name='lifecycle_manager_map',
                    output='screen',
                    parameters=[{
                        'autostart': True,
                        'node_names': ['map_server'],
                        'use_sim_time': False,
                    }],
                ),
            ])
        else:
            nodes.append(LogInfo(
                msg='[real_nav2] map:= empty; expecting /map from perception. '
                    'Do not also start another map publisher.'))

        return nodes

    return LaunchDescription([
        map_arg,
        OpaqueFunction(function=launch_setup),
    ])