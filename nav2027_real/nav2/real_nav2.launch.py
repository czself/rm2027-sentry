"""RM2027 真机走廊 Nav2 启动。

只启动导航服务，不启动仿真、不启动感知、不发送目标。
感知侧需提供：TF map->odom->base_link->front_mid360、/odometry、/scan、/map。
速度链路：velocity_smoother -> 混控失能保护 -> collision_monitor -> /cmd_vel。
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

    isolation_arg = DeclareLaunchArgument(
        'isolate_output', default_value='false', choices=['true', 'false'],
        description='Send collision monitor output to a diagnostic topic only.')
    trial_arg = DeclareLaunchArgument(
        'trial_output', default_value='false', choices=['true', 'false'],
        description='Limit translation and send only to /nav_trial/cmd_vel.')
    dual_arg = DeclareLaunchArgument(
        'dual_scan', default_value='false', choices=['true', 'false'],
        description='Use 3D-supported obstacle marking, keeping /scan for clearing and collision_monitor.')
    scan_arg = DeclareLaunchArgument(
        'compare_scan', default_value='false', choices=['true', 'false'],
        description='Compare weak near returns in isolated costmaps only.')

    def launch_setup(context, *args, **kwargs):
        selected_bt_xml = bt_xml
        isolate = LaunchConfiguration('isolate_output').perform(context) == 'true'
        trial = LaunchConfiguration('trial_output').perform(context) == 'true'
        compare = LaunchConfiguration('compare_scan').perform(context) == 'true'
        dual = LaunchConfiguration('dual_scan').perform(context) == 'true'
        if dual and (compare or isolate or trial):
            raise ValueError('Production marking and isolated modes cannot be combined')
        if compare and not isolate:
            raise ValueError('compare_scan requires isolate_output:=true')
        if trial and isolate:
            raise ValueError('Select exactly one isolated output')
        monitor_remaps = []
        smoother_params = [params_file]
        gain_fix = os.environ.get("NAV2027_NAV_GAIN_FIX") == "1"
        if gain_fix:
            gain_file = os.path.join(here, "nav_gain_sqrt2.yaml")
            smoother_params.append(gain_file)
        if isolate:
            monitor_remaps = [('/cmd_vel', '/nav_diagnostic/cmd_vel')]
        if trial:
            monitor_remaps = [('/cmd_vel', '/nav_trial/cmd_vel')]
            # Limit before collision_monitor so slowdown still halves the command.
            # The diagonal limit is sqrt(2) * 0.105 = 0.1485 m/s.
            smoother_params.append({
                'max_velocity': [0.105, 0.105, 0.0],
                'min_velocity': [-0.105, -0.105, 0.0],
                'velocity_timeout': 0.15,
            })
        map_yaml = LaunchConfiguration('map').perform(context)

        costmap_params = [params_file]
        fine_grid = os.environ.get('NAV2027_FINE_GRID') == '1'
        if fine_grid:
            costmap_params.append(os.path.join(here, 'fine_grid_1cm.yaml'))
        if os.environ.get('NAV2027_BODY_DIAMETER_CM') == '60':
            costmap_params.append(os.path.join(here, 'footprint_60cm.yaml'))
            print('[real_nav2] 60 cm body profile: footprint_60cm.yaml', flush=True)
        near_marking_enabled = (
            dual and
            os.environ.get('NAV2027_NEAR_MARKING') == '1' and
            os.environ.get('NAV2027_BODY_DIAMETER_CM') == '60')
        if near_marking_enabled:
            costmap_params.append(os.path.join(here, 'near_marking.yaml'))
            if fine_grid:
                selected_bt_xml = os.path.join(
                    here, 'nav2_corridor_refresh_bt.xml')
        # Keep the original raw observations for 2D and unfiltered diagnostics.
        scan_remaps = [] if dual or compare else [('/scan_marking', '/scan')]
        split_global = dual and gain_fix
        planner_remaps = [('/scan_marking', '/scan_marking_global')] if split_global else scan_remaps
        if compare:
            costmap_params.append(os.path.join(here, 'diagnostic_scan.yaml'))
        planner_params = list(costmap_params)
        if near_marking_enabled and fine_grid:
            planner_params.append({'GridBased.tolerance': 0.0})

        # NAV2027_CONTROL_TRIAL=1 applies the optional straight-cruise trial
        # only to controller_server; trial_output low-speed mode stays untouched.
        control_trial = (
            os.environ.get('NAV2027_CONTROL_TRIAL') == '1' and not trial)
        controller_params = list(costmap_params)
        if control_trial:
            controller_params.append({
                'FollowPath.straight_cruise_speed': 0.80,
                'FollowPath.approach_velocity_scaling_dist': 0.55,
                'FollowPath.steering_response_s': 0.30,
            })

        if gain_fix:
            controller_params.append(gain_file)
            planner_params.append(gain_file)

        nodes: list = [
            Node(
                package='nav2_controller',
                executable='controller_server',
                name='controller_server',
                output='screen',
                parameters=controller_params,
                remappings=scan_remaps + [('cmd_vel', 'cmd_vel_nav')],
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
                parameters=planner_params,
                remappings=planner_remaps,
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
                     'default_nav_to_pose_bt_xml': selected_bt_xml,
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
                    # Total correction is -2.44 degrees at +3.4 rad/s.
                    '-p', 'phase_lead_s:=0.0125' if gain_fix else 'phase_lead_s:=0.0',
                ],
                output='screen',
            ),
            Node(
                package='nav2_velocity_smoother',
                executable='velocity_smoother',
                name='velocity_smoother',
                output='screen',
                parameters=smoother_params,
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
                remappings=monitor_remaps + [('cmd_vel_smoothed', 'cmd_vel_guarded')],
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

        if dual or compare:
            topic = '/scan_marking' if dual else '/nav_probe/scan'
            nodes.insert(0, ExecuteProcess(
                cmd=['python3', os.path.join(os.path.dirname(here), 'tools',
                                             'compare_nav_scan.py'),
                     '--ros-args', '-p', 'marking_topic:=' + topic,
                     '-p', 'split_global:=' + str(split_global).lower()],
                output='screen'))

        if fine_grid:
            nodes.insert(0, ExecuteProcess(
                cmd=['python3', os.path.join(os.path.dirname(here), 'tools',
                                             'fine_static_map.py')],
                output='screen'))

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
        isolation_arg,
        trial_arg,
        scan_arg,
        dual_arg,
        OpaqueFunction(function=launch_setup),
    ])
