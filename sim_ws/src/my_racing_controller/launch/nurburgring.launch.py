"""
F1TENTH + Nürburgring baseline launch.

Starts the upstream gym bridge with the packaged Nürburgring map and a Pure
Pursuit controller. Optional arguments add the adaptive LiDAR safety node
and/or RViz.
"""

import csv
import math
import os
import subprocess

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import yaml


def _start_pose(path_file):
    with open(path_file, 'r', newline='') as handle:
        rows = csv.DictReader(handle)
        first = next(rows)
    return float(first['x']), float(first['y']), float(first['psi'])


def _pose_at_s(path_file, target_s):
    with open(path_file, 'r', newline='') as handle:
        rows = list(csv.DictReader(handle))
    points = [(float(row['x']), float(row['y'])) for row in rows]
    distance = 0.0
    best = float('inf')
    best_row = rows[0]
    for index, row in enumerate(rows):
        if index > 0:
            distance += math.hypot(
                points[index][0] - points[index - 1][0],
                points[index][1] - points[index - 1][1],
            )
        if abs(distance - target_s) < best:
            best = abs(distance - target_s)
            best_row = row
    return float(best_row['x']), float(best_row['y']), float(best_row['psi'])


def generate_launch_description():
    project_share = get_package_share_directory('my_racing_controller')
    bridge_share = get_package_share_directory('f1tenth_gym_ros')

    path_file = os.path.join(project_share, 'config', 'nuerburgring_raceline.csv')
    map_name = os.environ.get('F1TENTH_MAP', 'Nuerburgring_map')
    use_opponent = os.environ.get('F1TENTH_OPPONENT', '0') == '1'
    opponent_brake_s = float(os.environ.get('F1TENTH_OPPONENT_BRAKE_S', '0.0'))
    opponent_cutin = os.environ.get('F1TENTH_OPPONENT_CUTIN', '0') == '1'
    use_localization_error = os.environ.get('F1TENTH_LOCALIZATION_ERROR', '0') == '1'
    loc_offset_x = float(os.environ.get('F1TENTH_LOC_OFFSET_X', '0.0'))
    loc_offset_y = float(os.environ.get('F1TENTH_LOC_OFFSET_Y', '0.0'))
    loc_offset_yaw = float(os.environ.get('F1TENTH_LOC_OFFSET_YAW', '0.0'))
    controller_type = os.environ.get('F1TENTH_CONTROLLER', 'pure_pursuit')
    safety_odom_topic = (
        '/localization/odom' if use_localization_error else '/ego_racecar/odom'
    )
    map_base = os.path.join(project_share, 'maps', map_name)
    reference_map = os.path.join(project_share, 'maps', 'Nuerburgring_map.yaml')
    cutin_path_file = os.path.join(project_share, 'config', 'nuerburgring_cutin_raceline.csv')
    bridge_config = os.path.join(bridge_share, 'config', 'sim.yaml')
    use_rviz = LaunchConfiguration('use_rviz')
    use_safety = LaunchConfiguration('use_safety')
    use_map_filter = LaunchConfiguration('use_map_filter')
    rviz_condition = IfCondition(use_rviz)
    safety_condition = IfCondition(use_safety)

    with open(bridge_config, 'r') as handle:
        bridge_params = yaml.safe_load(handle)['bridge']['ros__parameters']

    sx, sy, stheta = _start_pose(path_file)
    bridge_params.update(
        {
            'map_path': map_base,
            'map_img_ext': '.png',
            'num_agent': 2 if use_opponent else 1,
            'sx': sx,
            'sy': sy,
            'stheta': stheta,
            'kb_teleop': False,
        }
    )
    if use_opponent:
        opponent_path = cutin_path_file if opponent_cutin else path_file
        opponent_start_s = 35.0 if opponent_cutin else 40.0
        ox, oy, otheta = _pose_at_s(opponent_path, opponent_start_s)
        bridge_params.update({'sx1': ox, 'sy1': oy, 'stheta1': otheta})

    bridge = Node(
        package='f1tenth_gym_ros',
        executable='gym_bridge',
        name='bridge',
        parameters=[bridge_params],
        output='screen',
    )

    controller = Node(
        package='my_racing_controller',
        executable='pure_pursuit_node',
        name='pure_pursuit_node',
        parameters=[
            {
                'path_file': path_file,
                'odom_topic': '/ego_racecar/odom',
                'drive_topic': '/drive',
                'speed_scale': 0.55,
                'max_speed': 4.0,
                'lookahead_distance': 1.1,
                'lookahead_speed_gain': 0.12,
                'stop_after_laps': 1,
                'controller_type': controller_type,
                'require_safety': ParameterValue(use_safety, value_type=bool),
            }
        ],
        output='screen',
    )

    opponent_controller = Node(
        package='my_racing_controller',
        executable='pure_pursuit_node',
        name='opp_pure_pursuit_node',
        parameters=[
            {
                'path_file': cutin_path_file if opponent_cutin else path_file,
                'odom_topic': '/opp_racecar/odom',
                'drive_topic': '/opp_drive',
                'path_topic': '/opp_tracked_path',
                'speed_scale': 0.15 if opponent_cutin else 0.30,
                'max_speed': 1.2 if opponent_cutin else 2.2,
                'lookahead_distance': 1.0,
                'lookahead_speed_gain': 0.10,
                'stop_after_laps': 1,
                'brake_after_s': opponent_brake_s,
                'require_safety': False,
                'safety_topic': '/opp_unused_safety',
            }
        ],
        condition=IfCondition('true' if use_opponent else 'false'),
        output='screen',
    )

    localization_error_node = Node(
        package='my_racing_controller',
        executable='localization_error_node',
        name='localization_error_node',
        parameters=[
            {
                'input_topic': '/ego_racecar/odom',
                'output_topic': '/localization/odom',
                'offset_x': loc_offset_x,
                'offset_y': loc_offset_y,
                'offset_yaw': loc_offset_yaw,
            }
        ],
        condition=IfCondition('true' if use_localization_error else 'false'),
        output='screen',
    )

    safety_node = Node(
        package='my_racing_controller',
        executable='safety_node',
        name='safety_node',
        parameters=[
            {
                'scan_topic': '/scan',
                'odom_topic': safety_odom_topic,
                'use_map_filter': ParameterValue(use_map_filter, value_type=bool),
                'reference_map': reference_map,
                'front_half_angle_deg': 12.0,
                'max_deceleration': 9.51,
                'reaction_time': 0.05,
                'stop_margin': 0.0,
                'min_stop_distance': 0.6,
                'slow_gap': 0.6,
                'ttc_stop': 0.15,
                'ttc_slow': 0.4,
                'residual_threshold': 0.20,
                'min_cluster_beams': 3,
                'min_speed': 0.4,
                'max_speed': 4.0,
                'scan_timeout': 0.25,
                'odom_timeout': 0.25,
            }
        ],
        condition=safety_condition,
        output='screen',
    )

    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        parameters=[
            {'yaml_filename': map_base + '.yaml', 'topic': 'map', 'frame_id': 'map',
             'use_sim_time': False}
        ],
        condition=rviz_condition,
        output='screen',
    )

    lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_localization',
        parameters=[
            {'autostart': True, 'node_names': ['map_server'], 'use_sim_time': False}
        ],
        condition=rviz_condition,
        output='screen',
    )

    # xacro is invoked with an explicit argv list because this workspace path
    # contains a space ("New Volume"), which a single command string would split.
    robot_description = subprocess.check_output(
        ['xacro', os.path.join(bridge_share, 'launch', 'ego_racecar.xacro')],
        text=True,
    )
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='ego_robot_state_publisher',
        parameters=[{'robot_description': robot_description}],
        remappings=[('/robot_description', 'ego_robot_description')],
        condition=rviz_condition,
        output='screen',
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', os.path.join(project_share, 'config', 'nurburgring.rviz')],
        condition=rviz_condition,
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_rviz', default_value='false'),
        DeclareLaunchArgument('use_safety', default_value='false'),
        DeclareLaunchArgument('use_map_filter', default_value='true'),
        bridge,
        localization_error_node,
        safety_node,
        controller,
        opponent_controller,
        map_server,
        lifecycle_manager,
        robot_state_publisher,
        rviz,
    ])
