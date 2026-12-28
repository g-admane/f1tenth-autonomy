"""
Headless F1TENTH + Nürburgring baseline launch.

Starts the upstream gym bridge with the project-owned Nürburgring map and a
Pure Pursuit controller. RViz and Nav2 are intentionally absent from this
first baseline so the closed-loop dynamics can be verified in isolation.
"""

import csv
import os
import subprocess

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


def _start_pose(path_file):
    with open(path_file, 'r', newline='') as handle:
        rows = csv.DictReader(handle)
        first = next(rows)
    return float(first['x']), float(first['y']), float(first['psi'])


def generate_launch_description():
    project_share = get_package_share_directory('my_racing_controller')
    bridge_share = get_package_share_directory('f1tenth_gym_ros')

    path_file = os.path.join(project_share, 'config', 'nuerburgring_raceline.csv')
    map_base = os.path.join(project_share, 'maps', 'Nuerburgring_map')
    bridge_config = os.path.join(bridge_share, 'config', 'sim.yaml')
    use_rviz = LaunchConfiguration('use_rviz')
    rviz_condition = IfCondition(use_rviz)

    with open(bridge_config, 'r') as handle:
        bridge_params = yaml.safe_load(handle)['bridge']['ros__parameters']

    sx, sy, stheta = _start_pose(path_file)
    bridge_params.update(
        {
            'map_path': map_base,
            'map_img_ext': '.png',
            'num_agent': 1,
            'sx': sx,
            'sy': sy,
            'stheta': stheta,
            'kb_teleop': False,
        }
    )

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
            }
        ],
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
        bridge,
        controller,
        map_server,
        lifecycle_manager,
        robot_state_publisher,
        rviz,
    ])
