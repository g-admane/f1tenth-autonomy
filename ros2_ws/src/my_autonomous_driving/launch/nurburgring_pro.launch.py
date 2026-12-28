import os
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import ExecuteProcess
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    pkg_dir = get_package_share_directory('my_autonomous_driving')
    map_yaml = os.path.join(pkg_dir, 'config', 'maps', 'Nuerburgring_map.yaml')

    # AMCL: now global frame is "map"
    amcl_params = {
        'use_sim_time': False,
        'base_frame_id': 'base_link',
        'global_frame_id': 'map',      # Changed from 'odom'
        'odom_frame_id': 'odom',
        'scan_topic': '/scan',
        'initial_pose_x': 0.0,
        'initial_pose_y': 0.0,
        'initial_pose_a': 0.0,
    }

    return LaunchDescription([
        # 1. Static transform: map -> odom (identity, so they overlap)
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='map_to_odom_broadcaster',
            arguments=['0', '0', '0', '0', '0', '0', 'map', 'odom']
        ),

        # 2. Map Server
        Node(
            package='nav2_map_server',
            executable='map_server',
            name='map_server',
            parameters=[{'yaml_filename': map_yaml, 'use_sim_time': False}],
            output='screen'
        ),

        # 3. AMCL
        Node(
            package='nav2_amcl',
            executable='amcl',
            name='amcl',
            parameters=[amcl_params],
            output='screen'
        ),

        # 4. Lifecycle Manager (auto‑activates map_server and amcl)
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager',
            parameters=[
                {'use_sim_time': False},
                {'autostart': True},
                {'node_names': ['map_server', 'amcl']}
            ],
            output='screen'
        ),

        # 5. Simulator
        Node(
            package='my_autonomous_driving',
            executable='simulator_node',
            name='simulator_node',
            output='screen'
        ),

        # 6. Controller
        Node(
            package='my_autonomous_driving',
            executable='controller_node',
            name='controller_node',
            output='screen'
        ),

        # 7. RViz with a pre‑made config (create this file in the next step)
        ExecuteProcess(
            cmd=['rviz2', '-d', os.path.join(pkg_dir, 'config', 'nurburgring.rviz')],
            output='screen'
        )
    ])
