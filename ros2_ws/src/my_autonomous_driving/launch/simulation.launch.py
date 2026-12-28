from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import ExecuteProcess
import os
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    # RViz config file (we'll create this next)
    rviz_config = os.path.join(
        get_package_share_directory('my_autonomous_driving'),
        'config',
        'simulation.rviz'
    )

    return LaunchDescription([
        Node(
            package='my_autonomous_driving',
            executable='simulator_node',
            name='simulator_node',
            output='screen'
        ),
        Node(
            package='my_autonomous_driving',
            executable='controller_node',
            name='controller_node',
            output='screen'
        ),
        ExecuteProcess(
            cmd=['rviz2', '-d', rviz_config],
            output='screen'
        )
    ])
