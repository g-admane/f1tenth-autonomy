from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import ExecuteProcess

def generate_launch_description():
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
        # Launch RViz without a config file – it will open default.
        ExecuteProcess(
            cmd=['rviz2'],
            output='screen'
        )
    ])
