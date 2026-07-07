from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='robot_nodes',
            executable='publisher_node',
            name='robot_publisher',
            output='screen'
        ),
        Node(
            package='robot_nodes',
            executable='subscriber_node',
            name='robot_subscriber',
            output='screen'
        ),
    ])
