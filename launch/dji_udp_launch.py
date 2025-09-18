from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='dji_ros2',
            executable='dji_udp',
            name='dji_udp_node',
            output='screen',
            parameters=[{
                'namespace': 'dji_namespace'  # Replace with your namespace if needed
            }]
        ),
    ])