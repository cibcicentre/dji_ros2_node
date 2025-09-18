from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='dji_ros2',
            executable='dji_tcp',
            name='dji_tcp',
            output='screen',
            parameters=['params/config.yaml']
        )
    ])