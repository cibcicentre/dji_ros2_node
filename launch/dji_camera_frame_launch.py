from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='dji_ros2',
            executable='dji_camera_frame',
            name='dji_camera_frame',
            output='screen',
            parameters=['params/config.yaml']
        ),
    ])