from launch import LaunchDescription
from launch_ros.actions import Node
import os

def generate_launch_description():
    # Define the path to the configuration file
    config_path = os.path.join(
        os.path.dirname(__file__), '..', 'params', 'config.yaml'
    )

    return LaunchDescription([
        # Node for dji_rtmp
        Node(
            package='dji_ros2',
            executable='dji_rtmp_ros',
            name='dji_rtmp_ros',
            output='log',
            parameters=[config_path]
        ),
        # Node for dji_udp
        Node(
            package='dji_ros2',
            executable='dji_udp',
            name='dji_udp',
            output='screen',
            parameters=[config_path]
        ),
        # Node for dji_tcp
        Node(
            package='dji_ros2',
            executable='dji_tcp',
            name='dji_tcp',
            output='screen',
            parameters=[config_path]
        )
    ])