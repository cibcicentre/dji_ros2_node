from setuptools import setup
import os

package_name = 'dji_ros2'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    py_modules=[
        'dji_ros2.dji_udp',
        'dji_ros2.dji_camera_frame',
        'dji_ros2.dji_rtmp_ros',
        'dji_ros2.dji_tcp',
    ],
    package_data={
        package_name: ['params/config.yaml'],
    },
    data_files=[
        (os.path.join('share', package_name, 'launch'), [
            'launch/dji_udp_launch.py',
            'launch/dji_camera_frame_launch.py',
            'launch/dji_rtmp_ros_launch.py',
            'launch/dji_tcp_launch.py',
            'launch/dji_launch.py',
        ]),
        (os.path.join('share', 'ament_index', 'resource_index', 'packages'), [
            'resource/' + package_name,
        ]),
        (os.path.join('share', package_name), ['package.xml']),
    ],
    install_requires=['setuptools', 'dji_ros2_utility'],
    zip_safe=True,
    maintainer='Your Name',
    maintainer_email='your.email@example.com',
    description='ROS2 package for DJI WebSocket and UDP integration',
    license='Apache License 2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'dji_udp = dji_ros2.dji_udp:main',
            'dji_camera_frame = dji_ros2.dji_camera_frame:main',
            'dji_rtmp_ros = dji_ros2.dji_rtmp_ros:main',
            'dji_tcp = dji_ros2.dji_tcp:main',
        ],
    },
)
