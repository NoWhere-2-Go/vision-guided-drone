"""Bridge the simulated camera into ROS 2, optionally with a viewer.

    ros2 launch vision_landing camera.launch.py
    ros2 launch vision_landing camera.launch.py view:=true   (needs a display)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(get_package_share_directory('vision_landing'),
                          'config', 'camera_bridge.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('view', default_value='false',
                              description='Open an image_view window'),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             name='camera_bridge', parameters=[{'config_file': config}]),
        Node(package='image_view', executable='image_view', name='camera_view',
             remappings=[('image', '/camera/image_raw')],
             condition=IfCondition(LaunchConfiguration('view'))),
    ])
