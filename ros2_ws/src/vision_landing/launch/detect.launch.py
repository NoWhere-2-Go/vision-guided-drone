"""Camera bridge plus marker detection.

    ros2 launch vision_landing detect.launch.py
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('vision_landing')
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'camera.launch.py'))),
        # Simulation time, so its timestamps match landing_node's.
        Node(package='vision_landing', executable='marker_node', name='marker_node',
             parameters=[{'use_sim_time': True}]),
    ])
