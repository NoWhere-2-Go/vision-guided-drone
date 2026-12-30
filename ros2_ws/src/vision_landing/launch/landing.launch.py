"""Everything but the simulator: DDS agent, camera bridge, marker_node and landing_node.

    ros2 launch vision_landing landing.launch.py
    ros2 launch vision_landing landing.launch.py mode:=track goto_north:=3 goto_east:=-1
    ros2 launch vision_landing landing.launch.py params_file:=/path/to/my.yaml agent:=false

Parameters come from config/landing.yaml (or params_file); the mission arguments below
override it when given. Everything stops when landing_node finishes its mission.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            OpaqueFunction, Shutdown)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

OVERRIDES = ('mode', 'takeoff_altitude', 'goto_north', 'goto_east', 'goto_yaw_deg')


def nodes(context):
    params_file = LaunchConfiguration('params_file').perform(context)
    overrides = {}
    for name in OVERRIDES:
        value = LaunchConfiguration(name).perform(context)
        if value:
            overrides[name] = float(value) if name != 'mode' else value
    return [
        Node(package='vision_landing', executable='marker_node', name='marker_node',
             parameters=[params_file], output='screen'),
        Node(package='vision_landing', executable='landing_node', name='landing_node',
             parameters=[params_file, overrides], output='screen',
             on_exit=Shutdown(reason='landing_node finished')),
    ]


def generate_launch_description():
    share = get_package_share_directory('vision_landing')
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=os.path.join(share, 'config', 'landing.yaml')),
        DeclareLaunchArgument('agent', default_value='true',
                              description='Start MicroXRCEAgent (false if one is already running)'),
        *[DeclareLaunchArgument(name, default_value='', description='Overrides params_file')
          for name in OVERRIDES],
        ExecuteProcess(cmd=['MicroXRCEAgent', 'udp4', '-p', '8888'], name='agent',
                       condition=IfCondition(LaunchConfiguration('agent'))),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'camera.launch.py'))),
        OpaqueFunction(function=nodes),
    ])
