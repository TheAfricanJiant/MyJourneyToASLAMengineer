"""slam_toolbox on my recording:  ros2 launch my_robot toolbox.launch.py drive:=drive1"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, IncludeLaunchDescription, RegisterEventHandler, TimerAction
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    toolbox = os.path.join(get_package_share_directory('slam_toolbox'), 'launch', 'online_sync_launch.py')
    settings = os.path.join(get_package_share_directory('my_robot'), 'config', 'toolbox.yaml')
    play = ExecuteProcess(cmd=['ros2', 'bag', 'play', LaunchConfiguration('drive')], output='screen')
    return LaunchDescription([
        DeclareLaunchArgument('drive'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(toolbox),
                                 launch_arguments={'slam_params_file': settings, 'use_sim_time': 'true'}.items()),
        Node(package='my_robot', executable='toolbox_logger', output='screen'),
        TimerAction(period=4.0, actions=[play]),
        # 4 s after the drive: time for the last map
        RegisterEventHandler(OnProcessExit(target_action=play, on_exit=[
            TimerAction(period=4.0, actions=[EmitEvent(event=Shutdown())])])),
    ])
