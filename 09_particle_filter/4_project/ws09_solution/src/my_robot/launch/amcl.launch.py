"""Nav2 AMCL on my recording:  ros2 launch my_robot amcl.launch.py drive:=drive1 map:=house.yaml"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, RegisterEventHandler, TimerAction
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    settings = os.path.join(get_package_share_directory('my_robot'), 'config', 'amcl.yaml')
    sim_time = {'use_sim_time': True}
    play = ExecuteProcess(cmd=['ros2', 'bag', 'play', LaunchConfiguration('drive')], output='screen')
    return LaunchDescription([
        DeclareLaunchArgument('drive'),
        DeclareLaunchArgument('map'),
        Node(package='nav2_map_server', executable='map_server', parameters=[sim_time, {'yaml_filename': LaunchConfiguration('map')}]),
        Node(package='nav2_amcl', executable='amcl', parameters=[settings, sim_time]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             parameters=[{'autostart': True, 'bond_timeout': 0.0, 'node_names': ['map_server', 'amcl']}]),
        Node(package='my_robot', executable='amcl_logger', output='screen'),
        TimerAction(period=5.0, actions=[play]),  # first let AMCL start
        RegisterEventHandler(OnProcessExit(target_action=play, on_exit=[EmitEvent(event=Shutdown())])),
    ])
