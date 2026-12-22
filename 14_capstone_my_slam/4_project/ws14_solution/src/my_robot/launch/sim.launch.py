"""Gazebo, the robot in the house, the noisy sensors and my filter.

robot:=my_robot or leo     gui:=false for no window
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = get_package_share_directory('my_robot')
    gz_launch = os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')
    world = os.path.join(share, 'worlds', 'house.sdf')
    robot = LaunchConfiguration('robot')
    urdf = Command(['xacro ', PathJoinSubstitution([share, 'urdf', robot]), '.urdf.xacro'])
    no_window = PythonExpression(["'' if '", LaunchConfiguration('gui'), "' == 'true' else '-s '"])
    sim_time = {'use_sim_time': True}

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('robot', default_value='my_robot', choices=['my_robot', 'leo']),
        DeclareLaunchArgument('slip', default_value='0.1'),
        # So Gazebo finds the meshes of the Leo Rover
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', PathJoinSubstitution([
            FindPackageShare(PythonExpression(["'leo_description' if '", robot, "' == 'leo' else 'my_robot'"])), '..'])),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(gz_launch),
            launch_arguments={'gz_args': [no_window, '-r ', world], 'on_exit_shutdown': 'true'}.items()),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[sim_time, {'robot_description': ParameterValue(urdf, value_type=str)}]),
        Node(package='ros_gz_sim', executable='create',
             arguments=['-topic', 'robot_description', '-name', 'robot', '-z', '0.01']),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             parameters=[sim_time, {'config_file': os.path.join(share, 'config', 'bridge.yaml')}]),
        Node(package='my_robot', executable='noisy_sensors',
             parameters=[{'slip': ParameterValue(LaunchConfiguration('slip'), value_type=float)}]),
        Node(package='my_robot', executable='my_filter'),
    ])
