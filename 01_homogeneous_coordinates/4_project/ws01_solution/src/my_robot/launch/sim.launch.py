"""Start Gazebo with the robot and the red box. Add gui:=false for no window."""
# world:=<file> picks another world (misc/film01.sh uses one with a camera)
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('my_robot')
    gz_launch = os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')
    world = os.path.join(share, 'worlds', 'red_box.sdf')
    urdf = Command(['xacro ', os.path.join(share, 'urdf', 'my_robot.urdf.xacro')])
    no_window = PythonExpression(["'' if '", LaunchConfiguration('gui'), "' == 'true' else '-s '"])
    sim_time = {'use_sim_time': True}

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('world', default_value=world),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(gz_launch),
            launch_arguments={'gz_args': [no_window, '-r ', LaunchConfiguration('world')], 'on_exit_shutdown': 'true'}.items()),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[sim_time, {'robot_description': ParameterValue(urdf, value_type=str)}]),
        Node(package='ros_gz_sim', executable='create',
             arguments=['-topic', 'robot_description', '-name', 'my_robot', '-z', '0.01']),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             parameters=[sim_time, {'config_file': os.path.join(share, 'config', 'bridge.yaml')}]),
        # Tells tf2 where the red box is, so we can check our own answer against it
        Node(package='tf2_ros', executable='static_transform_publisher', parameters=[sim_time],
             arguments=['--x', '2', '--y', '1', '--frame-id', 'odom', '--child-frame-id', 'red_box']),
    ])
