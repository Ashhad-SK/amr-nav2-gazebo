"""Gazebo Harmonic simulation: warehouse world, robot, ROS<->Gazebo bridge, EKF."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _gz_sim(context):
    pkg = get_package_share_directory('amr_gazebo_nav')
    world = os.path.join(pkg, 'worlds', 'warehouse.sdf')
    headless = LaunchConfiguration('headless').perform(context).lower() == 'true'
    # -r: start running. Headless: server only, no GUI.
    args = f'-r -s --headless-rendering {world}' if headless else f'-r {world}'
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': args}.items())]


def generate_launch_description():
    pkg = get_package_share_directory('amr_gazebo_nav')
    xacro_file = os.path.join(pkg, 'urdf', 'amr.urdf.xacro')
    robot_description = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)

    robot_state_publisher = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}])

    spawn = Node(
        package='ros_gz_sim', executable='create', output='screen',
        arguments=['-name', 'amr', '-topic', 'robot_description',
                   '-x', '0.0', '-y', '0.0', '-z', '0.05'])

    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', output='screen',
        parameters=[{'config_file': os.path.join(pkg, 'config', 'bridge.yaml')}])

    ekf = Node(
        package='robot_localization', executable='ekf_node', name='ekf_filter_node',
        output='screen', parameters=[os.path.join(pkg, 'config', 'ekf.yaml')])

    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false',
                              description='Run Gazebo without the GUI (e.g. in Docker/CI)'),
        OpaqueFunction(function=_gz_sim),
        robot_state_publisher,
        spawn,
        bridge,
        ekf,
    ])
