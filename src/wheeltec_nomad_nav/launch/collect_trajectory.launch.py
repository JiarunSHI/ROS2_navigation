"""Collect one synchronized RGB/odometry trajectory for NoMaD training."""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import os


def generate_launch_description():
    package_share = get_package_share_directory('wheeltec_nomad_nav')
    default_params = os.path.join(package_share, 'config', 'collector.yaml')

    params_file = LaunchConfiguration('params_file')
    output_root = LaunchConfiguration('output_root')
    trajectory_name = LaunchConfiguration('trajectory_name')

    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default_params),
        DeclareLaunchArgument(
            'output_root', default_value='/home/wheeltec/robot_data/datasets'
        ),
        DeclareLaunchArgument('trajectory_name', default_value=''),
        Node(
            package='wheeltec_nomad_nav',
            executable='nomad_trajectory_collector',
            name='nomad_trajectory_collector',
            output='screen',
            parameters=[
                params_file,
                {
                    'output_root': output_root,
                    'trajectory_name': trajectory_name,
                },
            ],
        ),
    ])
