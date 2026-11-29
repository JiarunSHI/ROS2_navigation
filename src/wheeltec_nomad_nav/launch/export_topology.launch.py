"""Export an active RTAB-Map graph and its RGB node images."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'output_dir', default_value='/home/wheeltec/robot_data/topologies'
        ),
        DeclareLaunchArgument('overwrite', default_value='false'),
        DeclareLaunchArgument(
            'map_service', default_value='/rtabmap/get_map_data2'
        ),
        DeclareLaunchArgument(
            'node_service', default_value='/rtabmap/get_node_data'
        ),
        Node(
            package='wheeltec_nomad_nav',
            executable='nomad_topology_exporter',
            name='nomad_topology_exporter',
            output='screen',
            parameters=[{
                'output_dir': LaunchConfiguration('output_dir'),
                'overwrite': LaunchConfiguration('overwrite'),
                'map_service': LaunchConfiguration('map_service'),
                'node_service': LaunchConfiguration('node_service'),
            }],
        ),
    ])
