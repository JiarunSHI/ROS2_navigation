import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import (
    AnyLaunchDescriptionSource,
    PythonLaunchDescriptionSource,
)


def generate_launch_description():
    astra_share = get_package_share_directory('astra_camera')
    ldlidar_share = get_package_share_directory('ldlidar_sl_ros2')

    astra_s = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(
            os.path.join(astra_share, 'launch', 'astra.launch.xml')
        ),
        launch_arguments={
            'camera_name': 'camera',
            'depth_registration': 'true',
            'color_depth_synchronization': 'true',
            'enable_color': 'true',
            'enable_depth': 'true',
            'enable_ir': 'false',
            'enable_point_cloud': 'false',
            'enable_colored_point_cloud': 'false',
            'color_width': '320',
            'color_height': '240',
            'color_fps': '15',
            'depth_width': '320',
            'depth_height': '240',
            'depth_fps': '15',
        }.items(),
    )

    lds14 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ldlidar_share, 'launch', 'ld14.launch.py')
        )
    )

    return LaunchDescription([astra_s, lds14])
