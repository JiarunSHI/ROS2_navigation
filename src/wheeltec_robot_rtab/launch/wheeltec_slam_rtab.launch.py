import os
from launch.substitutions import LaunchConfiguration
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch import LaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node


def generate_launch_description():

    use_sim_time = LaunchConfiguration('use_sim_time', )
    qos = LaunchConfiguration('qos')
    Localization = LaunchConfiguration('Localization')
    database_path = LaunchConfiguration('database_path')

    bringup_dir = get_package_share_directory('turn_on_wheeltec_robot')
    rtabmap_dir = get_package_share_directory('wheeltec_robot_rtab')

    wheeltec_robot = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(bringup_dir, 'launch','turn_on_wheeltec_robot.launch.py')),
    )
    wheeltec_sensors = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(rtabmap_dir, 'launch', 'wheeltec_sensors.launch.py')
            ),
    )
    parameters={
          # Robot tracking frame. Sensor data is transformed from camera/laser
          # frames to this frame through the static TF tree.
          'frame_id':'base_footprint',
          # Global frame optimized and published by RTAB-Map.
          'map_frame_id':'map',
          # Never delete this file automatically. Use a new path for a new map.
          'database_path':database_path,
          'use_sim_time':use_sim_time,
          'subscribe_rgbd':True,
          'subscribe_scan':True,
          'use_action_for_goal':True,
          'qos_scan':qos,
          'qos_image':qos,
          'qos_imu':qos,
          # RTAB-Map's parameters should be strings:
          'Reg/Strategy':'1',
          'Reg/Force3DoF':'true',
          'RGBD/NeighborLinkRefining':'True',
          # Keep compressed RGB-D data in every database node for topology export.
          'Mem/BinDataKept':'True',
          'Mem/IncrementalMemory':'True',
          'Grid/RangeMin':'0.2', # ignore laser scan points on the robot itself
          # LAB21's weak long-range returns created fan-shaped ghost walls.
          # Keep scan matching and occupancy generation on the reliable range.
          'Icp/RangeMax':'6.0',
          'Grid/RangeMax':'6.0',
          # Allow a modest amount of local drift without admitting loose matches.
          'Icp/MaxCorrespondenceDistance':'0.15',
          # Reject graph constraints that would require a large deformation.
          'RGBD/OptimizeMaxError':'1.5',
          'Grid/Sensor':'0',
          'RGBD/ProximityPathMaxNeighbors':'10',
          'Optimizer/GravitySigma':'0' # Disable imu constraints (we are already in 2D)
    }
    
    remappings=[
          ('odom', '/odom_combined'),
          ('scan', '/scan'),
          ('rgb/image', '/camera/color/image_raw'), 
          ('rgb/camera_info', '/camera/color/camera_info'),
          ('depth/image', '/camera/depth/image_raw')]

    return LaunchDescription([
        wheeltec_robot, wheeltec_sensors,
        # Set env var to print messages to stdout immediately
        #SetEnvironmentVariable('RCUTILS_CONSOLE_STDOUT_LINE_BUFFERED', '1'),

        # Launch arguments
        DeclareLaunchArgument('use_sim_time', default_value='false', description='Use simulation (Gazebo) clock if true'),

        DeclareLaunchArgument('qos',default_value='2',description='General QoS used for sensor input data: 0=system default, 1=Reliable, 2=Best Effort.'),
        DeclareLaunchArgument('Localization', default_value='false', description='Launch in localization mode.'),        
        DeclareLaunchArgument(
            'database_path',
            default_value='/home/wheeltec/.ros/rtabmap.db',
            description='Persistent RTAB-Map database. Use a new path for a new map.'),
        # Nodes to launch
        Node(
            package='rtabmap_sync', executable='rgbd_sync', output='screen',
            parameters=[{
                'approx_sync': True,
                'approx_sync_max_interval': 0.01,
                'use_sim_time': use_sim_time,
                'qos': qos,
            }],
            remappings=remappings),

        # Localization mode:
        Node(
            condition=IfCondition(Localization),
            package='rtabmap_slam', executable='rtabmap', output='screen',
            parameters=[parameters,
              {'Mem/IncrementalMemory':'False',
               'Mem/InitWMWithAllNodes':'True'}],
            remappings=remappings),      
        # SLAM mode:
        Node(
            condition=UnlessCondition(Localization),
            package='rtabmap_slam', executable='rtabmap', output='screen',
            parameters=[parameters],
            remappings=remappings),
           
    ])
