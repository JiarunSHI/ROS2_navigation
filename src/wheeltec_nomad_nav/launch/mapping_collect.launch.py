"""Start one persistent RTAB-Map mapping and NoMaD collection session."""

from datetime import datetime
import json
import os
from pathlib import Path
import re

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def _session_actions(context):
    data_root = Path(os.path.expandvars(os.path.expanduser(
        LaunchConfiguration('data_root').perform(context)
    )))
    session_name = LaunchConfiguration('session_name').perform(context).strip()
    if not session_name:
        session_name = datetime.now().strftime('mapping_%Y%m%d_%H%M%S')
    if not re.fullmatch(r'[A-Za-z0-9_-]+', session_name):
        raise RuntimeError(
            'session_name may contain only letters, digits, underscore and hyphen'
        )

    session_dir = data_root / 'sessions' / session_name
    if session_dir.exists() and any(session_dir.iterdir()):
        raise RuntimeError(
            f'Session already contains data: {session_dir}. '
            'Choose a new session_name to protect the existing database.'
        )

    database_dir = session_dir / 'database'
    dataset_dir = session_dir / 'dataset'
    map_dir = session_dir / 'nav2_map'
    topology_dir = session_dir / 'topology'
    for path in (database_dir, dataset_dir, map_dir, topology_dir):
        path.mkdir(parents=True, exist_ok=True)

    manifest = {
        'format': 'wheeltec_mapping_session_v1',
        'session_name': session_name,
        'started_at': datetime.now().astimezone().isoformat(),
        'database': str(database_dir / 'rtabmap.db'),
        'dataset_root': str(dataset_dir),
        'nav2_map_prefix': str(map_dir / 'map'),
        'topology': str(topology_dir / 'topology.json'),
    }
    (session_dir / 'session.json').write_text(
        json.dumps(manifest, indent=2) + '\n', encoding='utf-8'
    )

    rtab_share = get_package_share_directory('wheeltec_robot_rtab')
    nomad_share = get_package_share_directory('wheeltec_nomad_nav')
    mapping = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(rtab_share, 'launch', 'wheeltec_slam_rtab.launch.py')
        ),
        launch_arguments={
            'Localization': 'false',
            'database_path': str(database_dir / 'rtabmap.db'),
            'use_sim_time': LaunchConfiguration('use_sim_time').perform(context),
        }.items(),
    )
    collector = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nomad_share, 'launch', 'collect_trajectory.launch.py')
        ),
        launch_arguments={
            'output_root': str(dataset_dir),
            'trajectory_name': LaunchConfiguration('trajectory_name').perform(context),
        }.items(),
    )
    return [
        LogInfo(msg=f'Mapping session directory: {session_dir}'),
        LogInfo(msg=f'RTAB-Map database: {database_dir / "rtabmap.db"}'),
        LogInfo(msg=f'NoMaD dataset root: {dataset_dir}'),
        mapping,
        collector,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'data_root', default_value='/home/wheeltec/robot_data'
        ),
        DeclareLaunchArgument(
            'session_name',
            default_value='',
            description='Unique run name; blank creates a timestamped name.',
        ),
        DeclareLaunchArgument(
            'trajectory_name', default_value='trajectory_0001'
        ),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        OpaqueFunction(function=_session_actions),
    ])
