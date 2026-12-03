"""Arranca SLAM Toolbox para mapear con el robot real."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    slam_share = get_package_share_directory('slam_toolbox')
    default_params = os.path.join(
        slam_share, 'config', 'mapper_params_online_async.yaml'
    )
    params_file = RewrittenYaml(
        source_file=LaunchConfiguration('slam_params_file'),
        param_rewrites={
            'base_frame': LaunchConfiguration('base_frame'),
            'odom_frame': LaunchConfiguration('odom_frame'),
            'scan_topic': LaunchConfiguration('scan_topic'),
        },
        convert_types=True,
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'slam_params_file',
            default_value=default_params,
            description='Fichero de parametros de SLAM Toolbox.',
        ),
        DeclareLaunchArgument(
            'base_frame',
            default_value='base_link',
            description='Frame base publicado por el driver.',
        ),
        DeclareLaunchArgument(
            'odom_frame',
            default_value='odom',
            description='Frame de odometria publicado por el driver.',
        ),
        DeclareLaunchArgument(
            'scan_topic',
            default_value='/scan',
            description='Topic LaserScan del lidar.',
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(slam_share, 'launch', 'online_async_launch.py')
            ),
            launch_arguments={
                'slam_params_file': params_file,
                'use_sim_time': 'false',
                'autostart': 'true',
            }.items(),
        ),
    ])
