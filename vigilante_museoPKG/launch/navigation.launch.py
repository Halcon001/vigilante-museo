"""Arranca localizacion AMCL, Nav2 y la interfaz de comportamientos visuales."""

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from nav2_common.launch import ReplaceString, RewrittenYaml


def _validate_map(context):
    map_path = LaunchConfiguration('map').perform(context)
    if not map_path:
        raise RuntimeError(
            'Falta el argumento obligatorio map:=/ruta/al/mapa.yaml. '
            'Guarda primero un mapa con nav2_map_server map_saver_cli.'
        )
    map_file = Path(map_path).expanduser()
    if not map_file.is_file():
        raise RuntimeError(
            f'No se encuentra el mapa: {map_file}. '
            'Guarda primero un mapa con nav2_map_server map_saver_cli y '
            'lanza con map:=/ruta/al/mapa.yaml.'
        )
    return []


def generate_launch_description():
    nav2_share = get_package_share_directory('nav2_bringup')
    nav2_defaults = ReplaceString(
        source_file=os.path.join(nav2_share, 'params', 'nav2_params.yaml'),
        replacements={
            'max_velocity: [0.5, 0.0, 2.0]':
                'max_velocity: [0.25, 0.0, 0.5]',
            'min_velocity: [-0.5, 0.0, -2.0]':
                'min_velocity: [-0.10, 0.0, -0.5]',
            'max_accel: [2.5, 0.0, 3.2]':
                'max_accel: [0.3, 0.0, 0.8]',
            'max_decel: [-2.5, 0.0, -3.2]':
                'max_decel: [-0.3, 0.0, -0.8]',
        },
    )
    params_file = RewrittenYaml(
        source_file=nav2_defaults,
        param_rewrites={
            'base_frame_id': LaunchConfiguration('base_frame'),
            'robot_base_frame': LaunchConfiguration('base_frame'),
            'odom_frame_id': LaunchConfiguration('odom_frame'),
            'odom_topic': LaunchConfiguration('odom_topic'),
            'scan_topic': LaunchConfiguration('scan_topic'),
            'local_costmap.local_costmap.ros__parameters.global_frame':
                LaunchConfiguration('odom_frame'),
            'behavior_server.ros__parameters.local_frame':
                LaunchConfiguration('odom_frame'),
            'docking_server.ros__parameters.fixed_frame':
                LaunchConfiguration('odom_frame'),
            'local_costmap.local_costmap.ros__parameters.voxel_layer.scan.topic':
                LaunchConfiguration('scan_topic'),
            'global_costmap.global_costmap.ros__parameters.obstacle_layer.scan.topic':
                LaunchConfiguration('scan_topic'),
            'collision_monitor.ros__parameters.scan.topic':
                LaunchConfiguration('scan_topic'),
            'vx_max': LaunchConfiguration('max_linear_velocity'),
            'wz_max': LaunchConfiguration('max_angular_velocity'),
        },
        convert_types=True,
    )
    nav2_launch = os.path.join(nav2_share, 'launch', 'bringup_launch.py')

    return LaunchDescription([
        DeclareLaunchArgument(
            'map',
            default_value='',
            description='Ruta al mapa YAML guardado durante el mapeo.',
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
            'odom_topic',
            default_value='/odom',
            description='Topic de odometria.',
        ),
        DeclareLaunchArgument(
            'scan_topic',
            default_value='/scan',
            description='Topic LaserScan del lidar.',
        ),
        DeclareLaunchArgument(
            'max_linear_velocity',
            default_value='0.25',
            description='Limite conservador de velocidad lineal para MPPI.',
        ),
        DeclareLaunchArgument(
            'max_angular_velocity',
            default_value='0.5',
            description='Limite conservador de velocidad angular para MPPI.',
        ),
        DeclareLaunchArgument(
            'use_rviz',
            default_value='false',
            choices=['true', 'false'],
            description='Abrir RViz para fijar la pose inicial de AMCL.',
        ),
        DeclareLaunchArgument(
            'fuera_de_horario',
            default_value='false',
            choices=['true', 'false'],
            description='Activa la alerta de ropa oscura fuera del horario de apertura.',
        ),
        DeclareLaunchArgument(
            'imagenes_seguidas',
            default_value='5',
            description='Imágenes consecutivas necesarias para confirmar ropa oscura.',
        ),
        OpaqueFunction(function=_validate_map),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(nav2_launch),
            launch_arguments={
                'slam': 'False',
                'map': LaunchConfiguration('map'),
                'use_sim_time': 'false',
                'params_file': params_file,
                'autostart': 'true',
                'use_composition': 'False',
                'use_respawn': 'False',
                'use_localization': 'True',
            }.items(),
        ),
        Node(
            condition=IfCondition(LaunchConfiguration('use_rviz')),
            package='rviz2',
            executable='rviz2',
            arguments=[
                '-d',
                os.path.join(nav2_share, 'rviz', 'nav2_default_view.rviz'),
            ],
            output='screen',
        ),
        Node(
            package='vigilante_museo',
            executable='comportamiento_vision',
            name='comportamiento_vision',
            output='screen',
            parameters=[{
                'topic_detecciones': '/persona/info',
                'topic_persona': '/behavior/person_detected',
                'topic_alerta': '/behavior/dark_clothing_alert',
                'fuera_de_horario': ParameterValue(
                    LaunchConfiguration('fuera_de_horario'),
                    value_type=bool,
                ),
                'imagenes_seguidas': ParameterValue(
                    LaunchConfiguration('imagenes_seguidas'),
                    value_type=int,
                ),
            }],
        ),
    ])
