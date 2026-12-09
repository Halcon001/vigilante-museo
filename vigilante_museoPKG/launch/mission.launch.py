"""Arranque integrado del sistema para el robot real."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('vigilante_museo')
    map_default = os.path.join(share, 'maps', 'mapa_pasillos_limpio.yaml')
    route_default = os.path.join(share, 'config', 'patrulla.json')

    argumentos = [
        DeclareLaunchArgument('map', default_value=map_default),
        DeclareLaunchArgument('topic_rgb', default_value='/image_raw/compressed'),
        DeclareLaunchArgument('topic_scan', default_value='/scan_filtered'),
        DeclareLaunchArgument('ventana', default_value='false'),
        DeclareLaunchArgument(
            'fuera_de_horario',
            default_value='false',
            choices=['true', 'false'],
        ),
        DeclareLaunchArgument('imagenes_seguidas', default_value='5'),
        DeclareLaunchArgument(
            'patrulla', default_value='true', choices=['true', 'false']
        ),
        DeclareLaunchArgument('config_file', default_value=route_default),
        DeclareLaunchArgument('vueltas', default_value='0'),
        DeclareLaunchArgument('inicio', default_value=''),
        DeclareLaunchArgument(
            'casa', default_value='false', choices=['true', 'false']
        ),
        DeclareLaunchArgument(
            'use_rviz', default_value='false', choices=['true', 'false']
        ),
        DeclareLaunchArgument('vision_timeout_sec', default_value='1.0'),
    ]

    detector = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(share, 'launch', 'detector_personas.launch.py')
        ),
        launch_arguments={
            'topic_rgb': LaunchConfiguration('topic_rgb'),
            'topic_scan': LaunchConfiguration('topic_scan'),
            'ventana': LaunchConfiguration('ventana'),
        }.items(),
    )
    navegacion = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(share, 'launch', 'navigation.launch.py')
        ),
        launch_arguments={
            'map': LaunchConfiguration('map'),
            'scan_topic': LaunchConfiguration('topic_scan'),
            'use_rviz': LaunchConfiguration('use_rviz'),
            'fuera_de_horario': LaunchConfiguration('fuera_de_horario'),
            'imagenes_seguidas': LaunchConfiguration('imagenes_seguidas'),
        }.items(),
    )
    gestor_alerta = Node(
        package='vigilante_museo',
        executable='gestor_alerta',
        name='gestor_alerta',
        output='screen',
    )
    posicion_persona = Node(
        package='vigilante_museo',
        executable='posicion_persona_mapa',
        name='posicion_persona_mapa',
        output='screen',
    )
    patrulla = Node(
        condition=IfCondition(LaunchConfiguration('patrulla')),
        package='vigilante_museo',
        executable='bt_guardia',
        name='bt_guardia',
        output='screen',
        parameters=[{
            'config_file': LaunchConfiguration('config_file'),
            'fuera_de_horario': ParameterValue(
                LaunchConfiguration('fuera_de_horario'), value_type=bool
            ),
            'vueltas': ParameterValue(
                LaunchConfiguration('vueltas'), value_type=int
            ),
            'inicio': LaunchConfiguration('inicio'),
            'casa': ParameterValue(
                LaunchConfiguration('casa'), value_type=bool
            ),
            'vision_timeout_sec': ParameterValue(
                LaunchConfiguration('vision_timeout_sec'), value_type=float
            ),
            'use_sim_time': False,
        }],
    )

    return LaunchDescription([
        *argumentos,
        detector,
        navegacion,
        gestor_alerta,
        posicion_persona,
        patrulla,
    ])
