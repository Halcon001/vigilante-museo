"""Simulación completa del museo con MVSim o Gazebo."""

import json
import math
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _is_simulator(name):
    return IfCondition(
        PythonExpression(["'", LaunchConfiguration('simulador'), "' == '", name, "'"])
    )


def generate_launch_description():
    share = get_package_share_directory('vigilante_museo')
    simulation_share = os.path.join(share, 'simulation')
    nav2_share = get_package_share_directory('nav2_bringup')
    mvsim_share = get_package_share_directory('mvsim')
    map_mvsim = os.path.join(simulation_share, 'museo_mvsim.yaml')
    map_gazebo = os.path.join(share, 'maps', 'mapa_pasillos_limpio.yaml')
    mvsim_world = os.path.join(simulation_share, 'museo_mvsim.world.xml')
    gazebo_world = os.path.join(simulation_share, 'museo.sdf')
    nav2_mvsim_params = os.path.join(
        simulation_share, 'nav2_params_mvsim.yaml'
    )
    route_file = os.path.join(share, 'config', 'patrulla.json')
    with open(route_file, encoding='utf-8') as archivo:
        pose_casa = json.load(archivo)['pose_casa']

    simulador = LaunchConfiguration('simulador')
    headless = LaunchConfiguration('headless')
    use_rviz = LaunchConfiguration('use_rviz')
    fuera_de_horario = LaunchConfiguration('fuera_de_horario')
    python_expr_gazebo_headless = PythonExpression([
        "'", simulador, "' == 'gazebo' and '", headless, "' == 'true'"
    ])
    python_expr_gazebo_gui = PythonExpression([
        "'", simulador, "' == 'gazebo' and '", headless, "' == 'false'"
    ])

    mvsim_world_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(mvsim_share, 'launch', 'launch_world.launch.py')
        ),
        condition=_is_simulator('mvsim'),
        launch_arguments={
            'world_file': mvsim_world,
            'headless': headless,
            'do_fake_localization': 'False',
            'use_rviz': use_rviz,
        }.items(),
    )
    nav2_mvsim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_share, 'launch', 'bringup_launch.py')
        ),
        condition=_is_simulator('mvsim'),
        launch_arguments={
            'slam': 'False',
            'map': map_mvsim,
            'use_sim_time': 'true',
            'params_file': nav2_mvsim_params,
            'autostart': 'true',
            'use_composition': 'False',
            'use_respawn': 'False',
            'use_localization': 'True',
        }.items(),
    )
    gazebo_headless = ExecuteProcess(
        condition=IfCondition(python_expr_gazebo_headless),
        cmd=['gz', 'sim', '-r', '-s', gazebo_world],
        output='screen',
    )
    gazebo_gui = ExecuteProcess(
        condition=IfCondition(python_expr_gazebo_gui),
        cmd=['gz', 'sim', '-r', gazebo_world],
        output='screen',
    )
    nav2_gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_share, 'launch', 'tb3_simulation_launch.py')
        ),
        condition=_is_simulator('gazebo'),
        launch_arguments={
            'use_simulator': 'False',
            'world': gazebo_world,
            'map': map_gazebo,
            'x_pose': str(pose_casa['x']),
            'y_pose': str(pose_casa['y']),
            'yaw': str(math.radians(pose_casa['yaw_grados'])),
            'headless': headless,
            'use_rviz': use_rviz,
        }.items(),
    )

    vision_simulada = Node(
        package='vigilante_museo',
        executable='simulacion_detecciones',
        name='vision_simulada',
        output='screen',
        parameters=[{'use_sim_time': True}],
    )
    comportamiento_vision = Node(
        package='vigilante_museo',
        executable='comportamiento_vision',
        name='comportamiento_vision',
        output='screen',
        parameters=[{
            'config_file': route_file,
            'fuera_de_horario': ParameterValue(
                fuera_de_horario, value_type=bool
            ),
            'imagenes_seguidas': 5,
            'use_sim_time': True,
        }],
    )
    gestor_alerta = Node(
        package='vigilante_museo',
        executable='gestor_alerta',
        name='gestor_alerta',
        output='screen',
    )
    patrulla = Node(
        package='vigilante_museo',
        executable='bt_guardia',
        name='bt_guardia',
        output='screen',
        parameters=[{
            'fuera_de_horario': ParameterValue(
                fuera_de_horario, value_type=bool
            ),
            'casa': True,
            'use_sim_time': True,
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'simulador',
            default_value='mvsim',
            choices=['mvsim', 'gazebo'],
        ),
        DeclareLaunchArgument(
            'headless', default_value='true', choices=['true', 'false']
        ),
        DeclareLaunchArgument(
            'use_rviz', default_value='false', choices=['true', 'false']
        ),
        DeclareLaunchArgument(
            'fuera_de_horario', default_value='true', choices=['true', 'false']
        ),
        SetEnvironmentVariable('ROS_DOMAIN_ID', '30'),
        SetEnvironmentVariable('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST'),
        SetEnvironmentVariable('GZ_PARTITION', 'museo_vigilante'),
        mvsim_world_launch,
        nav2_mvsim,
        gazebo_headless,
        gazebo_gui,
        nav2_gazebo,
        vision_simulada,
        comportamiento_vision,
        gestor_alerta,
        patrulla,
    ])
