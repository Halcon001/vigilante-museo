"""
Arranque conjunto (versión inicial) del Vigilante del museo en el PC.

Lanza en paralelo, desde el paquete:
  - detector_personas      (YOLO + láser)  -> /persona/info, /persona/detectada, ...
  - comportamiento_vision  (alerta de ropa oscura) -> /behavior/person_detected,
                                                      /behavior/dark_clothing_alert
  - gestor_alerta          (mensaje + pitidos de alerta)

NO lanza Nav2, mapa, AMCL ni seguir_waypoints (todavía no se usan). El robot se mueve
con teleoperación en otra terminal:

    ros2 run teleop_twist_keyboard teleop_twist_keyboard

Antes, en el robot tiene que estar en marcha: base (kobuki), webcam (mjpeg_cam_node),
láser (urg_node2 con scan_topic_name:=scan_filtered) y la TF base_link -> laser.

Uso:
    ros2 launch vigilante_museo bringup.launch.py
    ros2 launch vigilante_museo bringup.launch.py ventana:=false
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('vigilante_museo')

    ventana = DeclareLaunchArgument('ventana', default_value='true')
    topic_rgb = DeclareLaunchArgument('topic_rgb', default_value='/image_raw/compressed')
    topic_scan = DeclareLaunchArgument('topic_scan', default_value='/scan_filtered')
    imagenes_seguidas = DeclareLaunchArgument('imagenes_seguidas', default_value='5')
    fuera_de_horario = DeclareLaunchArgument(
        'fuera_de_horario',
        default_value='false',
        choices=['true', 'false'],
        description='Activa la alerta de ropa oscura solo fuera del horario de apertura.',
    )

    detector = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(share, 'launch', 'detector_personas.launch.py')),
        launch_arguments={
            'ventana': LaunchConfiguration('ventana'),
            'topic_rgb': LaunchConfiguration('topic_rgb'),
            'topic_scan': LaunchConfiguration('topic_scan'),
        }.items(),
    )

    comportamiento = Node(
        package='vigilante_museo',
        executable='comportamiento_vision',
        name='comportamiento_vision',
        output='screen',
        parameters=[{
            'topic_detecciones': '/persona/info',
            'topic_persona': '/behavior/person_detected',
            'topic_alerta': '/behavior/dark_clothing_alert',
            'imagenes_seguidas': LaunchConfiguration('imagenes_seguidas'),
            'fuera_de_horario': ParameterValue(
                LaunchConfiguration('fuera_de_horario'),
                value_type=bool,
            ),
        }],
    )
    gestor_alerta = Node(
        package='vigilante_museo',
        executable='gestor_alerta',
        name='gestor_alerta',
        output='screen',
    )

    return LaunchDescription([
        ventana, topic_rgb, topic_scan, imagenes_seguidas, fuera_de_horario,
        detector,
        comportamiento,
        gestor_alerta,
    ])
