"""
Lanza en el PORTÁTIL todo el vigilante del museo:

    detector_personas    webcam del robot + láser -> /persona/...
    confirmador_intruso  /persona/info -> /alarma_intruso (ropa negra en N imágenes seguidas)
    gestor_alerta        servicio /alerta/activar (lo llama el behavior tree)

    ros2 launch vigilante_museo/launch/vigilante.launch.py
    ros2 launch vigilante_museo/launch/vigilante.launch.py v_negro:=90 ventana:=false

El behavior tree de patrulla (bt_guardia.py) se lanza aparte con patrullar.sh, cuando
el robot ya está localizado. En el robot tienen que estar en marcha la webcam, el láser
y la TF base_link -> laser (lanzar.sh lo hace todo). No hace falta compilar: los nodos se ejecutan como
módulos de Python desde la carpeta vigilante_museo/.
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration

# Carpeta vigilante_museo/ (la que contiene el paquete de Python vigilante_museo/)
RAIZ = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))

# Parámetros del detector que se pueden cambiar desde la línea de comandos
ARGS_DETECTOR = [
    ('topic_rgb', '/image_raw/compressed'),
    ('topic_scan', '/scan_filtered'),
    ('topic_depth', 'none'),
    ('ventana', 'true'),          # false = sin ventana con los recuadros
    ('confianza', '0.35'),
    ('v_negro', '70'),
    ('frac_negro', '0.6'),
    ('distancia_max', '6.0'),
    ('offset_camara_grados', '0.0'),
    ('cada_n_imagenes', '1'),
]
ARGS_OTROS = [
    ('imagenes_seguidas', '5'),   # imágenes seguidas con ropa negra para confirmar intruso
]


def nodo(modulo, parametros=()):
    """Ejecuta 'python3 -m vigilante_museo.<modulo>' con parámetros ROS."""
    cmd = ['python3', '-u', '-m', f'vigilante_museo.{modulo}', '--ros-args']
    for n in parametros:
        cmd += ['-p', [n, ':=', LaunchConfiguration(n)]]
    return ExecuteProcess(cmd=cmd, cwd=RAIZ, output='screen', name=modulo)


def generate_launch_description():
    declaraciones = [DeclareLaunchArgument(n, default_value=v)
                     for n, v in ARGS_DETECTOR + ARGS_OTROS]
    return LaunchDescription(declaraciones + [
        # El modelo yolov8n-seg.pt se descarga la primera vez en vigilante_museo/
        nodo('detector_personas', [n for n, _ in ARGS_DETECTOR]),
        nodo('confirmador_intruso', ['imagenes_seguidas']),
        nodo('gestor_alerta'),
    ])
