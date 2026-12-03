"""
Lanza el detector de personas (webcam del robot + láser) en el PC.

    ros2 launch vigilante_museo/launch/detector_personas.launch.py
    ros2 launch vigilante_museo/launch/detector_personas.launch.py ventana:=false
    ros2 launch vigilante_museo/launch/detector_personas.launch.py topic_scan:=/scan

Se puede incluir desde otro launch (el del behavior tree, Nav2...) con
IncludeLaunchDescription para que todo arranque a la vez.

En el robot tiene que estar en marcha: la webcam (mjpeg_cam_node), el láser (urg_node2)
y la TF base_link -> laser. Ver PRUEBA_CAMARA.md.
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration

# El detector es un script de Python (no hace falta compilar el paquete)
SCRIPT = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                      '..', 'vigilante_museo', 'detector_personas.py')

# Parámetros que se pueden cambiar desde la línea de comandos (nombre, valor por defecto)
ARGUMENTOS = [
    ('topic_rgb', '/image_raw/compressed'),
    ('topic_scan', '/scan_filtered'),
    ('topic_depth', 'none'),
    ('ventana', 'true'),          # false si no se quiere la ventana con los recuadros
    ('confianza', '0.35'),
    ('v_negro', '70'),
    ('frac_negro', '0.6'),
    ('distancia_max', '6.0'),
    ('offset_camara_grados', '0.0'),
    ('cada_n_imagenes', '1'),
]


def generate_launch_description():
    declaraciones = [DeclareLaunchArgument(n, default_value=v) for n, v in ARGUMENTOS]
    cmd = ['python3', '-u', os.path.normpath(SCRIPT), '--ros-args']
    for n, _ in ARGUMENTOS:
        cmd += ['-p', [n, ':=', LaunchConfiguration(n)]]
    # El modelo yolov8n-seg.pt se busca/descarga en la carpeta del script
    detector = ExecuteProcess(cmd=cmd, cwd=os.path.dirname(os.path.normpath(SCRIPT)),
                              output='screen', name='detector_personas')
    return LaunchDescription(declaraciones + [detector])
