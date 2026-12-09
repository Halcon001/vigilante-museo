"""Constantes compartidas por todos los nodos del vigilante del museo.

Flujo de datos:
    webcam USB del robot  -> /image_raw/compressed ┐
    láser Hokuyo          -> /scan_filtered        ┴> detector_personas -> /persona/info
    /persona/info -> confirmador_intruso -> /alarma_intruso -> bt_guardia -> /alerta/activar
"""
import math

# --- Sensores del robot (los publican los nodos que arranca lanzar_camara.sh) ---
TOPIC_CAMARA = '/image_raw/compressed'   # webcam USB Logitech, JPEG (CompressedImage)
TOPIC_LASER = '/scan_filtered'

# --- Salidas del detector (detector_personas.py; ahí van escritos tal cual para poder
#     probarlo sin ROS, si se cambian aquí hay que cambiarlos también allí) ---
TOPIC_PERSONA_INFO = '/persona/info'          # String con JSON de todas las personas
TOPIC_PERSONA_POSICION = '/persona/posicion'  # PointStamped de la más cercana

# --- Intruso confirmado (confirmador_intruso.py) y lo que escucha el behavior tree ---
TOPIC_INTRUSO = '/alarma_intruso'

SERVICIO_ALERTA = '/alerta/activar'
ACCION_NAV2 = '/navigate_to_pose'


def crear_pose(x: float, y: float, yaw: float = 0.0):
    """Crea un PoseStamped en el frame 'map' a partir de (x, y, yaw en radianes)."""
    from geometry_msgs.msg import PoseStamped
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.pose.position.x = float(x)
    pose.pose.position.y = float(y)
    pose.pose.orientation.z = math.sin(yaw / 2.0)
    pose.pose.orientation.w = math.cos(yaw / 2.0)
    return pose
