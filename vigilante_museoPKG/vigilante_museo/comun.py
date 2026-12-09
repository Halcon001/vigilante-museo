from __future__ import annotations

import math
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from geometry_msgs.msg import PoseStamped

TOPIC_PERSONA_INFO = '/persona/info'
TOPIC_PERSONA_DETECTADA = '/persona/detectada'
TOPIC_PERSONA_POSICION = '/persona/posicion'
TOPIC_PERSONA_POSICION_MAPA = '/persona/posicion_mapa'
TOPIC_PERSONA_IMAGEN = '/persona/imagen'
TOPIC_PERSONA = '/behavior/person_detected'
TOPIC_ALERTA_ROPA_OSCURA = '/behavior/dark_clothing_alert'
TOPIC_PATRULLA_ESTADO = '/patrulla/estado'
TOPIC_PATRULLA_PUNTOS = '/patrulla/puntos'
TOPIC_ALERTA_MENSAJE = '/alerta/mensaje'
TOPIC_SONIDO = '/commands/sound'
SERVICIO_ALERTA = '/alerta/activar'
ACCION_NAV2 = '/navigate_to_pose'
ACCION_SPIN = '/spin'


def crear_pose(x: float, y: float, yaw: float = 0.0) -> PoseStamped:
    from geometry_msgs.msg import PoseStamped

    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.pose.position.x = float(x)
    pose.pose.position.y = float(y)
    pose.pose.orientation.z = math.sin(yaw / 2.0)
    pose.pose.orientation.w = math.cos(yaw / 2.0)
    return pose
