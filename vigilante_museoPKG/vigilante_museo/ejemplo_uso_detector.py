#!/usr/bin/env python3
"""
Ejemplo para el grupo: cómo usar el detector de personas desde otro nodo
(por ejemplo, desde el behavior tree o la máquina de estados del vigilante).

El detector (detector_personas.py) corre en paralelo y publica:
  /persona/detectada  std_msgs/Bool               ¿hay alguna persona?
  /persona/info       std_msgs/String (JSON)      lista de personas con distancia, ropa...
  /persona/posicion   geometry_msgs/PointStamped  la persona más cercana (frame base_link)

Este nodo:
    - lee /persona/info y confirma una alerta de ropa oscura durante varias imágenes,
    - publica /behavior/dark_clothing_alert (std_msgs/Bool),
    - si hay mapa y localización (Nav2/AMCL en marcha), pasa la posición de la persona al
    frame "map" para saber DÓNDE está.

Es una alternativa de demostración a comportamiento_vision.py; no ejecutes ambos
a la vez porque publicarían el mismo estado de alerta.

      python3 ejemplo_uso_detector.py
"""
import json

import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformListener

from vigilante_museo.politica import debe_activar_alerta

try:
    import tf2_geometry_msgs  # noqa: F401  (registra PointStamped para tf_buffer.transform)
except ImportError:
    tf2_geometry_msgs = None


class EjemploUsoDetector(Node):
    def __init__(self):
        super().__init__('ejemplo_uso_detector')
        self.declare_parameter('imagenes_seguidas', 5)   # confirma la alerta
        self.necesarias = self.get_parameter('imagenes_seguidas').value
        self.fuera_de_horario = self.declare_parameter(
            'fuera_de_horario', False
        ).value
        self.seguidas = 0
        self.alarma = False

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.create_subscription(String, '/persona/info', self.cb_info, 10)
        self.create_subscription(PointStamped, '/persona/posicion', self.cb_posicion, 10)
        self.pub_alarma = self.create_publisher(
            Bool, '/behavior/dark_clothing_alert', 10
        )

    def cb_info(self, msg):
        personas = [p for p in json.loads(msg.data) if p['valida']]
        personas_ropa_oscura = [p for p in personas if p['ropa_negra']]

        # Ejemplo de los campos disponibles de cada persona
        for p in personas:
            dist = f"{p['distancia']:.2f} m" if p['distancia'] is not None else '?'
            self.get_logger().info(
                f"persona a {dist} ({p['fuente_distancia']}), {p['angulo_grados']}º, "
                f"ropa_negra={p['ropa_negra']} ({p['frac_negro']}), conf={p['conf']:.2f}",
                throttle_duration_sec=2.0)

        # Confirmar la alerta solo si se mantiene durante varias imágenes
        self.seguidas = (
            self.seguidas + 1
            if self.fuera_de_horario and personas_ropa_oscura
            else 0
        )
        alarma = debe_activar_alerta(
            self.fuera_de_horario,
            self.seguidas,
            self.necesarias,
        )
        if alarma != self.alarma:
            self.alarma = alarma
            if alarma:
                cerca = min(
                    personas_ropa_oscura,
                    key=lambda p: p['distancia'] or 99,
                )
                self.get_logger().warn(
                    f'Alerta: persona con ropa oscura a {cerca["distancia"]} m'
                )
            else:
                self.get_logger().info('Fin de la alarma')
        self.pub_alarma.publish(Bool(data=self.alarma))

    def cb_posicion(self, msg):
        """Pasa la posición de la persona más cercana al frame del mapa (si se puede)."""
        if tf2_geometry_msgs is None:
            return
        # Usamos la última TF disponible (stamp 0): los relojes del robot y del portátil
        # pueden no coincidir y la TF "en el instante exacto" fallaría
        msg.header.stamp = Time().to_msg()
        try:
            en_mapa = self.tf_buffer.transform(msg, 'map', timeout=Duration(seconds=0.2))
            self.get_logger().info(
                f'Persona en el mapa: x={en_mapa.point.x:.2f} y={en_mapa.point.y:.2f}',
                throttle_duration_sec=2.0)
        except Exception:  # noqa: BLE001  (sin mapa/AMCL todavía: no pasa nada)
            pass


def main():
    rclpy.init()
    nodo = EjemploUsoDetector()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        nodo.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
