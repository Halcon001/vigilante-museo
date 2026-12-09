import json

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String

from vigilante_museo.comun import TOPIC_PERSONA_INFO


class SimulacionDetecciones(Node):
    def __init__(self):
        super().__init__('vision_simulada')
        self.declare_parameter('persona_detectada', False)
        self.declare_parameter('ropa_negra', False)
        self.declare_parameter('periodo_sec', 0.1)
        periodo = self.get_parameter('periodo_sec').value
        if periodo <= 0.0:
            raise ValueError('periodo_sec debe ser positivo.')
        self._publisher = self.create_publisher(String, TOPIC_PERSONA_INFO, 10)
        self._timer = self.create_timer(periodo, self._publicar_deteccion)

    def _publicar_deteccion(self):
        persona = self.get_parameter('persona_detectada').value
        ropa_negra = self.get_parameter('ropa_negra').value
        detecciones = []
        if persona:
            detecciones.append({
                'caja': [0, 0, 1, 1],
                'conf': 1.0,
                'cortada_arriba': False,
                'cortada_abajo': False,
                'frac_negro': 1.0 if ropa_negra else 0.0,
                'ropa_negra': ropa_negra,
                'valida': True,
                'distancia': 1.0,
                'fuente_distancia': 'simulacion',
                'angulo_grados': 0.0,
            })
        self._publisher.publish(String(data=json.dumps(detecciones)))


def main(args=None):
    rclpy.init(args=args)
    node = SimulacionDetecciones()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
