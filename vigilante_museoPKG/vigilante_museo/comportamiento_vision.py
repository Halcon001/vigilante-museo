"""Publica estados de presencia y alerta de ropa oscura desde el detector."""

import json

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Bool, String

from vigilante_museo.comun import (
    TOPIC_ALERTA_ROPA_OSCURA,
    TOPIC_PERSONA,
    TOPIC_PERSONA_INFO,
)
from vigilante_museo.politica import debe_activar_alerta


class ComportamientoVision(Node):
    def __init__(self):
        super().__init__('comportamiento_vision')

        self._topic_detecciones = self.declare_parameter(
            'topic_detecciones', TOPIC_PERSONA_INFO
        ).value
        self._topic_persona = self.declare_parameter(
            'topic_persona', TOPIC_PERSONA
        ).value
        self._topic_alerta = self.declare_parameter(
            'topic_alerta', TOPIC_ALERTA_ROPA_OSCURA
        ).value
        self._imagenes_seguidas = self.declare_parameter(
            'imagenes_seguidas', 5
        ).value
        self._fuera_de_horario = self.declare_parameter(
            'fuera_de_horario', False
        ).value
        if self._imagenes_seguidas < 1:
            raise ValueError('imagenes_seguidas debe ser al menos 1.')

        self._frames_ropa_oscura = 0
        self._alerta_activa = False
        self._publisher_persona = self.create_publisher(
            Bool, self._topic_persona, 10
        )
        self._publisher_alerta = self.create_publisher(
            Bool, self._topic_alerta, 10
        )
        self._subscription = self.create_subscription(
            String,
            self._topic_detecciones,
            self._procesar_detecciones,
            10,
        )
        self.get_logger().info(
            f'Esperando JSON del detector en {self._topic_detecciones}; '
            f'estado de persona en {self._topic_persona}; '
            f'alerta de ropa oscura en {self._topic_alerta} '
            f'tras {self._imagenes_seguidas} imágenes consecutivas; '
            f'fuera_de_horario={self._fuera_de_horario}.'
        )

    def _procesar_detecciones(self, mensaje: String):
        try:
            detecciones = json.loads(mensaje.data)
        except json.JSONDecodeError as error:
            self.get_logger().error(
                f'JSON inválido en {self._topic_detecciones}: {error}'
            )
            return

        if not isinstance(detecciones, list) or any(
            not isinstance(deteccion, dict) for deteccion in detecciones
        ):
            self.get_logger().error(
                f'El mensaje de {self._topic_detecciones} debe ser una lista '
                'JSON de detecciones.'
            )
            return

        personas_validas = [
            deteccion
            for deteccion in detecciones
            if deteccion.get('valida') is True
        ]
        ropa_oscura_detectada = any(
            deteccion.get('ropa_negra') is True
            for deteccion in personas_validas
        )
        persona_detectada = bool(personas_validas)

        if self._fuera_de_horario and ropa_oscura_detectada:
            self._frames_ropa_oscura += 1
        else:
            self._frames_ropa_oscura = 0

        alerta = debe_activar_alerta(
            self._fuera_de_horario,
            self._frames_ropa_oscura,
            self._imagenes_seguidas,
        )
        if alerta != self._alerta_activa:
            self._alerta_activa = alerta
            if alerta:
                self.get_logger().warning(
                    'Alerta: persona detectada con ropa oscura.'
                )
            else:
                self.get_logger().info(
                    'Finaliza la alerta de ropa oscura.'
                )

        self._publisher_persona.publish(Bool(data=persona_detectada))
        self._publisher_alerta.publish(Bool(data=self._alerta_activa))


def main(args=None):
    rclpy.init(args=args)
    node = ComportamientoVision()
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
