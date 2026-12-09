"""
Gestiona las alertas visuales confirmadas en comportamiento_vision y el servicio
manual /alerta/activar (std_srvs/Trigger). Avisa por el log, por /alerta/mensaje y
con el zumbador de la base Kobuki del robot (/commands/sound).
"""
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

from vigilante_museo.comun import (
    SERVICIO_ALERTA,
    TOPIC_ALERTA_MENSAJE,
    TOPIC_ALERTA_ROPA_OSCURA,
    TOPIC_SONIDO,
)

try:  # mensajes de la base Kobuki (sin ellos la alerta funciona, pero sin sonido)
    from kobuki_ros_interfaces.msg import Sound
except ImportError:
    Sound = None

PITIDOS = 3          # veces que suena el sonido de error de la Kobuki
SEPARACION = 0.6     # s entre pitidos


class GestorAlerta(Node):
    def __init__(self):
        super().__init__('gestor_alerta')
        self.srv = self.create_service(Trigger, SERVICIO_ALERTA, self.alerta_cb)
        self.pub_mensaje = self.create_publisher(
            String, TOPIC_ALERTA_MENSAJE, 10
        )
        self.pub_sonido = self.create_publisher(Sound, TOPIC_SONIDO, 10) if Sound else None
        self.alerta_activa = False
        self.pendientes = 0
        self.create_subscription(
            Bool,
            TOPIC_ALERTA_ROPA_OSCURA,
            self._recibir_alerta_visual,
            10,
        )
        self.create_timer(SEPARACION, self.pitar)
        if Sound is None:
            self.get_logger().warn('Sin kobuki_ros_interfaces: la alerta no sonará en el robot')
        self.get_logger().info('Gestor de alertas listo.')

    def alerta_cb(self, _request, response):
        if not self.alerta_activa:
            self._emitir_alerta(
                'Alerta: persona con ropa oscura confirmada fuera de horario.'
            )
        self.alerta_activa = True
        response.success = True
        response.message = 'Alerta activada'
        return response

    def _recibir_alerta_visual(self, mensaje: Bool):
        if mensaje.data and not self.alerta_activa:
            self._emitir_alerta(
                'Alerta: persona con ropa oscura confirmada fuera de horario.'
            )
        self.alerta_activa = mensaje.data

    def _emitir_alerta(self, texto: str):
        self.get_logger().warn(texto)
        self.pub_mensaje.publish(String(data=texto))
        self.pendientes = PITIDOS   # los toca el temporizador sin bloquear el servicio

    def pitar(self):
        if self.pendientes > 0 and self.pub_sonido is not None:
            self.pub_sonido.publish(Sound(value=Sound.ERROR))
            self.pendientes -= 1


def main(args=None):
    rclpy.init(args=args)
    nodo = GestorAlerta()
    try:
        rclpy.spin(nodo)
    except (KeyboardInterrupt, ExternalShutdownException):  # Ctrl+C
        pass
    finally:
        nodo.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
