"""
Servicio /alerta/activar (std_srvs/Trigger): lo llama el behavior tree (bt_guardia.py)
cuando confirma un intruso fuera de horario. Avisa por el log, por /alerta/mensaje
y con el zumbador de la base Kobuki del robot (/commands/sound).
"""
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger

from vigilante_museo.comun import SERVICIO_ALERTA

try:  # mensajes de la base Kobuki (sin ellos la alerta funciona, pero sin sonido)
    from kobuki_ros_interfaces.msg import Sound
except ImportError:
    Sound = None

TOPIC_SONIDO = '/commands/sound'
PITIDOS = 3          # veces que suena el sonido de error de la Kobuki
SEPARACION = 0.6     # s entre pitidos


class GestorAlerta(Node):
    def __init__(self):
        super().__init__('gestor_alerta')
        self.srv = self.create_service(Trigger, SERVICIO_ALERTA, self.alerta_cb)
        self.pub_mensaje = self.create_publisher(String, '/alerta/mensaje', 10)
        self.pub_sonido = self.create_publisher(Sound, TOPIC_SONIDO, 10) if Sound else None
        self.pendientes = 0
        self.create_timer(SEPARACION, self.pitar)
        if Sound is None:
            self.get_logger().warn('Sin kobuki_ros_interfaces: la alerta no sonará en el robot')
        self.get_logger().info('Gestor de alertas listo.')

    def alerta_cb(self, request, response):
        texto = '¡ALERTA! INTRUSO DETECTADO FUERA DE HORARIO EN EL MUSEO'
        self.get_logger().warn(texto)
        self.pub_mensaje.publish(String(data=texto))
        self.pendientes = PITIDOS   # los toca el temporizador sin bloquear el servicio
        response.success = True
        response.message = 'Alerta disparada correctamente'
        return response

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
