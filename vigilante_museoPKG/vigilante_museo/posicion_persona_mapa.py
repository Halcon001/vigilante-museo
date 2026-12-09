import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from vigilante_museo.comun import (
    TOPIC_PERSONA_POSICION,
    TOPIC_PERSONA_POSICION_MAPA,
)

try:
    import tf2_geometry_msgs  # noqa: F401
except ImportError:
    tf2_geometry_msgs = None


class PosicionPersonaMapa(Node):
    def __init__(self):
        super().__init__('posicion_persona_mapa')
        self._frame_destino = self.declare_parameter(
            'frame_destino', 'map'
        ).value
        self._buffer = Buffer()
        self._listener = TransformListener(self._buffer, self)
        self._publisher = self.create_publisher(
            PointStamped, TOPIC_PERSONA_POSICION_MAPA, 10
        )
        self._subscription = self.create_subscription(
            PointStamped,
            TOPIC_PERSONA_POSICION,
            self._transformar_posicion,
            10,
        )
        if tf2_geometry_msgs is None:
            raise RuntimeError(
                'Falta tf2_geometry_msgs para transformar posiciones al mapa.'
            )

    def _transformar_posicion(self, mensaje: PointStamped):
        mensaje.header.stamp = Time().to_msg()
        try:
            posicion = self._buffer.transform(
                mensaje,
                self._frame_destino,
                timeout=Duration(seconds=0.2),
            )
        except TransformException as error:
            self.get_logger().warning(
                f'No se pudo transformar la posición a {self._frame_destino}: {error}',
                throttle_duration_sec=5.0,
            )
            return
        self._publisher.publish(posicion)


def main(args=None):
    rclpy.init(args=args)
    node = PosicionPersonaMapa()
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
