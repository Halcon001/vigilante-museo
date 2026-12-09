"""Navega por waypoints y pausa ante detecciones o perdida de vision."""

import math
import time
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import (
    BasicNavigator,
    TaskResult,
)
from rclpy.executors import ExternalShutdownException
from std_msgs.msg import Bool

from vigilante_museo.comun import TOPIC_PERSONA
from vigilante_museo.politica import debe_pausar_patulla
from vigilante_museo.rutas import cargar_waypoints


class NavegadorWaypoints(BasicNavigator):
    def __init__(self):
        super().__init__('navegador_waypoints')
        default_file = (
            Path(get_package_share_directory('vigilante_museo'))
            / 'config'
            / 'patrulla.json'
        )
        self._archivo_waypoints = Path(
            self.declare_parameter(
                'waypoints_file', str(default_file)
            ).value
        ).expanduser()
        self._topic_persona = self.declare_parameter(
            'topic_persona', TOPIC_PERSONA
        ).value
        self._timeout_detecciones = self.declare_parameter(
            'timeout_detecciones_sec', 1.0
        ).value
        self._fuera_de_horario = self.declare_parameter(
            'fuera_de_horario', False
        ).value
        if self._timeout_detecciones <= 0.0:
            raise ValueError('timeout_detecciones_sec debe ser positivo.')

        self._persona_detectada = None
        self._ultima_deteccion_monotonic = None
        self._espera_anunciada = False
        self._deteccion_subscription = self.create_subscription(
            Bool,
            self._topic_persona,
            self._recibir_estado_persona,
            10,
        )

    def ejecutar(self):
        waypoints = self._cargar_waypoints()
        if not waypoints:
            self.get_logger().error(
                f'No hay waypoints en {self._archivo_waypoints}. '
                'Anade poses [x, y, yaw_rad] al fichero.'
            )
            return False

        self.get_logger().info('Esperando a que Nav2 y AMCL esten activos.')
        self.waitUntilNav2Active()

        for indice, pose in enumerate(waypoints, start=1):
            while rclpy.ok():
                if not self._esperar_seguridad_vision():
                    return False
                self.get_logger().info(
                    f'Navegando al waypoint {indice}/{len(waypoints)}.'
                )
                pose.header.stamp = self.get_clock().now().to_msg()
                self.goToPose(pose)
                pausado = False

                while rclpy.ok() and not self.isTaskComplete():
                    if not self._vision_segura():
                        self.get_logger().warning(
                            'Vision bloqueada o sin datos recientes; '
                            'cancelando el objetivo de Nav2.'
                        )
                        self.cancelTask()
                        while rclpy.ok() and not self.isTaskComplete():
                            pass
                        pausado = True
                        break

                if pausado:
                    continue

                resultado = self.getResult()
                if resultado == TaskResult.SUCCEEDED:
                    break
                self.get_logger().error(
                    f'Nav2 no completo el waypoint {indice}: {resultado}.'
                )
                return False

        self.get_logger().info('Todos los waypoints se completaron.')
        return True

    def _recibir_estado_persona(self, mensaje: Bool):
        self._persona_detectada = mensaje.data
        self._ultima_deteccion_monotonic = time.monotonic()

    def _vision_segura(self):
        if self._persona_detectada is None:
            return False
        if self._ultima_deteccion_monotonic is None:
            return False
        reciente = (
            time.monotonic() - self._ultima_deteccion_monotonic
            <= self._timeout_detecciones
        )
        return reciente and not debe_pausar_patulla(
            self._fuera_de_horario,
            self._persona_detectada,
        )

    def _esperar_seguridad_vision(self):
        while rclpy.ok() and not self._vision_segura():
            if not self._espera_anunciada:
                self.get_logger().warning(
                    'Robot detenido hasta recibir detecciones recientes y '
                    'confirmar que no hay personas fuera del horario de apertura.'
                )
                self._espera_anunciada = True
            rclpy.spin_once(self, timeout_sec=0.1)
        self._espera_anunciada = False
        return rclpy.ok()

    def _cargar_waypoints(self):
        waypoints = cargar_waypoints(self._archivo_waypoints)
        poses = []
        for x, y, yaw in waypoints:
            pose = PoseStamped()
            pose.header.frame_id = 'map'
            pose.pose.position.x = float(x)
            pose.pose.position.y = float(y)
            pose.pose.orientation.z = math.sin(float(yaw) / 2.0)
            pose.pose.orientation.w = math.cos(float(yaw) / 2.0)
            poses.append(pose)
        return poses


def main(args=None):
    rclpy.init(args=args)
    navigator = NavegadorWaypoints()
    completado = False
    interrumpido = False
    try:
        completado = navigator.ejecutar()
    except (KeyboardInterrupt, ExternalShutdownException):
        interrumpido = True
    finally:
        if navigator.isTaskComplete() is False:
            navigator.cancelTask()
        navigator.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    if not completado and not interrumpido:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
