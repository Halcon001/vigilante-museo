#!/usr/bin/env python3
"""
Patrulla cíclica por waypoints con Nav2, para el Turtlebot real.

Lee los puntos de waypoints.yaml y los recorre en bucle con nav2_simple_commander,
igual que ir_a_punto.py del ejemplo buscar_rojo pero con varios puntos.
Si no puede llegar a un punto, avisa y pasa al siguiente.

Antes hay que tener Nav2 en marcha con vuestro mapa y el robot localizado
(2D Pose Estimate en rviz2).

    python3 patrulla.py                    # usa waypoints.yaml de esta carpeta
    python3 patrulla.py otros_puntos.yaml

Ctrl-C cancela el goal actual y para el robot.
Más adelante esto será la rama "Ronda" del behavior tree.
"""
import math
import os
import sys

import rclpy
import yaml
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from rclpy.signals import SignalHandlerOptions


def crear_pose(nav, x, y, yaw):
    """PoseStamped en el frame map. El giro yaw es el cuaternio (0, 0, sin(yaw/2), cos(yaw/2))."""
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.header.stamp = nav.get_clock().now().to_msg()
    pose.pose.position.x = float(x)
    pose.pose.position.y = float(y)
    pose.pose.orientation.z = math.sin(yaw / 2.0)
    pose.pose.orientation.w = math.cos(yaw / 2.0)
    return pose


def leer_waypoints(ruta):
    with open(ruta) as f:
        puntos = yaml.safe_load(f)['waypoints']
    if not puntos:
        raise SystemExit(f'No hay waypoints en {ruta}')
    return puntos


def main():
    carpeta = os.path.dirname(os.path.abspath(__file__))
    ruta = sys.argv[1] if len(sys.argv) > 1 else os.path.join(carpeta, 'waypoints.yaml')
    puntos = leer_waypoints(ruta)

    # Sin el manejador de Ctrl-C de rclpy, para poder cancelar el goal antes de salir
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    nav = BasicNavigator(node_name='patrulla')
    log = nav.get_logger()
    log.info(f'{len(puntos)} waypoints leídos de {ruta}')

    vuelta = 1
    try:
        while rclpy.ok():
            for i, p in enumerate(puntos, start=1):
                yaw = math.radians(p.get('yaw_grados', 0.0))
                log.info(f'Vuelta {vuelta} - waypoint {i}/{len(puntos)}: '
                         f'x={p["x"]:.2f} y={p["y"]:.2f} yaw={p.get("yaw_grados", 0)}º')
                nav.goToPose(crear_pose(nav, p['x'], p['y'], yaw))   # no bloquea

                while not nav.isTaskComplete():
                    feedback = nav.getFeedback()
                    if feedback:
                        log.info(f'  faltan {feedback.distance_remaining:.2f} m',
                                 throttle_duration_sec=2.0)

                if nav.getResult() == TaskResult.SUCCEEDED:
                    log.info(f'  waypoint {i} alcanzado')
                else:
                    log.warn(f'  no he podido llegar al waypoint {i}: paso al siguiente')
            vuelta += 1
    except KeyboardInterrupt:
        log.info('Ctrl-C: cancelando la navegación')
        try:
            nav.cancelTask()
        except Exception:  # noqa: BLE001
            pass
    finally:
        nav.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
