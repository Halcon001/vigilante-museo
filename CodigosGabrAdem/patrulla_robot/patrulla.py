#!/usr/bin/env python3
"""Robot Vigilante del museo - patrulla por waypoints.

Recorre los 3 pasillos (2 waypoints en cada uno) y se para delante de cada
cuadro mirandolo unos segundos. Publica en /patrulla/estado lo que esta
haciendo (para el futuro nodo de deteccion con YOLO) y dibuja los puntos
en RViz (topic /patrulla/puntos, tipo MarkerArray).

Uso (en la VM, con la navegacion lanzada y el robot localizado en RViz):
    python3 ~/patrulla/patrulla.py            # da vueltas sin parar
    python3 ~/patrulla/patrulla.py 1          # una sola vuelta
    python3 ~/patrulla/patrulla.py 1 C6       # una vuelta empezando por C6
    python3 ~/patrulla/patrulla.py 1 C6 casa  # ademas fija la pose inicial en CASA
                                              # (robot puesto a mano en el cruce,
                                              #  mirando hacia el pasillo lateral)
"""
import math
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray
from rclpy.qos import QoSProfile, DurabilityPolicy

# Coordenadas en el frame "map" (metros, grados).
# tipo: 'pasillo' = solo pasar por ahi; 'cuadro' = pararse y mirar el cuadro.
RUTA = [
    # nombre, tipo,     x,      y,     yaw(grados)
    # --- pasillo sur (zona izquierda/abajo) ---
    ('C5', 'cuadro', -11.52,  -2.04, -179),   # pasillo sur, pared oeste
    ('S1', 'pasillo', -9.42,  -2.14,  -90),   # pasillo sur 1
    ('C6', 'cuadro',  -9.26,  -6.63,   -1),   # pasillo sur, pared este
    ('S2', 'pasillo', -9.95,  -9.81,   90),   # pasillo sur 2, al fondo
    # --- pasillo norte ---
    ('C2', 'cuadro',  -8.11,   4.61,   -3),   # pasillo norte, pared este (cristales)
    ('N1', 'pasillo', -8.54,   6.59,   90),   # pasillo norte 1
    ('C1', 'cuadro',  -9.05,   7.47,  174),   # pasillo norte, pared oeste
    ('N2', 'pasillo', -8.98,  10.29,  -90),   # pasillo norte 2, al fondo
    # --- pasillo lateral (este) ---
    ('C4', 'cuadro',  -5.16,   2.11,  -92),   # pasillo lateral, pared sur
    ('E1', 'pasillo', -2.90,   2.35,    0),   # pasillo lateral 1
    ('C3', 'cuadro',   0.09,   1.91,   95),   # pasillo lateral, pared norte
    ('E2', 'pasillo',  2.92,   1.82,  180),   # pasillo lateral 2, al fondo
]

# Pose de salida conocida: centro del cruce, mirando al pasillo lateral (este).
CASA = (-9.0, 2.2, 0)

TIEMPO_MIRANDO = 5.0      # segundos parado delante de cada cuadro
TIEMPO_MAX_TRAMO = 120.0  # si tarda mas en llegar a un punto, se lo salta
DIST_LLEGADA = 0.6        # si Nav2 falla pero el robot esta a menos de esto (m),
                          # se da por llegado y se gira con el Spin de Nav2
# Arbol de comportamiento que solo recalcula la ruta si deja de ser valida
# (el de por defecto replanifica 1 vez por segundo y satura la CPU del robot)
BT_XML = ('/opt/ros/jazzy/share/nav2_bt_navigator/behavior_trees/'
          'navigate_w_recovery_and_replanning_only_if_path_becomes_invalid.xml')
ERROR_GIRO = 0.25         # rad (~15 grados): por debajo de esto no se corrige el giro


def pose(nav, x, y, yaw_deg):
    p = PoseStamped()
    p.header.frame_id = 'map'
    p.header.stamp = nav.get_clock().now().to_msg()
    p.pose.position.x = float(x)
    p.pose.position.y = float(y)
    yaw = math.radians(yaw_deg)
    p.pose.orientation.z = math.sin(yaw / 2.0)
    p.pose.orientation.w = math.cos(yaw / 2.0)
    return p


def marcadores(nav):
    arr = MarkerArray()
    for i, (nombre, tipo, x, y, yaw) in enumerate(RUTA):
        flecha = Marker()
        flecha.header.frame_id = 'map'
        flecha.ns, flecha.id = 'puntos', i
        flecha.type, flecha.action = Marker.ARROW, Marker.ADD
        flecha.pose = pose(nav, x, y, yaw).pose
        flecha.scale.x, flecha.scale.y, flecha.scale.z = 0.5, 0.08, 0.08
        if tipo == 'cuadro':
            flecha.color.r, flecha.color.g, flecha.color.b = 1.0, 0.1, 0.3
        else:
            flecha.color.r, flecha.color.g, flecha.color.b = 0.1, 0.5, 1.0
        flecha.color.a = 1.0
        texto = Marker()
        texto.header.frame_id = 'map'
        texto.ns, texto.id = 'nombres', i
        texto.type, texto.action = Marker.TEXT_VIEW_FACING, Marker.ADD
        texto.pose.position.x, texto.pose.position.y = float(x), float(y) + 0.35
        texto.pose.position.z = 0.3
        texto.scale.z = 0.35
        texto.color.r = texto.color.g = texto.color.b = texto.color.a = 1.0
        texto.text = nombre
        arr.markers += [flecha, texto]
    return arr


def yaw_de(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def angulo(a):
    return math.atan2(math.sin(a), math.cos(a))


def esperar(nav, tiempo_max):
    t0 = time.time()
    while not nav.isTaskComplete():
        if time.time() - t0 > tiempo_max:
            nav.cancelTask()
            return False
        time.sleep(0.2)
    return nav.getResult() == TaskResult.SUCCEEDED


def pose_actual(nav, amcl):
    # Lee la ultima pose de AMCL (procesa los mensajes pendientes)
    for _ in range(10):
        rclpy.spin_once(nav, timeout_sec=0.05)
    return amcl.get('pose')


def ir_a(nav, amcl, nombre, x, y, yaw_deg):
    nav.goToPose(pose(nav, x, y, yaw_deg), behavior_tree=BT_XML)
    if esperar(nav, TIEMPO_MAX_TRAMO):
        ok = True
    else:
        # Nav2 dice que ha fallado: miro si en realidad ya estoy cerca
        p = pose_actual(nav, amcl)
        if p is None:
            return False
        d = math.hypot(p.position.x - x, p.position.y - y)
        nav.get_logger().warn(f'{nombre}: Nav2 dice fallo, estoy a {d:.2f} m')
        if d > DIST_LLEGADA:
            return False
        ok = True
    # Corrige la orientacion girando sobre si mismo
    p = pose_actual(nav, amcl)
    if p is not None:
        err = angulo(math.radians(yaw_deg) - yaw_de(p.orientation))
        if abs(err) > ERROR_GIRO:
            nav.get_logger().info(f'{nombre}: giro {math.degrees(err):.0f} grados')
            nav.spin(spin_dist=err, time_allowance=15)
            esperar(nav, 20)
    return ok


def main():
    vueltas = int(sys.argv[1]) if len(sys.argv) > 1 else 0   # 0 = infinitas
    inicio = sys.argv[2].upper() if len(sys.argv) > 2 else RUTA[0][0]
    nombres = [r[0] for r in RUTA]
    if inicio not in nombres:
        print(f'Punto {inicio} no existe. Puntos: {nombres}')
        return
    k = nombres.index(inicio)
    ruta = RUTA[k:] + RUTA[:k]
    rclpy.init()
    nav = BasicNavigator()
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    pub_estado = nav.create_publisher(String, '/patrulla/estado', 10)
    pub_mark = nav.create_publisher(MarkerArray, '/patrulla/puntos', qos)
    pub_mark.publish(marcadores(nav))
    amcl = {}
    nav.create_subscription(PoseWithCovarianceStamped, '/amcl_pose',
                            lambda m: amcl.__setitem__('pose', m.pose.pose), 10)

    def estado(txt):
        pub_estado.publish(String(data=txt))
        nav.get_logger().info(txt)

    # No uso waitUntilNav2Active(): con AMCL reescribe la pose inicial.
    # El robot ya tiene que estar localizado con el 2D Pose Estimate,
    # o colocado en CASA y lanzado con la opcion "casa".
    if 'casa' in [a.lower() for a in sys.argv[3:]]:
        ini = PoseWithCovarianceStamped()
        ini.header.frame_id = 'map'
        ini.pose.pose = pose(nav, *CASA).pose
        ini.pose.covariance[0] = ini.pose.covariance[7] = 0.05
        ini.pose.covariance[35] = 0.05
        pub_ini = nav.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        for _ in range(3):
            ini.header.stamp = nav.get_clock().now().to_msg()
            pub_ini.publish(ini)
            time.sleep(0.5)
        estado(f'Pose inicial fijada en CASA {CASA}')
        time.sleep(2.0)
    estado('Patrulla iniciada')
    vuelta = 0
    try:
        while vueltas == 0 or vuelta < vueltas:
            vuelta += 1
            estado(f'--- Vuelta {vuelta} ---')
            for nombre, tipo, x, y, yaw in ruta:
                estado(f'YENDO {nombre}')
                if not ir_a(nav, amcl, nombre, x, y, yaw):
                    estado(f'FALLO {nombre} (sigo con el siguiente)')
                    continue
                if tipo == 'cuadro':
                    estado(f'MIRANDO {nombre}')
                    time.sleep(TIEMPO_MIRANDO)
                    estado(f'CUADRO {nombre} revisado')
                else:
                    estado(f'PASILLO {nombre} ok')
        estado('Patrulla terminada')
    except KeyboardInterrupt:
        nav.cancelTask()
        estado('Patrulla parada (Ctrl+C)')
    rclpy.shutdown()


if __name__ == '__main__':
    main()
