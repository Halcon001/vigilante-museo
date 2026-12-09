"""
Behavior tree del vigilante del museo.

    Raíz (Parallel)
    ├── Intruso -> BB              copia /alarma_intruso al blackboard en cada tick
    └── Guardia (Selector, se reevalúa en cada tick)
        ├── Protocolo Intruso (Sequence)
        │   ├── ¿Fuera de horario?
        │   ├── ¿Intruso detectado?
        │   └── Alerta (Sequence con memoria)
        │       ├── Disparar Alerta    llama una vez a /alerta/activar
        │       └── Vigilar intruso    robot parado mientras siga el intruso
        └── Patrulla                   recorre RUTA con Nav2 y mira cada cuadro

Si salta el protocolo, la patrulla se interrumpe (se cancela el goal de Nav2). Cuando el
intruso desaparece, la patrulla sigue por el mismo punto.

La patrulla se basa en la que ya se probó en el robot real: árbol de Nav2 que solo
replanifica si la ruta deja de valer (la CPU del robot va justa), da el punto por
alcanzado si Nav2 falla estando a menos de DIST_LLEGADA y corrige la orientación con
la acción Spin de Nav2.

Necesita en el robot: base, láser, TF del láser y navegación (robot/lanzar_robot.sh),
y el robot localizado en el mapa (ver README.md). Se arranca con
    ros2 launch vigilante_museo/launch/vigilante.launch.py patrulla:=true
    ros2 launch vigilante_museo/launch/vigilante.launch.py patrulla:=true vueltas:=1 inicio:=C6 casa:=true
"""
import math
import operator
import time

import py_trees
import py_trees_ros
import rclpy
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import PoseWithCovarianceStamped
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose, Spin
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker, MarkerArray

from vigilante_museo.comun import (
    ACCION_NAV2,
    SERVICIO_ALERTA,
    TOPIC_INTRUSO,
    crear_pose,
)

# ---------------------------------------------------------------------------
# Ajustes de la patrulla (coordenadas en el frame "map" de mapa_pasillos_limpio)
# ---------------------------------------------------------------------------
# tipo: 'pasillo' = solo pasar por ahí; 'cuadro' = pararse mirando el cuadro.
# Dibujo de la ruta: docs/ruta_patrulla.png
RUTA = [
    # nombre, tipo,     x,      y,     yaw(grados)
    # --- pasillo sur ---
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

TIEMPO_MIRANDO = 5.0      # s parado delante de cada cuadro
TIEMPO_MAX_TRAMO = 120.0  # s; si tarda más en llegar a un punto, se lo salta
TIEMPO_MAX_GIRO = 20.0    # s para la corrección de orientación
DIST_LLEGADA = 0.6        # m; si Nav2 falla pero el robot está más cerca, se da por llegado
ERROR_GIRO = 0.25         # rad (~15º); por debajo no se corrige la orientación
# Árbol de Nav2 que solo replanifica si la ruta deja de ser válida (el de por defecto
# replanifica 1 vez por segundo y satura la CPU del robot). Ruta dentro del ROBOT.
BT_XML_NAV2 = ('/opt/ros/jazzy/share/nav2_bt_navigator/behavior_trees/'
               'navigate_w_recovery_and_replanning_only_if_path_becomes_invalid.xml')

TOPIC_ESTADO = '/patrulla/estado'
TOPIC_PUNTOS = '/patrulla/puntos'
ACCION_SPIN = '/spin'


def yaw_de(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def normalizar(a):
    return math.atan2(math.sin(a), math.cos(a))


def marcadores(stamp):
    """Flechas (rojo = cuadro, azul = pasillo) y nombres de los puntos para RViz."""
    arr = MarkerArray()
    for i, (nombre, tipo, x, y, yaw) in enumerate(RUTA):
        flecha = Marker()
        flecha.header.frame_id, flecha.header.stamp = 'map', stamp
        flecha.ns, flecha.id = 'puntos', i
        flecha.type, flecha.action = Marker.ARROW, Marker.ADD
        flecha.pose = crear_pose(x, y, math.radians(yaw)).pose
        flecha.scale.x, flecha.scale.y, flecha.scale.z = 0.5, 0.08, 0.08
        rgb = (1.0, 0.1, 0.3) if tipo == 'cuadro' else (0.1, 0.5, 1.0)
        flecha.color.r, flecha.color.g, flecha.color.b = rgb
        flecha.color.a = 1.0
        texto = Marker()
        texto.header.frame_id, texto.header.stamp = 'map', stamp
        texto.ns, texto.id = 'nombres', i
        texto.type, texto.action = Marker.TEXT_VIEW_FACING, Marker.ADD
        texto.pose.position.x, texto.pose.position.y = float(x), float(y) + 0.35
        texto.pose.position.z = 0.3
        texto.scale.z = 0.35
        texto.color.r = texto.color.g = texto.color.b = texto.color.a = 1.0
        texto.text = nombre
        arr.markers += [flecha, texto]
    return arr


class Patrulla(py_trees.behaviour.Behaviour):
    """Recorre RUTA con Nav2. Sin bloquear el árbol: cada update() avanza una máquina
    de estados por punto: IR -> GIRAR -> MIRAR (solo cuadros) -> siguiente punto.

    RUNNING mientras patrulla; SUCCESS al terminar las vueltas pedidas (0 = infinitas).
    Si el árbol la interrumpe (intruso), cancela lo que esté haciendo Nav2 y, al volver,
    repite el punto en el que estaba."""

    def __init__(self, name, ruta, vueltas=0):
        super().__init__(name)
        self.ruta = ruta
        self.vueltas = vueltas
        self.vuelta = 1
        self.indice = 0
        self.fase = None
        self.t_fase = 0.0
        self.goal_future = self.goal_handle = self.result_future = None
        self.pose_amcl = None
        self.terminada = False   # True al acabar las vueltas pedidas (main() termina)

    def setup(self, **kwargs):
        self.node = kwargs['node']
        self.nav = ActionClient(self.node, NavigateToPose, ACCION_NAV2)
        self.spin = ActionClient(self.node, Spin, ACCION_SPIN)
        if not self.nav.wait_for_server(timeout_sec=10.0):
            raise RuntimeError(f'Servidor de acción {ACCION_NAV2} no disponible: ¿está '
                               f'lanzada la navegación en el robot (lanzar_robot.sh)?')
        self.pub_estado = self.node.create_publisher(String, TOPIC_ESTADO, 10)
        self.node.create_subscription(PoseWithCovarianceStamped, '/amcl_pose',
                                      self._cb_amcl, 10)

    def _cb_amcl(self, msg):
        self.pose_amcl = msg.pose.pose

    def estado(self, txt):
        """Publica lo que hace en /patrulla/estado (para rqt, la memoria, etc.)."""
        self.pub_estado.publish(String(data=txt))
        self.node.get_logger().info(txt)

    # ---------------- acciones de Nav2 sin bloquear ----------------
    def _enviar(self, cliente, goal):
        self.goal_handle = self.result_future = None
        self.goal_future = cliente.send_goal_async(goal)
        self.t_fase = time.time()

    def _resultado(self, tiempo_max):
        """None mientras sigue en marcha; True/False al acabar (o por tiempo)."""
        if self.goal_handle is None:
            if not self.goal_future.done():
                return None
            self.goal_handle = self.goal_future.result()
            if not self.goal_handle.accepted:
                return False
            self.result_future = self.goal_handle.get_result_async()
        if self.result_future.done():
            return self.result_future.result().status == GoalStatus.STATUS_SUCCEEDED
        if time.time() - self.t_fase > tiempo_max:
            self.goal_handle.cancel_goal_async()
            self.result_future = None
            return False
        return None

    def _cancelar(self):
        if self.goal_handle is not None and self.result_future is not None \
                and not self.result_future.done():
            self.goal_handle.cancel_goal_async()
        self.goal_handle = self.result_future = None

    # ---------------- fases de cada punto ----------------
    def _ir(self):
        nombre, _, x, y, yaw = self.ruta[self.indice]
        goal = NavigateToPose.Goal()
        goal.pose = crear_pose(x, y, math.radians(yaw))
        goal.pose.header.stamp = self.node.get_clock().now().to_msg()
        goal.behavior_tree = BT_XML_NAV2
        self.estado(f'YENDO {nombre}')
        self.fase = 'IR'
        self._enviar(self.nav, goal)

    def _girar_o_mirar(self):
        """Corrige la orientación si hace falta; si no, pasa a mirar el cuadro."""
        nombre, _, _, _, yaw = self.ruta[self.indice]
        if self.pose_amcl is not None:
            err = normalizar(math.radians(yaw) - yaw_de(self.pose_amcl.orientation))
            if abs(err) > ERROR_GIRO:
                self.node.get_logger().info(f'{nombre}: giro {math.degrees(err):.0f}º')
                goal = Spin.Goal()
                goal.target_yaw = float(err)
                goal.time_allowance = Duration(sec=15)
                self.fase = 'GIRAR'
                self._enviar(self.spin, goal)
                return
        self._mirar()

    def _mirar(self):
        nombre, tipo, *_ = self.ruta[self.indice]
        if tipo == 'cuadro':
            self.estado(f'MIRANDO {nombre}')
            self.fase = 'MIRAR'
            self.t_fase = time.time()
        else:
            self.estado(f'PASILLO {nombre} ok')
            self._siguiente()

    def _siguiente(self):
        self.indice += 1
        if self.indice >= len(self.ruta):
            self.indice = 0
            if self.vueltas and self.vuelta >= self.vueltas:
                self.fase = 'FIN'
                return
            self.vuelta += 1
            self.estado(f'--- Vuelta {self.vuelta} ---')
        self._ir()

    # ---------------- py_trees ----------------
    def initialise(self):
        if self.fase != 'FIN':
            self._ir()      # al empezar o al volver tras un intruso: repetir el punto

    def update(self):
        if self.fase == 'FIN':
            if not self.terminada:
                self.estado('Patrulla terminada')
                self.terminada = True
            return py_trees.common.Status.SUCCESS
        nombre = self.ruta[self.indice][0]

        if self.fase == 'IR':
            ok = self._resultado(TIEMPO_MAX_TRAMO)
            if ok is None:
                return py_trees.common.Status.RUNNING
            if not ok:
                # Nav2 dice que ha fallado: miro si en realidad ya estoy cerca
                _, _, x, y, _ = self.ruta[self.indice]
                d = (math.hypot(self.pose_amcl.position.x - x, self.pose_amcl.position.y - y)
                     if self.pose_amcl is not None else float('inf'))
                self.node.get_logger().warn(f'{nombre}: Nav2 dice fallo, estoy a {d:.2f} m')
                if d > DIST_LLEGADA:
                    self.estado(f'FALLO {nombre} (sigo con el siguiente)')
                    self._siguiente()
                    return py_trees.common.Status.RUNNING
            self._girar_o_mirar()

        elif self.fase == 'GIRAR':
            if self._resultado(TIEMPO_MAX_GIRO) is not None:   # bien o mal, se sigue
                self._mirar()

        elif self.fase == 'MIRAR':
            if time.time() - self.t_fase >= TIEMPO_MIRANDO:
                self.estado(f'CUADRO {nombre} revisado')
                self._siguiente()

        return py_trees.common.Status.RUNNING

    def terminate(self, new_status):
        # Interrumpida por el intruso (o Ctrl+C): parar el robot cancelando el goal
        if new_status == py_trees.common.Status.INVALID and self.fase in ('IR', 'GIRAR'):
            self.node.get_logger().info('Interrumpiendo patrulla: cancelando goal de Nav2.')
            self._cancelar()


def crear_arbol(ruta, vueltas, fuera_de_horario):
    bb = py_trees.blackboard.Client(name='Init')
    bb.register_key(key='fuera_de_horario', access=py_trees.common.Access.WRITE)
    bb.fuera_de_horario = fuera_de_horario

    # 1. Copiar el intruso confirmado (confirmador_intruso.py) al blackboard en cada tick
    intruso_a_bb = py_trees_ros.subscribers.ToBlackboard(
        name='Intruso -> BB',
        topic_name=TOPIC_INTRUSO,
        topic_type=Bool,
        qos_profile=py_trees_ros.utilities.qos_profile_unlatched(),
        blackboard_variables={'intruso_detectado': 'data'},
        initialise_variables={'intruso_detectado': False},
        clearing_policy=py_trees.common.ClearingPolicy.NEVER,
    )

    # 2. Rama de alta prioridad: protocolo ante intruso
    check_horario = py_trees.behaviours.CheckBlackboardVariableValue(
        name='¿Fuera de horario?',
        check=py_trees.common.ComparisonExpression('fuera_de_horario', True, operator.eq),
    )
    check_intruso = py_trees.behaviours.CheckBlackboardVariableValue(
        name='¿Intruso detectado?',
        check=py_trees.common.ComparisonExpression('intruso_detectado', True, operator.eq),
    )
    disparar_alerta = py_trees_ros.service_clients.FromConstant(
        name='Disparar Alerta',
        service_type=Trigger,
        service_name=SERVICIO_ALERTA,
        service_request=Trigger.Request(),
        key_response='respuesta_alerta',
    )
    # Con memoria: la alerta se dispara UNA vez y luego se queda vigilando (RUNNING)
    # hasta que el intruso desaparece; entonces la secuencia exterior falla y se resetea.
    alerta = py_trees.composites.Sequence(
        name='Alerta',
        memory=True,
        children=[disparar_alerta, py_trees.behaviours.Running(name='Vigilar intruso')],
    )
    protocolo_intruso = py_trees.composites.Sequence(
        name='Protocolo Intruso',
        memory=False,
        children=[check_horario, check_intruso, alerta],
    )

    # 3. Rama de patrulla
    patrulla = Patrulla(name='Patrulla', ruta=ruta, vueltas=vueltas)

    # Selector sin memoria: reevalúa el intruso en cada tick (prioridad sobre la patrulla)
    guardia = py_trees.composites.Selector(
        name='Guardia',
        memory=False,
        children=[protocolo_intruso, patrulla],
    )

    # Raíz en paralelo con synchronise=False para que Intruso -> BB siga en cada tick
    return py_trees.composites.Parallel(
        name='Raíz',
        policy=py_trees.common.ParallelPolicy.SuccessOnAll(synchronise=False),
        children=[intruso_a_bb, guardia],
    )


_pub_initialpose = None


def fijar_pose_casa(nodo, silencioso=False):
    """Publica /initialpose en CASA (robot puesto a mano en el cruce mirando al
    pasillo lateral) para que AMCL no empiece mal localizado."""
    global _pub_initialpose
    if _pub_initialpose is None:
        _pub_initialpose = nodo.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
    pub = _pub_initialpose
    ini = PoseWithCovarianceStamped()
    ini.header.frame_id = 'map'
    ini.pose.pose = crear_pose(CASA[0], CASA[1], math.radians(CASA[2])).pose
    ini.pose.covariance[0] = ini.pose.covariance[7] = ini.pose.covariance[35] = 0.05
    for _ in range(3):
        ini.header.stamp = nodo.get_clock().now().to_msg()
        pub.publish(ini)
        rclpy.spin_once(nodo, timeout_sec=0.5)
    if not silencioso:
        nodo.get_logger().info(f'Pose inicial fijada en CASA {CASA}')
        rclpy.spin_once(nodo, timeout_sec=2.0)


def esperar_nav2_activo(nodo, reenviar_casa=False, espera_max_servicio=30.0):
    """Espera a que bt_navigator esté ACTIVO. Que exista el servidor de acción no basta:
    mientras Nav2 arranca (o espera la pose inicial para AMCL) rechaza los goals, y la
    patrulla se saltaría todos los puntos. Con reenviar_casa, mientras espera vuelve a
    mandar la pose de CASA (por si AMCL aún no escuchaba cuando se mandó la primera)."""
    cliente = nodo.create_client(GetState, '/bt_navigator/get_state')
    if not cliente.wait_for_service(timeout_sec=espera_max_servicio):
        nodo.get_logger().warn('No encuentro /bt_navigator/get_state: no compruebo si Nav2 '
                               'está activo y empiezo igualmente')
        return True
    nodo.get_logger().info('Esperando a que Nav2 esté activo...')
    t0 = t_casa = time.time()
    while rclpy.ok():
        futuro = cliente.call_async(GetState.Request())
        rclpy.spin_until_future_complete(nodo, futuro, timeout_sec=2.0)
        if futuro.done() and futuro.result().current_state.label == 'active':
            nodo.get_logger().info(f'Nav2 activo ({time.time() - t0:.0f} s)')
            return True
        if reenviar_casa and time.time() - t_casa >= 5.0:
            fijar_pose_casa(nodo, silencioso=True)
            t_casa = time.time()
        if time.time() - t0 > 10:
            nodo.get_logger().info('Nav2 aún no está activo: ¿robot localizado? (casa:=true '
                                   'o 2D Pose Estimate en RViz)', throttle_duration_sec=10.0)
        time.sleep(1.0)
    return False


def main(args=None):
    rclpy.init(args=args)
    nodo = rclpy.create_node('bt_guardia')

    nodo.declare_parameter('fuera_de_horario', True)  # False = modo día: sin alarmas
    nodo.declare_parameter('vueltas', 0)              # 0 = sin parar
    nodo.declare_parameter('inicio', RUTA[0][0])      # punto por el que empezar
    nodo.declare_parameter('casa', False)             # fijar la pose inicial en CASA
    p = lambda n: nodo.get_parameter(n).value  # noqa: E731

    nombres = [r[0] for r in RUTA]
    inicio = str(p('inicio')).upper()
    if inicio not in nombres:
        nodo.get_logger().error(f'Punto {inicio} no existe. Puntos: {nombres}')
        return
    k = nombres.index(inicio)
    ruta = RUTA[k:] + RUTA[:k]

    # Puntos de la ruta en RViz (latched: les llegan también a los RViz abiertos después)
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    pub_puntos = nodo.create_publisher(MarkerArray, TOPIC_PUNTOS, qos)
    pub_puntos.publish(marcadores(nodo.get_clock().now().to_msg()))

    if p('casa'):
        fijar_pose_casa(nodo)
    if not esperar_nav2_activo(nodo, reenviar_casa=bool(p('casa'))):
        return

    raiz = crear_arbol(ruta, int(p('vueltas')), bool(p('fuera_de_horario')))
    patrulla = next(b for b in raiz.iterate() if isinstance(b, Patrulla))
    arbol = py_trees_ros.trees.BehaviourTree(raiz)
    try:
        arbol.setup(node=nodo, timeout=15.0)
    except RuntimeError as e:
        nodo.get_logger().error(
            f'No se pudo preparar el árbol: {e}. ¿Está en marcha vigilante.launch.py '
            f'(gestor_alerta da {SERVICIO_ALERTA}) y la navegación ({ACCION_NAV2})?')
        nodo.destroy_node()
        rclpy.try_shutdown()
        raise SystemExit(1)
    arbol.tick_tock(period_ms=100)  # 10 ticks por segundo

    try:
        # La raíz no termina nunca (Intruso -> BB sigue escuchando): se sale al acabar la
        # patrulla, salvo si en ese momento hay un intruso (se sigue vigilando)
        while rclpy.ok() and not (patrulla.terminada and
                                  patrulla.status == py_trees.common.Status.SUCCESS):
            rclpy.spin_once(nodo, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        # Llama a terminate() de todo lo que esté activo (cancela el goal de Nav2)
        arbol.root.stop(py_trees.common.Status.INVALID)
        arbol.shutdown()
        nodo.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
