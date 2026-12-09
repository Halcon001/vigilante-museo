"""
Behavior tree del vigilante del museo.

    Guardia (Selector, se reevalúa en cada tick)
    ├── Seguridad visual     detiene la patrulla ante una persona fuera de horario
    └── Patrulla             recorre la ruta y se detiene ante cada cuadro

La alerta de ropa oscura se confirma en comportamiento_vision y la gestiona
gestor_alerta. Si la visión se pierde, el robot también se detiene por seguridad.

La patrulla se basa en la que ya se probó en el robot real: árbol de Nav2 que solo
replanifica si la ruta deja de valer (la CPU del robot va justa), da el punto por
alcanzado si Nav2 falla estando a menos de DIST_LLEGADA y corrige la orientación con
la acción Spin de Nav2.

Necesita en el robot: base, láser, TF del láser y navegación (robot/lanzar_robot.sh),
y el robot localizado en el mapa (ver README.md). Se arranca con
    ros2 run vigilante_museo bt_guardia --ros-args -p fuera_de_horario:=true
    ros2 run vigilante_museo bt_guardia --ros-args -p vueltas:=1 -p inicio:=C6 -p casa:=true
"""
import math
import time
from pathlib import Path

import py_trees
import py_trees_ros
import rclpy
from ament_index_python.packages import get_package_share_directory
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import PoseWithCovarianceStamped
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose, Spin
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, String
from visualization_msgs.msg import Marker, MarkerArray

from vigilante_museo.comun import (
    ACCION_NAV2,
    ACCION_SPIN,
    TOPIC_PATRULLA_ESTADO,
    TOPIC_PATRULLA_PUNTOS,
    TOPIC_PERSONA,
    crear_pose,
)
from vigilante_museo.politica import debe_pausar_patulla
from vigilante_museo.rutas import cargar_configuracion_patrulla

# ---------------------------------------------------------------------------
TIEMPO_MIRANDO = 5.0      # s parado delante de cada cuadro
TIEMPO_MAX_TRAMO = 120.0  # s; si tarda más en llegar a un punto, se lo salta
TIEMPO_MAX_GIRO = 20.0    # s para la corrección de orientación
DIST_LLEGADA = 0.6        # m; si Nav2 falla pero el robot está más cerca, se da por llegado
ERROR_GIRO = 0.25         # rad (~15º); por debajo no se corrige la orientación
# Árbol de Nav2 que solo replanifica si la ruta deja de ser válida (el de por defecto
# replanifica 1 vez por segundo y satura la CPU del robot). Ruta dentro del ROBOT.
BT_XML_NAV2 = str(
    Path(get_package_share_directory('nav2_bt_navigator'))
    / 'behavior_trees'
    / 'navigate_w_recovery_and_replanning_only_if_path_becomes_invalid.xml'
)

def yaw_de(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def normalizar(a):
    return math.atan2(math.sin(a), math.cos(a))


def marcadores(stamp, ruta):
    """Flechas (rojo = cuadro, azul = pasillo) y nombres de los puntos para RViz."""
    arr = MarkerArray()
    for i, (nombre, tipo, x, y, yaw) in enumerate(ruta):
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
        self.pub_estado = self.node.create_publisher(
            String, TOPIC_PATRULLA_ESTADO, 10
        )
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


class PausarPorPresencia(py_trees.behaviour.Behaviour):
    def __init__(self, fuera_de_horario, timeout_sec):
        super().__init__('Seguridad visual')
        self.fuera_de_horario = fuera_de_horario
        self.timeout_sec = timeout_sec
        self.persona_detectada = None
        self.ultima_deteccion = None
        self._aviso_espera = False

    def setup(self, **kwargs):
        self.node = kwargs['node']
        self.node.create_subscription(
            Bool, TOPIC_PERSONA, self._recibir_estado, 10
        )

    def _recibir_estado(self, mensaje):
        self.persona_detectada = mensaje.data
        self.ultima_deteccion = time.monotonic()

    def update(self):
        reciente = (
            self.ultima_deteccion is not None
            and time.monotonic() - self.ultima_deteccion <= self.timeout_sec
        )
        if not reciente:
            if not self._aviso_espera:
                self.node.get_logger().warning(
                    'Patrulla detenida hasta recibir detecciones visuales recientes.'
                )
                self._aviso_espera = True
            return py_trees.common.Status.RUNNING

        pausar = debe_pausar_patulla(
            self.fuera_de_horario,
            self.persona_detectada,
        )
        if pausar:
            if not self._aviso_espera:
                self.node.get_logger().warning(
                    'Persona detectada fuera de horario; patrulla en pausa.'
                )
                self._aviso_espera = True
            return py_trees.common.Status.RUNNING

        self._aviso_espera = False
        return py_trees.common.Status.FAILURE


def crear_arbol(ruta, vueltas, fuera_de_horario, timeout_vision):
    seguridad = PausarPorPresencia(fuera_de_horario, timeout_vision)
    patrulla = Patrulla(name='Patrulla', ruta=ruta, vueltas=vueltas)
    guardia = py_trees.composites.Selector(
        name='Guardia',
        memory=False,
        children=[seguridad, patrulla],
    )
    return guardia, patrulla


_pub_initialpose = None


def fijar_pose_casa(nodo, pose_casa, silencioso=False):
    """Publica /initialpose en CASA (robot puesto a mano en el cruce mirando al
    pasillo lateral) para que AMCL no empiece mal localizado."""
    global _pub_initialpose
    if _pub_initialpose is None:
        _pub_initialpose = nodo.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
    pub = _pub_initialpose
    ini = PoseWithCovarianceStamped()
    ini.header.frame_id = 'map'
    ini.pose.pose = crear_pose(
        pose_casa[0], pose_casa[1], math.radians(pose_casa[2])
    ).pose
    ini.pose.covariance[0] = ini.pose.covariance[7] = ini.pose.covariance[35] = 0.05
    for _ in range(3):
        ini.header.stamp = nodo.get_clock().now().to_msg()
        pub.publish(ini)
        rclpy.spin_once(nodo, timeout_sec=0.5)
    if not silencioso:
        nodo.get_logger().info(f'Pose inicial fijada en CASA {pose_casa}')
        rclpy.spin_once(nodo, timeout_sec=2.0)


def esperar_nav2_activo(
    nodo, pose_casa, reenviar_casa=False, espera_max_servicio=30.0
):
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
            fijar_pose_casa(nodo, pose_casa, silencioso=True)
            t_casa = time.time()
        if time.time() - t0 > 10:
            nodo.get_logger().info('Nav2 aún no está activo: ¿robot localizado? (casa:=true '
                                   'o 2D Pose Estimate en RViz)', throttle_duration_sec=10.0)
        time.sleep(1.0)
    return False


def main(args=None):
    rclpy.init(args=args)
    nodo = rclpy.create_node('bt_guardia')

    archivo_default = (
        Path(get_package_share_directory('vigilante_museo'))
        / 'config'
        / 'patrulla.json'
    )
    nodo.declare_parameter('config_file', str(archivo_default))
    nodo.declare_parameter('fuera_de_horario', False)
    nodo.declare_parameter('vueltas', 0)
    nodo.declare_parameter('inicio', '')
    nodo.declare_parameter('casa', False)
    nodo.declare_parameter('vision_timeout_sec', 1.0)

    archivo_config = Path(
        nodo.get_parameter('config_file').value
    ).expanduser()
    try:
        pose_casa, ruta_completa = cargar_configuracion_patrulla(archivo_config)
    except (OSError, ValueError) as error:
        nodo.get_logger().error(f'No se pudo cargar {archivo_config}: {error}')
        nodo.destroy_node()
        rclpy.try_shutdown()
        raise SystemExit(1)
    fuera_de_horario = nodo.get_parameter('fuera_de_horario').value
    vueltas = nodo.get_parameter('vueltas').value
    inicio = str(nodo.get_parameter('inicio').value).upper()
    casa = nodo.get_parameter('casa').value
    timeout_vision = nodo.get_parameter('vision_timeout_sec').value
    if vueltas < 0:
        raise ValueError('vueltas no puede ser negativo.')
    if timeout_vision <= 0.0:
        raise ValueError('vision_timeout_sec debe ser positivo.')

    nombres = [r[0] for r in ruta_completa]
    inicio = inicio or nombres[0]
    if inicio not in nombres:
        nodo.get_logger().error(f'Punto {inicio} no existe. Puntos: {nombres}')
        nodo.destroy_node()
        rclpy.try_shutdown()
        return
    k = nombres.index(inicio)
    ruta = ruta_completa[k:] + ruta_completa[:k]

    # Puntos de la ruta en RViz (latched: les llegan también a los RViz abiertos después)
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    pub_puntos = nodo.create_publisher(MarkerArray, TOPIC_PATRULLA_PUNTOS, qos)
    pub_puntos.publish(marcadores(nodo.get_clock().now().to_msg(), ruta))

    if casa:
        fijar_pose_casa(nodo, pose_casa)
    if not esperar_nav2_activo(
        nodo,
        pose_casa,
        reenviar_casa=casa,
    ):
        nodo.destroy_node()
        rclpy.try_shutdown()
        return

    raiz, patrulla = crear_arbol(
        ruta,
        int(vueltas),
        bool(fuera_de_horario),
        float(timeout_vision),
    )
    arbol = py_trees_ros.trees.BehaviourTree(raiz)
    try:
        arbol.setup(node=nodo, timeout=15.0)
    except RuntimeError as e:
        nodo.get_logger().error(
            f'No se pudo preparar el árbol: {e}. '
            f'¿Está en marcha el gestor de alertas y la navegación ({ACCION_NAV2})?'
        )
        nodo.destroy_node()
        rclpy.try_shutdown()
        raise SystemExit(1)
    arbol.tick_tock(period_ms=100)  # 10 ticks por segundo

    try:
        # La patrulla puede terminar tras las vueltas pedidas; la seguridad sigue activa.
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
