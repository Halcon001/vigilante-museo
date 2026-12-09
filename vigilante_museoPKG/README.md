# Vigilante del museo

Paquete ROS 2 Jazzy que integra detección visual, navegación, patrulla y alertas.
Los drivers de la base, la cámara y el láser corren en el robot; YOLO, Nav2 y la
coordinación pueden correr en el portátil.

```text
cámara + láser → detector → comportamiento visual
                              ├─ persona fuera de horario → pausa de patrulla
                              └─ ropa oscura confirmada → gestor de alertas
AMCL + Nav2 ← árbol de comportamiento → ruta compartida
```

La detección de ropa oscura es una señal visual, no una identificación de
conducta delictiva.

## Requisitos e instalación

Se necesita Ubuntu 24.04, ROS 2 Jazzy, `colcon`, Nav2, SLAM Toolbox y
`py_trees_ros`. Para la simulación con MVSim instala también `mvsim`; Gazebo es
opcional. Los drivers físicos de Kobuki, cámara y láser se instalan en el robot.

```bash
sudo apt install ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox \
  ros-jazzy-nav2-simple-commander ros-jazzy-py-trees-ros \
  ros-jazzy-tf2-geometry-msgs ros-jazzy-mvsim python3-pydot
/usr/bin/python3 -m pip install --user --break-system-packages \
  torch torchvision --index-url https://download.pytorch.org/whl/cpu
/usr/bin/python3 -m pip install --user --break-system-packages \
  -r vigilante_museoPKG/requirements.txt
```

Usa `/usr/bin/python3` y desactiva Conda antes de cargar ROS:

```bash
conda deactivate 2>/dev/null
source /opt/ros/jazzy/setup.bash
```

El detector puede descargar `yolov8n-seg.pt` la primera vez que se ejecuta. Para
comprobar el entorno también está disponible `bash comprobar_entorno.sh` desde
la raíz del repositorio.

## Compilar

Desde la raíz del repositorio:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --base-paths vigilante_museoPKG
source install/setup.bash
```

## Drivers del robot

El robot y el portátil deben usar el mismo `ROS_DOMAIN_ID`. Inicia los drivers
en el robot, cada uno en una terminal:

```bash
# Base Kobuki
ros2 launch kobuki kobuki.launch.py

# Cámara comprimida
cd ~/ros2_ws && source install/setup.bash
ros2 run mjpeg_cam mjpeg_cam_node

# Láser
ros2 launch urg_node2 urg_node2.launch.py scan_topic_name:=scan_filtered

# TF del láser; publícala solo si no existe ya
ros2 run tf2_ros static_transform_publisher \
  0 0 0 1 0 0 0 base_link laser
```

La cámara debe publicar `/image_raw/compressed`, el láser `/scan_filtered`, y
Nav2 debe recibir `/odom`, TF `odom -> base_link` y control por `/cmd_vel`.

## Modos de ejecución

### Detector, alertas y teleoperación

Con los drivers activos, desde el portátil y la raíz del workspace:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=4
ros2 launch vigilante_museo bringup.launch.py ventana:=false
```

Este modo inicia detector, comportamiento visual y gestor de alertas, pero no
Nav2 ni la patrulla. Para conducir manualmente, ejecuta en otra terminal:

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=4
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

### Sistema integrado con patrulla

Primero inicia los drivers y configura/localiza el robot en el mapa. Después:

```bash
ros2 launch vigilante_museo mission.launch.py \
  fuera_de_horario:=true casa:=true
```

`casa:=true` solo corresponde si el robot está en la pose CASA de
[`config/patrulla.json`](./config/patrulla.json). Si no, usa RViz para fijar su
pose (`use_rviz:=true`, `casa:=false`). `fuera_de_horario` es manual; no hay una
agenda automática. Fuera de horario, cualquier persona válida pausa la patrulla
y cancela el objetivo actual. Al desaparecer la detección, se reanuda en el
mismo waypoint. La ropa oscura confirmada durante cinco imágenes activa la
alerta. Si se pierde el flujo visual, la patrulla se detiene por seguridad.

No ejecutes `bt_guardia` directamente junto con `mission.launch.py` ni inicies
otro controlador de Nav2: ambos podrían enviar objetivos simultáneamente.

### Crear un mapa

Con los drivers activos, inicia SLAM:

```bash
ros2 launch vigilante_museo mapping.launch.py
```

Conduce bajo supervisión y guarda el mapa cuando cubra la zona:

```bash
mkdir -p ~/maps
ros2 run nav2_map_server map_saver_cli -f ~/maps/museo
```

La conducción durante el mapeado debe venir de una herramienta de teleoperación;
este lanzamiento no inicia un controlador de movimiento.

## Detector e interfaces

`detector_personas.launch.py` ejecuta YOLO y publica una detección JSON por
imagen en `/persona/info`.

| Topic | Tipo | Contenido |
|---|---|---|
| `/persona/detectada` | `std_msgs/Bool` | Si hay una persona válida en la imagen. |
| `/persona/info` | `std_msgs/String` | Lista JSON con las detecciones. |
| `/persona/posicion` | `geometry_msgs/PointStamped` | Persona más cercana, en `base_link`. |
| `/persona/imagen` | `sensor_msgs/Image` | Imagen con las cajas de detección. |
| `/behavior/person_detected` | `std_msgs/Bool` | Presencia para el árbol de patrulla. |
| `/behavior/dark_clothing_alert` | `std_msgs/Bool` | Alerta confirmada fuera de horario. |
| `/persona/posicion_mapa` | `geometry_msgs/PointStamped` | Posición transformada a `map`. |
| `/alerta/mensaje` | `std_msgs/String` | Texto de alerta. |

Ejemplo de `/persona/info`:

```json
[
  {
    "caja": [312, 40, 455, 479],
    "conf": 0.87,
    "valida": true,
    "ropa_negra": true,
    "frac_negro": 0.82,
    "distancia": 1.85,
    "fuente_distancia": "laser",
    "angulo_grados": -5.2
  }
]
```

Filtra las detecciones por `valida`. `distancia` puede ser `null`; el ángulo es
0° hacia delante, positivo a la izquierda y negativo a la derecha.
`posicion_persona_mapa` transforma `/persona/posicion` cuando existe una TF
disponible.

El detector considera oscuro un píxel si su brillo HSV es inferior a
`v_negro` (70 por defecto). `ropa_negra` se activa cuando la fracción de píxeles
oscuros alcanza `frac_negro` (0.6 por defecto) en las partes visibles de la
ropa. La patrulla pausa ante cualquier persona fuera de horario; la alerta por
ropa oscura requiere cinco imágenes consecutivas por defecto.

Parámetros habituales de `detector_personas.launch.py`:

| Parámetro | Por defecto | Uso |
|---|---:|---|
| `topic_rgb` | `/image_raw/compressed` | Topic de imagen. |
| `topic_scan` | `/scan_filtered` | Topic del láser. |
| `topic_depth` | `none` | Topic de profundidad si existe. |
| `ventana` | `true` | Mostrar la ventana de detección. |
| `confianza` | `0.35` | Umbral de confianza YOLO. |
| `v_negro` | `70` | Umbral de brillo HSV. |
| `frac_negro` | `0.6` | Fracción mínima de píxeles oscuros. |
| `distancia_max` | `6.0` | Distancia máxima para considerar válida la persona. |
| `offset_camara_grados` | `0.0` | Corrección angular de la cámara. |
| `cada_n_imagenes` | `1` | Procesar una de cada N imágenes. |

En `mission.launch.py` y `bringup.launch.py`, ajusta la confirmación con
`imagenes_seguidas:=8`. La simulación usa cinco imágenes. El servicio manual
`/alerta/activar` también está disponible; la alerta visual publica su mensaje y
activa los pitidos si `kobuki_ros_interfaces` está disponible.

## Simulación

Los mapas, mundos y parámetros Nav2 de MVSim y Gazebo están incluidos:

```bash
ros2 launch vigilante_museo simulation.launch.py \
  simulador:=mvsim fuera_de_horario:=true
```

Para Gazebo, añade `simulador:=gazebo`; para las interfaces gráficas,
`headless:=false use_rviz:=true`. La simulación usa `ROS_DOMAIN_ID=30`. Desde
otra terminal del mismo equipo, establece también:

```bash
export ROS_DOMAIN_ID=30
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 param set /vision_simulada persona_detectada true
ros2 param set /vision_simulada ropa_negra true
```

Para retirar la detección, establece `persona_detectada` a `false`.

## Añadir un nodo propio

Un nodo adicional puede suscribirse a los topics ROS sin importar el detector:

```python
import json

from rclpy.node import Node
from std_msgs.msg import String


class MiNodo(Node):
    def __init__(self):
        super().__init__('mi_nodo')
        self.create_subscription(String, '/persona/info', self.procesar, 10)

    def procesar(self, mensaje):
        personas = [
            persona for persona in json.loads(mensaje.data)
            if persona.get('valida') is True
        ]
        if personas:
            self.get_logger().info(f'{len(personas)} persona(s) válida(s)')
```

Para instalarlo en el paquete, añade su `console_script` en `setup.py`, sus
dependencias en `package.xml` y el nodo al launch correspondiente. No añadas un
segundo `comportamiento_vision` al mismo launch: duplicaría las publicaciones.

## Límites y solución de problemas

- `fuera_de_horario` se establece manualmente; no hay horario automático.
- La patrulla se detiene en waypoints de tipo `cuadro`, pero aún no los valida
  con ArUco.
- Falta `/persona/posicion` o su distancia: comprueba cámara, láser, TF y
  `ROS_DOMAIN_ID`.
- `Package 'vigilante_museo' not found`: carga `install/setup.bash` en esa
  terminal.
- Faltan `rclpy` o `cv_bridge`: desactiva Conda y usa `/usr/bin/python3`.
- El modelo no está disponible: permite la descarga inicial de
  `yolov8n-seg.pt` o instala el archivo localmente.

## Archivos principales

| Ruta | Función |
|---|---|
| [`launch/mission.launch.py`](./launch/mission.launch.py) | Sistema integrado con patrulla real. |
| [`launch/bringup.launch.py`](./launch/bringup.launch.py) | Detector, comportamiento visual y alertas. |
| [`launch/simulation.launch.py`](./launch/simulation.launch.py) | Simulación MVSim/Gazebo. |
| [`launch/mapping.launch.py`](./launch/mapping.launch.py) | SLAM Toolbox. |
| [`vigilante_museo/bt_guardia.py`](./vigilante_museo/bt_guardia.py) | Patrulla, pausas y reanudación. |
| [`config/patrulla.json`](./config/patrulla.json) | Pose CASA y ruta compartida. |
| [`maps/`](./maps) y [`simulation/`](./simulation) | Mapas, mundos y parámetros de simulación. |
