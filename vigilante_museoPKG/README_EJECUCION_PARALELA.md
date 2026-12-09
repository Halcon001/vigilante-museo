# Vigilante del museo: ejecución en paralelo con el Turtlebot

Guía para el grupo. Explica cómo arrancar **todo el paquete a la vez** con un solo comando y
cómo añadir vuestro código para que corra en paralelo con el resto.

> Esta guía explica la prueba de **detector + alerta + teleoperación**.
> Para iniciar la patrulla integrada con Nav2, comportamiento y alertas, usa
> `mission.launch.py` como se describe en [`README.md`](./README.md).

---

## 1. Idea general

En ROS 2 cada programa es un **nodo** y los nodos se hablan por **topics**. Por eso se pueden
ejecutar a la vez y por separado: ninguno importa el código del otro, solo se suscriben a los
topics que les interesan. El paquete aprovecha esto: `bringup.launch.py` arranca varios nodos
en paralelo, y cualquier compañero puede añadir su nodo sin tocar los demás.

```text
ROBOT (Turtlebot)                         PORTÁTIL
─────────────────                         ────────────────────────────────────────────
kobuki (base, /cmd_vel) <───────────────── teleop_twist_keyboard (otra terminal)
mjpeg_cam_node ── /image_raw/compressed ─┐
urg_node2 ─────── /scan_filtered ────────┼─> detector_personas ─> /persona/info (JSON)
static TF ─────── base_link -> laser ────┘                        /persona/detectada
                                                                  /persona/posicion
                                                                  /persona/imagen
                                                                         │
                                          comportamiento_vision <────────┘
                                             ├─> /behavior/person_detected (Bool)
                                             └─> /behavior/dark_clothing_alert (Bool)
                                                              │
                                              vuestro nodo <──┘   (aquí se enchufa lo nuevo)
```

**Regla de oro:** en el robot solo corren los drivers del hardware. YOLO y todo lo demás
corren en el portátil (YOLO no se instala en los Turtlebot).

## 2. Qué lanza `bringup.launch.py`

| Nodo | Qué hace |
|---|---|
| `detector_personas` | YOLO sobre la imagen de la webcam + láser para la distancia. Publica `/persona/*`. |
| `comportamiento_vision` | Lee `/persona/info`. Publica si hay persona y, tras 5 imágenes seguidas con ropa oscura, una alerta. |
| `gestor_alerta` | Publica el mensaje de alerta y activa los pitidos de la base Kobuki si están disponibles. |

**No** arranca Nav2, AMCL, el mapa ni `seguir_waypoints` (todavía no se usan en esta prueba).
La teleoperación va en otra terminal porque necesita teclado.

## 3. Instalación (una vez por portátil)

Requisitos: Ubuntu 24.04 con ROS 2 Jazzy, `colcon` y `teleop_twist_keyboard`.

```bash
sudo apt install ros-jazzy-teleop-twist-keyboard
```

Dependencias de Python del detector. Usad el Python del sistema y **sin conda activo**
(`conda deactivate`), o `rclpy`/`cv_bridge` no se encuentran:

```bash
/usr/bin/python3 -m pip install --user --break-system-packages \
    torch torchvision --index-url https://download.pytorch.org/whl/cpu
/usr/bin/python3 -m pip install --user --break-system-packages \
    "numpy<2" "opencv-python<4.12" ultralytics
```

(`numpy<2` y `opencv-python<4.12` son importantes: con versiones más nuevas `cv_bridge` deja de funcionar.)

El modelo `yolov8n-seg.pt` se descarga solo la primera vez que arranca el detector
(hace falta internet esa primera vez).

## 4. Compilar

Si el paquete no está dentro de un workspace, se puede compilar desde fuera sin ensuciar la
carpeta del repositorio. Desde la carpeta que **contiene** `vigilante_museoPKG`:

```bash
conda deactivate 2>/dev/null
source /opt/ros/jazzy/setup.bash

colcon build --symlink-install \
  --base-paths vigilante_museoPKG \
  --build-base ~/ws_vigilante/build \
  --install-base ~/ws_vigilante/install \
  --packages-select vigilante_museo

source ~/ws_vigilante/install/setup.bash
```

Alternativa clásica: copiar o enlazar `vigilante_museoPKG` en `~/mi_ws/src/` y hacer
`colcon build --symlink-install` desde `~/mi_ws`.

Con `--symlink-install` no hace falta recompilar al editar un `.py` o un launch que ya
existía. **Sí** hay que recompilar si añadís un fichero nuevo (launch, nodo o entry point).

## 5. Ejecutar (con el robot)

Datos de cada sesión (**cambian según el robot que os toque**):

```bash
export NUM=4              # número del robot  (= ROS_DOMAIN_ID)
export IP=192.168.1.8     # IP del robot
```

Wifi del laboratorio: `labrobot5-1` o `labrobot5-2`. Comprobad con `ping -c 2 $IP`.
Cada bloque va en una **terminal distinta**.

### 5.1 Robot (ssh, contraseña `ros`)

Una terminal por comando: `ssh turtlebot@$IP` y luego:

```bash
# R1 – base Kobuki (sin esto no se mueve)
ros2 launch kobuki kobuki.launch.py

# R2 – webcam (publica /image_raw/compressed)
cd ~/ros2_ws && source install/setup.bash && ros2 run mjpeg_cam mjpeg_cam_node

# R3 – láser (publica /scan_filtered)
ros2 launch urg_node2 urg_node2.launch.py scan_topic_name:=scan_filtered

# R4 – TF base_link -> laser
ros2 run tf2_ros static_transform_publisher 0 0 0 1 0 0 0 base_link laser
```

### 5.2 Portátil

```bash
# P0 – comprobar que el portátil ve el robot (si no sale nada, no sigáis)
conda deactivate 2>/dev/null
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=$NUM
ros2 daemon stop
ros2 topic hz /image_raw/compressed
ros2 topic hz /scan_filtered
```

```bash
# P1 – prueba del detector y el comportamiento visual
conda deactivate 2>/dev/null
source /opt/ros/jazzy/setup.bash
source ~/ws_vigilante/install/setup.bash
export ROS_DOMAIN_ID=$NUM
ros2 launch vigilante_museo bringup.launch.py
```

```bash
# P2 – teleoperación (i avanza, , retrocede, j/l giran, k para)
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=$NUM
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

```bash
# P3 – comprobar que funciona
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=$NUM
ros2 node list                                   # detector, comportamiento y gestor de alertas
ros2 topic echo /persona/detectada               # true si hay alguien delante
ros2 topic echo /behavior/dark_clothing_alert    # true tras ~5 imágenes con ropa oscura
```

Primero probad con velocidad baja, el robot en el suelo y espacio libre alrededor.

### 5.3 Argumentos de `bringup.launch.py`

| Argumento | Por defecto | Para qué |
|---|---|---|
| `ventana` | `true` | ventana con los recuadros del detector (`false` si no la queréis) |
| `topic_rgb` | `/image_raw/compressed` | topic de la webcam |
| `topic_scan` | `/scan_filtered` | topic del láser |
| `imagenes_seguidas` | `5` | imágenes seguidas con ropa oscura para activar la alerta |
| `fuera_de_horario` | `false` | modo manual; `true` activa la alerta de ropa oscura |

Ejemplo: `ros2 launch vigilante_museo bringup.launch.py ventana:=false imagenes_seguidas:=8`.
Para activar la alerta de ropa oscura fuera del horario de apertura, añadid
`fuera_de_horario:=true`; por defecto el modo está desactivado. El horario aún no
se calcula automáticamente: hay que cambiar este argumento según corresponda.
El detector tiene más parámetros (umbral de YOLO, brillo de "negro", distancia máxima…);
están en `launch/detector_personas.launch.py`.

### 5.4 Sistema completo: patrulla, Nav2 y alertas

Con los drivers del robot ya en marcha, ejecutad desde el portátil:

```bash
ros2 launch vigilante_museo mission.launch.py \
  fuera_de_horario:=true casa:=true
```

`casa:=true` presupone que el robot está colocado en CASA. Si se localiza con RViz,
usad `use_rviz:=true` y `casa:=false`. Este lanzamiento inicia también la
navegación y la patrulla; no ejecutéis a la vez `bringup.launch.py` ni otro
controlador de Nav2.

## 6. Cómo añadir vuestro código en paralelo

Hay dos formas. Las dos funcionan a la vez que lo anterior.

**A) Probarlo suelto (lo más rápido).** Escribid un nodo que se suscriba a los topics y
ejecutadlo en otra terminal con `python3 mi_nodo.py` (con ROS cargado y el mismo
`ROS_DOMAIN_ID`). Mínimo para reaccionar a una persona:

```python
import json
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

class MiNodo(Node):
    def __init__(self):
        super().__init__('mi_nodo')
        self.create_subscription(String, '/persona/info', self.cb, 10)

    def cb(self, msg):
        personas = [p for p in json.loads(msg.data) if p['valida']]   # filtrad siempre por 'valida'
        if personas:
            self.get_logger().info(f"Persona a {personas[0]['distancia']} m")

rclpy.init()
rclpy.spin(MiNodo())
```

**B) Meterlo en el paquete y en el bringup (para que arranque con todo).**

1. Poned el fichero en `vigilante_museo/` (junto a `comportamiento_vision.py`) con una
   función `main()`.
2. Añadid una línea en `setup.py`, dentro de `console_scripts`:
   `'mi_nodo = vigilante_museo.mi_nodo:main',`
3. Añadid el nodo en `launch/bringup.launch.py` y ponedlo en la lista que devuelve
   `LaunchDescription`:
   ```python
   mi_nodo = Node(package='vigilante_museo', executable='mi_nodo', name='mi_nodo', output='screen')
   ```
4. Recompilad (hay entry point nuevo) y lanzad con `ros2 launch vigilante_museo bringup.launch.py`.

Para el formato completo de `/persona/info` (distancia, ángulo, `ropa_negra`, `valida`…) ver
`INTEGRACION_DETECTOR.md`.

> No ejecutéis a la vez `comportamiento_vision` y `ejemplo_uso_detector.py`: publican en el
> mismo topic de alerta y se pisarían.

## 7. Problemas frecuentes

| Síntoma | Causa probable |
|---|---|
| `ros2 topic list` no muestra topics del robot | `ROS_DOMAIN_ID` distinto del número del robot, o wifi equivocada. Probad `ros2 daemon stop`. |
| `ros2 topic hz` no da imágenes | La webcam (R2) no está en marcha en el robot. |
| El detector no da distancia (`null`) | Falta el láser (R3) o la TF (R4). |
| `ModuleNotFoundError: rclpy` o `cv_bridge` | Hay conda activo. `conda deactivate` y usad `/usr/bin/python3`. |
| El detector no arranca la primera vez | Falta internet para descargar `yolov8n-seg.pt`, o falta `ultralytics`/torch. |
| El robot no se mueve con el teclado | La base (R1) no está en marcha, o no hay foco en la terminal del teleop. |
| `Package 'vigilante_museo' not found` | Falta `source ~/ws_vigilante/install/setup.bash` en esa terminal. |
| Va lento | YOLO corre en CPU. Subid `cada_n_imagenes` en el launch del detector (procesa 1 de cada N imágenes). |

## 8. Límites actuales

- El modo fuera de horario se activa manualmente; todavía no hay una agenda con horas de apertura.
- La patrulla se detiene ante cada waypoint tipo `cuadro`, pero no valida el cuadro con ArUco.
- La ropa oscura es una señal visual, no una identificación de conducta delictiva.

## 9. Qué subir a git (y qué no)

Subid: `vigilante_museoPKG/` y las guías. **No subáis:** `__pycache__/`, `*.pyc`, `*.pt`
(el modelo se descarga solo), `logs/`, ni las carpetas `build/`, `install/` y `log/` de colcon.
Un `.gitignore` mínimo:

```gitignore
__pycache__/
*.pyc
*.pt
logs/
build/
install/
log/
```
