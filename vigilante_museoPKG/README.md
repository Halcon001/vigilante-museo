# Paquete `vigilante_museo`

Paquete ROS 2 Jazzy que consolida percepción, navegación, patrulla y alertas del
vigilante. Los drivers del Turtlebot siguen ejecutándose en el robot; la
percepción YOLO, Nav2 y la coordinación se pueden ejecutar en el portátil.

```text
cámara + láser → detector YOLO → comportamiento visual
                                     ├─ persona fuera de horario → pausa la patrulla
                                     └─ ropa negra confirmada → gestor de alerta

AMCL + Nav2 ← árbol de comportamiento → ruta por pasillos y cuadros
```

## Requisitos e interfaces

ROS 2 Jazzy, Nav2, SLAM Toolbox, `py_trees_ros` y los drivers de Kobuki y láser
deben estar instalados donde corresponda. Para MVSim instala también
`ros-jazzy-mvsim`; Gazebo es opcional. En Ubuntu 24.04:

```bash
sudo apt install ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox \
  ros-jazzy-nav2-simple-commander ros-jazzy-py-trees-ros \
  ros-jazzy-tf2-geometry-msgs ros-jazzy-mvsim python3-pydot
/usr/bin/python3 -m pip install --user --break-system-packages \
  torch torchvision --index-url https://download.pytorch.org/whl/cpu
/usr/bin/python3 -m pip install --user --break-system-packages \
  -r vigilante_museoPKG/requirements.txt
```

Los drivers se ejecutan por separado y deben proporcionar:

- `/scan` (`sensor_msgs/LaserScan`), `/odom` y TF `odom -> base_link`.
- Control de ruedas desde `/cmd_vel`.
- TF estática desde `base_link` al frame del láser y a los frames de cámara.
- Cámara publicando imágenes comprimidas en `/image_raw/compressed` y láser en
  `/scan_filtered` (son argumentos del launch y pueden cambiarse).
- Para el detector YOLO: paquetes Python `ultralytics`, `opencv-python` y
  `numpy`, además de los paquetes ROS declarados en `package.xml`.

El detector puede descargar `yolov8n-seg.pt` al ejecutarse por primera vez si no
está disponible localmente. Si faltan mensajes del detector, el ejecutor de
waypoints espera y no envía objetivos de movimiento.

## Compilar

Desde la raíz del repositorio:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --base-paths vigilante_museoPKG
source install/setup.bash
```

## Crear un mapa

Arranca primero los drivers. Conduce el robot despacio y bajo supervisión:

```bash
ros2 launch vigilante_museo mapping.launch.py
```

Cuando SLAM Toolbox haya cubierto la zona, guarda el mapa:

```bash
mkdir -p ~/maps
ros2 run nav2_map_server map_saver_cli -f ~/maps/museo
```

Se generan `~/maps/museo.yaml` y la imagen del mapa. Durante el mapeado, la
conducción debe venir de una herramienta de teleoperación independiente; este
paquete no pone en marcha un controlador de movimiento en ese modo.

## Lanzamiento integrado en el robot real

Primero inicia en el robot la base, la cámara, el láser y sus TF. El portátil y
el robot deben compartir el mismo `ROS_DOMAIN_ID`. Desde el portátil:

```bash
ros2 launch vigilante_museo mission.launch.py \
  fuera_de_horario:=true casa:=true
```

`mission.launch.py` arranca el detector, AMCL/Nav2, el comportamiento visual, la
transformación de posiciones al mapa, el gestor de alertas y el árbol de
patrulla. `casa:=true` solo debe usarse si el robot está físicamente en la pose
CASA definida en `config/patrulla.json`; en otro caso fija la pose inicial en
RViz (`use_rviz:=true`).

`fuera_de_horario` es un modo manual (por defecto `false`); todavía no hay horas
de apertura configuradas por reloj. Fuera de horario, cualquier persona válida
pausa la patrulla y cancela el objetivo actual. Cuando deja de detectarse, se
reanuda en el mismo punto. La ropa negra confirmada durante cinco imágenes activa
la alerta de la base Kobuki y el topic de mensaje. Durante el horario de apertura
no se pausa por presencia ni se activa esa alerta. Si se pierde el flujo de
detecciones, la patrulla se detiene por seguridad.

`mission.launch.py` es el controlador recomendado. No ejecutes a la vez
`seguir_waypoints`, `bt_guardia` ni otro controlador de Nav2: todos pueden enviar
objetivos de movimiento.

## Detección visual y alerta

`detector_personas.launch.py` ejecuta YOLO sobre las imágenes y publica
información JSON en `/persona/info`. Por defecto, considera oscuro un píxel
cuyo brillo HSV es inferior a 70 (`v_negro`) y activa `ropa_negra` cuando la
fracción de píxeles oscuros alcanza el 60 % (`frac_negro`) en las partes
visibles de la ropa. Para ajustar el umbral:

```bash
ros2 launch vigilante_museo detector_personas.launch.py frac_negro:=0.6
```

`comportamiento_vision` consume `/persona/info` y publica presencia en
`/behavior/person_detected`. Fuera del horario de apertura, el ejecutor pausa
ante cualquier persona válida. Si además se detecta `ropa_negra` durante cinco
imágenes consecutivas, `comportamiento_vision` publica `true` en
`/behavior/dark_clothing_alert`; la alerta vuelve a `false` cuando deja de
confirmarse. Durante el horario de apertura no se activa la alerta por ropa
oscura. `gestor_alerta` reacciona al flanco de activación y publica el texto en
`/alerta/mensaje`, además de emitir pitidos si está disponible
`kobuki_ros_interfaces`. También ofrece el servicio `/alerta/activar`. La alerta
es una indicación neutral de ropa oscura, no una identificación de conducta
delictiva, y no sustituye un paro de emergencia físico.

`posicion_persona_mapa` transforma `/persona/posicion` desde `base_link` al
frame `map` y publica `/persona/posicion_mapa`.

## Simulación

Los mundos de MVSim y Gazebo, el mapa y los parámetros Nav2 están incluidos en el
paquete. Para iniciar la simulación con MVSim:

```bash
ros2 launch vigilante_museo simulation.launch.py \
  simulador:=mvsim fuera_de_horario:=true
```

Para Gazebo, añade `simulador:=gazebo`; para abrir las interfaces gráficas,
`headless:=false use_rviz:=true`. La simulación usa el dominio ROS 30 aislado.
El nodo `/vision_simulada` genera detecciones de prueba; se puede simular una
persona oscura así:

```bash
ros2 param set /vision_simulada persona_detectada true
ros2 param set /vision_simulada ropa_negra true
```

Para retirar la persona, establece `persona_detectada` a `false`. La ruta y la
pose CASA se comparten entre la patrulla real y la simulación en
[`config/patrulla.json`](./config/patrulla.json). La patrulla se detiene unos
segundos en cada waypoint de tipo `cuadro`; todavía no verifica el estado del
cuadro mediante ArUco.

## Componentes principales

| Archivo | Responsabilidad |
|---|---|
| [`launch/mission.launch.py`](./launch/mission.launch.py) | Arranque integrado para detector, Nav2, comportamiento, alertas y patrulla real. |
| [`launch/simulation.launch.py`](./launch/simulation.launch.py) | Arranca el museo en MVSim o Gazebo con detecciones simuladas. |
| [`launch/mapping.launch.py`](./launch/mapping.launch.py) | Inicia SLAM Toolbox con los frames y el topic de láser configurados. |
| [`launch/navigation.launch.py`](./launch/navigation.launch.py) | Inicia AMCL, Nav2, el comportamiento visual y RViz opcional. |
| [`launch/detector_personas.launch.py`](./launch/detector_personas.launch.py) | Ejecuta el detector YOLO sobre la cámara y calcula la fracción de ropa oscura. |
| [`vigilante_museo/seguir_waypoints.py`](./vigilante_museo/seguir_waypoints.py) | Carga waypoints y supervisa el recorrido ante personas o pérdida de detecciones. |
| [`vigilante_museo/bt_guardia.py`](./vigilante_museo/bt_guardia.py) | Árbol de comportamiento: patrulla, inspección de paradas y pausa/reanudación. |
| [`vigilante_museo/comportamiento_vision.py`](./vigilante_museo/comportamiento_vision.py) | Publica presencia y alerta de ropa oscura confirmada. |
| [`vigilante_museo/gestor_alerta.py`](./vigilante_museo/gestor_alerta.py) | Emite el mensaje y los pitidos ante la alerta visual confirmada. |
| [`vigilante_museo/posicion_persona_mapa.py`](./vigilante_museo/posicion_persona_mapa.py) | Transforma la posición detectada al frame del mapa. |
| [`config/patrulla.json`](./config/patrulla.json) | Pose CASA y ruta común para patrulla y simulación. |
| [`maps/`](./maps) y [`simulation/`](./simulation) | Mapas, mundos y parámetros de los simuladores. |
