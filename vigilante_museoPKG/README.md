# Paquete `vigilante_museo`

Paquete ROS 2 Jazzy para operar el robot real. Mantiene tres responsabilidades:

```text
drivers del robot (/scan, /odom, TF)
        |
        +--> SLAM Toolbox --> mapa guardado
        |
        +--> AMCL + Nav2 --> objetivos en waypoints --> /cmd_vel

camara + lidar --> detector YOLO --> /persona/info (JSON)
                                      |
                                      +--> persona --> pausa de waypoints
                                      +--> ropa oscura confirmada --> alerta Bool
```

## Requisitos e interfaces

Nav2, SLAM Toolbox y los drivers de Kobuki, RPLIDAR y Astra deben estar
instalados en el robot. Los drivers se ejecutan por separado y deben
proporcionar:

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

Desde la raíz del workspace:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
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

## Navegar por waypoints

Arranca primero los drivers y el detector (por ejemplo, en terminales separadas):

```bash
ros2 launch vigilante_museo detector_personas.launch.py ventana:=false
```

Inicia localización y Nav2 usando el mapa:

```bash
ros2 launch vigilante_museo navigation.launch.py \
  map:=/home/usuario/maps/museo.yaml use_rviz:=true
```

En RViz fija la pose inicial de AMCL con **2D Pose Estimate**. Edita
[`config/waypoints.json`](./config/waypoints.json) con coordenadas `[x, y, yaw]`
en el frame `map` (metros y radianes), por ejemplo:

```json
{
  "waypoints": [[1.0, 0.5, 0.0], [2.0, 1.0, 1.57]]
}
```

En otra terminal, inicia el recorrido:

```bash
ros2 run vigilante_museo seguir_waypoints
```

El nodo espera que Nav2/AMCL estén activos y que las detecciones visuales
recientes indiquen que no hay personas. Ante una persona o una interrupción del
flujo de detecciones, cancela el objetivo actual y espera antes de reintentarlo.
Los objetivos se envían a Nav2; el nodo no publica directamente en `/cmd_vel`.
No ejecutes al mismo tiempo otro controlador de movimiento.

## Detección visual y alerta

`detector_personas.launch.py` ejecuta YOLO sobre las imágenes y publica
información JSON en `/persona/info`. Por defecto, considera oscuro un píxel
cuyo brillo HSV es inferior a 70 (`v_negro`) y activa `ropa_negra` cuando la
fracción de píxeles oscuros alcanza el 60 % (`frac_negro`) en las partes
visibles de la ropa. Para ajustar el umbral:

```bash
ros2 launch vigilante_museo detector_personas.launch.py frac_negro:=0.6
```

`comportamiento_vision` consume `/persona/info`. Publica presencia de persona
en `/behavior/person_detected`, que usa el ejecutor de waypoints para pausar el
recorrido. Tras cinco imágenes consecutivas de una persona válida marcada con
`ropa_negra`, publica `true` en `/behavior/dark_clothing_alert`; publica `false`
cuando deja de confirmarse. `imagenes_seguidas` se puede ajustar como parámetro
de `comportamiento_vision`.

La señal es una alerta neutral de ropa oscura, no una identificación de
ladrones: el color de la ropa no demuestra una conducta delictiva. En esta
versión se publica solo el estado booleano, sin síntesis de voz. Cualquier voz
de alarma requerirá conectar posteriormente un nodo TTS a ese estado. La
detección tampoco sustituye un paro de emergencia físico.

## Componentes principales

| Archivo | Responsabilidad |
|---|---|
| [`launch/mapping.launch.py`](./launch/mapping.launch.py) | Inicia SLAM Toolbox con los frames y el topic de láser configurados. |
| [`launch/navigation.launch.py`](./launch/navigation.launch.py) | Inicia AMCL, Nav2, el comportamiento visual y RViz opcional. |
| [`launch/detector_personas.launch.py`](./launch/detector_personas.launch.py) | Ejecuta el detector YOLO sobre la cámara y calcula la fracción de ropa oscura. |
| [`vigilante_museo/seguir_waypoints.py`](./vigilante_museo/seguir_waypoints.py) | Carga waypoints y supervisa el recorrido ante personas o pérdida de detecciones. |
| [`vigilante_museo/comportamiento_vision.py`](./vigilante_museo/comportamiento_vision.py) | Publica presencia y alerta de ropa oscura confirmada. |
| [`config/waypoints.json`](./config/waypoints.json) | Lista ordenada de poses de navegación. |
