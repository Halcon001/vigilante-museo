# Detector de personas: cómo usarlo desde vuestro código

Este documento es para el resto del grupo. El detector de personas corre como un **nodo
independiente** en el portátil, en paralelo con el resto del sistema (Nav2, la patrulla,
el behavior tree...). Vuestro código **no tiene que importar nada del detector**: basta con
suscribirse a sus topics.

Para arrancarlo en el robot real, ver **PRUEBA_CAMARA.md**.

## 1. Qué hay que compartir

Todo está dentro de la carpeta del proyecto (lo ideal: subirla a GitHub, que además puntúa):

```
Proyecto RMoviles/
├── PRUEBA_CAMARA.md                    guía para arrancar la cámara, el láser y el detector
├── INTEGRACION_DETECTOR.md             este documento
├── lanzar_camara.sh                    arranca todo con un comando (robot + detector)
├── comprobar_entorno.sh                comprueba que el portátil tiene todo instalado
└── vigilante_museo/
    ├── requirements.txt                dependencias de Python del detector
    ├── launch/
    │   └── detector_personas.launch.py launch del detector (se puede incluir en el vuestro)
    └── vigilante_museo/
        ├── detector_personas.py        EL DETECTOR (nodo ROS 2)
        └── ejemplo_uso_detector.py     ejemplo de nodo que usa el detector (alarma de intruso)
```

No subáis `yolov8n-seg.pt` ni `logs/` a GitHub: el modelo se descarga solo y los logs son de cada prueba.

Cada persona del grupo que vaya a ejecutarlo en su portátil necesita el paso 0 de PRUEBA_CAMARA.md
(ROS 2 Jazzy, `requirements.txt`, torch CPU y descargar el modelo). Para quien solo **use**
los topics desde otro nodo (en el mismo portátil o en otro de la misma red y mismo `ROS_DOMAIN_ID`),
no hace falta instalar YOLO: los mensajes son estándar de ROS.

## 2. Arquitectura

```
ROBOT (Turtlebot)                         PORTÁTIL
─────────────────                         ─────────────────────────────────────────────
mjpeg_cam_node ── /image_raw/compressed ──┐
urg_node2 ─────── /scan_filtered ─────────┼──> detector_personas ──> /persona/detectada
static TF ─────── base_link -> laser ─────┘                       ──> /persona/info
                                                                  ──> /persona/posicion
                                                                  ──> /persona/imagen
                                                                          │
                                       vuestro nodo (BT / FSM) <──────────┘
                                       (p. ej. ejemplo_uso_detector.py -> /alarma_intruso)
```

Todos los nodos comparten `ROS_DOMAIN_ID` = número del robot. Pueden correr a la vez sin problema.

## 3. Topics que publica el detector

| Topic | Tipo | Contenido |
|-------|------|-----------|
| `/persona/detectada` | `std_msgs/Bool` | `true` si hay al menos una persona válida en la imagen actual |
| `/persona/info` | `std_msgs/String` | JSON con **todas** las personas de la imagen actual (ver abajo) |
| `/persona/posicion` | `geometry_msgs/PointStamped` | la persona **más cercana**, en el frame `base_link` (x delante, y izquierda, metros). Solo se publica si se conoce su distancia |
| `/persona/imagen` | `sensor_msgs/Image` | imagen con los recuadros (para rqt o vídeos) |

Se publica una vez por imagen procesada (~10-25 veces por segundo según el portátil).

### Formato de `/persona/info`

Una lista JSON, una entrada por persona:

```json
[
  {
    "caja": [312, 40, 455, 479],
    "conf": 0.87,
    "cortada_arriba": false,
    "cortada_abajo": true,
    "frac_negro": 0.82,
    "ropa_negra": true,
    "valida": true,
    "distancia": 1.85,
    "fuente_distancia": "laser",
    "angulo_grados": -5.2
  }
]
```

| Campo | Significado |
|-------|-------------|
| `caja` | `[x1, y1, x2, y2]` en píxeles de la imagen |
| `conf` | confianza de YOLO (0-1) |
| `cortada_arriba` / `cortada_abajo` | la persona se sale de la imagen (p. ej. de cerca solo se ven las piernas) |
| `frac_negro` | fracción de ropa negra (la parte, arriba o abajo, menos negra); `null` si no se pudo medir |
| `ropa_negra` | `true` = va de negro → **intruso** (recuadro rojo) |
| `valida` | `false` = descartada (demasiado lejos o, con la Astra, una imagen plana). **Filtrad siempre por `valida`** |
| `distancia` | metros, o `null` si no se sabe |
| `fuente_distancia` | `"laser"`, `"profundidad"` (Astra), `"altura"` (estimación grosera) o `null` |
| `angulo_grados` | dirección de la persona respecto al robot: 0 = delante, **+ izquierda**, − derecha |

## 4. Cómo leerlo desde vuestro nodo

Lo mínimo (Python):

```python
import json
from std_msgs.msg import String

self.create_subscription(String, '/persona/info', self.cb_personas, 10)

def cb_personas(self, msg):
    personas = [p for p in json.loads(msg.data) if p['valida']]
    intrusos = [p for p in personas if p['ropa_negra']]
    if intrusos:
        p = min(intrusos, key=lambda p: p['distancia'] or 99)
        self.get_logger().warn(f"Intruso a {p['distancia']} m, {p['angulo_grados']}º")
```

`vigilante_museo/ejemplo_uso_detector.py` es un nodo completo que:
- confirma un intruso solo si aparece en **5 imágenes seguidas** (evita alarmas por un falso positivo de una imagen),
- publica `/alarma_intruso` (`std_msgs/Bool`),
- pasa la posición de la persona al frame **`map`** con tf2, para saber dónde está en el museo (necesita Nav2/AMCL en marcha).

Se prueba con el detector en marcha:
```bash
cd ~/Documentos/"Proyecto RMoviles"/vigilante_museo/vigilante_museo
python3 ejemplo_uso_detector.py
```

### Ideas para el behavior tree / FSM

- **Condición "¿hay intruso?"**: `/alarma_intruso` (o vuestra propia lógica sobre `/persona/info`).
- **Acción "dar la alarma"**: parar la patrulla (cancelar el goal de Nav2), avisar (log, sonido, topic...) y guardar la posición en `map`.
- **Acción "mirar a la persona"**: girar el robot `angulo_grados` para centrarla en la imagen.
- **Modo día/noche**: de día `ropa_negra` puede no importar (visitantes) y usar solo `distancia` para la zona protegida de cada obra; de noche cualquier persona puede ser alarma.

## 5. Arrancarlo junto con el resto del sistema

Desde vuestro launch file se puede incluir el del detector para que arranque todo a la vez:

```python
import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource

CARPETA = os.path.dirname(os.path.abspath(__file__))

def generate_launch_description():
    detector = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(CARPETA, 'detector_personas.launch.py')),
        launch_arguments={'ventana': 'false'}.items(),   # sin ventana cuando va todo junto
    )
    return LaunchDescription([
        detector,
        # ... vuestros nodos: patrulla, behavior tree, etc.
    ])
```

O simplemente en terminales separadas: el detector en una (`ros2 launch launch/detector_personas.launch.py`)
y vuestro código en otra. ROS los conecta solos por los topics.

### Argumentos del launch

| Argumento | Por defecto | Para qué |
|-----------|-------------|----------|
| `topic_rgb` | `/image_raw/compressed` | imagen de la webcam |
| `topic_scan` | `/scan_filtered` | láser (`none` = sin láser) |
| `topic_depth` | `none` | profundidad (solo con la Astra) |
| `ventana` | `true` | ventana con los recuadros |
| `confianza` | `0.35` | umbral de YOLO |
| `v_negro` | `70` | brillo (0-255) por debajo del cual un píxel es "negro" |
| `frac_negro` | `0.6` | fracción de píxeles negros para "ropa negra" |
| `distancia_max` | `6.0` | personas más lejos se marcan como no válidas |
| `offset_camara_grados` | `0.0` | si la webcam no mira justo al frente |
| `cada_n_imagenes` | `1` | procesar 1 de cada N imágenes (si el portátil va justo) |

## 6. Cosas a tener en cuenta

- **Rendimiento**: YOLO va en la CPU del portátil (~10-20 imágenes/s). Si además corren Nav2 y rviz en el mismo portátil y va lento, usad `cada_n_imagenes:=2`.
- **Luz**: la ropa negra se decide por el brillo; con poca luz la ropa oscura puede parecer negra. Ajustad `v_negro` en las condiciones reales de la demo.
- **Distancia**: necesita el láser y su TF en marcha; sin láser `distancia` es `null` (salvo una estimación grosera si la persona se ve entera).
- **Simulación (mvsim)**: el detector funciona igual con la cámara simulada pasando sus topics (`topic_rgb:=... topic_depth:=...`); los actores de mvsim pueden no parecer personas reales para YOLO.
- **Python del sistema**: todo con `/usr/bin/python3` y sin conda activo, o `rclpy`/`cv_bridge` no se encuentran.
