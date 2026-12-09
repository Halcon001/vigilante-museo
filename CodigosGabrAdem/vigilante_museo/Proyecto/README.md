# Vigilante del museo (Turtlebot + ROS 2 Jazzy)

El robot **patrulla** los pasillos del museo con Nav2 y se para delante de cada cuadro.
Mientras tanto vigila con su **webcam USB**: detecta personas con **YOLO** y mide su
distancia con el **láser**. Si fuera de horario ve a alguien vestido de negro durante
varias imágenes seguidas, lo confirma como **intruso**. Entonces deja la patrulla,
**da la alarma** (log y pitido de la base Kobuki) y vigila hasta que el intruso se va.
Toda la secuencia la lleva un **behavior tree** (py_trees).

![Ruta de patrulla](docs/ruta_patrulla.png)

## Estructura

```
Proyecto/
├── README.md                       esta guía
├── lanzar.sh                       PORTÁTIL: arranca robot + detector + RViz con un comando
├── patrullar.sh                    PORTÁTIL: arranca la patrulla (behavior tree)
├── simular.sh                      SIN ROBOT: simulación + patrulla con un comando
├── comprobar_entorno.sh            comprueba que el portátil tiene todo instalado
├── mapa_pasillos_limpio.{pgm,yaml} mapa de los pasillos (lanzar.sh lo copia al robot)
├── robot/
│   ├── lanzar_robot.sh             ROBOT: base, webcam, láser, TF del láser y Nav2
│   └── crear_nav_params.sh         ROBOT: parámetros de Nav2 afinados (~/nav_params_fino.yaml)
├── docs/                           ruta_patrulla.png, casa.png
├── simulacion/
│   ├── lanzar_simulacion.sh        simulador (MVSim o Gazebo) + Nav2 + gestor de alertas
│   ├── generar_mundo.py            crea los mundos a partir del mapa (ya generados)
│   └── museo*, nav2_params_mvsim   mundos de MVSim y Gazebo y parámetros de Nav2
├── *.pdf                           enunciado y teoría
└── vigilante_museo/
    ├── requirements.txt            dependencias de Python
    ├── launch/vigilante.launch.py  detector + confirmador + alerta
    └── vigilante_museo/
        ├── comun.py                topics y constantes compartidas
        ├── detector_personas.py    YOLO + ropa negra + distancia con láser
        ├── confirmador_intruso.py  intruso confirmado -> /alarma_intruso
        ├── bt_guardia.py           behavior tree: patrulla por la RUTA / protocolo intruso
        └── gestor_alerta.py        servicio /alerta/activar (log + pitido Kobuki)
```

## Arquitectura

```
ROBOT (Turtlebot nº 4, 192.168.1.8)        PORTÁTIL
───────────────────────────────────        ──────────────────────────────────────────────────
mjpeg_cam_node ── /image_raw/compressed ─┐
urg_node2 ─────── /scan_filtered ────────┼─> detector_personas ─> /persona/info ─> confirmador_intruso
static TF ─────── base_link -> laser ────┘                                               │
                                                                                 /alarma_intruso
kobuki ────────── /commands/sound <─────── gestor_alerta <── /alerta/activar ──┐        │
Nav2 + AMCL ───── /navigate_to_pose, /spin <──────────────────────────────── bt_guardia <┘
                                                                        └─> /patrulla/estado
```

| Qué | Dónde corre | Topic |
|-----|-------------|-------|
| Webcam USB Logitech C270 (046d:0825) | robot (`mjpeg_cam_node`) | `/image_raw/compressed` (~30 Hz, JPEG) |
| Láser Hokuyo | robot (`urg_node2`) | `/scan_filtered` (~40 Hz) |
| TF del láser | robot (`static_transform_publisher`) | `base_link -> laser` |
| Navegación (mapa, AMCL, Nav2) | robot (`navigation-mod`) | `/navigate_to_pose`, `/spin`, `/amcl_pose` |
| Detector, confirmador, alerta, BT | **portátil** | `/persona/...`, `/alarma_intruso`, `/patrulla/estado` |

La webcam ya envía la imagen comprimida, así que va fluida por la wifi. La cámara Astra del
robot no se usa porque envía las imágenes sin comprimir y por la wifi iba a trompicones.
Todos los nodos tienen que tener el mismo `ROS_DOMAIN_ID`, que es el número del robot.

---

## 0. Preparación (una sola vez por portátil)

Ubuntu 24.04 + ROS 2 Jazzy, **sin conda activo**. Si el ordenador es una máquina virtual,
la red tiene que estar en modo puente (bridged). Las órdenes se ejecutan desde la carpeta del proyecto:

```bash
conda config --set auto_activate_base false      # si tienes conda
echo 'source /opt/ros/jazzy/setup.bash' >> ~/.bashrc
sudo apt install ros-jazzy-cv-bridge ros-jazzy-tf2-geometry-msgs ros-jazzy-rqt-image-view \
                 ros-jazzy-py-trees-ros ros-jazzy-nav2-msgs ros-jazzy-nav2-bringup \
                 ros-jazzy-kobuki-ros-interfaces

# Dependencias de Python (torch en versión CPU; numpy<2 para no romper cv_bridge)
/usr/bin/python3 -m pip install --user --break-system-packages \
    torch torchvision --index-url https://download.pytorch.org/whl/cpu
/usr/bin/python3 -m pip install --user --break-system-packages -r vigilante_museo/requirements.txt

# Descargar el modelo (necesita internet) y probar con la webcam del PORTÁTIL (q para salir)
cd vigilante_museo && python3 -m vigilante_museo.detector_personas --webcam; cd ..

bash comprobar_entorno.sh                        # todo debería salir [OK]
```

No hace falta compilar con colcon: los nodos se ejecutan directamente desde la carpeta.

## 1. Cada día en el laboratorio

1. Conecta el portátil a la wifi **labrobot5-1** o **labrobot5-2** (IP del tipo 192.168.1.XX).
2. Mira el **número** pegado encima del robot y su **IP**. Robot 4: 192.168.1.8 (es la IP por defecto). Robot 1: 192.168.1.5.
3. La primera vez con ese robot, para no tener que escribir la contraseña (`ros`) varias veces:
   `ssh-copy-id turtlebot@192.168.1.8`
4. Si vas a usar el truco de CASA (paso 3), pon el robot **a mano en CASA**: en el centro del
   cruce, en medio del pasillo principal a la altura de la entrada del pasillo lateral, y
   **mirando hacia el pasillo lateral**.

   ![CASA](docs/casa.png)

## 2. Arrancar el robot y el detector

```bash
bash lanzar.sh 4                           # robot 4 en 192.168.1.8
bash lanzar.sh 4 192.168.1.5               # otra IP
bash lanzar.sh 4 sin_nav                   # solo cámara + detector (sin base ni Nav2): pruebas
bash lanzar.sh 4 v_negro:=90               # cualquier argumento del launch (sección 6)
```

Copia al robot `robot/*.sh` y el mapa (la primera vez crea además `~/nav_params_fino.yaml`)
y abre 3 pestañas:

| Pestaña | Qué hace |
|---------|----------|
| **Robot** | `lanzar_robot.sh` por ssh: base, webcam, láser, TF del láser y Nav2 (logs del robot en `/tmp/*.log`) |
| **Vigilante** | comprueba que llegan la imagen y el láser y lanza `vigilante.launch.py`: a los ~25 s se abre la ventana **"detector de personas"** |
| **RViz** | para ver y localizar el robot (no se abre con `sin_nav`) |

Todo lo que sale se guarda en `logs/`. Si algo falla, mirad esos logs (o pasádselos a Claude).

## 3. Localizar el robot  ⚠ MUY IMPORTANTE

Si AMCL coloca mal el robot o lo tiene girado 180º, el robot irá a sitios equivocados
(por ejemplo, irá a C1 creyendo que está en C6). En RViz: **LaserScan → Topic `/scan_filtered`**.

- **Opción A (recomendada):** el robot puesto a mano en CASA y la patrulla lanzada con `casa:=true`.
- **Opción B:** usar **2D Pose Estimate** en RViz hasta que los puntos del láser caigan justo
  encima de las paredes del mapa. Comprobad bien hacia dónde apunta la flecha.

Opcional: en RViz, *Add → By topic → `/patrulla/puntos`* muestra los puntos de la ruta.

## 4. Patrullar

```bash
bash patrullar.sh 4 casa:=true                    # fija la pose en CASA y patrulla sin parar
bash patrullar.sh 4                               # (ya localizado con 2D Pose Estimate)
bash patrullar.sh 4 vueltas:=1 inicio:=C6         # una vuelta empezando en C6
bash patrullar.sh 4 fuera_de_horario:=false       # modo día: patrulla sin alarmas
bash patrullar.sh 4 192.168.1.5 casa:=true        # otra IP
```

Antes de mover el robot, la patrulla espera a que Nav2 esté **activo**. Con `casa:=true`, mientras
espera vuelve a enviar la pose de CASA cada 5 s, por si AMCL aún no la había recibido. Si se queda
en `Nav2 aún no está activo`, el robot no está localizado (paso 3).

Ctrl+C para la patrulla, cancela el goal de Nav2 y el robot se detiene. Log en `logs/patrulla.log`.

**Ruta** (`RUTA` en `bt_guardia.py`): C5 S1 C6 S2 (pasillo sur) → C2 N1 C1 N2 (pasillo norte)
→ C4 E1 C3 E2 (pasillo lateral). En los cuadros (C1..C6) se para a ~0,9 m de la pared,
mirando al cuadro, durante 5 s. Publica lo que hace en `/patrulla/estado` (`YENDO X`,
`MIRANDO Cx`, `CUADRO Cx revisado`, `PASILLO X ok`, `FALLO X`).

Para no saturar la CPU del robot, Nav2 usa un árbol que solo replanifica la ruta si deja
de ser válida. Si Nav2 da fallo pero el robot está a menos de 0,6 m del punto, lo da por
alcanzado y corrige la orientación con la acción Spin.

### Behavior tree (`bt_guardia.py`)

```
Raíz (Parallel)
├── Intruso -> BB              copia /alarma_intruso al blackboard en cada tick
└── Guardia (Selector, se reevalúa en cada tick)
    ├── Protocolo Intruso (Sequence)
    │   ├── ¿Fuera de horario?
    │   ├── ¿Intruso detectado?
    │   └── Alerta (Sequence con memoria)
    │       ├── Disparar Alerta    /alerta/activar, una vez por intruso
    │       └── Vigilar intruso    robot parado mientras siga el intruso
    └── Patrulla                   IR -> GIRAR -> MIRAR (cuadros) -> siguiente punto
```

Cuando salta el protocolo, la patrulla se interrumpe y cancela el goal de Nav2. Cuando el
intruso se va, la patrulla repite el punto en el que estaba.

Ajustes al principio de `bt_guardia.py`: `RUTA` (nombre, tipo, x, y en metros en el frame `map`,
yaw en grados), `CASA`, `TIEMPO_MIRANDO`, `DIST_LLEGADA`, `TIEMPO_MAX_TRAMO`.

## 4 bis. Probarlo en simulación (sin robot)

Se puede probar la patrulla completa, la salida desde CASA y el protocolo de intruso en el
portátil, sin robot. El museo se genera a partir del mismo mapa (`mapa_pasillos_limpio`), con
las mismas coordenadas, y Nav2 + AMCL usan ese mapa, igual que en el robot.

```bash
bash simular.sh                       # MVSim, sin ventanas, patrulla sin parar
bash simular.sh gui                   # con la ventana del simulador y RViz
bash simular.sh gui vueltas:=1        # una vuelta (cualquier parámetro de patrullar.sh)
bash simular.sh gazebo gui            # en Gazebo en vez de MVSim (más pesado)
```

`simular.sh` arranca la simulación, espera a que Nav2 esté listo y lanza `patrullar.sh` con
`casa:=true`. Ctrl+C lo cierra todo. Logs en `logs/simulacion.log` y `logs/patrulla.log`.

Para simular un intruso, en otra terminal mientras patrulla:
```bash
source /opt/ros/jazzy/setup.bash
ROS_DOMAIN_ID=30 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  ros2 topic pub -r 10 /alarma_intruso std_msgs/msg/Bool "{data: true}"
```
El robot se para y salta la alerta. Con Ctrl+C en esa terminal el intruso "se va" y la patrulla sigue.

- Todo va en `ROS_DOMAIN_ID=30` y solo en el propio ordenador, así que no interfiere con ningún robot.
- Necesita `ros-jazzy-mvsim` (o Gazebo: `ros-jazzy-nav2-minimal-tb3-sim`) y `ros-jazzy-nav2-bringup`.
- Es un TurtleBot3 con los parámetros por defecto de Nav2, no el Kobuki con `nav_params_fino`,
  y no hay cámara ni detector. Sirve para validar la ruta, la localización desde CASA y el
  behavior tree, pero no sustituye la prueba en el robot real.
- Si se cambia el mapa, hay que regenerar los mundos: `python3 simulacion/generar_mundo.py`.

## 5. Qué publica cada nodo

| Topic | Tipo | Quién | Contenido |
|-------|------|-------|-----------|
| `/persona/detectada` | `std_msgs/Bool` | detector | hay al menos una persona válida en la imagen |
| `/persona/info` | `std_msgs/String` | detector | JSON con **todas** las personas de la imagen |
| `/persona/posicion` | `geometry_msgs/PointStamped` | detector | la persona más cercana, en `base_link` (x delante, y izquierda, m) |
| `/persona/imagen` | `sensor_msgs/Image` | detector | imagen con los recuadros |
| `/alarma_intruso` | `std_msgs/Bool` | confirmador | `true` si hay persona con ropa negra en `imagenes_seguidas` imágenes seguidas |
| `/alerta/activar` | `std_srvs/Trigger` (servicio) | gestor_alerta | lo llama el BT. Pitido en `/commands/sound` y texto en `/alerta/mensaje` |
| `/patrulla/estado` | `std_msgs/String` | bt_guardia | qué está haciendo la patrulla |
| `/patrulla/puntos` | `visualization_msgs/MarkerArray` | bt_guardia | puntos de la ruta para RViz |

Recuadro **ROJO**: ropa negra (intruso). **VERDE**: no va toda de negro. **Gris**: descartada.
El confirmador también pasa la posición del intruso al frame `map` (lo escribe en el log).

Formato de `/persona/info`, una entrada por persona:

```json
[{"caja": [312, 40, 455, 479], "conf": 0.87, "cortada_arriba": false, "cortada_abajo": true,
  "frac_negro": 0.82, "ropa_negra": true, "valida": true,
  "distancia": 1.85, "fuente_distancia": "laser", "angulo_grados": -5.2}]
```

| Campo | Significado |
|-------|-------------|
| `caja` | `[x1, y1, x2, y2]` en píxeles |
| `conf` | confianza de YOLO (0-1) |
| `cortada_arriba` / `cortada_abajo` | la persona se sale de la imagen (de cerca solo se ven las piernas) |
| `frac_negro` / `ropa_negra` | fracción de ropa negra; `true` = intruso |
| `valida` | `false` = descartada (demasiado lejos). **Filtrad siempre por `valida`** |
| `distancia` / `fuente_distancia` | metros (`null` si no se sabe); `"laser"` o `"altura"` (estimación grosera) |
| `angulo_grados` | 0 = delante, **+ izquierda**, − derecha |

Para verlo: `ros2 topic echo /persona/info`, `ros2 topic echo /patrulla/estado`,
`ros2 run rqt_image_view rqt_image_view /persona/imagen`. En una terminal nueva hay que
exportar antes `ROS_DOMAIN_ID=4` y `ROS_STATIC_PEERS=192.168.1.8`.

## 6. Ajustes del detector (argumentos de `lanzar.sh` / del launch)

| Argumento | Por defecto | Para qué |
|-----------|-------------|----------|
| `imagenes_seguidas` | `5` | imágenes seguidas con ropa negra para confirmar intruso |
| `ventana` | `true` | ventana con los recuadros |
| `confianza` | `0.35` | umbral de YOLO |
| `v_negro` | `70` | brillo (0-255) por debajo del cual un píxel es "negro" |
| `frac_negro` | `0.6` | fracción de píxeles negros para "ropa negra" |
| `distancia_max` | `6.0` | personas más lejos se marcan como no válidas |
| `offset_camara_grados` | `0.0` | si la webcam no mira justo al frente (+ izquierda) |
| `cada_n_imagenes` | `1` | procesar 1 de cada N imágenes (si el portátil va justo) |
| `topic_rgb` / `topic_scan` | `/image_raw/compressed` / `/scan_filtered` | otros topics (p. ej. simulación) |

| Problema | Ajuste |
|----------|--------|
| Ropa negra sale verde | `v_negro:=90` o `frac_negro:=0.5` |
| Ropa oscura (no negra) sale roja | `v_negro:=50` o `frac_negro:=0.7` |
| No detecta a alguien (lejos, solo piernas) | `confianza:=0.25` |
| Detecta cosas que no son personas | `confianza:=0.5` |
| Distancia de otra cosa (pared) | `offset_camara_grados:=X` |
| Va lento (con RViz en el mismo portátil) | `cada_n_imagenes:=2` y `ventana:=false` |
| Alarmas por un falso positivo | `imagenes_seguidas:=10` |

Con poca luz la ropa oscura puede parecer negra, así que conviene ajustar `v_negro` con la luz real de la demo.

## 7. Pruebas para la memoria

Apuntad los resultados y grabad vídeo (ventana del detector y RViz).

| # | Prueba | Resultado esperado |
|---|--------|--------------------|
| 1 | Persona a 1 / 2 / 3 / 4 m de frente | Distancia del láser ≈ cinta métrica |
| 2 | Persona a la izquierda / derecha | Ángulo + a la izquierda, distancia correcta |
| 3 | Persona vestida toda de negro | Recuadro rojo y `/alarma_intruso` = true |
| 4 | Camiseta de color + pantalón negro | Recuadro verde, sin alarma |
| 5 | Ropa clara | Recuadro verde |
| 6 | Poca luz / contraluz | ¿Se confunde con "negro"? |
| 7 | Muy cerca (solo piernas) | ¿Sigue detectando? |
| 8 | Dos personas | Ambas con su distancia |
| 9 | Nadie delante | Sin falsos positivos |
| 10 | Una vuelta completa (`vueltas:=1 casa:=true`) | Pasa por los 12 puntos y mira los 6 cuadros |
| 11 | Intruso durante la patrulla | El robot se para, pita y sigue cuando el intruso se va |
| 12 | Intruso con `fuera_de_horario:=false` | Sigue patrullando sin alarma |

## 8. Si algo falla

| Síntoma | Solución |
|---------|----------|
| `ros2: command not found` | `source ~/.bashrc` (y `conda deactivate` si sale `(base)`) |
| `ros2 topic list` no muestra los topics del robot | dominio = número del robot, wifi del laboratorio, `ROS_STATIC_PEERS=IP`, `ros2 daemon stop` |
| `No module named vigilante_museo` | lanzar con los scripts, o con `python3 -m` **desde la carpeta `vigilante_museo/`** |
| `Persona a distancia desconocida` / `No llega ningún dato del láser` | mirar `/tmp/laser.log` en el robot y `ros2 topic hz /scan_filtered` |
| No llega la imagen | mirar `/tmp/webcam.log` en el robot: debe decir `Cámara: UVC Camera (046d:0825)` |
| `Servidor de acción /navigate_to_pose no disponible` | la navegación no ha terminado de arrancar (pestaña Robot) o se lanzó `sin_nav` |
| Todos los goals salen "aborted" | falta la TF del láser (`/tmp/tf.log` en el robot) |
| Goals "rejected" / el robot no responde al ping | se ha quedado sin wifi (pasa al fondo de los pasillos): acercarlo al cruce y relanzar |
| El robot va a sitios equivocados | está mal localizado: paso 3 |
| La patrulla se queda en `Nav2 aún no está activo` | AMCL no tiene pose: robot sin localizar (paso 3) o navegación sin arrancar |
| `simular.sh`: `la simulación se ha parado` | mirar `logs/simulacion.log` (¿falta `ros-jazzy-mvsim` o `nav2-bringup`?) |
| `Couldn't parse parameter override` | un parámetro vacío: no usar `''`, usar `none` |
| `Corrupt JPEG data` | aviso de la webcam, inofensivo |

## Anexo: cámara Astra (no se usa)

La Astra (`ros2 launch kobuki kobuki.launch.py astra:=true`) da profundidad, pero sin comprimir
no cabe por la wifi. Para usarla habría que comprimir las imágenes en el robot con
`image_transport republish` y lanzar con `topic_rgb:=/color/jpeg/compressed
topic_depth:=/depth/png/compressedDepth`. El detector ya entiende la profundidad y además
descarta las personas "planas", como los retratos.
