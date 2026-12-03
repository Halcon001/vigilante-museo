# Cámara y detector de personas: cómo arrancarlo

Guía para poner en marcha la detección de personas en el Turtlebot real.
Para usarlo desde el código del grupo (behavior tree, etc.), ver **INTEGRACION_DETECTOR.md**.

## Qué hace

- Detecta personas con **YOLO** (`yolov8n-seg.pt`) en la imagen de la **webcam** del robot.
- Recuadro **ROJO**: la persona va vestida de negro (intruso). Recuadro **VERDE**: no va toda de negro. Gris: detección descartada.
- Calcula la **distancia** con el **láser**: mira la distancia del láser en la dirección en que está la persona en la imagen. El láser está a ~20 cm del suelo y mide justo las piernas.

## Material

| Qué | Dónde corre | Topic |
|-----|-------------|-------|
| Webcam USB Logitech (046d:0825) | robot (`mjpeg_cam_node`) | `/image_raw/compressed` (~30 Hz, JPEG) |
| Láser Hokuyo | robot (`urg_node2`) | `/scan_filtered` (~40 Hz) |
| TF del láser | robot (`static_transform_publisher`) | `base_link -> laser` |
| Detector | **portátil** | `/persona/...` |

La webcam ya manda la imagen comprimida, así que va fluida por la wifi. La cámara Astra
del robot no se usa: manda imágenes sin comprimir y por la wifi iba a trompicones.

---

## 0. Preparación (una sola vez por portátil)

Ubuntu 24.04 + ROS 2 Jazzy, **sin conda activo**:

```bash
conda config --set auto_activate_base false      # si tienes conda
echo 'source /opt/ros/jazzy/setup.bash' >> ~/.bashrc

# Dependencias de Python (torch en versión CPU; numpy<2 para no romper cv_bridge)
/usr/bin/python3 -m pip install --user --break-system-packages \
    torch torchvision --index-url https://download.pytorch.org/whl/cpu
cd ~/Documentos/"Proyecto RMoviles"/vigilante_museo
/usr/bin/python3 -m pip install --user --break-system-packages -r requirements.txt

# Descargar el modelo (necesita internet) y probar con la webcam del portátil (q para salir)
cd vigilante_museo
python3 -c "from ultralytics import YOLO; YOLO('yolov8n-seg.pt')"
python3 detector_personas.py --webcam
```

Para comprobar que todo está bien: `bash ~/Documentos/"Proyecto RMoviles"/comprobar_entorno.sh`.

## 1. Cada día en el laboratorio: elegir el robot

1. Conecta el portátil a la wifi **labrobot5-1** o **labrobot5-2** (IP del tipo 192.168.1.XX).
2. Mira el **número** pegado encima del robot y su **IP**.
3. Pon el número del robot como dominio de ROS (aquí, el robot 4):

```bash
sed -i '/export ROS_DOMAIN_ID=/d' ~/.bashrc
echo 'export ROS_DOMAIN_ID=4' >> ~/.bashrc
source ~/.bashrc
ros2 daemon stop
```

Opcional, para no escribir la contraseña en cada ssh: `ssh-copy-id turtlebot@IP_ROBOT` (contraseña `ros`).

## 2. Arrancar: opción rápida (un solo comando)

```bash
cd ~/Documentos/"Proyecto RMoviles"
bash lanzar_camara.sh 192.168.1.8 4        # IP y número del robot
```

Abre 4 pestañas (3 en el robot + el detector) y guarda todo lo que sale en `logs/`.
Si algo falla, mirad (o pasadle a Claude) esos logs.

## 3. Arrancar: opción manual (terminal a terminal)

### Robot — Terminal 1: webcam
```bash
ssh turtlebot@IP_ROBOT                    # contraseña: ros
cd ~/ros2_ws
source install/setup.bash
ros2 run mjpeg_cam mjpeg_cam_node
```
Debe escribir `Cámara: UVC Camera (046d:0825) (/dev/video0 ...)`. El aviso "Sin calibración" es normal.

### Robot — Terminal 2: láser
```bash
ssh turtlebot@IP_ROBOT
ros2 launch urg_node2 urg_node2.launch.py scan_topic_name:=scan_filtered
```
Debe escribir `Connected to a network device ... Hardware ID: ...`.

### Robot — Terminal 3: TF del láser
```bash
ssh turtlebot@IP_ROBOT
ros2 run tf2_ros static_transform_publisher 0 0 0 1 0 0 0 base_link laser
```
(Si ya está en marcha la navegación de Nav2 con su propio launch, puede que esta TF ya la publique; tenerla dos veces no hace daño.)

### Portátil — Terminal 4: comprobar y lanzar el detector
```bash
echo $ROS_DOMAIN_ID                       # el número del robot
ros2 topic hz /image_raw/compressed       # ~30 Hz. Ctrl+C
ros2 topic hz /scan_filtered              # ~40 Hz. Ctrl+C
cd ~/Documentos/"Proyecto RMoviles"/vigilante_museo
ros2 launch launch/detector_personas.launch.py
```

Equivalente sin launch:
```bash
cd ~/Documentos/"Proyecto RMoviles"/vigilante_museo/vigilante_museo
python3 detector_personas.py --ros-args -p topic_rgb:=/image_raw/compressed -p topic_scan:=/scan_filtered
```

Qué debe salir:
- `Escuchando /image_raw/compressed; distancia con: láser /scan_filtered`
- `Láser recibido: ... puntos válidos`
- Se abre la ventana **"detector de personas"** con los recuadros.
- Por cada persona: `Persona a 1.85 m (laser), ángulo -5.2º, ROPA NEGRA (82% negro), conf 0.78`

### (Opcional) Portátil — ver los datos
```bash
ros2 topic echo /persona/info             # JSON con todas las personas
ros2 topic echo /persona/posicion         # la más cercana, en base_link
ros2 run rqt_image_view rqt_image_view /persona/imagen
```

## 4. Ajustes

Con el launch: `ros2 launch launch/detector_personas.launch.py v_negro:=90`.
Con python3: añadir `-p v_negro:=90`.

| Problema | Ajuste |
|----------|--------|
| Ropa negra sale verde | `v_negro:=90` o `frac_negro:=0.5` |
| Ropa oscura (no negra) sale roja | `v_negro:=50` o `frac_negro:=0.7` |
| No detecta a alguien (lejos, solo piernas) | `confianza:=0.25` |
| Detecta cosas que no son personas | `confianza:=0.5` |
| Distancia de otra cosa (pared) | la webcam no mira al frente: `offset_camara_grados:=X` (+ izquierda) |
| Va lento | `cada_n_imagenes:=2` |
| No queremos la ventana (p. ej. con todo el sistema) | `ventana:=false` |
| Detecta personas demasiado lejos | `distancia_max:=4.0` |

## 5. Pruebas para la memoria

Apuntad los resultados (y grabad vídeo de la ventana del detector) para la memoria y la presentación del 16 de diciembre.

| # | Prueba | Resultado esperado |
|---|--------|--------------------|
| 1 | Persona a 1 / 2 / 3 / 4 m de frente | Distancia del láser ≈ cinta métrica |
| 2 | Persona a la izquierda / derecha | Ángulo + a la izquierda, distancia correcta |
| 3 | Persona vestida toda de negro | Recuadro rojo |
| 4 | Camiseta de color + pantalón negro | Recuadro verde |
| 5 | Ropa clara | Recuadro verde |
| 6 | Poca luz / contraluz | ¿Se confunde con "negro"? |
| 7 | Muy cerca (solo piernas) | ¿Sigue detectando? |
| 8 | Dos personas | Ambas con su distancia |
| 9 | Nadie delante | Sin falsos positivos |

## 6. Si algo falla

| Síntoma | Solución |
|---------|----------|
| `ros2: command not found` | `source ~/.bashrc` (y `conda deactivate` si sale `(base)`) |
| `ROS_DOMAIN_ID is not an integral number` | en el `.bashrc` hay algo que no es un número: repetir el paso 1 |
| `ros2 topic list` no muestra los topics del robot | dominio = número del robot, wifi del laboratorio, `ros2 daemon stop` |
| `Persona a distancia desconocida` | el láser no llega: lanzar la Terminal 2 y comprobar `ros2 topic hz /scan_filtered` |
| Aviso `No llega ningún dato del láser` | igual que arriba |
| No se ven los recuadros | mirar la ventana "detector de personas" (o rqt en `/persona/imagen` + refrescar) |
| `Couldn't parse parameter override` | un parámetro vacío: no usar `''`, usar `none` |
| `Corrupt JPEG data` | aviso de la webcam, inofensivo (el detector ya lo oculta) |

---

## Anexo: cámara Astra (no se usa)

La Astra (`ros2 launch kobuki kobuki.launch.py astra:=true`, topics `/color/image_raw`,
`/depth/image_raw`) da profundidad, pero sin comprimir no cabe por la wifi. Si se quisiera usar,
hay que comprimir en el robot con `image_transport republish` (JPEG y compressedDepth) y lanzar el
detector con `topic_rgb:=/color/jpeg/compressed topic_depth:=/depth/png/compressedDepth
topic_info:=/color/camera_info`. El script `lanzar_prueba_camara.sh` era para esta opción.
