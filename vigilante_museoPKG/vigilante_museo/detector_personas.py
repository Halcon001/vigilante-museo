#!/usr/bin/env python3
"""
Detector de personas para el vigilante del museo (Turtlebot) usando YOLO.

Qué hace:
  1. Detecta personas con YOLO (modelo de segmentación: además de la caja da la silueta).
  2. Mira el color de la ropa dentro de la silueta: si casi todo es negro, la caja sale
     en ROJO ("ropa negra"); si no, en VERDE.
  3. Calcula la distancia a la persona:
       - con la imagen de profundidad si la cámara la tiene (Astra), o
       - con el láser (webcam sin profundidad): se calcula el ángulo de la persona en la
         imagen y se mira qué distancia mide el láser en esa dirección (el láser está a
         ~20 cm del suelo, así que mide justo las piernas), o
       - si no hay nada de eso, una estimación aproximada por la altura de la caja
         (solo si la persona se ve entera), marcada con "~".

Cámara baja: de cerca solo se ven las piernas. YOLO sí detecta personas parciales con
menos confianza, por eso el umbral es más bajo de lo normal y se marca "(parcial)".

Publica:
  /persona/detectada   std_msgs/Bool               hay al menos una persona válida
  /persona/posicion    geometry_msgs/PointStamped  la más cercana (frame de la cámara o base)
  /persona/info        std_msgs/String             JSON con todas las detecciones (para el BT)
  /persona/imagen      sensor_msgs/Image           imagen con las cajas (rqt_image_view)

Uso con la webcam del robot + láser:
    python3 detector_personas.py --ros-args -p topic_rgb:=/image_raw/compressed \
        -p topic_depth:=none -p topic_scan:=/scan_filtered
Uso con la Astra (profundidad):
    python3 detector_personas.py --ros-args -p topic_rgb:=/color/jpeg/compressed \
        -p topic_depth:=/depth/png/compressedDepth -p topic_info:=/color/camera_info

Prueba sin ROS (webcam del portátil o una foto): sirve para ajustar lo de la ropa negra.
    python3 detector_personas.py --webcam
    python3 detector_personas.py --foto persona.jpg
"""
import json
import math
import os
import sys
import time
from contextlib import contextmanager

import cv2
import numpy as np

from vigilante_museo.comun import (
    TOPIC_PERSONA_DETECTADA,
    TOPIC_PERSONA_IMAGEN,
    TOPIC_PERSONA_INFO,
    TOPIC_PERSONA_POSICION,
)

CLASE_PERSONA = 0  # 'person' en COCO

ROJO = (0, 0, 255)       # BGR
VERDE = (0, 200, 0)
GRIS = (160, 160, 160)


# ---------------------------------------------------------------------------
# Parte independiente de ROS (para poder probarla con fotos / webcam)
# ---------------------------------------------------------------------------
class DetectorYolo:
    def __init__(self, modelo='yolov8n-seg.pt', confianza=0.35, margen_borde=8,
                 v_negro=70, frac_negro=0.6):
        from ultralytics import YOLO  # import aquí para que el --help funcione sin ultralytics
        self.yolo = YOLO(modelo)
        self.confianza = confianza
        self.margen_borde = margen_borde  # px: si la caja toca el borde, persona cortada
        self.v_negro = v_negro            # brillo (0-255) por debajo del cual un píxel es "negro"
        self.frac_negro = frac_negro      # fracción de píxeles negros para decir "ropa negra"

    def detectar(self, bgr):
        """Devuelve una lista de dicts con caja, conf, cortada_arriba/abajo y la ropa."""
        alto, ancho = bgr.shape[:2]
        res = self.yolo(bgr, classes=[CLASE_PERSONA], conf=self.confianza, verbose=False)[0]
        siluetas = res.masks.xy if res.masks is not None else [None] * len(res.boxes)
        hsv_v = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)[:, :, 2]  # canal de brillo

        detecciones = []
        for caja, conf, silueta in zip(res.boxes.xyxy.cpu().numpy(),
                                       res.boxes.conf.cpu().numpy(), siluetas):
            x1, y1, x2, y2 = [int(v) for v in caja]
            d = {
                'caja': (x1, y1, x2, y2),
                'conf': float(conf),
                'cortada_arriba': y1 <= self.margen_borde,
                'cortada_abajo': y2 >= alto - 1 - self.margen_borde,
            }
            d.update(self.analizar_ropa(hsv_v, d, silueta, alto, ancho))
            detecciones.append(d)
        return detecciones

    def analizar_ropa(self, v, d, silueta, alto, ancho):
        """Fracción de píxeles oscuros en la parte de arriba y de abajo de la persona.
        'Todo negro' = todas las partes visibles por encima del umbral."""
        x1, y1, x2, y2 = d['caja']
        mascara = np.zeros((alto, ancho), np.uint8)
        if silueta is not None and len(silueta) >= 3:
            cv2.fillPoly(mascara, [silueta.astype(np.int32)], 255)
        else:
            # Sin silueta: franja central de la caja (evita el fondo de los lados)
            w = x2 - x1
            mascara[y1:y2, x1 + w // 4:x2 - w // 4] = 255
        # Quitamos la cabeza (piel y pelo) si se ve: ~15 % superior de la persona
        if not d['cortada_arriba']:
            mascara[y1:y1 + int(0.15 * (y2 - y1)), :] = 0

        filas = np.where(mascara.any(axis=1))[0]
        if filas.size == 0:
            return {'frac_negro': None, 'ropa_negra': False}
        mitad = (filas[0] + filas[-1]) // 2
        fracciones = []
        for parte_m, parte_v in ((mascara[:mitad], v[:mitad]), (mascara[mitad:], v[mitad:])):
            pix = parte_v[parte_m > 0]
            if pix.size > 200:   # parte suficientemente visible
                fracciones.append(float(np.mean(pix < self.v_negro)))
        if not fracciones:
            return {'frac_negro': None, 'ropa_negra': False}
        return {
            'frac_negro': round(min(fracciones), 2),   # la parte "menos negra" manda
            'ropa_negra': min(fracciones) >= self.frac_negro,
        }


def dibujar(bgr, detecciones):
    for d in detecciones:
        x1, y1, x2, y2 = d['caja']
        if not d.get('valida', True):
            color = GRIS
        else:
            color = ROJO if d.get('ropa_negra') else VERDE
        cv2.rectangle(bgr, (x1, y1), (x2, y2), color, 3)
        lineas = [f"persona {d['conf']:.2f}" + (' (parcial)' if d['cortada_arriba'] else '')]
        if d.get('frac_negro') is not None:
            lineas.append(('ROPA NEGRA ' if d.get('ropa_negra') else 'ropa ') +
                          f"{int(100 * d['frac_negro'])}% negro")
        if d.get('distancia') is not None:
            aprox = '~' if d.get('fuente_distancia') == 'altura' else ''
            lineas.append(f"{aprox}{d['distancia']:.2f} m ({d.get('fuente_distancia')})")
        if not d.get('valida', True):
            lineas.append('PLANA? (descartada)')
        for i, t in enumerate(lineas):
            pos = (x1 + 4, max(y1 + 22 + 22 * i, 22 + 22 * i))
            cv2.putText(bgr, t, pos, cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 4)
            cv2.putText(bgr, t, pos, cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)
    return bgr


def probar_sin_ros(args):
    det = DetectorYolo()
    if '--foto' in args:
        img = cv2.imread(args[args.index('--foto') + 1])
        detecciones = det.detectar(img)
        print(json.dumps(detecciones, indent=2))
        cv2.imshow('detector', dibujar(img, detecciones))
        cv2.waitKey(0)
        return
    cam = cv2.VideoCapture(0)
    while True:
        ok, img = cam.read()
        if not ok:
            break
        cv2.imshow('detector (q para salir)', dibujar(img, det.detectar(img)))
        if cv2.waitKey(1) & 0xFF == ord('q'):
            break


@contextmanager
def sin_stderr():
    """Silencia los avisos de libjpeg ('Corrupt JPEG data: N extraneous bytes...') que
    escribe la webcam en cada imagen: la imagen se decodifica bien igualmente."""
    try:
        guardado = os.dup(2)
        nulo = os.open(os.devnull, os.O_WRONLY)
        os.dup2(nulo, 2)
        os.close(nulo)
    except OSError:
        yield
        return
    try:
        yield
    finally:
        os.dup2(guardado, 2)
        os.close(guardado)


def quat_a_matriz(x, y, z, w):
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def desactivado(valor):
    return str(valor).strip().lower() in ('', 'none', 'ninguno')


# ---------------------------------------------------------------------------
# Nodo ROS 2
# ---------------------------------------------------------------------------
def main_ros():
    import rclpy
    from cv_bridge import CvBridge
    from geometry_msgs.msg import PointStamped
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import CameraInfo, CompressedImage, Image, LaserScan
    from std_msgs.msg import Bool, String
    from tf2_ros import Buffer, TransformListener

    class NodoDetectorPersonas(Node):
        def __init__(self):
            super().__init__('detector_personas')
            # Los nombres de los topics cambian según la cámara: comprobadlos con
            # "ros2 topic list". "none" desactiva profundidad / camera_info / láser.
            self.declare_parameter('topic_rgb', '/image_raw/compressed')
            self.declare_parameter('topic_depth', 'none')
            self.declare_parameter('topic_info', 'none')
            self.declare_parameter('topic_scan', '/scan_filtered')
            self.declare_parameter('modelo', 'yolov8n-seg.pt')
            self.declare_parameter('confianza', 0.35)
            self.declare_parameter('v_negro', 70)              # 0-255, ver analizar_ropa()
            self.declare_parameter('frac_negro', 0.6)          # 0-1
            self.declare_parameter('distancia_max', 6.0)       # m, más lejos se ignora
            self.declare_parameter('relieve_min', 0.02)        # m, ver es_plana() (solo Astra)
            self.declare_parameter('cada_n_imagenes', 1)       # procesar 1 de cada N (CPU)
            # Cámara sin calibrar (webcam): focal a partir del campo de visión diagonal.
            # Logitech C270 (046d:0825): ~55º diagonal según el fabricante.
            self.declare_parameter('fov_diagonal_grados', 55.0)
            # Si la cámara no mira exactamente al frente del robot, corregidlo aquí
            # (positivo = la cámara está girada hacia la izquierda).
            self.declare_parameter('offset_camara_grados', 0.0)
            # Solo si no hay TF base_link<-laser: el láser de los Turtlebot va montado boca
            # abajo (static_transform_publisher ... 1 0 0 0 base_link laser), ángulos al revés.
            self.declare_parameter('laser_invertido', True)
            self.declare_parameter('frame_base', 'base_link')
            self.declare_parameter('altura_persona', 1.70)     # m, para la estimación "~"
            # Ventana propia con los recuadros (además del topic /persona/imagen para rqt)
            self.declare_parameter('ventana', True)

            p = lambda n: self.get_parameter(n).value  # noqa: E731
            self.detector = DetectorYolo(p('modelo'), p('confianza'),
                                         v_negro=p('v_negro'), frac_negro=p('frac_negro'))
            self.distancia_max = p('distancia_max')
            self.relieve_min = p('relieve_min')
            self.cada_n = max(1, int(p('cada_n_imagenes')))
            self.fov_diag = math.radians(p('fov_diagonal_grados'))
            self.offset_cam = math.radians(p('offset_camara_grados'))
            self.laser_invertido = p('laser_invertido')
            self.frame_base = p('frame_base')
            self.altura_persona = p('altura_persona')
            self.ventana = bool(p('ventana'))
            self.topic_scan = None if desactivado(p('topic_scan')) else p('topic_scan')
            self.t_scan = None            # momento del último scan recibido
            self.t_inicio = time.time()
            self.fx = self.fy = self.cx = self.cy = None   # se rellenan con camera_info o FOV
            self.tiene_info = False
            self.bridge = CvBridge()
            self.depth = None
            self.depth_frame = None
            self.scan = None              # (angulos_base, distancias) del último scan
            self.avisado_tf = False
            self.contador = 0

            comprimido = lambda t: t.endswith(('/compressed', '/compressedDepth'))  # noqa: E731
            tipo_rgb = CompressedImage if comprimido(p('topic_rgb')) else Image
            self.create_subscription(tipo_rgb, p('topic_rgb'), self.cb_rgb, qos_profile_sensor_data)
            fuentes = []
            if not desactivado(p('topic_depth')):
                tipo_depth = CompressedImage if comprimido(p('topic_depth')) else Image
                self.create_subscription(tipo_depth, p('topic_depth'), self.cb_depth,
                                         qos_profile_sensor_data)
                fuentes.append(f"profundidad {p('topic_depth')}")
            if not desactivado(p('topic_info')):
                self.create_subscription(CameraInfo, p('topic_info'), self.cb_info, 10)
            if not desactivado(p('topic_scan')):
                self.tf_buffer = Buffer()
                self.tf_listener = TransformListener(self.tf_buffer, self)
                self.create_subscription(LaserScan, p('topic_scan'), self.cb_scan,
                                         qos_profile_sensor_data)
                fuentes.append(f"láser {p('topic_scan')}")

            self.pub_hay = self.create_publisher(
                Bool, TOPIC_PERSONA_DETECTADA, 10
            )
            self.pub_pos = self.create_publisher(
                PointStamped, TOPIC_PERSONA_POSICION, 10
            )
            self.pub_info = self.create_publisher(
                String, TOPIC_PERSONA_INFO, 10
            )
            self.pub_img = self.create_publisher(
                Image, TOPIC_PERSONA_IMAGEN, 1
            )
            self.get_logger().info(
                f"Escuchando {p('topic_rgb')}; distancia con: "
                f"{', '.join(fuentes) if fuentes else 'solo estimación por altura (~)'}")

        # ---------------- callbacks de sensores ----------------
        def cb_info(self, msg):
            self.fx, self.fy, self.cx, self.cy = msg.k[0], msg.k[4], msg.k[2], msg.k[5]
            self.tiene_info = True

        def cb_depth(self, msg):
            if isinstance(msg, CompressedImage):
                # compressedDepth = cabecera de 12 bytes + PNG de 16 bits (mm)
                datos = np.frombuffer(msg.data, np.uint8)
                d = cv2.imdecode(datos[12:], cv2.IMREAD_UNCHANGED) \
                    if 'compressedDepth' in msg.format else None
                if d is None:
                    d = cv2.imdecode(datos, cv2.IMREAD_UNCHANGED)
                if d is None:
                    self.get_logger().warn(f'No puedo decodificar la profundidad ({msg.format})',
                                           throttle_duration_sec=5.0)
                    return
            else:
                d = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
            # Astra real: 16UC1 en mm. Simulador: normalmente 32FC1 en m.
            d = d.astype(np.float32) / 1000.0 if d.dtype == np.uint16 else d.astype(np.float32)
            d[~np.isfinite(d)] = 0.0
            self.depth, self.depth_frame = d, msg.header.frame_id

        def cb_scan(self, msg):
            """Guarda el scan en coordenadas del robot: ángulo (0 = delante, + izquierda)
            y distancia. Usa la TF base_link<-laser si existe (así da igual cómo esté
            montado el láser); si no, el parámetro laser_invertido."""
            r = np.asarray(msg.ranges, dtype=np.float32)
            ang = msg.angle_min + np.arange(r.size) * msg.angle_increment
            ok = np.isfinite(r) & (r > max(msg.range_min, 0.05)) & (r < msg.range_max)
            r, ang = r[ok], ang[ok]
            pts = np.stack([r * np.cos(ang), r * np.sin(ang), np.zeros_like(r)])
            try:
                t = self.tf_buffer.lookup_transform(self.frame_base, msg.header.frame_id, Time())
                q, tr = t.transform.rotation, t.transform.translation
                pts = quat_a_matriz(q.x, q.y, q.z, q.w) @ pts + \
                    np.array([[tr.x], [tr.y], [tr.z]])
            except Exception:  # noqa: BLE001
                if not self.avisado_tf:
                    self.get_logger().warn(
                        f'Sin TF {self.frame_base}<-{msg.header.frame_id}: uso '
                        f'laser_invertido={self.laser_invertido}')
                    self.avisado_tf = True
                if self.laser_invertido:
                    pts[1] = -pts[1]
            self.scan = (np.arctan2(pts[1], pts[0]), np.hypot(pts[0], pts[1]))
            if self.t_scan is None:
                self.get_logger().info(
                    f'Láser recibido: {r.size} puntos válidos, frame "{msg.header.frame_id}"')
            self.t_scan = time.time()

        def comprobar_laser(self):
            """Avisa si el láser está configurado pero no llegan datos."""
            if self.topic_scan is None or time.time() - self.t_inicio < 5:
                return
            if self.t_scan is None:
                self.get_logger().warn(
                    f'No llega ningún dato del láser por {self.topic_scan}. ¿Está lanzado '
                    f'urg_node2 en el robot? Comprueba: ros2 topic hz {self.topic_scan}',
                    throttle_duration_sec=5.0)
            elif time.time() - self.t_scan > 2.0:
                self.get_logger().warn(f'El láser ({self.topic_scan}) ha dejado de llegar',
                                       throttle_duration_sec=5.0)

        # ---------------- distancia ----------------
        def asegurar_intrinsecos(self, ancho, alto):
            """Sin camera_info: focal a partir del campo de visión diagonal de la webcam."""
            if self.tiene_info:
                return
            f = (math.hypot(ancho, alto) / 2.0) / math.tan(self.fov_diag / 2.0)
            self.fx = self.fy = f
            self.cx, self.cy = ancho / 2.0, alto / 2.0

        def angulo_columna(self, u):
            """Ángulo (rad) en el robot de la columna u de la imagen: 0 delante, + izquierda."""
            return -math.atan((u - self.cx) / self.fx) + self.offset_cam

        def distancia_laser(self, caja):
            """Distancia del láser en el sector de ángulos que ocupa la persona en la imagen
            (60 % central de la caja). Se toma un percentil bajo: las piernas son lo más
            cercano de ese sector; lo de detrás (pared) queda más lejos."""
            if self.scan is None:
                return None
            x1, _, x2, _ = caja
            w = x2 - x1
            a_izq = self.angulo_columna(x1 + 0.2 * w)   # ángulo mayor (más a la izquierda)
            a_der = self.angulo_columna(x2 - 0.2 * w)
            # sector mínimo de ±2º por si la caja es muy estrecha
            centro, semi = (a_izq + a_der) / 2, max((a_izq - a_der) / 2, math.radians(2))
            ang, dist = self.scan
            sel = dist[(np.abs(ang - centro) <= semi) & (dist < self.distancia_max)]
            if sel.size < 3:
                self.get_logger().warn(
                    f'El láser no tiene puntos hacia {math.degrees(centro):.1f}º '
                    f'(±{math.degrees(semi):.1f}º); rango del scan: '
                    f'{math.degrees(ang.min()):.0f}º a {math.degrees(ang.max()):.0f}º',
                    throttle_duration_sec=3.0)
                return None
            return float(np.percentile(sel, 20))

        def profundidad_persona(self, caja):
            """Distancia con la imagen de profundidad (Astra): mediana del centro de la caja."""
            if self.depth is None:
                return None, None
            x1, y1, x2, y2 = caja
            sy = self.depth.shape[0] / self.alto_rgb
            sx = self.depth.shape[1] / self.ancho_rgb
            ancho, alto = x2 - x1, y2 - y1
            u1, u2 = int((x1 + 0.3 * ancho) * sx), int((x2 - 0.3 * ancho) * sx)
            v1, v2 = int((y1 + 0.2 * alto) * sy), int((y2 - 0.1 * alto) * sy)
            recorte = self.depth[max(v1, 0):max(v2, 1), max(u1, 0):max(u2, 1)]
            validos = recorte[recorte > 0.05]
            if validos.size < 20:
                return None, None
            return float(np.median(validos)), validos

        def es_plana(self, validos, distancia):
            """Un retrato es plano; una persona tiene relieve (solo con profundidad)."""
            cerca = validos[np.abs(validos - distancia) < 0.5]
            if cerca.size < 20:
                return False
            p10, p90 = np.percentile(cerca, [10, 90])
            return (p90 - p10) < self.relieve_min

        def distancia_por_altura(self, d):
            """Estimación grosera si la persona se ve entera: d = f * H_real / h_pixeles."""
            if d['cortada_arriba'] or d['cortada_abajo']:
                return None
            h = d['caja'][3] - d['caja'][1]
            return self.fy * self.altura_persona / h if h > 20 else None

        # ---------------- imagen ----------------
        def cb_rgb(self, msg):
            self.contador += 1
            if self.contador % self.cada_n:
                return
            if isinstance(msg, CompressedImage):
                with sin_stderr():
                    bgr = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
            else:
                bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            self.comprobar_laser()
            if bgr is None:
                self.get_logger().warn('No puedo decodificar la imagen', throttle_duration_sec=5.0)
                return
            self.alto_rgb, self.ancho_rgb = bgr.shape[:2]
            self.asegurar_intrinsecos(self.ancho_rgb, self.alto_rgb)
            detecciones = self.detector.detectar(bgr)

            for d in detecciones:
                d['valida'] = True
                d['distancia'], d['fuente_distancia'] = None, None
                x1, _, x2, _ = d['caja']
                d['angulo_grados'] = round(math.degrees(self.angulo_columna((x1 + x2) / 2)), 1)

                dist, validos = self.profundidad_persona(d['caja'])
                if dist is not None:
                    d['distancia'], d['fuente_distancia'] = dist, 'profundidad'
                    if self.es_plana(validos, dist):
                        d['valida'] = False   # probablemente un cuadro/foto
                else:
                    dist = self.distancia_laser(d['caja'])
                    if dist is not None:
                        d['distancia'], d['fuente_distancia'] = dist, 'laser'
                    else:
                        dist = self.distancia_por_altura(d)
                        if dist is not None:
                            d['distancia'], d['fuente_distancia'] = dist, 'altura'
                if d['distancia'] is not None and d['distancia'] > self.distancia_max:
                    d['valida'] = False

            validas = [d for d in detecciones if d['valida']]
            self.pub_hay.publish(Bool(data=bool(validas)))
            self.pub_info.publish(String(data=json.dumps(detecciones)))

            con_dist = [d for d in validas if d['distancia'] is not None]
            if con_dist:
                mejor = min(con_dist, key=lambda d: d['distancia'])
                punto = PointStamped()
                punto.header.stamp = msg.header.stamp
                a, z = math.radians(mejor['angulo_grados']), mejor['distancia']
                if mejor['fuente_distancia'] == 'profundidad':
                    # frame óptico de la cámara: z delante, x derecha
                    punto.header.frame_id = self.depth_frame or msg.header.frame_id
                    punto.point.x = -math.tan(a) * z
                    punto.point.z = z
                else:
                    # frame del robot: x delante, y izquierda (se puede pasar a "map" con tf2)
                    punto.header.frame_id = self.frame_base
                    punto.point.x = z * math.cos(a)
                    punto.point.y = z * math.sin(a)
                self.pub_pos.publish(punto)

            for d in validas:
                dist = (f"{'~' if d['fuente_distancia'] == 'altura' else ''}{d['distancia']:.2f} m "
                        f"({d['fuente_distancia']})" if d['distancia'] is not None
                        else 'distancia desconocida')
                ropa = 'ROPA NEGRA' if d['ropa_negra'] else 'ropa no negra'
                negro = f"{int(100 * d['frac_negro'])}%" if d['frac_negro'] is not None else '?'
                self.get_logger().info(
                    f"Persona a {dist}, ángulo {d['angulo_grados']}º, {ropa} ({negro} negro), "
                    f"conf {d['conf']:.2f}{', parcial' if d['cortada_arriba'] else ''}",
                    throttle_duration_sec=1.0)

            dibujar(bgr, detecciones)
            if self.ventana:
                cv2.imshow('detector de personas', bgr)
                cv2.waitKey(1)
            if self.pub_img.get_subscription_count() > 0:
                out = self.bridge.cv2_to_imgmsg(bgr, encoding='bgr8')
                out.header = msg.header
                self.pub_img.publish(out)

    rclpy.init()
    nodo = NodoDetectorPersonas()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        nodo.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    if '--foto' in sys.argv or '--webcam' in sys.argv:
        probar_sin_ros(sys.argv)
    else:
        main_ros()
