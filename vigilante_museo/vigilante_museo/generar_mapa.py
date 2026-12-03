#!/usr/bin/env python3
"""
Genera el mapa de ocupación (mapa_museo.pgm + mapa_museo.yaml) a partir del mundo de mvsim.

En la práctica 2 el mapa se construía con slam_toolbox. Aquí, como el mundo lo hemos
definido nosotros, el mapa se puede "dibujar" directamente: se rasterizan las paredes
(vertical_plane) y los bloques (block) que corta el plano del láser. Así:

  - el mapa coincide exactamente con el mundo (no hay deriva ni paredes dobles), y
  - el frame map tiene las mismas coordenadas que el mundo de mvsim, de modo que los
    waypoints de config/museo.yaml se pueden leer directamente del fichero del mundo.

Si queréis comparar con un mapa hecho con slam_toolbox (buena idea para la memoria),
mapead el museo como en la práctica 2 y superponed los dos.

Uso:
    ros2 run vigilante_museo generar_mapa                 # ficheros del paquete
    ros2 run vigilante_museo generar_mapa --mundo worlds/museo.world.xml --salida worlds/mapa_museo
"""
import argparse
import math
import os
import re
import xml.etree.ElementTree as ET

import numpy as np

ALTURA_LASER = 0.201   # z del láser en worlds/robot/sensores.xml
RESOLUCION = 0.05      # m/celda, como los mapas de la práctica 2
MARGEN = 0.5           # m de margen alrededor de lo dibujado
GROSOR_PARED = 0.10    # m: las paredes de mvsim no tienen grosor, el láser las ve como una línea

LIBRE, OCUPADO = 254, 0   # valores del pgm (modo trinary, negate 0)


def leer_mundo(ruta):
    """Devuelve (segmentos, poligonos) que corta el plano del láser.

    segmentos: lista de ((x0, y0), (x1, y1))
    poligonos: lista de arrays (N, 2) en coordenadas del mundo
    """
    with open(ruta, encoding='utf-8') as f:
        texto = f.read()
    # mvsim usa etiquetas como <actor:class> o <block:class>, que no son XML con
    # espacios de nombres válido: se renombran solo para poder leer el fichero.
    texto = re.sub(r'<(/?)(\w+):class', r'<\1\2_class', texto)
    raiz = ET.fromstring(texto)

    segmentos, poligonos = [], []
    for elem in raiz.iter('element'):
        if elem.get('class') != 'vertical_plane':
            continue
        z = float(elem.findtext('z', '0'))
        alto = float(elem.findtext('height', '1'))
        if not (z <= ALTURA_LASER <= z + alto):
            continue   # p.ej. un cuadro colgado más alto que el láser
        p0 = (float(elem.findtext('x0')), float(elem.findtext('y0')))
        p1 = (float(elem.findtext('x1')), float(elem.findtext('y1')))
        segmentos.append((p0, p1))

    for bloque in raiz.iter('block'):
        zmin = float(bloque.findtext('zmin', '0'))
        zmax = float(bloque.findtext('zmax', '1'))
        if not (zmin <= ALTURA_LASER <= zmax):
            continue
        forma = bloque.find('shape')
        if forma is None:
            print(f'Aviso: bloque sin <shape> (¿usa un modelo 3D?), no se dibuja: {bloque.attrib}')
            continue
        x, y, yaw_g = (float(v) for v in bloque.findtext('init_pose', '0 0 0').split()[:3])
        yaw = math.radians(yaw_g)
        c, s = math.cos(yaw), math.sin(yaw)
        puntos = []
        for pt in forma.findall('pt'):
            px, py = (float(v) for v in pt.text.split())
            puntos.append((x + c * px - s * py, y + s * px + c * py))
        poligonos.append(np.array(puntos))
    return segmentos, poligonos


def rasterizar(segmentos, poligonos, resolucion=RESOLUCION, margen=MARGEN,
               grosor=GROSOR_PARED):
    """Devuelve (rejilla, origen_x, origen_y). rejilla[fila, col] con fila = y (hacia arriba)."""
    xs = [p[0] for s in segmentos for p in s] + [p[0] for pol in poligonos for p in pol]
    ys = [p[1] for s in segmentos for p in s] + [p[1] for pol in poligonos for p in pol]
    ox, oy = min(xs) - margen, min(ys) - margen
    ancho = int(math.ceil((max(xs) + margen - ox) / resolucion))
    alto = int(math.ceil((max(ys) + margen - oy) / resolucion))
    rejilla = np.full((alto, ancho), LIBRE, dtype=np.uint8)

    # Centros de las celdas
    cx = ox + (np.arange(ancho) + 0.5) * resolucion
    cy = oy + (np.arange(alto) + 0.5) * resolucion
    gx, gy = np.meshgrid(cx, cy)

    # Paredes: celdas a menos de grosor/2 del segmento
    for (x0, y0), (x1, y1) in segmentos:
        dx, dy = x1 - x0, y1 - y0
        largo2 = dx * dx + dy * dy
        t = np.clip(((gx - x0) * dx + (gy - y0) * dy) / largo2, 0.0, 1.0)
        dist = np.hypot(gx - (x0 + t * dx), gy - (y0 + t * dy))
        rejilla[dist <= grosor / 2.0] = OCUPADO

    # Bloques: celdas cuyo centro cae dentro del polígono (regla par-impar)
    for pol in poligonos:
        dentro = np.zeros_like(gx, dtype=bool)
        n = len(pol)
        for i in range(n):
            xa, ya = pol[i]
            xb, yb = pol[(i + 1) % n]
            cruza = ((ya > gy) != (yb > gy)) & \
                (gx < (xb - xa) * (gy - ya) / ((yb - ya) + 1e-12) + xa)
            dentro ^= cruza
        rejilla[dentro] = OCUPADO
    return rejilla, ox, oy


def guardar(rejilla, ox, oy, salida, resolucion=RESOLUCION):
    """Escribe salida.pgm (P5) y salida.yaml en el formato de map_server."""
    imagen = np.flipud(rejilla)   # en el pgm la fila 0 es la de arriba (y máxima)
    alto, ancho = imagen.shape
    with open(salida + '.pgm', 'wb') as f:
        f.write(f'P5\n# generado por vigilante_museo/generar_mapa.py\n{ancho} {alto}\n255\n'.encode())
        f.write(imagen.tobytes())
    with open(salida + '.yaml', 'w') as f:
        f.write(f'image: {os.path.basename(salida)}.pgm\n'
                'mode: trinary\n'
                f'resolution: {resolucion}\n'
                f'origin: [{ox:.3f}, {oy:.3f}, 0.0]\n'
                'negate: 0\n'
                'occupied_thresh: 0.65\n'
                'free_thresh: 0.25\n')


def main():
    carpeta = None
    try:
        from ament_index_python.packages import get_package_share_directory
        carpeta = os.path.join(get_package_share_directory('vigilante_museo'), 'worlds')
    except Exception:  # noqa: BLE001  (sin ROS: rutas relativas a la carpeta actual)
        carpeta = 'worlds'
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[1])
    parser.add_argument('--mundo', default=os.path.join(carpeta, 'museo.world.xml'))
    parser.add_argument('--salida', default=os.path.join(carpeta, 'mapa_museo'),
                        help='ruta sin extensión: se escriben .pgm y .yaml')
    parser.add_argument('--resolucion', type=float, default=RESOLUCION)
    args = parser.parse_args()

    segmentos, poligonos = leer_mundo(args.mundo)
    rejilla, ox, oy = rasterizar(segmentos, poligonos, args.resolucion)
    guardar(rejilla, ox, oy, args.salida, args.resolucion)
    print(f'{len(segmentos)} paredes y {len(poligonos)} bloques a la altura del láser')
    print(f'Mapa de {rejilla.shape[1]} x {rejilla.shape[0]} celdas guardado en {args.salida}.pgm/.yaml')
    print('Ojo: con colcon build --symlink-install el fichero de share es un enlace al de src,')
    print('así que se sobrescribe el del paquete. Si no, copiadlo a src/vigilante_museo/worlds/.')


if __name__ == '__main__':
    main()
