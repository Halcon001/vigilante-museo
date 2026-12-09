#!/usr/bin/env python3
"""
Genera los mundos de simulación a partir de mapa_pasillos_limpio.pgm:
  - Gazebo: museo.sdf, con paredes levantadas sobre las celdas ocupadas
  - MVSim:  museo_mvsim.pgm/.yaml (mapa con las paredes cerradas) y museo_mvsim.world.xml
  - nav2_params_mvsim.yaml: parámetros de Nav2 por defecto con el frame base_link de MVSim
Los mundos usan las mismas coordenadas que el frame "map", así que los waypoints de
bt_guardia.py y la pose CASA valen tal cual en la simulación.

    python3 simulacion/generar_mundo.py          (lo llama lanzar_simulacion.sh si falta)

Los huecos pequeños de las paredes del mapa (el láser no las vio enteras) se cierran
para que el láser simulado no vea a través de ellas.
"""
import json
import os

import cv2
import numpy as np
import yaml

CARPETA = os.path.dirname(os.path.abspath(__file__))
MAPA_YAML = os.path.join(CARPETA, '..', 'maps', 'mapa_pasillos_limpio.yaml')
SALIDA = os.path.join(CARPETA, 'museo.sdf')
NAV2_PARAMS = '/opt/ros/jazzy/share/nav2_bringup/params/nav2_params.yaml'
RUTA_CONFIG = os.path.join(CARPETA, '..', 'config', 'patrulla.json')
ALTO_PARED = 0.6   # m
CIERRE = 5         # px (5 cm/px): tamaño del cierre morfológico de huecos


def rectangulos(ocupado):
    """Agrupa las celdas ocupadas en rectángulos: tramos por fila, y tramos iguales de
    filas consecutivas se juntan. Devuelve (fila0, col0, fila1, col1) inclusivos."""
    abiertos, hechos = {}, []
    for r in range(ocupado.shape[0]):
        fila = np.concatenate(([0], ocupado[r].astype(np.int8), [0]))
        cambios = np.flatnonzero(np.diff(fila))
        tramos = set(zip(cambios[::2], cambios[1::2] - 1))
        nuevos = {}
        for t in tramos:
            nuevos[t] = abiertos.pop(t, r)       # sigue el rectángulo o empieza uno
        hechos += [(r0, c0, r - 1, c1) for (c0, c1), r0 in abiertos.items()]
        abiertos = nuevos
    hechos += [(r0, c0, ocupado.shape[0] - 1, c1) for (c0, c1), r0 in abiertos.items()]
    return hechos


def main():
    with open(RUTA_CONFIG, encoding='utf-8') as archivo:
        pose_casa = json.load(archivo)['pose_casa']
    casa = (
        pose_casa['x'],
        pose_casa['y'],
        pose_casa['yaw_grados'],
    )
    info = yaml.safe_load(open(MAPA_YAML))
    img = cv2.imread(os.path.join(os.path.dirname(MAPA_YAML), info['image']),
                     cv2.IMREAD_GRAYSCALE)
    res = info['resolution']
    ox, oy = info['origin'][:2]
    alto = img.shape[0]
    ocupado = (img < 50).astype(np.uint8)
    ocupado = cv2.morphologyEx(ocupado, cv2.MORPH_CLOSE, np.ones((CIERRE, CIERRE), np.uint8))

    paredes = []
    for i, (r0, c0, r1, c1) in enumerate(rectangulos(ocupado)):
        sx, sy = (c1 - c0 + 1) * res, (r1 - r0 + 1) * res
        # fila 0 del pgm = arriba del mapa (y máxima)
        cx = ox + (c0 + c1 + 1) / 2 * res
        cy = oy + (alto - (r0 + r1 + 1) / 2) * res
        geo = f'<geometry><box><size>{sx:.3f} {sy:.3f} {ALTO_PARED}</size></box></geometry>'
        paredes.append(
            f'      <collision name="c{i}"><pose>{cx:.3f} {cy:.3f} {ALTO_PARED / 2} 0 0 0</pose>{geo}</collision>\n'
            f'      <visual name="v{i}"><pose>{cx:.3f} {cy:.3f} {ALTO_PARED / 2} 0 0 0</pose>{geo}'
            f'<material><ambient>0.6 0.6 0.6 1</ambient><diffuse>0.7 0.7 0.7 1</diffuse></material></visual>\n')

    with open(SALIDA, 'w') as f:
        f.write(PLANTILLA.replace('@PAREDES@', ''.join(paredes)))
    print(f'{SALIDA}: {len(paredes)} bloques de pared')

    # MVSim: el mismo mapa con las paredes cerradas (negro = pared, blanco = libre)
    cv2.imwrite(os.path.join(CARPETA, 'museo_mvsim.pgm'),
                np.where(ocupado > 0, 0, 254).astype(np.uint8))
    with open(os.path.join(CARPETA, 'museo_mvsim.yaml'), 'w') as f:
        f.write(f"image: museo_mvsim.pgm\nmode: trinary\nresolution: {res}\n"
                f"origin: [{ox}, {oy}, 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n")
    with open(os.path.join(CARPETA, 'museo_mvsim.world.xml'), 'w') as f:
        f.write(PLANTILLA_MVSIM.replace('@CASA@', ' '.join(str(v) for v in casa)))
    print(f'{CARPETA}/museo_mvsim.world.xml (+ museo_mvsim.pgm/.yaml)')

    # Nav2 para MVSim: el robot de MVSim se llama base_link (en Gazebo, base_footprint)
    with open(NAV2_PARAMS) as f, open(os.path.join(CARPETA, 'nav2_params_mvsim.yaml'), 'w') as g:
        g.write('# GENERADO por generar_mundo.py desde los parámetros por defecto de Nav2\n')
        g.write(f.read().replace('base_footprint', 'base_link'))
    print(f'{CARPETA}/nav2_params_mvsim.yaml')


PLANTILLA = '''<?xml version="1.0"?>
<!-- GENERADO por generar_mundo.py a partir de mapa_pasillos_limpio.pgm: no editar a mano -->
<sdf version="1.6">
  <world name="default">
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <light name="sol" type="directional">
      <cast_shadows>0</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.8 0.8 0.8 1</diffuse>
      <direction>-0.5 0.1 -0.9</direction>
    </light>
    <model name="suelo">
      <static>1</static>
      <link name="link">
        <collision name="collision"><geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry></collision>
        <visual name="visual"><geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry>
          <material><ambient>0.8 0.8 0.8 1</ambient><diffuse>0.8 0.8 0.8 1</diffuse></material></visual>
      </link>
    </model>
    <model name="paredes_museo">
      <static>1</static>
      <link name="link">
@PAREDES@      </link>
    </model>
  </world>
</sdf>
'''

PLANTILLA_MVSIM = """<!-- GENERADO por generar_mundo.py: no editar a mano -->
<mvsim_world version="1.0">
  <simul_timestep>0</simul_timestep>
  <gui>
    <ortho>true</ortho>
    <cam_distance>40</cam_distance>
    <follow_vehicle>r1</follow_vehicle>
  </gui>
  <lights><enable_shadows>false</enable_shadows></lights>

  <!-- Paredes: mapa de los pasillos (mismas coordenadas que el frame map del robot) -->
  <element class="occupancy_grid">
    <file>museo_mvsim.yaml</file>
  </element>
  <element class="ground_grid"/>

  <!-- TurtleBot3 con láser 2D, colocado en CASA (x, y, yaw en grados) -->
  <include file="/opt/ros/jazzy/share/mvsim/definitions/turtlebot3_burger.vehicle.xml"
           default_sensors="false"/>
  <vehicle name="r1" class="turtlebot3_burger">
    <init_pose>@CASA@</init_pose>
    <include file="/opt/ros/jazzy/share/mvsim/definitions/rplidar-a2.sensor.xml"
             sensor_x="-0.032" sensor_z="0.171" sensor_yaw="0" sensor_name="scan" sensor_hz="10.0"/>
  </vehicle>
</mvsim_world>
"""

if __name__ == '__main__':
    main()
