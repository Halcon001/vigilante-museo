import json
import math
from pathlib import Path


def _numero(valor, campo):
    if (
        isinstance(valor, bool)
        or not isinstance(valor, (int, float))
        or not math.isfinite(valor)
    ):
        raise ValueError(f'{campo} debe ser un número finito.')
    return float(valor)


def cargar_configuracion_patrulla(archivo: Path):
    with archivo.open(encoding='utf-8') as contenido:
        config = json.load(contenido)
    if not isinstance(config, dict):
        raise ValueError('La configuración de patrulla debe ser un objeto JSON.')

    casa = config.get('pose_casa')
    puntos = config.get('waypoints')
    if not isinstance(casa, dict) or not isinstance(puntos, list) or not puntos:
        raise ValueError(
            'La configuración debe incluir "pose_casa" y una lista no vacía "waypoints".'
        )

    pose_casa = tuple(
        _numero(casa.get(campo), f'pose_casa.{campo}')
        for campo in ('x', 'y', 'yaw_grados')
    )
    ruta = []
    nombres = set()
    for indice, punto in enumerate(puntos, start=1):
        if not isinstance(punto, dict):
            raise ValueError(f'Waypoint {indice} debe ser un objeto JSON.')
        nombre = punto.get('nombre')
        tipo = punto.get('tipo')
        if not isinstance(nombre, str) or not nombre or nombre in nombres:
            raise ValueError(f'Waypoint {indice} debe tener un nombre único.')
        if tipo not in ('cuadro', 'pasillo'):
            raise ValueError(f'Waypoint {nombre} debe tener tipo cuadro o pasillo.')
        x, y, yaw = (
            _numero(punto.get(campo), f'Waypoint {nombre}.{campo}')
            for campo in ('x', 'y', 'yaw_grados')
        )
        ruta.append((nombre, tipo, x, y, yaw))
        nombres.add(nombre)
    return pose_casa, ruta


def cargar_waypoints(archivo: Path):
    with archivo.open(encoding='utf-8') as contenido:
        config = json.load(contenido)
    if not isinstance(config, dict) or not isinstance(
        config.get('waypoints'), list
    ):
        raise ValueError('El JSON debe contener una lista "waypoints".')

    waypoints = []
    for indice, waypoint in enumerate(config['waypoints'], start=1):
        if isinstance(waypoint, dict):
            x = _numero(waypoint.get('x'), f'Waypoint {indice}.x')
            y = _numero(waypoint.get('y'), f'Waypoint {indice}.y')
            yaw = math.radians(
                _numero(
                    waypoint.get('yaw_grados', 0.0),
                    f'Waypoint {indice}.yaw_grados',
                )
            )
        elif isinstance(waypoint, list) and len(waypoint) == 3:
            x, y, yaw = (
                _numero(valor, f'Waypoint {indice}')
                for valor in waypoint
            )
        else:
            raise ValueError(
                f'Waypoint {indice} debe ser un objeto x/y/yaw_grados '
                'o una lista [x, y, yaw_rad].'
            )
        waypoints.append((x, y, yaw))
    return waypoints
