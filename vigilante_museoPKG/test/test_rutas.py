import json
import math
import tempfile
import unittest
from pathlib import Path

from vigilante_museo.rutas import (
    cargar_configuracion_patrulla,
    cargar_waypoints,
)


class RutasTests(unittest.TestCase):
    def test_loads_shared_patrol_route_and_pose(self):
        config = (
            Path(__file__).parents[1]
            / 'config'
            / 'patrulla.json'
        )
        pose_casa, ruta = cargar_configuracion_patrulla(config)
        self.assertEqual(pose_casa, (-9.0, 2.2, 0.0))
        self.assertEqual(len(ruta), 12)
        self.assertEqual(ruta[0][:2], ('C5', 'cuadro'))
        self.assertEqual(
            cargar_waypoints(config)[0],
            (ruta[0][2], ruta[0][3], math.radians(ruta[0][4])),
        )

    def test_accepts_legacy_waypoint_triplets(self):
        with tempfile.TemporaryDirectory() as directorio:
            config = Path(directorio) / 'waypoints.json'
            config.write_text(
                json.dumps({'waypoints': [[1.0, 2.0, 1.57]]}),
                encoding='utf-8',
            )
            self.assertEqual(cargar_waypoints(config), [(1.0, 2.0, 1.57)])

    def test_rejects_duplicate_patrol_names(self):
        with tempfile.TemporaryDirectory() as directorio:
            config = Path(directorio) / 'patrulla.json'
            config.write_text(
                json.dumps({
                    'pose_casa': {'x': 0, 'y': 0, 'yaw_grados': 0},
                    'waypoints': [
                        {
                            'nombre': 'C1',
                            'tipo': 'cuadro',
                            'x': 1,
                            'y': 2,
                            'yaw_grados': 0,
                        },
                        {
                            'nombre': 'C1',
                            'tipo': 'pasillo',
                            'x': 3,
                            'y': 4,
                            'yaw_grados': 0,
                        },
                    ],
                }),
                encoding='utf-8',
            )
            with self.assertRaisesRegex(ValueError, 'nombre único'):
                cargar_configuracion_patrulla(config)


if __name__ == '__main__':
    unittest.main()
