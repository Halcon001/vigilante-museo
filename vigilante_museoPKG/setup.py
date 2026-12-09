from pathlib import Path

from setuptools import find_packages, setup


package_name = 'vigilante_museo'


def install_resources(directory):
    """Instala los recursos conservando sus subdirectorios y rutas relativas."""
    files_by_destination = {}
    for path in sorted(Path(directory).rglob('*')):
        if path.is_file() and '__pycache__' not in path.parts and not path.name.endswith('.pyc'):
            destination = str(Path('share') / package_name / path.parent)
            files_by_destination.setdefault(destination, []).append(str(path))
    return list(files_by_destination.items())


setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        (
            'share/' + package_name,
            ['package.xml', 'README.md', 'LICENSE', 'requirements.txt'],
        ),
        *install_resources('launch'),
        *install_resources('config'),
        *install_resources('maps'),
        *install_resources('simulation'),
        *install_resources('docs'),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Docencia de Robots Móviles',
    maintainer_email='docencia@example.com',
    description='SLAM, navegación por waypoints y comportamiento visual para Kobuki.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'comportamiento_vision = vigilante_museo.comportamiento_vision:main',
            'detector_personas = vigilante_museo.detector_personas:main_ros',
            'gestor_alerta = vigilante_museo.gestor_alerta:main',
            'posicion_persona_mapa = vigilante_museo.posicion_persona_mapa:main',
            'bt_guardia = vigilante_museo.bt_guardia:main',
            'simulacion_detecciones = vigilante_museo.simulacion_detecciones:main',
            'seguir_waypoints = vigilante_museo.seguir_waypoints:main',
        ],
    },
)
