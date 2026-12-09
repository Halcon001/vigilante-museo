# Vigilante del museo

Implementación integrada del proyecto en ROS 2 Jazzy. El paquete contiene
detección de personas, patrulla con Nav2, alertas, mapas y simulación.

La guía única de instalación, operación, interfaces y desarrollo está en
[`vigilante_museoPKG/README.md`](./vigilante_museoPKG/README.md).

Inicio rápido desde la raíz del repositorio:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --base-paths vigilante_museoPKG
source install/setup.bash
ros2 launch vigilante_museo mission.launch.py
```

Inicia primero los drivers del robot y consulta el README del paquete para los
requisitos, configuración del horario, simulación y solución de problemas.
