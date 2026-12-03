#!/usr/bin/env bash
# Arranca todo lo de la cámara en pestañas de gnome-terminal:
#   robot (ssh): webcam, láser y TF base_link->laser
#   portátil:    detector de personas (con su ventana de recuadros)
#
#   bash lanzar_camara.sh IP_ROBOT NUMERO_ROBOT
#   bash lanzar_camara.sh 192.168.1.8 4
#
# La primera vez con cada robot, para no escribir la contraseña en cada pestaña:
#   ssh-copy-id turtlebot@IP_ROBOT          (contraseña: ros)
# Todo lo que sale se guarda en logs/ dentro de esta carpeta.

IP=${1:?Uso: bash lanzar_camara.sh IP_ROBOT NUMERO_ROBOT}
NUM=${2:?Uso: bash lanzar_camara.sh IP_ROBOT NUMERO_ROBOT}
CARPETA="$(cd "$(dirname "$0")" && pwd)"
LOGS="$CARPETA/logs"
LAUNCH="$CARPETA/vigilante_museo/launch/detector_personas.launch.py"
mkdir -p "$LOGS"
rm -f "$LOGS"/*.log

ENTORNO="conda deactivate 2>/dev/null; source /opt/ros/jazzy/setup.bash; export ROS_DOMAIN_ID=$NUM"

echo "Robot $NUM en $IP"
if ! ping -c 1 -W 2 "$IP" >/dev/null; then
  echo "ERROR: no hay respuesta de $IP. ¿Estás en la wifi labrobot5-1 / labrobot5-2?"
  exit 1
fi
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=$NUM
ros2 daemon stop >/dev/null 2>&1

# Ejecuta un comando en el robot cargando su .bashrc (ROS y su ROS_DOMAIN_ID)
en_robot() { printf 'ssh -t turtlebot@%s bash -ic %q' "$IP" "$(printf '%q' "$1")"; }

ARGS=(--window)
pestana() {
  ARGS+=(--tab --title="$1" -- bash -c "{ $2; } 2>&1 | tee '$LOGS/$3.log'; echo; echo '--- terminado, pulsa Enter ---'; read")
}

pestana "R1 webcam" "$(en_robot "cd ~/ros2_ws && source install/setup.bash && ros2 run mjpeg_cam mjpeg_cam_node")" r1_webcam
pestana "R2 laser" "$(en_robot "ros2 launch urg_node2 urg_node2.launch.py scan_topic_name:=scan_filtered")" r2_laser
pestana "R3 TF laser" "$(en_robot "ros2 run tf2_ros static_transform_publisher 0 0 0 1 0 0 0 base_link laser")" r3_tf
pestana "P1 detector" "$ENTORNO; sleep 12; echo == comprobando topics; timeout 5 ros2 topic hz /image_raw/compressed; timeout 5 ros2 topic hz /scan_filtered; ros2 launch '$LAUNCH'" p1_detector

${GNOME_TERMINAL:-gnome-terminal} "${ARGS[@]}"

echo "Abierto. En ~20 s aparece la ventana 'detector de personas'. Logs en: $LOGS"
