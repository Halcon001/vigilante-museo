#!/usr/bin/env bash
# Lanza toda la prueba del detector de personas en pestañas de gnome-terminal.
#
#   bash lanzar_prueba_camara.sh [IP_ROBOT] [NUMERO_ROBOT]
#   bash lanzar_prueba_camara.sh 192.168.1.8 4
#
# Abre:
#   - en el robot (ssh): base+cámara, compresión del color, compresión de la profundidad
#   - en el portátil: detector, rqt_image_view y la distancia
# Todo lo que sale se guarda en logs/ dentro de esta carpeta (Claude lo puede leer).
#
# Para no escribir la contraseña del robot en cada pestaña, la primera vez:
#   ssh-copy-id turtlebot@IP_ROBOT        (contraseña: ros)
#
# Para pararlo todo: cierra la ventana de terminal que se abre (o Ctrl+C en cada pestaña).

IP=${1:-192.168.1.8}
NUM=${2:-4}
CARPETA="$(cd "$(dirname "$0")" && pwd)"
LOGS="$CARPETA/logs"
DETECTOR_DIR="$CARPETA/vigilante_museo/vigilante_museo"
mkdir -p "$LOGS"
rm -f "$LOGS"/*.log

# Entorno del portátil: ROS, dominio del robot y sin conda
ENTORNO="conda deactivate 2>/dev/null; source /opt/ros/jazzy/setup.bash; export ROS_DOMAIN_ID=$NUM"

# Comprobaciones previas
echo "Robot $NUM en $IP"
if ! ping -c 1 -W 2 "$IP" >/dev/null; then
  echo "ERROR: no hay respuesta de $IP. ¿Estás en la wifi labrobot5-1 / labrobot5-2?"
  exit 1
fi
grep -q "ROS_DOMAIN_ID=$NUM" ~/.bashrc || \
  echo "AVISO: tu ~/.bashrc no tiene ROS_DOMAIN_ID=$NUM (este script lo pone igualmente en sus pestañas)"
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=$NUM
ros2 daemon stop >/dev/null 2>&1

# Ejecuta un comando en el robot cargando su .bashrc (ROS y su ROS_DOMAIN_ID).
# Se pasa con printf %q para que las comillas lleguen intactas.
en_robot() { printf 'ssh -t turtlebot@%s bash -ic %q' "$IP" "$(printf '%q' "$1")"; }

ARGS=(--window --maximize)
# Pestaña: título, comando, fichero de log
pestana() {
  ARGS+=(--tab --title="$1" -- bash -c "{ $2; } 2>&1 | tee '$LOGS/$3.log'; echo; echo '--- terminado, pulsa Enter ---'; read")
}

pestana "R1 base+camara" "$(en_robot "ros2 launch kobuki kobuki.launch.py astra:=true")" r1_base
pestana "R2 comprimir color" "$(en_robot "sleep 10; ros2 run image_transport republish --ros-args -p in_transport:=raw -p out_transport:=compressed -r in:=/color/image_raw -r out:=/color/jpeg -r out/compressed:=/color/jpeg/compressed -r __node:=comprimir_color")" r2_color
pestana "R3 comprimir profundidad" "$(en_robot "sleep 10; ros2 run image_transport republish --ros-args -p in_transport:=raw -p out_transport:=compressedDepth -r in:=/depth/image_raw -r out:=/depth/png -r out/compressedDepth:=/depth/png/compressedDepth -r __node:=comprimir_depth")" r3_depth
pestana "P1 comprobar" "$ENTORNO; sleep 20; echo == ROS_DOMAIN_ID=\$ROS_DOMAIN_ID; echo == topics:; ros2 topic list | grep -E 'color|depth|jpeg|png'; echo == hz color comprimido; timeout 8 ros2 topic hz /color/jpeg/compressed; echo == hz profundidad comprimida; timeout 8 ros2 topic hz /depth/png/compressedDepth; echo == bw color comprimido; timeout 8 ros2 topic bw /color/jpeg/compressed" p1_comprobar
pestana "P2 detector" "$ENTORNO; sleep 25; cd '$DETECTOR_DIR'; python3 -u detector_personas.py --ros-args -p topic_rgb:=/color/jpeg/compressed -p topic_depth:=/depth/png/compressedDepth -p topic_info:=/color/camera_info" p2_detector
pestana "P3 rqt" "$ENTORNO; sleep 30; ros2 run rqt_image_view rqt_image_view /persona/imagen" p3_rqt
pestana "P4 distancia" "$ENTORNO; sleep 30; ros2 topic echo /persona/posicion" p4_distancia

${GNOME_TERMINAL:-gnome-terminal} "${ARGS[@]}"

echo "Abierto. Si las pestañas R1-R3 piden contraseña, es 'ros'."
echo "En ~30 s aparecerá la ventana de rqt. Los logs quedan en: $LOGS"
