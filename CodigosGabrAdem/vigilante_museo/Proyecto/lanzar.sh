#!/usr/bin/env bash
# Arranca el vigilante en pestañas de gnome-terminal (todo se guarda en logs/):
#   Robot     (ssh) copia robot/*.sh y el mapa al robot y lanza base, webcam, láser,
#             TF del láser y navegación (robot/lanzar_robot.sh)
#   Vigilante (portátil) detector de personas + confirmador de intrusos + alerta
#   RViz      (portátil) para localizar el robot (2D Pose Estimate) antes de patrullar
# La patrulla se lanza DESPUÉS, con el robot localizado:  bash patrullar.sh
#
#   bash lanzar.sh NUMERO_ROBOT [IP_ROBOT] [sin_nav] [argumentos del launch...]
#   bash lanzar.sh 4                       # robot 4 en 192.168.1.8
#   bash lanzar.sh 4 192.168.1.5           # otra IP
#   bash lanzar.sh 4 sin_nav               # solo cámara + detector (sin base ni Nav2)
#   bash lanzar.sh 4 v_negro:=90 ventana:=false
#
# La primera vez con cada robot, para no escribir la contraseña (ros) varias veces:
#   ssh-copy-id turtlebot@IP_ROBOT
uso="Uso: bash lanzar.sh NUMERO_ROBOT [IP_ROBOT] [sin_nav] [argumentos del launch...]"
NUM=${1:?$uso}; shift
IP=192.168.1.8
if [[ $1 =~ ^[0-9]+\.[0-9]+\.[0-9]+\.[0-9]+$ ]]; then IP=$1; shift; fi
MODO=""
if [ "$1" = "sin_nav" ]; then MODO=sin_nav; shift; fi
ARGS_LAUNCH="$*"

CARPETA="$(cd "$(dirname "$0")" && pwd)"
LOGS="$CARPETA/logs"
mkdir -p "$LOGS"
rm -f "$LOGS"/*.log
# ROS_STATIC_PEERS: descubrimiento directo con el robot (la wifi del laboratorio pierde multicast)
ENTORNO="conda deactivate 2>/dev/null; source /opt/ros/jazzy/setup.bash; export ROS_DOMAIN_ID=$NUM; export ROS_STATIC_PEERS=$IP"

echo "Robot $NUM en $IP ${MODO:+($MODO)}"
if ! ping -c 1 -W 2 "$IP" >/dev/null; then
  echo "ERROR: no hay respuesta de $IP. ¿Estás en la wifi labrobot5-1 / labrobot5-2?"
  exit 1
fi
eval "$ENTORNO"
ros2 daemon stop >/dev/null 2>&1

echo "Copiando scripts y mapa al robot..."
scp -q "$CARPETA"/robot/*.sh "$CARPETA"/mapa_pasillos_limpio.{pgm,yaml} "turtlebot@$IP:~/" || exit 1

# Comando del robot: crea los parámetros de Nav2 la primera vez y lanza todo
EN_ROBOT="[ -f ~/nav_params_fino.yaml ] || ~/crear_nav_params.sh; ~/lanzar_robot.sh $MODO"

ARGS=(--window)
pestana() {
  ARGS+=(--tab --title="$1" -- bash -c "{ $2; } 2>&1 | tee '$LOGS/$3.log'; echo; echo '--- terminado, pulsa Enter ---'; read")
}
pestana "Robot" "ssh -t turtlebot@$IP bash -ic $(printf '%q' "$(printf '%q' "$EN_ROBOT")")" robot
pestana "Vigilante" "$ENTORNO; sleep 15; echo == comprobando topics; timeout 5 ros2 topic hz /image_raw/compressed; timeout 5 ros2 topic hz /scan_filtered; ros2 launch '$CARPETA/vigilante_museo/launch/vigilante.launch.py' $ARGS_LAUNCH" vigilante
if [ -z "$MODO" ]; then
  pestana "RViz" "$ENTORNO; sleep 20; rviz2 -d /opt/ros/jazzy/share/nav2_bringup/rviz/nav2_default_view.rviz" rviz
fi

${GNOME_TERMINAL:-gnome-terminal} "${ARGS[@]}"

echo "Abierto. En ~25 s aparece la ventana 'detector de personas'. Logs en: $LOGS"
[ -z "$MODO" ] && echo "Localiza el robot en RViz y después: bash patrullar.sh $NUM $IP"
