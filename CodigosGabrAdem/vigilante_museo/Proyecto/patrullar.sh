#!/usr/bin/env bash
# Lanza el behavior tree de patrulla (bt_guardia.py) en el portátil.
# Antes: bash lanzar.sh NUMERO_ROBOT, y el robot LOCALIZADO en RViz (o puesto en CASA).
#
#   bash patrullar.sh NUMERO_ROBOT [IP_ROBOT] [parámetros...]
#   bash patrullar.sh 4                               # vueltas sin parar desde C5
#   bash patrullar.sh 4 vueltas:=1 inicio:=C6         # una vuelta empezando en C6
#   bash patrullar.sh 4 casa:=true                    # robot puesto a mano en CASA
#   bash patrullar.sh 4 fuera_de_horario:=false       # modo día: patrulla sin alarmas
# Ctrl+C para pararla (se cancela el goal de Nav2 y el robot se detiene).
uso="Uso: bash patrullar.sh NUMERO_ROBOT [IP_ROBOT] [vueltas:=N] [inicio:=C6] [casa:=true] [fuera_de_horario:=false]"
NUM=${1:?$uso}; shift
IP=192.168.1.8
if [[ $1 =~ ^[0-9]+\.[0-9]+\.[0-9]+\.[0-9]+$ ]]; then IP=$1; shift; fi
PARAMS=()
for a in "$@"; do PARAMS+=(-p "$a"); done

set -o pipefail   # que el código de salida sea el de python, no el de tee
conda deactivate 2>/dev/null
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=$NUM ROS_STATIC_PEERS=$IP
mkdir -p "$(dirname "$0")/logs"
cd "$(dirname "$0")/vigilante_museo" || exit 1
python3 -u -m vigilante_museo.bt_guardia --ros-args "${PARAMS[@]}" 2>&1 | tee ../logs/patrulla.log
