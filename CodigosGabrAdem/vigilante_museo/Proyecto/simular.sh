#!/usr/bin/env bash
# Prueba la patrulla en SIMULACIÓN con un solo comando (no hace falta el robot):
# arranca el simulador + Nav2, espera a que estén listos y lanza la patrulla desde CASA.
#
#   bash simular.sh                          # MVSim, sin ventanas, patrulla sin parar
#   bash simular.sh gui                      # con la ventana del simulador y RViz
#   bash simular.sh gazebo gui               # en Gazebo
#   bash simular.sh gui vueltas:=1 inicio:=C6     # parámetros de la patrulla (ver patrullar.sh)
#
# Simular un intruso (en otra terminal):
#   source /opt/ros/jazzy/setup.bash
#   ROS_DOMAIN_ID=30 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
#     ros2 topic pub -r 10 /alarma_intruso std_msgs/msg/Bool "{data: true}"
#
# Ctrl+C lo cierra todo. Logs: logs/simulacion.log y logs/patrulla.log
CARPETA="$(cd "$(dirname "$0")" && pwd)"
ARGS_SIM=(); ARGS_PATRULLA=()
for a in "$@"; do
  case "$a" in
    mvsim|gazebo|gui) ARGS_SIM+=("$a") ;;
    *) ARGS_PATRULLA+=("$a") ;;
  esac
done
mkdir -p "$CARPETA/logs"
LOG="$CARPETA/logs/simulacion.log"

# La simulación va en su propio grupo de procesos para poder cerrarla entera
setsid bash "$CARPETA/simulacion/lanzar_simulacion.sh" "${ARGS_SIM[@]}" > "$LOG" 2>&1 &
SIM=$!
cerrar() { trap - EXIT INT TERM; echo; echo "Cerrando la simulación..."; kill -- -$SIM 2>/dev/null; wait $SIM 2>/dev/null; }
trap cerrar EXIT INT TERM

echo "Arrancando la simulación (${ARGS_SIM[*]:-mvsim})... log: logs/simulacion.log"
for i in $(seq 1 90); do
  grep -q "lifecycle_manager_localization.*Managed nodes are active" "$LOG" 2>/dev/null && break
  if ! kill -0 $SIM 2>/dev/null || grep -q "process has died" "$LOG"; then
    echo "ERROR: la simulación se ha parado. Últimas líneas de logs/simulacion.log:"
    grep -v "^$" "$LOG" | tail -15
    exit 1
  fi
  sleep 2
done
grep -q "lifecycle_manager_localization.*Managed nodes are active" "$LOG" \
  || { echo "ERROR: Nav2 no arranca en 3 minutos (mira logs/simulacion.log)"; exit 1; }

echo "Simulación lista. Lanzando la patrulla desde CASA (Ctrl+C para terminar)"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
bash "$CARPETA/patrullar.sh" 30 127.0.0.1 casa:=true use_sim_time:=true "${ARGS_PATRULLA[@]}"
