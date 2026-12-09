#!/usr/bin/env bash
# Simulación del museo para probar la patrulla sin robot: simulador + Nav2 (AMCL con el
# mismo mapa que el robot real) + gestor de alertas. El robot sale de CASA.
# Lo normal es usar ../simular.sh, que además espera a que esté lista y lanza la patrulla.
#
#   bash simulacion/lanzar_simulacion.sh [mvsim|gazebo] [gui]
#     mvsim   (por defecto) simulador de la asignatura, ligero
#     gazebo  Gazebo Harmonic, más pesado
#     gui     abre la ventana del simulador y RViz
#
# Todo va en ROS_DOMAIN_ID=30 y solo en este ordenador (no se mezcla con ningún robot).
# Diferencias con el robot real: es un TurtleBot3 (no un Kobuki) con los parámetros por
# defecto de Nav2, y no hay cámara ni detector: el intruso se simula con /alarma_intruso.
CARPETA="$(cd "$(dirname "$0")" && pwd)"
MAPA="$CARPETA/../mapa_pasillos_limpio.yaml"
SIMULADOR=mvsim; GUI=false
for a in "$@"; do
  case "$a" in
    mvsim|gazebo) SIMULADOR=$a ;;
    gui) GUI=true ;;
    *) echo "Argumento desconocido: $a  (uso: [mvsim|gazebo] [gui])"; exit 1 ;;
  esac
done

conda deactivate 2>/dev/null
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=30 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_PARTITION=museo_$USER     # Gazebo: no mezclarse con otros de la red
[ -f "$CARPETA/museo.sdf" ] && [ -f "$CARPETA/museo_mvsim.world.xml" ] || python3 "$CARPETA/generar_mundo.py"

# Al salir (Ctrl+C) se cierra todo lo que se ha arrancado aquí
trap 'trap - EXIT INT TERM; kill 0' EXIT INT TERM

# Gestor de alertas: lo necesita el behavior tree (el detector no: no hay cámara)
(cd "$CARPETA/../vigilante_museo" && exec python3 -u -m vigilante_museo.gestor_alerta) &

echo "== Simulador: $SIMULADOR (ventanas: $GUI). Robot en CASA (-9.0, 2.2, 0)"
if [ $SIMULADOR = mvsim ]; then
  ros2 launch mvsim launch_world.launch.py "world_file:=$CARPETA/museo_mvsim.world.xml" \
      headless:=$([ $GUI = true ] && echo False || echo True) use_rviz:=False \
      do_fake_localization:=False &
  ros2 launch nav2_bringup bringup_launch.py "map:=$MAPA" use_sim_time:=True \
      "params_file:=$CARPETA/nav2_params_mvsim.yaml" &
  [ $GUI = true ] && ros2 launch nav2_bringup rviz_launch.py use_sim_time:=True &
else
  # Gazebo se arranca aquí con el mundo ya generado (el launch de nav2_bringup lanza
  # xacro y Gazebo a la vez y, con un mundo grande, Gazebo a veces no encuentra el archivo)
  if [ $GUI = true ]; then gz sim -r "$CARPETA/museo.sdf" & else gz sim -r -s "$CARPETA/museo.sdf" & fi
  ros2 launch nav2_bringup tb3_simulation_launch.py use_simulator:=False \
      "world:=$CARPETA/museo.sdf" "map:=$MAPA" x_pose:=-9.0 y_pose:=2.2 yaw:=0.0 \
      headless:=True use_rviz:=$([ $GUI = true ] && echo True || echo False) &
fi
wait
