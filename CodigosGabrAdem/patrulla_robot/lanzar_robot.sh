#!/bin/bash
# EJECUTAR EN EL ROBOT (por ssh, en UNA sola terminal). Lanza las 4 cosas:
# base, laser, TF del laser (IMPRESCINDIBLE) y navegacion con el mapa.
# Dominio privado: el mismo numero en el robot y en TODAS las terminales del ordenador.
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID_PATRULLA:-41}
# Cierra todo lo anterior, incluidos restos de otros lanzamientos/sesiones
pkill -f "kobuki|urg_node|static_transform|navigation-mod|nav2|amcl|robot_state_publisher|joint_state_publisher"
sleep 3
ros2 daemon stop >/dev/null 2>&1
nohup ros2 launch kobuki kobuki.launch.py > /tmp/base.log 2>&1 &
sleep 6
nohup ros2 launch urg_node2 urg_node2.launch.py scan_topic_name:=scan_filtered > /tmp/laser.log 2>&1 &
# TF base_link -> laser (laser colgado boca abajo): sin esto todo aborta
nohup ros2 run tf2_ros static_transform_publisher 0 0 0 1 0 0 0 base_link laser > /tmp/tf.log 2>&1 &
sleep 6
echo "Nodos repetidos (tiene que salir vacio):"; ros2 node list | sort | uniq -d
ros2 launch kobuki-mod navigation-mod.launch.py \
    map:=$HOME/mapa_pasillos_limpio.yaml params_file:=$HOME/nav_params_fino.yaml rviz:=false
