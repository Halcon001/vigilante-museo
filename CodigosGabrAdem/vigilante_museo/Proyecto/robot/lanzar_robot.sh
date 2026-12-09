#!/bin/bash
# EJECUTAR EN EL ROBOT (por ssh; lanzar.sh lo copia y lo ejecuta solo).
# Lanza las 5 cosas: base Kobuki, webcam USB, láser, TF del láser (IMPRESCINDIBLE)
# y navegación con el mapa de los pasillos. Logs en /tmp/*.log del robot.
#
#   ./lanzar_robot.sh            todo
#   ./lanzar_robot.sh sin_nav    sin navegación (solo para probar la cámara y el detector)
pkill -f "kobuki|urg_node|static_transform|navigation-mod|nav2|amcl|mjpeg_cam"
sleep 2
nohup ros2 launch kobuki kobuki.launch.py > /tmp/base.log 2>&1 &
# Webcam USB Logitech -> /image_raw/compressed (JPEG, va fluido por la wifi)
nohup bash -c 'cd ~/ros2_ws && source install/setup.bash && ros2 run mjpeg_cam mjpeg_cam_node' \
    > /tmp/webcam.log 2>&1 &
sleep 6
nohup ros2 launch urg_node2 urg_node2.launch.py scan_topic_name:=scan_filtered > /tmp/laser.log 2>&1 &
# TF base_link -> laser: sin esto Nav2 no sabe dónde está el láser y todo aborta
nohup ros2 run tf2_ros static_transform_publisher 0 0 0 1 0 0 0 base_link laser > /tmp/tf.log 2>&1 &
sleep 6
grep -h "Cámara\|Camara\|rror" /tmp/webcam.log | head -3
if [ "$1" = "sin_nav" ]; then
    echo "Sin navegación. Ctrl+C no para nada: lo de arriba sigue en segundo plano."
    tail -f /tmp/webcam.log /tmp/laser.log
else
    ros2 launch kobuki-mod navigation-mod.launch.py \
        map:=$HOME/mapa_pasillos_limpio.yaml params_file:=$HOME/nav_params_fino.yaml rviz:=false
fi
