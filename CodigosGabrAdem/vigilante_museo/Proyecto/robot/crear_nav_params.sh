#!/bin/bash
# EJECUTAR EN EL ROBOT (lanzar.sh lo ejecuta solo la primera vez). Crea
# ~/nav_params_fino.yaml a partir de los parámetros por defecto del kobuki, sin tocar el original.
F=/home/turtlebot/ros2_ws/install/kobuki/share/kobuki/config/kobuki_nav_params.yaml
sed -e 's/robot_radius: 0.275/robot_radius: 0.18/' \
    -e 's/inflation_radius: 0.55/inflation_radius: 0.25/' \
    -e 's/cost_scaling_factor: 3.0/cost_scaling_factor: 5.0/' \
    -e 's/default_server_timeout: 20$/default_server_timeout: 2000/' \
    -e 's/controller_frequency: 30.0/controller_frequency: 15.0/' \
    -e 's/expected_planner_frequency: 20.0/expected_planner_frequency: 1.0/' \
    -e 's/yaw_goal_tolerance: [0-9.]*/yaw_goal_tolerance: 0.5/' \
    -e 's/xy_goal_tolerance: [0-9.]*/xy_goal_tolerance: 0.3/' \
    "$F" > ~/nav_params_fino.yaml
grep -nE "robot_radius|inflation_radius|cost_scaling|default_server_timeout|controller_frequency|expected_planner|goal_tolerance" ~/nav_params_fino.yaml
