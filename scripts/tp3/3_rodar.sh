#!/usr/bin/env bash
# TP3 - sobe TUDO com um unico comando (Gazebo + RSP + RViz + SLAM + percepcao)
# Exemplos:  bash 3_rodar.sh                 (voce dirige com o teclado)
#            bash 3_rodar.sh explorar:=true  (robo anda sozinho)
source /opt/ros/humble/setup.bash
source ~/firefighter_ws/install/setup.bash
cd ~   # os modelos yolov8n*.pt ficam aqui
ros2 launch firefighter_bringup bringup.launch.py "$@"
