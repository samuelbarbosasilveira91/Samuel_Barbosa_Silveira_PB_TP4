#!/usr/bin/env bash
# =====================================================================
#  TP3 - Comandos para gerar as evidencias (rode com o bringup ja aberto)
#  Gera tudo em ~/evidencias_tp3
# =====================================================================
source /opt/ros/humble/setup.bash
source ~/firefighter_ws/install/setup.bash
mkdir -p ~/evidencias_tp3 && cd ~/evidencias_tp3

echo "==> Nos ativos";        ros2 node list | tee nos.txt
echo "==> Topicos";           ros2 topic list -t | tee topicos.txt
echo "==> Frequencia /scan";  timeout 5 ros2 topic hz /scan | tail -3
echo "==> Frequencia /map";   timeout 8 ros2 topic hz /map | tail -3
echo "==> /vision/segmented"; timeout 5 ros2 topic hz /vision/segmented | tail -3
echo "==> Parametros do segmentador"; ros2 param dump /segmentacao_semantica | tee params_segmentacao.yaml

echo "==> TF tree (gera frames_*.pdf nesta pasta)"
ros2 run tf2_tools view_frames
echo "==> TF map -> base_footprint"
timeout 4 ros2 run tf2_ros tf2_echo map base_footprint | head -12

echo "==> Servico do TP1"; ros2 service call /vision/status std_srvs/srv/Trigger
echo ""
echo "==> Salvando o mapa construido pelo SLAM"
ros2 run nav2_map_server map_saver_cli -f ~/evidencias_tp3/mapa_predio --ros-args -p use_sim_time:=true
echo ""
echo "Evidencias em ~/evidencias_tp3 (frames_*.pdf = arvore de TF, mapa_predio.pgm/.yaml = mapa)"
