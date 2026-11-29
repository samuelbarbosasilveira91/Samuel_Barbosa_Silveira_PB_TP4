#!/bin/bash
# TP4 - sessao completa: Gazebo + Nav2 + RViz -> ros2 bag record -> patrulha com behavior tree
source /opt/ros/humble/setup.bash
source ~/firefighter_ws/install/setup.bash
L=/media/sf_TP3/TP4/logs
GZ_GUI=${GZ_GUI:-false}
rm -rf ~/tp4_bags/patrulha
mkdir -p ~/tp4_bags $L

echo ">>> [1/4] Subindo Gazebo + Nav2 + RViz (log em $L/nav_launch.log)"
ros2 launch firefighter_nav tp4_nav.launch.py gz_gui:=$GZ_GUI > $L/nav_launch.log 2>&1 &
LPID=$!
sleep 45

echo ">>> [2/4] Gravando a sessao com ros2 bag record"
ros2 bag record -o ~/tp4_bags/patrulha /amcl_pose /odom /scan /cmd_vel /plan /tf /tf_static \
    /patrulha/estado /patrulha/distancia_frontal /local_costmap/costmap > $L/bag_record.log 2>&1 &
BPID=$!
sleep 5

echo ">>> [3/4] Patrulha de inspecao com behavior tree"
ros2 run firefighter_nav patrulha_bt --ros-args -p use_sim_time:=true 2>&1 | tee $L/patrulha.log

echo ">>> [4/4] Encerrando gravacao"
kill -INT $BPID; sleep 5
ros2 bag info ~/tp4_bags/patrulha | tee $L/bag_info.txt
echo ">>> Sessao terminada. (Gazebo/Nav2 continuam abertos para os prints; feche com: pkill -f ros2; pkill -f gz)"
