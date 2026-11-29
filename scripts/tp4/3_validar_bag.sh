#!/bin/bash
# TP4 - validacao OFFLINE do bag: info, replay (ros2 bag play) ecoando as decisoes da BT, e graficos
source /opt/ros/humble/setup.bash
source ~/firefighter_ws/install/setup.bash
L=/media/sf_TP3/TP4/logs
ros2 daemon stop > /dev/null 2>&1; ros2 daemon start > /dev/null 2>&1
echo "===== ros2 bag info ====="
ros2 bag info ~/tp4_bags/patrulha | tee $L/bag_info.txt
echo
echo "===== ros2 bag play (replay x20) + eco de /patrulha/estado ====="
ros2 topic echo --no-daemon /patrulha/estado std_msgs/msg/String --field data > $L/bag_replay_estado.txt 2>&1 &
EPID=$!
sleep 3
ros2 bag play ~/tp4_bags/patrulha --rate 20.0 --topics /patrulha/estado /patrulha/distancia_frontal /amcl_pose /odom 2>&1 | tail -3
sleep 2; kill -INT $EPID 2>/dev/null
grep -v '^---' $L/bag_replay_estado.txt | sed '/^$/d' | tee $L/bag_replay_estado_limpo.txt
echo
echo "===== analise offline do bag (rosbag2_py) ====="
ros2 run firefighter_nav analisar_bag ~/tp4_bags/patrulha 2>&1 | tee $L/analise_bag.log
