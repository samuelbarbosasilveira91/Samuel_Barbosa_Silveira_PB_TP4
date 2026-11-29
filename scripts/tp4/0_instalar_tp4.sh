#!/usr/bin/env bash
# TP4 - dependencias: Nav2, py_trees (behavior tree), rosbag2, venv com MetaDrive + TensorFlow
set -x
LOG=/media/sf_TP3/TP4/logs/instalar.log
{
sudo apt update
sudo apt install -y ros-humble-navigation2 ros-humble-nav2-bringup \
  ros-humble-py-trees ros-humble-py-trees-ros ros-humble-rosbag2 \
  ros-humble-rosbag2-storage-default-plugins python3-matplotlib python3.10-venv graphviz
# Ambiente separado para MetaDrive + TensorFlow (nao mexe no Python do ROS)
python3 -m venv ~/venv_tp4
~/venv_tp4/bin/pip install --upgrade pip wheel
~/venv_tp4/bin/pip install "numpy<2" "tensorflow-cpu==2.15.1" metadrive-simulator \
  opencv-python matplotlib scikit-learn pillow
~/venv_tp4/bin/python -m metadrive.pull_asset
echo "===== VERIFICACAO TP4 ====="
source /opt/ros/humble/setup.bash
ros2 pkg list | grep -E "^(nav2_bringup|nav2_amcl|nav2_bt_navigator|py_trees_ros)$"
~/venv_tp4/bin/python -c "import metadrive, tensorflow as tf, cv2, numpy; print('metadrive ok | tf', tf.__version__, '| cv2', cv2.__version__, '| numpy', numpy.__version__)"
echo "===== FIM ====="
} 2>&1 | tee $LOG
