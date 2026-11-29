#!/usr/bin/env bash
# =====================================================================
#  TP3 - Robo Bombeiro | Instalacao do ambiente na VM (Ubuntu 22.04)
#  Instala: ROS 2 Humble + Gazebo Harmonic + ros_gz + SLAM Toolbox +
#           ferramentas de TF + OpenCV + YOLO (ultralytics, CPU)
#  Uso:  bash 1_instalar_ambiente.sh      (pede a senha do sudo)
#  Tempo: 20 a 40 min, dependendo da internet.
# =====================================================================
set -e
echo "==> [1/8] Conferindo o sistema"
. /etc/os-release
if [ "$VERSION_CODENAME" != "jammy" ]; then
  echo "ERRO: este script e para Ubuntu 22.04 (jammy). Encontrado: $PRETTY_NAME"; exit 1
fi

echo "==> [2/8] Locale UTF-8 e atualizacoes do sistema"
sudo apt update
sudo apt install -y locales software-properties-common curl gnupg lsb-release wget git
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8
sudo add-apt-repository -y universe
sudo apt update && sudo apt upgrade -y

echo "==> [3/8] Repositorio do ROS 2 (ros2-apt-source)"
ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F "tag_name" | awk -F\" '{print $4}')
curl -L -o /tmp/ros2-apt-source.deb \
  "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo ${UBUNTU_CODENAME:-${VERSION_CODENAME}})_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb

echo "==> [4/8] Repositorio do Gazebo (packages.osrfoundation.org)"
sudo curl -sSL https://packages.osrfoundation.org/gazebo.gpg \
  --output /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] https://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" \
  | sudo tee /etc/apt/sources.list.d/gazebo-stable.list > /dev/null
sudo apt update

echo "==> [5/8] ROS 2 Humble Desktop + ferramentas"
sudo apt install -y ros-humble-desktop ros-dev-tools \
  python3-colcon-common-extensions python3-rosdep python3-pip \
  ros-humble-slam-toolbox ros-humble-tf2-tools ros-humble-tf2-ros \
  ros-humble-teleop-twist-keyboard ros-humble-robot-state-publisher \
  ros-humble-joint-state-publisher ros-humble-xacro \
  ros-humble-cv-bridge ros-humble-vision-opencv ros-humble-nav2-map-server ros-humble-rqt-graph ros-humble-rqt-image-view \
  python3-opencv opencv-data graphviz

echo "==> [6/8] Gazebo Harmonic + ponte ROS<->Gazebo (ros-humble-ros-gzharmonic)"
# Remove a ponte do Fortress, se existir (conflita com a do Harmonic)
sudo apt remove -y 'ros-humble-ros-gz*' 'ros-humble-ros-ign*' 2>/dev/null || true
sudo apt install -y gz-harmonic ros-humble-ros-gzharmonic

echo "==> [7/8] YOLO (ultralytics) para CPU"
python3 -m pip install --upgrade pip
python3 -m pip install torch torchvision --index-url https://download.pytorch.org/whl/cpu
# numpy < 2 e obrigatorio: o cv_bridge do Humble foi compilado com numpy 1.x
# opencv-python >= 4.12 exige numpy 2, por isso fixamos a 4.11
python3 -m pip install ultralytics "numpy<2" "opencv-python<4.12"
# setuptools novo (puxado pelo ultralytics) quebra o colcon do Humble
python3 -m pip install "setuptools==58.2.0"
mkdir -p ~/modelos_yolo && cd ~/modelos_yolo
python3 -c "from ultralytics import YOLO; YOLO('yolov8n.pt'); YOLO('yolov8n-seg.pt'); print('Modelos YOLO baixados')"
cd ~

echo "==> [8/8] rosdep e ~/.bashrc"
sudo rosdep init 2>/dev/null || true
rosdep update
grep -q "/opt/ros/humble/setup.bash" ~/.bashrc || echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
grep -q "firefighter_ws/install/setup.bash" ~/.bashrc || \
  echo '[ -f ~/firefighter_ws/install/setup.bash ] && source ~/firefighter_ws/install/setup.bash' >> ~/.bashrc

echo ""
echo "===================== VERIFICACAO ====================="
source /opt/ros/humble/setup.bash
echo -n "ROS 2: ";      printenv ROS_DISTRO
echo -n "Gazebo: ";     gz sim --version | head -1
echo -n "OpenCV: ";     python3 -c "import cv2; print(cv2.__version__)"
echo -n "numpy: ";      python3 -c "import numpy; print(numpy.__version__)"
echo -n "ultralytics: ";python3 -c "import ultralytics; print(ultralytics.__version__)"
echo -n "cv_bridge: ";  python3 -c "from cv_bridge import CvBridge; CvBridge(); print('ok')"
ros2 pkg list | grep -E "^(ros_gz_sim|ros_gz_bridge|slam_toolbox)$"
echo "========================================================"
echo "Pronto! Feche e abra o terminal e rode: bash 2_compilar.sh"
