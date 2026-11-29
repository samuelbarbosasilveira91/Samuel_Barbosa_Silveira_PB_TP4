#!/bin/bash
# TP4 - copia os pacotes do repositorio para ~/firefighter_ws e compila
set -e
REPO="$(cd "$(dirname "$0")/../.." && pwd)"
WS=~/firefighter_ws
source /opt/ros/humble/setup.bash
mkdir -p $WS/src ~/tp4_bags /media/sf_TP3/TP4/resultados/metadrive /media/sf_TP3/TP4/logs
cp -r "$REPO"/firefighter_ws/src/* $WS/src/
cd $WS
colcon build --symlink-install --packages-select firefighter_interfaces firefighter_bringup firefighter_nav 2>&1 | tee /media/sf_TP3/TP4/logs/compilar.log
echo ">>> TP4 compilado. Agora: source ~/firefighter_ws/install/setup.bash"
