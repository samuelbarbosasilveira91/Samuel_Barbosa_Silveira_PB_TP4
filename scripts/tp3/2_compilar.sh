#!/usr/bin/env bash
# =====================================================================
#  TP3 - Copia o workspace para ~/firefighter_ws e compila com colcon
#  Pode ser rodado de qualquer pasta (usa a raiz do repositorio).
# =====================================================================
set -e
ORIGEM="$(cd "$(dirname "$0")/../.." && pwd)/firefighter_ws"
if [ ! -d "$ORIGEM/src" ]; then echo "ERRO: nao achei $ORIGEM/src"; exit 1; fi
source /opt/ros/humble/setup.bash

echo "==> Copiando $ORIGEM -> ~/firefighter_ws"
mkdir -p ~/firefighter_ws
cp -r "$ORIGEM/src" ~/firefighter_ws/

# Modelos YOLO ficam na pasta de onde os nos sao executados
cp -n ~/modelos_yolo/*.pt ~/ 2>/dev/null || true

cd ~/firefighter_ws
rm -rf build install log
colcon build --symlink-install
source install/setup.bash

echo ""
echo "==> Interfaces customizadas:"
ros2 interface list | grep firefighter_interfaces
echo "==> Executaveis:"
ros2 pkg executables | grep -E "firefighter|vision_pkg"
echo ""
echo "Pronto! Para rodar tudo:  bash 3_rodar.sh"
