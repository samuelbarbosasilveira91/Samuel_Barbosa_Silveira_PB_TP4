#!/bin/bash
# TP4 - percepcao veicular e CNN no MetaDrive (venv separado: TF + MetaDrive)
PY=~/venv_tp4/bin/python
L=/media/sf_TP3/TP4/logs
cd "$(cd "$(dirname "$0")/../.." && pwd)/metadrive"
mkdir -p /media/sf_TP3/TP4/resultados/metadrive
ETAPA=${1:-tudo}
if [ "$ETAPA" = "faixas" ] || [ "$ETAPA" = "tudo" ]; then
  echo "===== (4) faixas: HSV + Canny + Hough | formas: HoughCircles + Harris ====="
  $PY -u faixas_formas.py 2>&1 | grep --line-buffered -v "^\[38\|Warning\|warn(" | tee $L/faixas_formas.log
fi
if [ "$ETAPA" = "coleta" ] || [ "$ETAPA" = "tudo" ]; then
  echo "===== (5a) coleta de 500 frames rotulados ====="
  $PY -u coletar_dataset.py 2>&1 | grep --line-buffered -v "^\[38\|Warning\|warn(" | tee $L/coleta.log
fi
if [ "$ETAPA" = "cnn" ] || [ "$ETAPA" = "tudo" ]; then
  echo "===== (5b) treino da CNN com e sem augmentation ====="
  $PY -u treinar_cnn.py 2>&1 | tee $L/treino_cnn.log
fi
if [ "$ETAPA" = "gen" ] || [ "$ETAPA" = "tudo" ]; then
  echo "===== (5c) generalizacao: cenarios novos e teste perturbado ====="
  $PY -u avaliar_generalizacao.py 2>&1 | grep --line-buffered -v "^\[38\|Warning\|warn(" | tee $L/generalizacao.log
fi
