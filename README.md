# TP4 – Robô Bombeiro

Projeto de Bloco – Samuel Barbosa Silveira

Continuação do robô bombeiro simulado (TP1–TP3) com:

1. **Navegação autônoma com Nav2:** AMCL, costmaps local e global, planejador NavFn e controlador DWB. Uma rota de inspeção dos focos de incêndio com goals sequenciais e desvio reativo de obstáculos.
2. **Behavior tree (py_trees) + ROS 2 Bags:** interrompe a navegação quando o LiDAR mede menos de 0,5 m à frente, espera 2 s e retoma o goal. A sessão é gravada com `ros2 bag record`, reproduzida e analisada offline (gráfico de trajetória).
3. **Percepção veicular no MetaDrive:**
   - faixas com HSV + máscara, Canny e Hough, com sobreposição no quadro;
   - formas de sinalização com Hough Circle e Harris Corner.
4. **CNN (TensorFlow/Keras):** classifica o estado da via (via livre / obstáculo / cruzamento) em 500 quadros do MetaDrive, com e sem data augmentation.

O relatório completo, com prints e gráficos, está em [`docs/TP4_Robo_Bombeiro.docx`](docs/TP4_Robo_Bombeiro.docx) e as evidências em [`docs/evidencias`](docs/evidencias).

## Ambiente

| Item | Versão |
|---|---|
| VM | VirtualBox – Ubuntu 22.04 |
| ROS 2 | Humble |
| Simulador | Gazebo Harmonic (`ros_gz`) |
| Linguagem | Python 3.10 |
| MetaDrive / TensorFlow | 0.4.3 / 2.15.1 (venv `~/venv_tp4`) |

## Estrutura

```
firefighter_ws/src/
  firefighter_bringup/    mundo do prédio, URDF do robô, launch principal (TP3, atualizado)
  firefighter_nav/        TP4: Nav2 (params, mapa, launch), patrulha + behavior tree, análise do bag
  firefighter_control/    action server de combate ao incêndio, bomba, explorador (TP3)
  firefighter_vision/     YOLO e segmentação (TP3)
  firefighter_interfaces/ mensagens, serviços e ações (TP3)
  vision_pkg/             câmera e assinante de visão (TP2/TP3)
metadrive/
  comum.py                ambiente MetaDrive, câmera BEV e verdade de campo
  faixas_formas.py        HSV -> Canny -> Hough (faixas) + Hough Circle / Harris (formas)
  coletar_dataset.py      500 quadros rotulados em 3 classes
  treinar_cnn.py          CNN com e sem augmentation (curvas, matrizes de confusão)
  avaliar_generalizacao.py  teste perturbado e cenários novos
scripts/tp3/              instalação e execução do TP3
scripts/tp4/              instalação, compilação, patrulha, validação do bag, MetaDrive
docs/                     relatório (.docx) e evidências
```

## Como rodar

```bash
# 1) dependências do TP4 (Nav2, py_trees, rosbag2, venv com MetaDrive + TensorFlow)
bash scripts/tp4/0_instalar_tp4.sh
# 2) compilar o workspace
bash scripts/tp4/1_compilar_tp4.sh
source ~/firefighter_ws/install/setup.bash
# 3) Gazebo + Nav2 + RViz, ros2 bag record e a patrulha com behavior tree
bash scripts/tp4/2_rodar_nav.sh
# 4) validação offline: ros2 bag info, ros2 bag play e gráficos
bash scripts/tp4/3_validar_bag.sh
# 5) MetaDrive: faixas/formas, coleta, CNN e generalização
bash scripts/tp4/4_rodar_metadrive.sh            # ou: faixas | coleta | cnn | gen
```

Os scripts gravam logs e resultados na pasta compartilhada da VM (`/media/sf_TP3/TP4/logs` e `/media/sf_TP3/TP4/resultados`). O bag fica em `~/tp4_bags/patrulha`.

## Resultados principais

- **Patrulha:** 5/5 waypoints, 48,4 m em 377,8 s de simulação, com desvio do entulho não mapeado.
- **Behavior tree:** 3 interrupções com o obstáculo a 0,35–0,47 m; em todas o robô ficou parado 2,00 s com v = 0,000 m/s e depois retomou o mesmo goal. Validado offline a partir do bag.
- **Faixas:** linhas esquerda e direita da faixa do ego detectadas em 100% dos 415 quadros.
- **Formas:** círculo, triângulo e octógono classificados corretamente em 12/12 detecções.
- **CNN:** 100% no teste original com e sem augmentation. No teste perturbado (rotação, zoom e deslocamento), 86,7% sem e 98,7% com augmentation.

## Observações

- O mapa do Nav2 (`firefighter_nav/maps/predio.pgm`) foi gerado a partir da geometria do mundo do Gazebo. O mapa do SLAM do TP3 cobria só uma sala.
- O robô é skid-steer e a odometria de rodas escorrega nas rotações. Por isso o `/odom` e o TF `odom → base_footprint` vêm do plugin `OdometryPublisher` do Gazebo; a odometria das rodas continua em `/odom_rodas`.
- A VM não tem GPU e a câmera RGB 3D do MetaDrive levava de 10 a 90 s por quadro. A percepção usa a câmera sintética BEV (vista de cima) do MetaDrive. As placas de trânsito são sintéticas, desenhadas na margem da via, porque o MetaDrive não tem placas.
