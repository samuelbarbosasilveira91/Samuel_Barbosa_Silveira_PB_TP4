"""
yolo_tracker_node.py - Rastreamento com YOLO + filtro de media movel (TP2, versao ROS 2)

No do TP2 reescrito como no ROS 2 real (rclpy):
  - assina a camera (/camera/image_raw, vinda do Gazebo);
  - detecta objetos com YOLOv8 e focos de fogo por cor (HSV);
  - rastreia o alvo principal e suaviza a trajetoria (media movel);
  - desenha bounding box + trilha e publica /vision/tracking (Image);
  - publica cada deteccao em /vision/deteccoes (firefighter_interfaces/DeteccaoObj).

Parametros (params.yaml), alteraveis em tempo de execucao com ros2 param set:
  topico_imagem, modelo_yolo, confianca_limiar, frequencia_publicacao,
  janela_suavizacao_trajetoria, tamanho_trilha, classe_alvo
"""
from collections import deque

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from firefighter_interfaces.msg import DeteccaoObj
from rclpy.node import Node
from sensor_msgs.msg import Image


class YoloTracker(Node):

    def __init__(self):
        super().__init__('yolo_tracker')

        self.declare_parameter('topico_imagem', '/camera/image_raw')
        self.declare_parameter('modelo_yolo', 'yolov8n.pt')
        self.declare_parameter('confianca_limiar', 0.40)
        self.declare_parameter('frequencia_publicacao', 5.0)
        self.declare_parameter('janela_suavizacao_trajetoria', 7)
        self.declare_parameter('tamanho_trilha', 40)
        self.declare_parameter('classe_alvo', 'fogo')

        self.bridge = CvBridge()
        self.ultimo_frame = None
        self.ultimo_header = None
        self.modelo = None
        self.nome_modelo = None
        self._carregar_modelo(self.get_parameter('modelo_yolo').value)

        n = self.get_parameter('tamanho_trilha').value
        self.historico_bruto = deque(maxlen=n)
        self.historico_suave = deque(maxlen=n)

        topico = self.get_parameter('topico_imagem').value
        self.sub = self.create_subscription(Image, topico, self._cb_imagem, 10)
        self.pub_img = self.create_publisher(Image, '/vision/tracking', 10)
        self.pub_det = self.create_publisher(DeteccaoObj, '/vision/deteccoes', 10)

        freq = float(self.get_parameter('frequencia_publicacao').value)
        self.timer = self.create_timer(1.0 / freq, self._processar)
        self.add_on_set_parameters_callback(self._cb_parametros)

        self.get_logger().info(
            f'YOLO tracker pronto | imagem: {topico} | saida: /vision/tracking, /vision/deteccoes')

    # ------------------------------------------------------------------
    def _carregar_modelo(self, nome):
        try:
            from ultralytics import YOLO
            self.modelo = YOLO(nome)
            self.nome_modelo = nome
            self.get_logger().info(f'Modelo YOLO carregado: {nome}')
        except Exception as e:  # noqa: BLE001
            self.modelo = None
            self.get_logger().warn(
                f'Nao foi possivel carregar o YOLO ({e}). Seguindo so com deteccao de fogo por cor.')

    def _cb_parametros(self, params):
        from rcl_interfaces.msg import SetParametersResult
        for p in params:
            if p.name == 'modelo_yolo' and p.value != self.nome_modelo:
                self._carregar_modelo(p.value)
            if p.name == 'frequencia_publicacao' and p.value > 0:
                self.timer.cancel()
                self.timer = self.create_timer(1.0 / float(p.value), self._processar)
            self.get_logger().info(f'[PARAMETRO DINAMICO] {p.name} = {p.value}')
        return SetParametersResult(successful=True)

    def _cb_imagem(self, msg):
        self.ultimo_frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        self.ultimo_header = msg.header

    # ------------------------------------------------------------------
    def _detectar_fogo_hsv(self, frame):
        """Focos de fogo por cor (o YOLO pre-treinado nao tem a classe 'fogo')."""
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, np.array([5, 120, 150]), np.array([35, 255, 255]))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
        contornos, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        dets = []
        area_total = frame.shape[0] * frame.shape[1]
        for c in contornos:
            area = cv2.contourArea(c)
            if area < 300:
                continue
            x, y, w, h = cv2.boundingRect(c)
            conf = float(min(0.99, 0.5 + 20.0 * area / area_total))
            dets.append(('fogo', conf, x, y, w, h))
        return dets

    def _detectar_yolo(self, frame, conf_min):
        if self.modelo is None:
            return []
        res = self.modelo.predict(frame, conf=conf_min, verbose=False)[0]
        dets = []
        for box in res.boxes:
            x1, y1, x2, y2 = box.xyxy[0].tolist()
            classe = res.names[int(box.cls[0])]
            dets.append((classe, float(box.conf[0]), int(x1), int(y1),
                         int(x2 - x1), int(y2 - y1)))
        return dets

    def _suavizar(self, ponto):
        janela = int(self.get_parameter('janela_suavizacao_trajetoria').value)
        self.historico_bruto.append(ponto)
        pts = list(self.historico_bruto)[-janela:]
        suave = (int(np.mean([p[0] for p in pts])), int(np.mean([p[1] for p in pts])))
        self.historico_suave.append(suave)
        return suave

    def _processar(self):
        if self.ultimo_frame is None:
            return
        frame = self.ultimo_frame.copy()
        conf_min = float(self.get_parameter('confianca_limiar').value)
        alvo = self.get_parameter('classe_alvo').value

        dets = self._detectar_yolo(frame, conf_min) + self._detectar_fogo_hsv(frame)

        # Publica todas as deteccoes e desenha as caixas
        for classe, conf, x, y, w, h in dets:
            msg = DeteccaoObj()
            msg.header = self.ultimo_header
            msg.classe = classe
            msg.confianca = conf
            msg.x, msg.y, msg.w, msg.h = int(x), int(y), int(w), int(h)
            msg.chama_detectada = (classe == 'fogo')
            self.pub_det.publish(msg)
            cor = (0, 140, 255) if classe == 'fogo' else (255, 200, 0)
            cv2.rectangle(frame, (x, y), (x + w, y + h), cor, 2)
            cv2.putText(frame, f'{classe} {conf:.2f}', (x, max(15, y - 6)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, cor, 2)

        # Alvo principal: classe_alvo com maior confianca, senao a maior confianca geral
        candidatos = [d for d in dets if d[0] == alvo] or dets
        if candidatos:
            classe, conf, x, y, w, h = max(candidatos, key=lambda d: d[1])
            bruto = (x + w // 2, y + h // 2)
            suave = self._suavizar(bruto)
            cv2.circle(frame, bruto, 5, (0, 0, 255), -1)    # posicao bruta (vermelho)
            cv2.circle(frame, suave, 7, (0, 255, 0), -1)    # posicao filtrada (verde)

        # Trilha suavizada
        pts = list(self.historico_suave)
        for i in range(1, len(pts)):
            esp = max(1, int(np.sqrt(len(pts) / float(len(pts) - i + 1)) * 2))
            cv2.line(frame, pts[i - 1], pts[i], (0, 255, 0), esp)

        cv2.putText(frame, f'ROBO BOMBEIRO - YOLO + FILTRO MEDIA MOVEL | deteccoes: {len(dets)}',
                    (10, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 2)

        out = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        out.header = self.ultimo_header
        self.pub_img.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = YoloTracker()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
