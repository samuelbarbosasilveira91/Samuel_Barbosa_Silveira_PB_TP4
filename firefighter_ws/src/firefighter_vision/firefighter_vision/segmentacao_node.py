"""
segmentacao_node.py - Segmentacao semantica por instancia com YOLOv8-seg (TP3)

  - Fonte: camera do Gazebo (/camera/image_raw) OU um video/imagem do ambiente
    (parametro 'fonte' = "topico" ou caminho do arquivo).
  - Aplica o YOLOv8-seg (segmentacao por instancia).
  - Pinta cada mascara com a cor da sua classe, com transparencia 0,5
    (parametro 'alpha_mascara'), sobreposta ao frame original.
  - Como o modelo pre-treinado (COCO) nao tem a classe "fogo", os focos de
    incendio tambem sao segmentados por cor (HSV) e pintados como classe "fogo".
  - Publica a imagem segmentada em /vision/segmented (visivel no RViz2).
"""
import colorsys
import os

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image

COR_FOGO = (0, 90, 255)  # BGR laranja


def cor_da_classe(cls_id):
    """Cor fixa e bem distinta para cada id de classe (BGR)."""
    h = (cls_id * 0.137) % 1.0
    r, g, b = colorsys.hsv_to_rgb(h, 0.85, 1.0)
    return (int(b * 255), int(g * 255), int(r * 255))


class SegmentacaoSemantica(Node):

    def __init__(self):
        super().__init__('segmentacao_semantica')

        self.declare_parameter('fonte', 'topico')
        self.declare_parameter('topico_imagem', '/camera/image_raw')
        self.declare_parameter('topico_saida', '/vision/segmented')
        self.declare_parameter('modelo_seg', 'yolov8n-seg.pt')
        self.declare_parameter('confianca_limiar', 0.35)
        self.declare_parameter('alpha_mascara', 0.5)
        self.declare_parameter('frequencia_publicacao', 5.0)
        self.declare_parameter('segmentar_fogo_hsv', True)

        self.bridge = CvBridge()
        self.ultimo_frame = None
        self.ultimo_header = None
        self.video = None

        try:
            from ultralytics import YOLO
            self.modelo = YOLO(self.get_parameter('modelo_seg').value)
            self.get_logger().info(f"Modelo carregado: {self.get_parameter('modelo_seg').value}")
        except Exception as e:  # noqa: BLE001
            self.modelo = None
            self.get_logger().error(f'Falha ao carregar YOLO-seg: {e}')

        fonte = self.get_parameter('fonte').value
        if fonte == 'topico':
            topico = self.get_parameter('topico_imagem').value
            self.create_subscription(Image, topico, self._cb_imagem, 10)
            self.get_logger().info(f'Fonte: topico {topico}')
        else:
            caminho = os.path.expanduser(fonte)
            self.video = cv2.VideoCapture(caminho)
            if not self.video.isOpened():
                self.get_logger().error(f'Nao consegui abrir o arquivo: {caminho}')
            else:
                self.get_logger().info(f'Fonte: arquivo {caminho}')

        saida = self.get_parameter('topico_saida').value
        self.pub = self.create_publisher(Image, saida, 10)
        freq = float(self.get_parameter('frequencia_publicacao').value)
        self.create_timer(1.0 / freq, self._processar)
        self.get_logger().info(f'Publicando imagem segmentada em {saida}')

    def _cb_imagem(self, msg):
        self.ultimo_frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        self.ultimo_header = msg.header

    def _ler_frame(self):
        if self.video is None:
            return self.ultimo_frame
        ok, frame = self.video.read()
        if not ok:  # fim do video: volta para o inicio
            self.video.set(cv2.CAP_PROP_POS_FRAMES, 0)
            ok, frame = self.video.read()
        return frame if ok else None

    def _processar(self):
        frame = self._ler_frame()
        if frame is None:
            return
        frame = frame.copy()
        alpha = float(self.get_parameter('alpha_mascara').value)
        conf = float(self.get_parameter('confianca_limiar').value)

        camada = frame.copy()       # recebe as mascaras coloridas
        rotulos = []                # (texto, cor, x, y)
        classes_vistas = {}

        # 1) YOLOv8-seg: uma mascara por instancia
        if self.modelo is not None:
            r = self.modelo.predict(frame, conf=conf, verbose=False)[0]
            if r.masks is not None:
                for poligono, box in zip(r.masks.xy, r.boxes):
                    if len(poligono) < 3:
                        continue
                    cls_id = int(box.cls[0])
                    nome = r.names[cls_id]
                    cor = cor_da_classe(cls_id)
                    cv2.fillPoly(camada, [poligono.astype(np.int32)], cor)
                    x1, y1, _, _ = map(int, box.xyxy[0].tolist())
                    rotulos.append((f'{nome} {float(box.conf[0]):.2f}', cor, x1, y1))
                    classes_vistas[nome] = cor

        # 2) Fogo por cor (classe extra do dominio do projeto)
        if self.get_parameter('segmentar_fogo_hsv').value:
            hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
            m = cv2.inRange(hsv, np.array([5, 120, 150]), np.array([35, 255, 255]))
            m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
            contornos, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            for c in contornos:
                if cv2.contourArea(c) < 300:
                    continue
                cv2.drawContours(camada, [c], -1, COR_FOGO, thickness=cv2.FILLED)
                x, y, _, _ = cv2.boundingRect(c)
                rotulos.append(('fogo', COR_FOGO, x, y))
                classes_vistas['fogo'] = COR_FOGO

        # 3) Mistura com transparencia: saida = frame*(1-alpha) + mascaras*alpha
        saida = cv2.addWeighted(camada, alpha, frame, 1.0 - alpha, 0)

        for texto, cor, x, y in rotulos:
            cv2.putText(saida, texto, (x, max(15, y - 6)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 3)
            cv2.putText(saida, texto, (x, max(15, y - 6)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, cor, 1)

        # Legenda das classes
        for i, (nome, cor) in enumerate(sorted(classes_vistas.items())):
            y = 20 + 20 * i
            cv2.rectangle(saida, (10, y - 12), (24, y + 2), cor, -1)
            cv2.putText(saida, nome, (30, y), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
        cv2.putText(saida, f'YOLOv8-seg | alpha={alpha:.1f} | instancias: {len(rotulos)}',
                    (10, saida.shape[0] - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)

        msg = self.bridge.cv2_to_imgmsg(saida, encoding='bgr8')
        if self.ultimo_header is not None and self.video is None:
            msg.header = self.ultimo_header
        else:
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = 'camera_link_optical'
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = SegmentacaoSemantica()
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
