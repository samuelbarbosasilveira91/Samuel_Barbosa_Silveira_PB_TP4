"""
vision_subscriber.py (TP1) - conversao HSV + segmentacao por cor, deteccao de faces,
extracao de features (ORB) e servico /vision/status.

No TP3 assina a camera do Gazebo e a faixa HSV (params.yaml) foi ajustada
para a cor do fogo. Publica a imagem anotada em /vision/hsv_debug.
"""
import os

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_srvs.srv import Trigger


def caminho_haarcascade():
    nome = 'haarcascade_frontalface_default.xml'
    candidatos = ['/usr/share/opencv4/haarcascades/' + nome]
    if hasattr(cv2, 'data'):
        candidatos.insert(0, os.path.join(cv2.data.haarcascades, nome))
    for c in candidatos:
        if os.path.exists(c):
            return c
    return candidatos[-1]


class VisionSubscriber(Node):

    def __init__(self):
        super().__init__('vision_subscriber')
        self.declare_parameter('topico_imagem', '/camera/image_raw')
        self.declare_parameter('hsv_min', [5, 120, 150])
        self.declare_parameter('hsv_max', [35, 255, 255])
        self.declare_parameter('area_minima', 300)
        self.declare_parameter('publicar_debug', True)

        self.bridge = CvBridge()
        self.object_count = 0
        self.face_count = 0
        self.feature_count = 0
        self.face_cascade = cv2.CascadeClassifier(caminho_haarcascade())
        self.orb = cv2.ORB_create(nfeatures=500)

        topico = self.get_parameter('topico_imagem').value
        self.subscription = self.create_subscription(Image, topico, self.image_callback, 10)
        self.pub_debug = self.create_publisher(Image, '/vision/hsv_debug', 10)
        self.status_service = self.create_service(Trigger, '/vision/status', self.status_callback)
        self.get_logger().info(f'Subscriber de visao iniciado em {topico}.')

    def status_callback(self, request, response):
        response.success = True
        response.message = (f'Objetos segmentados (cor): {self.object_count} | '
                            f'Faces: {self.face_count} | Features: {self.feature_count}')
        return response

    def image_callback(self, msg):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            original = frame.copy()

            hsv = cv2.cvtColor(original, cv2.COLOR_BGR2HSV)
            lower = np.array(self.get_parameter('hsv_min').value, dtype=np.uint8)
            upper = np.array(self.get_parameter('hsv_max').value, dtype=np.uint8)
            mask = cv2.inRange(hsv, lower, upper)
            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

            area_min = int(self.get_parameter('area_minima').value)
            objects = 0
            for contour in contours:
                if cv2.contourArea(contour) > area_min:
                    objects += 1
                    x, y, w, h = cv2.boundingRect(contour)
                    cv2.rectangle(frame, (x, y), (x + w, y + h), (0, 140, 255), 2)
            self.object_count = objects

            gray = cv2.cvtColor(original, cv2.COLOR_BGR2GRAY)
            faces = [] if self.face_cascade.empty() else self.face_cascade.detectMultiScale(
                gray, scaleFactor=1.1, minNeighbors=4, minSize=(30, 30))
            self.face_count = len(faces)
            for (x, y, w, h) in faces:
                cv2.rectangle(frame, (x, y), (x + w, y + h), (255, 0, 0), 2)
                cv2.putText(frame, 'Face', (x, y - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 0, 0), 2)

            keypoints, _ = self.orb.detectAndCompute(gray, None)
            self.feature_count = len(keypoints) if keypoints is not None else 0
            frame = cv2.drawKeypoints(frame, keypoints or [], None, color=(0, 255, 0))

            if self.get_parameter('publicar_debug').value:
                out = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
                out.header = msg.header
                self.pub_debug.publish(out)

            self.get_logger().info(
                f'Objetos (cor do fogo): {self.object_count} | Faces: {self.face_count} | '
                f'Features: {self.feature_count}', throttle_duration_sec=2.0)
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f'Erro ao processar imagem: {e}')


def main(args=None):
    rclpy.init(args=args)
    node = VisionSubscriber()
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
