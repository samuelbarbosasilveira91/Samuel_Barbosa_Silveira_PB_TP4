"""
camera_publisher.py (TP1) - captura frames da webcam com OpenCV e publica em /camera/image_raw.
No TP3 a camera principal e a do Gazebo; este no so e usado com usar_webcam:=true
(o launch remapeia a saida para /webcam/image_raw).
"""
import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image


class CameraPublisher(Node):

    def __init__(self):
        super().__init__('camera_publisher')
        self.declare_parameter('dispositivo', 0)
        self.declare_parameter('largura', 640)
        self.declare_parameter('altura', 480)
        self.declare_parameter('fps', 15.0)

        self.publisher = self.create_publisher(Image, '/camera/image_raw', 10)
        self.bridge = CvBridge()
        self.camera = cv2.VideoCapture(int(self.get_parameter('dispositivo').value))
        if not self.camera.isOpened():
            self.get_logger().error('Nao foi possivel abrir a camera.')
            return
        self.camera.set(cv2.CAP_PROP_FRAME_WIDTH, int(self.get_parameter('largura').value))
        self.camera.set(cv2.CAP_PROP_FRAME_HEIGHT, int(self.get_parameter('altura').value))
        fps = float(self.get_parameter('fps').value)
        self.timer = self.create_timer(1.0 / fps, self.publish_frame)
        self.get_logger().info('Camera aberta com sucesso!')

    def publish_frame(self):
        ret, frame = self.camera.read()
        if not ret:
            self.get_logger().error('Nao foi possivel capturar o frame.')
            return
        msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'camera_link_optical'
        self.publisher.publish(msg)

    def destroy_node(self):
        if self.camera.isOpened():
            self.camera.release()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = CameraPublisher()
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
