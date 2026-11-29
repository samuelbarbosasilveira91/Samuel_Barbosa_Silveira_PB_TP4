"""
explorador_node.py - Exploracao autonoma simples (TP3)

Faz o robo andar sozinho pelo predio para o SLAM construir o mapa:
anda para frente e, quando o LiDAR ve um obstaculo a frente, gira
para o lado com mais espaco livre.
  assina: /scan   publica: /cmd_vel
"""
import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import LaserScan


class Explorador(Node):

    def __init__(self):
        super().__init__('explorador')
        self.declare_parameter('velocidade_linear', 0.15)
        self.declare_parameter('velocidade_angular', 0.6)
        self.declare_parameter('distancia_seguranca', 0.45)
        self.scan = None
        self.girando = 0  # ciclos restantes de giro
        self.sentido = 1.0
        self.create_subscription(LaserScan, '/scan', self._cb_scan, 10)
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_timer(0.1, self._controle)
        self.get_logger().info('Explorador autonomo ativo (publicando em /cmd_vel).')

    def _cb_scan(self, msg):
        self.scan = msg

    def _min_setor(self, ang_ini, ang_fim):
        s = self.scan
        valores = []
        for i, r in enumerate(s.ranges):
            a = s.angle_min + i * s.angle_increment
            if ang_ini <= a <= ang_fim and math.isfinite(r) and r > s.range_min:
                valores.append(r)
        return min(valores) if valores else s.range_max

    def _controle(self):
        if self.scan is None:
            return
        v = float(self.get_parameter('velocidade_linear').value)
        w = float(self.get_parameter('velocidade_angular').value)
        d = float(self.get_parameter('distancia_seguranca').value)

        frente = self._min_setor(-0.45, 0.45)
        esquerda = self._min_setor(0.45, 1.6)
        direita = self._min_setor(-1.6, -0.45)

        cmd = Twist()
        if self.girando > 0:
            self.girando -= 1
            cmd.angular.z = self.sentido * w
        elif frente < d:
            self.sentido = 1.0 if esquerda > direita else -1.0
            self.girando = 12
            cmd.angular.z = self.sentido * w
        else:
            cmd.linear.x = v
            # afasta-se levemente da parede mais proxima
            if esquerda < 0.35:
                cmd.angular.z = -0.3
            elif direita < 0.35:
                cmd.angular.z = 0.3
        self.pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = Explorador()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.pub.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
