"""
fire_fighting_action_client.py - Cliente da acao /combater_incendio (TP2, versao ROS 2)

Uso:
  ros2 run firefighter_control action_client
  ros2 run firefighter_control action_client --zona "Setor B" --cancelar 2.0
"""
import argparse
import sys

import rclpy
from action_msgs.msg import GoalStatus
from firefighter_interfaces.action import CombaterIncendio
from rclpy.action import ActionClient
from rclpy.node import Node


class FireFightingActionClient(Node):

    def __init__(self):
        super().__init__('fire_fighting_action_client')
        self.cliente = ActionClient(self, CombaterIncendio, '/combater_incendio')

    def enviar(self, zona, temp_limite, tempo_max, vel, cancelar_apos):
        self.get_logger().info('Aguardando o action server...')
        self.cliente.wait_for_server()
        meta = CombaterIncendio.Goal()
        meta.zona_alvo = zona
        meta.temperatura_limite_celsius = temp_limite
        meta.tempo_maximo_segundos = tempo_max
        meta.velocidade_motores_bo = vel
        self.get_logger().info(f'Enviando meta: zona="{zona}"')
        fut = self.cliente.send_goal_async(meta, feedback_callback=self.no_feedback)
        rclpy.spin_until_future_complete(self, fut)
        handle = fut.result()
        if not handle.accepted:
            self.get_logger().error('Meta rejeitada.')
            return
        self.get_logger().info('Meta aceita.')

        if cancelar_apos > 0:
            self.create_timer(cancelar_apos, lambda: self._cancelar(handle))

        res_fut = handle.get_result_async()
        rclpy.spin_until_future_complete(self, res_fut)
        r = res_fut.result()
        estado = 'CANCELADA' if r.status == GoalStatus.STATUS_CANCELED else 'CONCLUIDA'
        res = r.result
        self.get_logger().info(
            f'RESULTADO ({estado}) | sucesso={res.sucesso} | tempo={res.tempo_total_execucao:.2f}s | '
            f'focos extintos={res.focos_incendio_extintos} | agua={res.total_agua_usada_ml:.0f} ml')
        self.get_logger().info(f'Relatorio: {res.relatorio_operacao}')

    def _cancelar(self, handle):
        if getattr(self, '_ja_cancelou', False):
            return
        self._ja_cancelou = True
        self.get_logger().warn('Enviando pedido de cancelamento...')
        handle.cancel_goal_async()

    def no_feedback(self, msg):
        fb = msg.feedback
        self.get_logger().info(
            f'FEEDBACK | {fb.status_atual} | {fb.temperatura_atual:.1f} C | '
            f'{fb.progresso_porcentagem:.1f}% | agua {fb.nivel_reservatorio_agua:.1f}% | '
            f'chama visivel: {fb.chama_visivel}')


def main(args=None):
    argv = rclpy.utilities.remove_ros_args(sys.argv)[1:]
    p = argparse.ArgumentParser()
    p.add_argument('--zona', default='Sala Noroeste - foco_incendio_1')
    p.add_argument('--temp-limite', type=float, default=40.0)
    p.add_argument('--tempo-max', type=float, default=8.0)
    p.add_argument('--velocidade', type=int, default=180)
    p.add_argument('--cancelar', type=float, default=0.0,
                   help='cancela a meta depois de N segundos (0 = nao cancela)')
    a = p.parse_args(argv)

    rclpy.init(args=args)
    node = FireFightingActionClient()
    try:
        node.enviar(a.zona, a.temp_limite, a.tempo_max, a.velocidade, a.cancelar)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
