"""
fire_fighting_action_server.py - Acao assincrona de combate a incendio (TP2, versao ROS 2)

  - Action Server  /combater_incendio  (firefighter_interfaces/action/CombaterIncendio)
      goal: zona_alvo, temperatura_limite_celsius, tempo_maximo_segundos, velocidade_motores_bo
      feedback periodico: status, temperatura, progresso, nivel de agua, chama visivel
      result: sucesso, tempo total, focos extintos, agua usada, relatorio
      suporta cancelamento.
  - Service  /bomba/controle  (firefighter_interfaces/srv/ControleBombaAgua)
      liga a bomba e aponta o mini servo (publica em /servo/comando -> Gazebo).
"""
import math
import time

import rclpy
from firefighter_interfaces.action import CombaterIncendio
from firefighter_interfaces.srv import ControleBombaAgua
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Float64


class FireFightingActionServer(Node):

    def __init__(self):
        super().__init__('fire_fighting_action_server')
        self.declare_parameter('temperatura_inicial', 85.0)
        self.declare_parameter('passo_segundos', 0.5)
        self.declare_parameter('consumo_agua_por_passo_ml', 35.0)
        self.declare_parameter('pressao_bomba_psi', 45.0)
        self.declare_parameter('capacidade_reservatorio_ml', 1500.0)

        self.agua_ml = float(self.get_parameter('capacidade_reservatorio_ml').value)
        self.bateria = 100.0
        grupo = ReentrantCallbackGroup()

        self.pub_servo = self.create_publisher(Float64, '/servo/comando', 10)
        self._action_server = ActionServer(
            self, CombaterIncendio, '/combater_incendio',
            execute_callback=self.executar,
            goal_callback=self.aceitar_meta,
            cancel_callback=self.aceitar_cancelamento,
            callback_group=grupo)
        self.srv = self.create_service(
            ControleBombaAgua, '/bomba/controle', self.controlar_bomba,
            callback_group=grupo)
        self.get_logger().info('Action server /combater_incendio e servico /bomba/controle prontos.')

    # ------------------------- ACAO -------------------------
    def aceitar_meta(self, goal):
        self.get_logger().info(f'Meta recebida: zona="{goal.zona_alvo}"')
        return GoalResponse.ACCEPT

    def aceitar_cancelamento(self, goal_handle):
        self.get_logger().warn('Pedido de cancelamento recebido.')
        return CancelResponse.ACCEPT

    def executar(self, goal_handle):
        g = goal_handle.request
        passo = float(self.get_parameter('passo_segundos').value)
        consumo = float(self.get_parameter('consumo_agua_por_passo_ml').value)
        temp = float(self.get_parameter('temperatura_inicial').value)
        capacidade = float(self.get_parameter('capacidade_reservatorio_ml').value)
        total_passos = max(1, int(g.tempo_maximo_segundos / passo))
        inicio = time.time()
        agua_usada = 0.0
        resultado = CombaterIncendio.Result()

        for i in range(1, total_passos + 1):
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                resultado.sucesso = False
                resultado.tempo_total_execucao = time.time() - inicio
                resultado.focos_incendio_extintos = 0
                resultado.total_agua_usada_ml = agua_usada
                resultado.relatorio_operacao = f'Operacao CANCELADA na zona {g.zona_alvo}.'
                self.get_logger().warn(resultado.relatorio_operacao)
                return resultado

            progresso = 100.0 * i / total_passos
            temp = max(25.0, temp - 0.6 * (100.0 / total_passos) * (g.velocidade_motores_bo / 180.0))
            self.agua_ml = max(0.0, self.agua_ml - consumo)
            agua_usada += consumo

            # Varre o jato de agua com o servo (+-30 graus)
            self.pub_servo.publish(Float64(data=math.radians(30.0) * math.sin(i * 0.6)))

            fb = CombaterIncendio.Feedback()
            fb.status_atual = f"Jato d'agua ativo na zona {g.zona_alvo}"
            fb.temperatura_atual = temp
            fb.progresso_porcentagem = progresso
            fb.nivel_reservatorio_agua = 100.0 * self.agua_ml / capacidade
            fb.chama_visivel = temp > g.temperatura_limite_celsius
            goal_handle.publish_feedback(fb)
            self.get_logger().info(
                f'Feedback: {progresso:5.1f}% | {temp:5.1f} C | agua {fb.nivel_reservatorio_agua:5.1f}%')

            if temp <= g.temperatura_limite_celsius or self.agua_ml <= 0.0:
                break
            time.sleep(passo)

        self.pub_servo.publish(Float64(data=0.0))
        sucesso = temp <= g.temperatura_limite_celsius
        goal_handle.succeed()
        resultado.sucesso = sucesso
        resultado.tempo_total_execucao = time.time() - inicio
        resultado.focos_incendio_extintos = 1 if sucesso else 0
        resultado.total_agua_usada_ml = agua_usada
        resultado.relatorio_operacao = (
            f'Combate na zona "{g.zona_alvo}" finalizado. Temperatura final {temp:.1f} C.')
        self.get_logger().info(resultado.relatorio_operacao)
        return resultado

    # ------------------------- SERVICO -------------------------
    def controlar_bomba(self, req, resp):
        self.pub_servo.publish(Float64(data=math.radians(float(req.angulo_mini_servo))))
        if req.ativar_bomba:
            volume = 15.0 * req.pressao_psi / 45.0 * req.duracao_segundos
            volume = min(volume, self.agua_ml)
            self.agua_ml -= volume
            self.bateria = max(0.0, self.bateria - 0.5 * req.duracao_segundos)
            resp.sucesso = True
            resp.mensagem = (f'Bomba ligada {req.duracao_segundos:.1f}s a {req.pressao_psi:.0f} psi, '
                             f'servo em {req.angulo_mini_servo} graus.')
            resp.volume_agua_dispensado_ml = volume
        else:
            resp.sucesso = True
            resp.mensagem = f'Bomba desligada, servo em {req.angulo_mini_servo} graus.'
            resp.volume_agua_dispensado_ml = 0.0
        resp.nivel_bateria_restante = self.bateria
        self.get_logger().info(resp.mensagem)
        return resp


def main(args=None):
    rclpy.init(args=args)
    node = FireFightingActionServer()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
