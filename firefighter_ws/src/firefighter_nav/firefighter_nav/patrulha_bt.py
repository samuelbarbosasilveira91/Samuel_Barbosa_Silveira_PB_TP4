"""
patrulha_bt.py - Rota de inspecao de incendio com Nav2 + Behavior Tree (TP4)

- Envia goals de pose SEQUENCIAIS ao Nav2 (NavigateToPose) para inspecionar
  os 3 focos de incendio do predio e voltar a base.
- Behavior tree (py_trees) com prioridade de seguranca:

    [?] Patrulha de inspecao (Selector, sem memoria)
     |-- [->] Seguranca: obstaculo < 0,5 m (Sequence, com memoria)
     |     |-- ObstaculoProximo   (condicao: LiDAR frontal < 0,5 m)
     |     |-- PausarNavegacao    (cancela o goal no Nav2)
     |     |-- Esperar 2 s        (tempo de simulacao)
     |     '-- RetomarGoal        (reenvia o MESMO goal)
     '-- SeguirRota               (envia o proximo waypoint e acompanha)

- Durante a 2a perna da rota um obstaculo ("entulho") e inserido no Gazebo,
  fora do mapa estatico, para demonstrar o desvio reativo.
- Na 3a perna uma "viga" cai subitamente ~0,65 m a frente do robo: o LiDAR mede < 0,5 m
  e a behavior tree pausa, espera 2 s e retoma o goal (Nav2 replaneja contornando).
- Publica /patrulha/estado (String) e /patrulha/distancia_frontal (Range)
  para serem gravados no ros2 bag e analisados offline.
"""
import csv
import math
import os
import subprocess

import py_trees
import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, Range
from std_msgs.msg import String

ROTA = [
    ('WP1 - foco 1 (sala noroeste)', -3.0, 1.0, 0.0),
    ('WP2 - foco 3 (sala sudeste)', 2.8, -2.6, -90.0),
    ('WP3 - foco 2 (sala nordeste)', 3.5, 3.0, 0.0),
    ('WP4 - inspecao sala sudoeste', -1.5, -2.8, 180.0),
    ('WP5 - retorno a base', -5.0, 2.5, 0.0),
]
BASE = (-5.0, 2.5, 0.0)
OBSTACULO = (1.1, -1.0)  # inserido no inicio da perna WP1 -> WP2
SDF_OBSTACULO = (
    "<sdf version='1.9'><model name='entulho'><static>true</static><link name='l'>"
    "<collision name='c'><geometry><box><size>0.4 0.4 0.5</size></box></geometry></collision>"
    "<visual name='v'><geometry><box><size>0.4 0.4 0.5</size></box></geometry>"
    "<material><ambient>0.45 0.25 0.1 1</ambient><diffuse>0.45 0.25 0.1 1</diffuse></material>"
    "</visual></link></model></sdf>")
SAIDA = '/media/sf_TP3/TP4/resultados'
# obstaculo SUBITO (ex.: viga/entulho que cai) logo a frente do robo durante a perna WP2 -> WP3
SDF_SUBITO = SDF_OBSTACULO.replace("name='entulho'", "name='viga_caida'").replace(
    '0.4 0.4 0.5', '0.3 0.3 0.5').replace('0.45 0.25 0.1', '0.8 0.1 0.1')
DIST_SUBITO = 0.65


def pose(nav, x, y, yaw_graus):
    p = PoseStamped()
    p.header.frame_id = 'map'
    p.header.stamp = nav.get_clock().now().to_msg()
    p.pose.position.x = float(x)
    p.pose.position.y = float(y)
    yaw = math.radians(yaw_graus)
    p.pose.orientation.z = math.sin(yaw / 2.0)
    p.pose.orientation.w = math.cos(yaw / 2.0)
    return p


class Patrulha(BasicNavigator):
    """Node ROS 2 (BasicNavigator) + estado compartilhado pela behavior tree."""

    def __init__(self):
        super().__init__(node_name='patrulha_bt')
        self.declare_parameter('limiar_obstaculo', 0.5)
        self.declare_parameter('espera_s', 2.0)
        self.declare_parameter('cooldown_s', 6.0)
        self.declare_parameter('setor_frontal_graus', 20.0)
        self.declare_parameter('inserir_obstaculo', True)
        self.limiar = float(self.get_parameter('limiar_obstaculo').value)
        self.espera = float(self.get_parameter('espera_s').value)
        self.cooldown = float(self.get_parameter('cooldown_s').value)
        self.setor = math.radians(float(self.get_parameter('setor_frontal_graus').value))

        self.dist_frente = float('inf')
        self.idx = 0
        self.goal_ativo = False
        self.goal_atual = None
        self.cooldown_ate = 0.0
        self.tentativas = 0
        self.pausas = 0
        self.armado = True  # histerese: so rearma depois que a distancia volta a > limiar + 0,15 m
        self.obstaculo_inserido = False
        self.subito_inserido = False
        self.t_goal = 0.0
        self.pose_xy = None  # (x, y, yaw) estimado pelo AMCL

        self.pub_estado = self.create_publisher(String, '/patrulha/estado', 10)
        self.pub_dist = self.create_publisher(Range, '/patrulha/distancia_frontal', 10)
        self.create_subscription(LaserScan, '/scan', self._cb_scan, qos_profile_sensor_data)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self._cb_amcl, 10)

        os.makedirs(SAIDA, exist_ok=True)
        self.csv = open(os.path.join(SAIDA, 'patrulha_eventos.csv'), 'w', newline='')
        self.w = csv.writer(self.csv)
        self.w.writerow(['t_sim_s', 'evento'])

    # ----------------------------------------------------------------
    def agora(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def evento(self, texto):
        t = self.agora()
        linha = f't={t:8.2f}s | {texto}'
        self.info(linha)
        self.pub_estado.publish(String(data=linha))
        self.w.writerow([f'{t:.3f}', texto])
        self.csv.flush()

    def _cb_scan(self, msg):
        m = float('inf')
        for i, r in enumerate(msg.ranges):
            a = msg.angle_min + i * msg.angle_increment
            a = math.atan2(math.sin(a), math.cos(a))
            if abs(a) <= self.setor and math.isfinite(r) and r > msg.range_min:
                m = min(m, r)
        self.dist_frente = m
        if m > self.limiar + 0.15:
            self.armado = True
        rg = Range()
        rg.header = msg.header
        rg.radiation_type = Range.INFRARED
        rg.field_of_view = 2 * self.setor
        rg.min_range = msg.range_min
        rg.max_range = msg.range_max
        rg.range = m if math.isfinite(m) else msg.range_max
        self.pub_dist.publish(rg)

    def _cb_amcl(self, msg):
        p = msg.pose.pose
        yaw = 2.0 * math.atan2(p.orientation.z, p.orientation.w)
        self.pose_xy = (p.position.x, p.position.y, yaw)

    def talvez_obstaculo_subito(self):
        """Na perna WP2 -> WP3, quando o robo atravessa a sala sudeste rumo a porta (y entre -1,3 e -0,2),
        uma 'viga' cai a ~0,65 m a frente dele: obstaculo subito para acionar a behavior tree."""
        if self.subito_inserido or self.idx != 2 or not self.goal_ativo or self.pose_xy is None:
            return
        x, y, yaw = self.pose_xy
        if not (-1.3 < y < -0.2) or self.agora() - self.t_goal < 3.0:
            return
        self.subito_inserido = True
        ox, oy = x + DIST_SUBITO * math.cos(yaw), y + DIST_SUBITO * math.sin(yaw)
        subprocess.Popen(['ros2', 'run', 'ros_gz_sim', 'create', '-world', 'incendio_predio',
                          '-name', 'viga_caida', '-x', f'{ox:.2f}', '-y', f'{oy:.2f}', '-z', '0.25',
                          '-string', SDF_SUBITO], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        self.evento(f'OBSTACULO SUBITO (viga caida) a {DIST_SUBITO} m a frente do robo em ({ox:.2f}, {oy:.2f})')

    def enviar_goal(self, i):
        nome, x, y, yaw = ROTA[i]
        self.goal_atual = pose(self, x, y, yaw)
        self.goToPose(self.goal_atual)
        self.goal_ativo = True
        self.t_goal = self.agora()
        self.evento(f'GOAL enviado -> {nome} ({x:.1f}, {y:.1f}, {yaw:.0f} graus)')

    def inserir_obstaculo(self):
        if self.obstaculo_inserido or not self.get_parameter('inserir_obstaculo').value:
            return
        self.obstaculo_inserido = True
        x, y = OBSTACULO
        subprocess.Popen(['ros2', 'run', 'ros_gz_sim', 'create', '-world', 'incendio_predio',
                          '-name', 'entulho', '-x', str(x), '-y', str(y), '-z', '0.25',
                          '-string', SDF_OBSTACULO],
                         stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        self.evento(f'OBSTACULO NAO MAPEADO inserido no Gazebo em ({x}, {y})')


# ======================= Nos da Behavior Tree =======================
class ObstaculoProximo(py_trees.behaviour.Behaviour):
    def __init__(self, n):
        super().__init__('ObstaculoProximo (LiDAR < 0,5 m)')
        self.n = n

    def update(self):
        n = self.n
        if not n.goal_ativo or not n.armado or n.agora() < n.cooldown_ate:
            return py_trees.common.Status.FAILURE
        if n.dist_frente < n.limiar:
            n.armado = False
            n.evento(f'BT: OBSTACULO a {n.dist_frente:.2f} m (< {n.limiar} m)')
            return py_trees.common.Status.SUCCESS
        return py_trees.common.Status.FAILURE


class PausarNavegacao(py_trees.behaviour.Behaviour):
    def __init__(self, n):
        super().__init__('PausarNavegacao')
        self.n = n

    def update(self):
        self.n.cancelTask()
        self.n.goal_ativo = False
        self.n.pausas += 1
        self.n.evento(f'BT: PAUSA #{self.n.pausas} - navegacao interrompida')
        return py_trees.common.Status.SUCCESS


class Esperar(py_trees.behaviour.Behaviour):
    def __init__(self, n):
        super().__init__(f'Esperar {n.espera:.0f} s')
        self.n = n
        self.t0 = 0.0

    def initialise(self):
        self.t0 = self.n.agora()

    def update(self):
        if self.n.agora() - self.t0 >= self.n.espera:
            self.n.evento(f'BT: espera de {self.n.agora() - self.t0:.2f} s concluida')
            return py_trees.common.Status.SUCCESS
        return py_trees.common.Status.RUNNING


class RetomarGoal(py_trees.behaviour.Behaviour):
    """Retoma o MESMO goal. Se o obstaculo continua a < 0,5 m apos a espera, primeiro recua
    0,3 m (BackUp do Nav2) para sair da zona inflada e so entao reenvia o goal."""

    def __init__(self, n):
        super().__init__('RetomarGoal')
        self.n = n
        self.recuando = False

    def initialise(self):
        n = self.n
        self.recuando = False
        if n.dist_frente < n.limiar:
            self.recuando = True
            n.evento(f'BT: obstaculo ainda a {n.dist_frente:.2f} m -> recuo de 0,30 m antes de retomar')
            n.backup(backup_dist=0.30, backup_speed=0.08, time_allowance=20)

    def update(self):
        n = self.n
        if self.recuando and not n.isTaskComplete():
            return py_trees.common.Status.RUNNING
        n.goToPose(n.goal_atual)
        n.goal_ativo = True
        n.cooldown_ate = n.agora() + n.cooldown
        n.evento(f'BT: RETOMADA - mesmo goal reenviado ({ROTA[n.idx][0]})')
        return py_trees.common.Status.SUCCESS


class SeguirRota(py_trees.behaviour.Behaviour):
    def __init__(self, n):
        super().__init__('SeguirRota (goals sequenciais)')
        self.n = n

    def update(self):
        n = self.n
        if n.idx >= len(ROTA):
            return py_trees.common.Status.SUCCESS
        if not n.goal_ativo:
            if n.idx == 1:
                n.inserir_obstaculo()
            n.enviar_goal(n.idx)
            return py_trees.common.Status.RUNNING
        n.talvez_obstaculo_subito()
        if not n.isTaskComplete():
            return py_trees.common.Status.RUNNING
        r = n.getResult()
        nome = ROTA[n.idx][0]
        if r == TaskResult.SUCCEEDED:
            n.evento(f'CHEGOU em {nome}')
            n.idx += 1
            n.tentativas = 0
            n.goal_ativo = False
        else:
            n.tentativas += 1
            n.evento(f'Falha em {nome} ({r}); tentativa {n.tentativas}')
            if n.tentativas > 2:
                n.evento(f'Pulando {nome}')
                n.idx += 1
                n.tentativas = 0
            n.goal_ativo = False
        return py_trees.common.Status.RUNNING


def montar_arvore(n):
    seguranca = py_trees.composites.Sequence(
        'Seguranca: obstaculo < 0,5 m', memory=True,
        children=[ObstaculoProximo(n), PausarNavegacao(n), Esperar(n), RetomarGoal(n)])
    raiz = py_trees.composites.Selector(
        'Patrulha de inspecao', memory=False, children=[seguranca, SeguirRota(n)])
    return raiz


def main():
    rclpy.init()
    n = Patrulha()
    raiz = montar_arvore(n)
    arvore = py_trees.trees.BehaviourTree(raiz)
    texto = py_trees.display.unicode_tree(raiz)
    print(texto)
    with open(os.path.join(SAIDA, 'behavior_tree.txt'), 'w') as f:
        f.write(texto)
    try:
        py_trees.display.render_dot_tree(raiz, name='behavior_tree', target_directory=SAIDA)
    except Exception as e:  # noqa: BLE001
        n.info(f'(render da arvore em PNG indisponivel: {e})')

    n.setInitialPose(pose(n, *BASE))
    n.waitUntilNav2Active(localizer='amcl')
    n.evento('Nav2 ativo - iniciando patrulha de inspecao')
    t_ini = n.agora()

    while rclpy.ok() and n.idx < len(ROTA):
        arvore.tick()
        rclpy.spin_once(n, timeout_sec=0.05)

    dur = n.agora() - t_ini
    n.evento(f'PATRULHA CONCLUIDA: {len(ROTA)} waypoints, {n.pausas} pausas, {dur:.1f} s (simulacao)')
    print(py_trees.display.unicode_tree(raiz, show_status=True))
    n.csv.close()
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
