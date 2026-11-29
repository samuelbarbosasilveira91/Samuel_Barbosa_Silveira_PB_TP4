"""
analisar_bag.py - Validacao OFFLINE da sessao de navegacao gravada com ros2 bag (TP4)

Le o bag (rosbag2_py), sem o Gazebo nem o Nav2 rodando, e gera:
  1) trajetoria_patrulha.png : trajetoria AMCL sobre o mapa, waypoints,
     obstaculo inserido e pontos onde a behavior tree pausou o robo;
  2) validacao_bt.png        : distancia frontal (LiDAR) e velocidade do robo
     no tempo, com as janelas de pausa destacadas;
  3) validacao_bt.txt        : resumo numerico (duracao de cada pausa,
     velocidade maxima durante a pausa, waypoints alcancados).

Uso: ros2 run firefighter_nav analisar_bag ~/tp4_bags/patrulha
"""
import math
import os
import re
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import rosbag2_py  # noqa: E402
from ament_index_python.packages import get_package_share_directory  # noqa: E402
from matplotlib.patches import Rectangle  # noqa: E402
from PIL import Image  # noqa: E402
from rclpy.serialization import deserialize_message  # noqa: E402
from rosidl_runtime_py.utilities import get_message  # noqa: E402

SAIDA = '/media/sf_TP3/TP4/resultados'
ROTA = [('WP1', -3.0, 1.0), ('WP2', 2.8, -2.6), ('WP3', 3.5, 3.0), ('WP4', -1.5, -2.8), ('WP5', -5.0, 2.5)]
OBST = (1.1, -1.0)


def stamp(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9


def ler_bag(uri):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=uri, storage_id='sqlite3'),
           rosbag2_py.ConverterOptions('cdr', 'cdr'))
    tipos = {t.name: t.type for t in r.get_all_topics_and_types()}
    dados = {k: [] for k in ['/amcl_pose', '/odom', '/patrulha/distancia_frontal', '/patrulha/estado']}
    contagem = {}
    while r.has_next():
        topico, raw, _ = r.read_next()
        contagem[topico] = contagem.get(topico, 0) + 1
        if topico not in dados:
            continue
        msg = deserialize_message(raw, get_message(tipos[topico]))
        if topico == '/amcl_pose':
            dados[topico].append((stamp(msg.header), msg.pose.pose.position.x, msg.pose.pose.position.y))
        elif topico == '/odom':
            v = math.hypot(msg.twist.twist.linear.x, msg.twist.twist.linear.y)
            dados[topico].append((stamp(msg.header), v, msg.twist.twist.angular.z))
        elif topico == '/patrulha/distancia_frontal':
            dados[topico].append((stamp(msg.header), msg.range))
        else:
            m = re.match(r't=\s*([\d.]+)s \| (.*)', msg.data)
            if m:
                dados[topico].append((float(m.group(1)), m.group(2)))
    return dados, contagem


def main():
    uri = os.path.expanduser(sys.argv[1] if len(sys.argv) > 1 else '~/tp4_bags/patrulha')
    os.makedirs(SAIDA, exist_ok=True)
    d, contagem = ler_bag(uri)
    amcl = np.array(d['/amcl_pose'])
    odom = np.array(d['/odom'])
    dist = np.array(d['/patrulha/distancia_frontal'])
    ev = d['/patrulha/estado']

    # cada pausa: (inicio PAUSA, fim da espera de 2 s, RETOMADA)
    pausas, t_p, t_e = [], None, None
    for t, e in ev:
        if 'PAUSA' in e:
            t_p, t_e = t, None
        elif 'espera' in e and t_p is not None:
            t_e = t
        elif 'RETOMADA' in e and t_p is not None:
            pausas.append((t_p, t_e if t_e is not None else t, t))
            t_p = None
    chegadas = [(t, e) for t, e in ev if e.startswith('CHEGOU')]

    # ---------------- 1) Trajetoria sobre o mapa ----------------
    share = get_package_share_directory('firefighter_nav')
    img = np.array(Image.open(os.path.join(share, 'maps', 'predio.pgm')))
    res, ox, oy = 0.05, -6.5, -5.5
    ext = [ox, ox + img.shape[1] * res, oy, oy + img.shape[0] * res]
    fig, ax = plt.subplots(figsize=(10, 8.5))
    ax.imshow(img, cmap='gray', extent=ext, origin='upper', vmin=0, vmax=255)
    if len(amcl):
        sc = ax.scatter(amcl[:, 1], amcl[:, 2], c=amcl[:, 0], cmap='viridis', s=6, zorder=3)
        ax.plot(amcl[:, 1], amcl[:, 2], '-', color='tab:blue', lw=1, alpha=0.5, zorder=2)
        fig.colorbar(sc, ax=ax, fraction=0.035, label='tempo de simulacao (s)')
        ax.plot(amcl[0, 1], amcl[0, 2], 'o', ms=12, mfc='lime', mec='k', zorder=5, label='inicio (base)')
    for nome, x, y in ROTA:
        ax.plot(x, y, '*', ms=16, mfc='gold', mec='k', zorder=5)
        ax.annotate(nome, (x, y), xytext=(6, 6), textcoords='offset points', fontsize=11, weight='bold')
    ax.add_patch(Rectangle((OBST[0] - 0.2, OBST[1] - 0.2), 0.4, 0.4, color='saddlebrown', zorder=4,
                           label='obstaculo nao mapeado (entulho)'))
    for i, (t0, _, _) in enumerate(pausas):
        if len(amcl):
            k = np.argmin(np.abs(amcl[:, 0] - t0))
            ax.plot(amcl[k, 1], amcl[k, 2], 'X', ms=14, color='red', mec='k', zorder=6,
                    label='pausa da BT (< 0,5 m)' if i == 0 else None)
    for (fx, fy) in [(-2.0, 1.2), (4.5, 3.0), (2.8, -3.6)]:
        ax.plot(fx, fy, 'o', ms=10, color='orangered', zorder=4)
    ax.set_title('Patrulha de inspecao - trajetoria AMCL gravada no ros2 bag')
    ax.set_xlabel('x (m)')
    ax.set_ylabel('y (m)')
    ax.legend(loc='lower left', fontsize=9)
    fig.tight_layout()
    fig.savefig(os.path.join(SAIDA, 'trajetoria_patrulha.png'), dpi=130)

    # ---------------- 2) Series temporais ----------------
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(11, 6.5), sharex=True)
    t0 = 0.0  # eixo em tempo de simulacao absoluto (o mesmo dos eventos da BT)
    if len(dist):
        a1.plot(dist[:, 0] - t0, np.clip(dist[:, 1], 0, 3), lw=1, label='distancia frontal (LiDAR, setor frontal +-20 graus)')
    a1.axhline(0.5, color='red', ls='--', label='limiar 0,5 m')
    a1.set_ylabel('distancia (m)')
    a1.set_ylim(0, 3)
    if len(odom):
        a2.plot(odom[:, 0] - t0, odom[:, 1], lw=1, color='tab:green', label='velocidade linear (odom)')
    a2.set_ylabel('v (m/s)')
    a2.set_xlabel('tempo de simulacao (s)')
    for k, (p0, pe, p1) in enumerate(pausas):
        for a in (a1, a2):
            a.axvspan(p0 - t0, pe - t0, color='red', alpha=0.3, label='BT: parado 2 s' if (k == 0 and a is a2) else None)
            a.axvspan(pe - t0, p1 - t0, color='orange', alpha=0.25, label='BT: recuo 0,30 m' if (k == 0 and a is a2) else None)
    for t, e in chegadas:
        a2.axvline(t - t0, color='gray', ls=':', lw=1)
        a2.text(t - t0, a2.get_ylim()[1] * 0.9, e.split(' - ')[0].replace('CHEGOU em ', ''), fontsize=8)
    a1.legend(loc='upper right', fontsize=8)
    a2.legend(loc='upper right', fontsize=8)
    a1.set_title('Validacao offline da behavior tree (vermelho = parado 2 s, laranja = recuo antes de retomar)')
    fig.tight_layout()
    fig.savefig(os.path.join(SAIDA, 'validacao_bt.png'), dpi=130)

    # ---------------- 3) Resumo ----------------
    linhas = [f'Bag: {uri}', 'Mensagens por topico:']
    linhas += [f'  {k}: {v}' for k, v in sorted(contagem.items())]
    linhas.append(f'Waypoints alcancados: {len(chegadas)} de {len(ROTA)}')
    for t, e in chegadas:
        linhas.append(f'  t={t:.1f}s  {e}')
    linhas.append(f'Pausas da behavior tree: {len(pausas)}')
    for i, (p0, pe, p1) in enumerate(pausas, 1):
        dd = dist[(dist[:, 0] >= p0 - 0.5) & (dist[:, 0] <= p0 + 0.2), 1] if len(dist) else []
        vv = odom[(odom[:, 0] >= p0 + 0.5) & (odom[:, 0] <= pe), 1] if len(odom) else []
        linhas.append(f'  pausa {i}: gatilho t={p0:.2f}s | distancia {np.min(dd) if len(dd) else float("nan"):.2f} m | '
                      f'parado {pe - p0:.2f} s (v max {np.max(vv) if len(vv) else float("nan"):.3f} m/s) | '
                      f'recuo {p1 - pe:.2f} s | retomada t={p1:.2f}s')
    if len(amcl) > 1:
        comp = np.sum(np.hypot(np.diff(amcl[:, 1]), np.diff(amcl[:, 2])))
        linhas.append(f'Comprimento da trajetoria: {comp:.1f} m em {amcl[-1, 0] - amcl[0, 0]:.1f} s de simulacao')
    texto = '\n'.join(linhas)
    print(texto)
    with open(os.path.join(SAIDA, 'validacao_bt.txt'), 'w') as f:
        f.write(texto + '\n')


if __name__ == '__main__':
    main()
