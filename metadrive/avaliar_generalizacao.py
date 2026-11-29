"""
avaliar_generalizacao.py - Mede a generalizacao das duas CNNs (sem vs com augmentation) - TP4, item 5

No teste original (mesma distribuicao do treino) as duas redes acertam ~100%, entao a melhora do
augmentation so aparece fora da distribuicao. Dois testes:
  (1) Cenarios NOVOS do MetaDrive (sementes e mapas nunca vistos: so curvas, trafego denso, cruzamentos entre curvas),
      150 quadros rotulados pela verdade de campo (50 por classe).
  (2) Teste original perturbado: cada imagem de teste girada (+-25 graus), com zoom (0,75-1,3) e
      deslocamento lateral, imitando um carro fora do centro da faixa / camera desalinhada.
Saidas: generalizacao.png, generalizacao.json, generalizacao.txt
"""
import json
import os
import random

os.environ.setdefault('TF_CPP_MIN_LOG_LEVEL', '2')
import cv2
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import tensorflow as tf
from sklearn.model_selection import train_test_split

from comum import SAIDA, criar_env_bev, quadro_bev
from coletar_dataset import CLASSES, LADO, rotular
from treinar_cnn import H, W, carregar

CEN_NOVOS = {
    'via_livre': [('CCCC', 0.0, 0.0), ('SCCS', 0.0, 0.0), ('CCSC', 0.03, 0.0)],
    'obstaculo': [('CCC', 0.5, 1.0), ('SCC', 0.6, 0.8), ('CSC', 0.5, 1.0)],
    'cruzamento': [('CXC', 0.1, 0.0), ('CTC', 0.1, 0.0), ('CXT', 0.05, 0.0)],
}


def coletar_novos(n_por_classe=50):
    pasta = os.path.join(SAIDA, 'dataset_novos_cenarios')
    X, y, cont = [], [], {c: 0 for c in CLASSES}
    for alvo in CLASSES:
        k = 0
        while cont[alvo] < n_por_classe and k < 40:
            mapa, traf, acid = CEN_NOVOS[alvo][k % 3]
            seed = 5000 + 100 * CLASSES.index(alvo) + k
            k += 1
            env = criar_env_bev(mapa=mapa, seed=seed, trafego=traf, acidentes=acid)
            env.reset()
            for passo in range(900):
                _, _, term, trunc, _ = env.step([0, 0])
                if term or trunc:
                    break
                if passo < 15 or passo % 4:
                    continue
                r = rotular(env)
                if cont[r] >= n_por_classe:
                    continue
                img = cv2.resize(quadro_bev(env), (LADO, LADO), interpolation=cv2.INTER_AREA)
                os.makedirs(os.path.join(pasta, r), exist_ok=True)
                cv2.imwrite(os.path.join(pasta, r, f'{r}_{cont[r]:03d}.png'), img)
                X.append(cv2.cvtColor(cv2.resize(img, (W, H)), cv2.COLOR_BGR2RGB))
                y.append(CLASSES.index(r))
                cont[r] += 1
                if cont[alvo] >= n_por_classe:
                    break
            env.close()
        print(f'[NOVOS] {alvo}: {cont}', flush=True)
    return np.array(X, np.uint8), np.array(y)


def perturbar(X, semente=0):
    rng = random.Random(semente)
    out = []
    for img in X:
        h, w = img.shape[:2]
        ang = rng.uniform(-25, 25)
        esc = rng.uniform(0.75, 1.3)
        M = cv2.getRotationMatrix2D((w / 2, h / 2), ang, esc)
        M[0, 2] += rng.uniform(-0.12, 0.12) * w
        out.append(cv2.warpAffine(img, M, (w, h), borderMode=cv2.BORDER_REPLICATE))
    return np.array(out)


def main():
    X, y = carregar()
    _, Xtmp, _, ytmp = train_test_split(X, y, test_size=0.30, stratify=y, random_state=42)
    _, Xte, _, yte = train_test_split(Xtmp, ytmp, test_size=0.50, stratify=ytmp, random_state=42)
    Xp = perturbar(Xte)
    Xn, yn = coletar_novos()
    cv2.imwrite(os.path.join(SAIDA, 'amostras_perturbadas.png'),
                cv2.cvtColor(np.hstack([np.vstack([Xte[i], Xp[i]]) for i in range(0, 60, 6)]), cv2.COLOR_RGB2BGR))

    res = {}
    for nome in ('sem_augmentation', 'com_augmentation'):
        m = tf.keras.models.load_model(os.path.join(SAIDA, f'modelo_{nome}.keras'))
        res[nome] = {}
        for teste, (A, b) in {'teste_original': (Xte, yte), 'teste_perturbado': (Xp, yte),
                              'cenarios_novos': (Xn, yn)}.items():
            pred = m.predict(A, verbose=0).argmax(1)
            res[nome][teste] = float(np.mean(pred == b))
        print(nome, res[nome], flush=True)

    testes = ['teste_original', 'teste_perturbado', 'cenarios_novos']
    rot = ['teste original\n(mesma distribuicao)', 'teste perturbado\n(rotacao/zoom/deslocamento)',
           'cenarios novos\n(mapas e sementes nunca vistos)']
    fig, ax = plt.subplots(figsize=(9, 4.6))
    xs = np.arange(3)
    for k, (nome, cor) in enumerate((('sem_augmentation', '#d62728'), ('com_augmentation', '#1f77b4'))):
        v = [res[nome][t] for t in testes]
        bars = ax.bar(xs + (k - 0.5) * 0.36, v, 0.36, color=cor, label=nome.replace('_', ' '))
        for bb, vv in zip(bars, v):
            ax.text(bb.get_x() + bb.get_width() / 2, vv + 0.01, f'{100 * vv:.1f}%', ha='center', fontsize=9)
    ax.set_xticks(xs, rot)
    ax.set_ylim(0, 1.1)
    ax.set_ylabel('acuracia')
    ax.set_title('Generalizacao da CNN: com vs sem data augmentation')
    ax.legend(loc='lower left')
    ax.grid(axis='y', alpha=.3)
    fig.tight_layout()
    fig.savefig(os.path.join(SAIDA, 'generalizacao.png'), dpi=130)
    with open(os.path.join(SAIDA, 'generalizacao.json'), 'w') as f:
        json.dump({'resultados': res, 'n_novos': int(len(yn)), 'n_teste': int(len(yte)),
                   'novos_por_classe': np.bincount(yn, minlength=3).tolist()}, f, indent=2)
    with open(os.path.join(SAIDA, 'generalizacao.txt'), 'w') as f:
        for t in testes:
            s, c = res['sem_augmentation'][t], res['com_augmentation'][t]
            f.write(f'{t}: sem aug {100 * s:.1f}% | com aug {100 * c:.1f}% | ganho {100 * (c - s):+.1f} p.p.\n')
    print(open(os.path.join(SAIDA, 'generalizacao.txt')).read())


if __name__ == '__main__':
    main()
