"""
coletar_dataset.py - Coleta de 500 frames rotulados no MetaDrive (TP4, item 5)

Classes:  0 via_livre | 1 obstaculo | 2 cruzamento
Rotulo automatico por ground truth do simulador:
  - obstaculo  : objeto (veiculo/cone/triangulo/barreira) na faixa do ego entre 3 e 28 m
  - cruzamento : ego a menos de 20 m de um bloco de intersecao (X) ou T (T)
  - via_livre  : nenhuma das condicoes anteriores
Saida: dataset/<classe>/*.png (128x128, camera BEV) + amostras_<classe>.png + rotulos.csv
Uso:   ~/venv_tp4/bin/python coletar_dataset.py [--n 500]
"""
import argparse
import csv
import os
import random

import cv2
import numpy as np

from comum import SAIDA, criar_env_bev, objeto_a_frente, perto_de_cruzamento, quadro_bev

LADO = 128  # imagens do dataset: 128x128 (BEV)

CLASSES = ['via_livre', 'obstaculo', 'cruzamento']

# cenario de cada classe: (mapa, trafego, acidentes)
CENARIOS = {
    'via_livre': [('SSSS', 0.0, 0.0), ('SCSC', 0.0, 0.0), ('CSCS', 0.02, 0.0)],
    'obstaculo': [('SSSS', 0.25, 1.0), ('SCS', 0.3, 1.0), ('SSS', 0.4, 0.6)],
    'cruzamento': [('SXS', 0.0, 0.0), ('STS', 0.0, 0.0), ('SX', 0.05, 0.0), ('ST', 0.05, 0.0)],
}


def rotular(env):
    if objeto_a_frente(env) is not None:
        return 'obstaculo'
    if perto_de_cruzamento(env, antecedencia=20.0):  # 20 m: o cruzamento ja aparece no quadro BEV
        return 'cruzamento'
    return 'via_livre'


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--n', type=int, default=500)
    ap.add_argument('--pular', type=int, default=3, help='passos entre frames salvos (evita frames quase iguais)')
    a = ap.parse_args()
    random.seed(0)

    raiz = os.path.join(SAIDA, 'dataset')
    for c in CLASSES:
        os.makedirs(os.path.join(raiz, c), exist_ok=True)
    meta = {c: a.n // 3 + (1 if i < a.n % 3 else 0) for i, c in enumerate(CLASSES)}
    cont = {c: 0 for c in CLASSES}
    linhas = []

    for alvo in CLASSES:
        k = 0
        while cont[alvo] < meta[alvo]:
            mapa, traf, acid = CENARIOS[alvo][k % len(CENARIOS[alvo])]
            seed = 100 * (CLASSES.index(alvo) + 1) + k
            k += 1
            env = criar_env_bev(mapa=mapa, seed=seed, trafego=traf, acidentes=acid)
            obs, _ = env.reset()
            for passo in range(900):
                obs, _, term, trunc, _ = env.step([0, 0])
                if term or trunc:
                    break
                if passo < 15 or passo % a.pular:
                    continue
                rot = rotular(env)
                # aceita qualquer classe que ainda falte (aproveita frames "de outra classe")
                if cont[rot] >= meta[rot]:
                    continue
                img = cv2.resize(quadro_bev(env), (LADO, LADO), interpolation=cv2.INTER_AREA)
                nome = f'{rot}_{cont[rot]:03d}.png'
                cv2.imwrite(os.path.join(raiz, rot, nome), img)
                linhas.append((f'{rot}/{nome}', rot, CLASSES.index(rot), mapa, seed, passo))
                cont[rot] += 1
                if cont[alvo] >= meta[alvo]:
                    break
            env.close()
            print(f'[COLETA] cenario {mapa} seed {seed} -> {cont}', flush=True)
            if k > 80:
                print(f'[COLETA] aviso: limite de cenarios para {alvo}')
                break

    with open(os.path.join(raiz, 'rotulos.csv'), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['arquivo', 'classe', 'id', 'mapa', 'seed', 'passo'])
        w.writerows(linhas)

    # mosaico de amostras por classe
    for c in CLASSES:
        arqs = sorted(os.listdir(os.path.join(raiz, c)))
        amostra = random.sample(arqs, min(12, len(arqs)))
        imgs = [cv2.imread(os.path.join(raiz, c, x)) for x in amostra]
        while len(imgs) < 12:
            imgs.append(np.zeros((LADO, LADO, 3), np.uint8))
        grade = np.vstack([np.hstack(imgs[i:i + 4]) for i in range(0, 12, 4)])
        grade = cv2.copyMakeBorder(grade, 34, 0, 0, 0, cv2.BORDER_CONSTANT, value=(30, 30, 30))
        cv2.putText(grade, f'classe: {c} ({len(arqs)} imagens)', (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.7,
                    (255, 255, 255), 2)
        cv2.imwrite(os.path.join(SAIDA, f'amostras_{c}.png'), grade)
    print(f'[COLETA] total {sum(cont.values())} frames: {cont} -> {raiz}')


if __name__ == '__main__':
    main()
