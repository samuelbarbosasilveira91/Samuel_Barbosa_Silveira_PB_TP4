"""
treinar_cnn.py - CNN (TensorFlow/Keras) para estados da via no MetaDrive (TP4, item 5)

Treina duas vezes a mesma arquitetura (mesma semente e mesma divisao):
  (1) SEM augmentation   (2) COM augmentation: rotacao +-15 graus, zoom 0.2, flip horizontal
Arquitetura: [Conv-BN-ReLU-MaxPool] x3 (32/64/128) -> GAP -> Dense128-BN-ReLU -> Dropout(0.5) -> softmax(3)
Saidas: curvas_acuracia_perda.png, matrizes_confusao.png, metricas_cnn.json, relatorio_cnn.txt
Uso:   ~/venv_tp4/bin/python treinar_cnn.py [--epocas 40]
"""
import argparse
import json
import os

os.environ.setdefault('TF_CPP_MIN_LOG_LEVEL', '2')
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import tensorflow as tf
from sklearn.metrics import classification_report, confusion_matrix
from sklearn.model_selection import train_test_split
from tensorflow.keras import layers, models

SAIDA = '/media/sf_TP3/TP4/resultados/metadrive'
CLASSES = ['via_livre', 'obstaculo', 'cruzamento']
H, W = 64, 64  # quadros BEV 128x128 reduzidos para 64x64 (CPU da VM)


def carregar():
    import cv2
    X, y = [], []
    for i, c in enumerate(CLASSES):
        pasta = os.path.join(SAIDA, 'dataset', c)
        for arq in sorted(os.listdir(pasta)):
            img = cv2.imread(os.path.join(pasta, arq))
            if img is None:
                continue
            X.append(cv2.cvtColor(cv2.resize(img, (W, H)), cv2.COLOR_BGR2RGB))
            y.append(i)
    return np.array(X, np.uint8), np.array(y)


def criar_modelo(augment):
    entrada = layers.Input((H, W, 3))
    x = layers.Rescaling(1 / 255.0)(entrada)
    if augment:
        x = layers.RandomRotation(15 / 360.0, fill_mode='nearest')(x)   # +-15 graus
        x = layers.RandomZoom(0.2, fill_mode='nearest')(x)
        x = layers.RandomFlip('horizontal')(x)
    for f in (32, 64, 128):
        x = layers.Conv2D(f, 3, padding='same', use_bias=False)(x)
        x = layers.BatchNormalization(momentum=0.9)(x)
        x = layers.ReLU()(x)
        x = layers.Conv2D(f, 3, padding='same', use_bias=False)(x)
        x = layers.BatchNormalization(momentum=0.9)(x)
        x = layers.ReLU()(x)
        x = layers.MaxPooling2D()(x)
    x = layers.GlobalAveragePooling2D()(x)
    x = layers.Dense(128, use_bias=False)(x)
    x = layers.BatchNormalization(momentum=0.9)(x)
    x = layers.ReLU()(x)
    x = layers.Dropout(0.5)(x)
    saida = layers.Dense(len(CLASSES), activation='softmax')(x)
    m = models.Model(entrada, saida, name='cnn_aug' if augment else 'cnn_sem_aug')
    m.compile(optimizer=tf.keras.optimizers.Adam(1e-3), loss='sparse_categorical_crossentropy', metrics=['accuracy'])
    return m


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--epocas', type=int, default=30)
    ap.add_argument('--lote', type=int, default=32)
    a = ap.parse_args()

    X, y = carregar()
    print(f'[CNN] dataset: {len(X)} imagens | por classe: {np.bincount(y).tolist()}')
    Xtr, Xtmp, ytr, ytmp = train_test_split(X, y, test_size=0.30, stratify=y, random_state=42)
    Xva, Xte, yva, yte = train_test_split(Xtmp, ytmp, test_size=0.50, stratify=ytmp, random_state=42)
    print(f'[CNN] treino {len(Xtr)} | validacao {len(Xva)} | teste {len(Xte)}')

    hist, res, cms = {}, {}, {}
    for aug in (False, True):
        nome = 'com_augmentation' if aug else 'sem_augmentation'
        tf.keras.utils.set_random_seed(7)
        m = criar_modelo(aug)
        if not aug:
            m.summary(print_fn=lambda s: print('   ' + s))
        h = m.fit(Xtr, ytr, validation_data=(Xva, yva), epochs=a.epocas, batch_size=a.lote, verbose=2)
        hist[nome] = h.history
        perda, acc = m.evaluate(Xte, yte, verbose=0)
        pred = m.predict(Xte, verbose=0).argmax(1)
        cms[nome] = confusion_matrix(yte, pred, labels=range(3))
        tr_acc = h.history['accuracy'][-5:]
        va_acc = h.history['val_accuracy'][-5:]
        res[nome] = dict(
            acuracia_teste=float(acc), perda_teste=float(perda),
            acuracia_treino_final=float(np.mean(tr_acc)), acuracia_val_final=float(np.mean(va_acc)),
            melhor_acuracia_val=float(max(h.history['val_accuracy'])),
            perda_val_final=float(np.mean(h.history['val_loss'][-5:])),
            gap_treino_val=float(np.mean(tr_acc) - np.mean(va_acc)),
            relatorio=classification_report(yte, pred, target_names=CLASSES, digits=3, zero_division=0),
        )
        m.save(os.path.join(SAIDA, f'modelo_{nome}.keras'))
        print(f'[CNN] {nome}: acuracia teste = {acc:.3f} | gap treino-val = {res[nome]["gap_treino_val"]:.3f}')

    # ---------- curvas ----------
    fig, ax = plt.subplots(1, 2, figsize=(13, 4.8))
    cores = {'sem_augmentation': '#d62728', 'com_augmentation': '#1f77b4'}
    for nome, hh in hist.items():
        ep = np.arange(1, len(hh['accuracy']) + 1)
        rot = 'sem aug.' if nome.startswith('sem') else 'com aug.'
        ax[0].plot(ep, hh['accuracy'], '--', color=cores[nome], alpha=.7, label=f'treino ({rot})')
        ax[0].plot(ep, hh['val_accuracy'], '-', color=cores[nome], lw=2, label=f'validacao ({rot})')
        ax[1].plot(ep, hh['loss'], '--', color=cores[nome], alpha=.7, label=f'treino ({rot})')
        ax[1].plot(ep, hh['val_loss'], '-', color=cores[nome], lw=2, label=f'validacao ({rot})')
    ax[0].set(title='Acuracia por epoca', xlabel='epoca', ylabel='acuracia', ylim=(0, 1.02))
    ax[1].set(title='Perda (cross-entropy) por epoca', xlabel='epoca', ylabel='perda')
    ax[1].set_ylim(0, min(3.0, ax[1].get_ylim()[1]))
    for x in ax:
        x.grid(alpha=.3)
        x.legend(fontsize=8)
    fig.suptitle('CNN MetaDrive (via livre / obstaculo / cruzamento): com vs sem data augmentation')
    fig.tight_layout()
    fig.savefig(os.path.join(SAIDA, 'curvas_acuracia_perda.png'), dpi=130)

    fig, ax = plt.subplots(1, 2, figsize=(10, 4.2))
    for x, (nome, cm) in zip(ax, cms.items()):
        x.imshow(cm, cmap='Blues')
        for i in range(3):
            for j in range(3):
                x.text(j, i, cm[i, j], ha='center', va='center', color='white' if cm[i, j] > cm.max() / 2 else 'black')
        x.set_xticks(range(3), CLASSES, rotation=20)
        x.set_yticks(range(3), CLASSES)
        x.set(title=f'{nome.replace("_", " ")} (teste: {res[nome]["acuracia_teste"]:.1%})', xlabel='previsto',
              ylabel='real')
    fig.tight_layout()
    fig.savefig(os.path.join(SAIDA, 'matrizes_confusao.png'), dpi=130)

    s, c = res['sem_augmentation'], res['com_augmentation']
    with open(os.path.join(SAIDA, 'metricas_cnn.json'), 'w') as f:
        json.dump({k: {kk: vv for kk, vv in v.items() if kk != 'relatorio'} for k, v in res.items()}, f, indent=2)
    with open(os.path.join(SAIDA, 'relatorio_cnn.txt'), 'w') as f:
        f.write(f'Dataset: {len(X)} imagens {np.bincount(y).tolist()} | treino {len(Xtr)} val {len(Xva)} teste {len(Xte)}\n')
        f.write(f'Epocas: {a.epocas} | lote {a.lote} | Adam 1e-3\n\n')
        for nome in res:
            r = res[nome]
            f.write(f'== {nome} ==\nacuracia teste {r["acuracia_teste"]:.3f} | perda teste {r["perda_teste"]:.3f}\n'
                    f'acuracia treino (5 ult.) {r["acuracia_treino_final"]:.3f} | val {r["acuracia_val_final"]:.3f} | '
                    f'gap {r["gap_treino_val"]:.3f} | melhor val {r["melhor_acuracia_val"]:.3f}\n{r["relatorio"]}\n')
        f.write(f'Ganho de generalizacao (acuracia de teste): {100 * (c["acuracia_teste"] - s["acuracia_teste"]):+.1f} p.p.\n')
        f.write(f'Reducao do gap treino-validacao: {s["gap_treino_val"]:.3f} -> {c["gap_treino_val"]:.3f}\n')
    print(open(os.path.join(SAIDA, 'relatorio_cnn.txt')).read())


if __name__ == '__main__':
    main()
