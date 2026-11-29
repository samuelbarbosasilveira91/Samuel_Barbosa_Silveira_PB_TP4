"""
faixas_formas.py - Pipeline de percepcao veicular no MetaDrive (TP4, item 4)

Entrada: quadros da camera sintetica BEV (vista de cima) do MetaDrive, centrada no carro ego.
(A) Faixas: (a) HSV + mascara de cor das marcacoes -> (b) Canny -> (c) HoughLinesP ->
    agrupamento das linhas pela posicao lateral -> faixa do ego (linha esquerda/direita) ->
    ajuste polinomial e sobreposicao da faixa no quadro.
(B) Formas geometricas (sinalizacao): HoughCircles (placas circulares) + Harris Corner (vertices de
    placas triangulares/octogonais e dos cones/triangulos de acidente do MetaDrive) + approxPolyDP.
    O MetaDrive nao tem placas de transito: placas sinteticas (circulo, triangulo, octogono) sao
    desenhadas na margem da via para validar os detectores.

Uso: ~/venv_tp4/bin/python faixas_formas.py
Saidas em /media/sf_TP3/TP4/resultados/metadrive
"""
import os
import time

import cv2
import numpy as np

from comum import BEV_PX, SAIDA, criar_env_bev, objeto_a_frente, quadro_bev

EGO = (BEV_PX // 2, BEV_PX // 2)


# =========================== (A) FAIXAS ===========================
def mascara_faixas(bgr):
    """Marcacoes de faixa: cinza escuro/preto com baixa saturacao (pista = cinza claro, fundo = branco)."""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    neutro = cv2.inRange(hsv, (0, 0, 0), (180, 50, 175))        # S baixo e V < 175 -> linhas
    # veiculos (inclusive o ego) sao coloridos, mas tem contorno escuro: remove o contorno dilatando a cor
    colorido = cv2.dilate(cv2.inRange(hsv, (0, 60, 40), (180, 255, 255)), np.ones((7, 7), np.uint8))
    m = cv2.bitwise_and(neutro, cv2.bitwise_not(colorido))
    # tira o ego e veiculos (coloridos) e pequenos ruidos
    return cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((2, 2), np.uint8))


def detectar_faixas(bgr):
    h, w = bgr.shape[:2]
    mascara = mascara_faixas(bgr)                                     # (a) HSV
    bordas = cv2.Canny(cv2.GaussianBlur(mascara, (3, 3), 0), 50, 150)  # (b) Canny
    linhas = cv2.HoughLinesP(bordas, 1, np.pi / 180, threshold=18,      # (c) Hough
                             minLineLength=18, maxLineGap=30)
    saida = bgr.copy()
    segs = []
    if linhas is not None:
        for x1, y1, x2, y2 in linhas.reshape(-1, 4):
            ang = abs(np.degrees(np.arctan2(y2 - y1, x2 - x1)))
            if 55 < ang < 125:                       # direcao da via (ego aponta para cima)
                segs.append((x1, y1, x2, y2))
                cv2.line(saida, (x1, y1), (x2, y2), (0, 200, 255), 1)
    # base das linhas da faixa do ego: segmentos de Hough perto da linha do carro (y do ego +- 45 px)
    perto = [s for s in segs if min(s[1], s[3]) < EGO[1] + 45 and max(s[1], s[3]) > EGO[1] - 45]
    xs_base = [(s[0] + s[2]) / 2 for s in perto]
    esq = [x for x in xs_base if x < EGO[0] - 6]
    dir_ = [x for x in xs_base if x > EGO[0] + 6]
    base_e = max(esq) if esq else None
    base_d = min(dir_) if dir_ else None

    def curva(x0):
        """Janelas deslizantes na mascara a partir da base (para cima e para baixo) + ajuste polinomial."""
        if x0 is None:
            return None
        ys, xs = [], []
        for passo in (-1, 1):
            x, dx = float(x0), 0.0
            for k in range(0, h // 2, 8):
                y0 = EGO[1] + passo * k
                ya, yb = sorted((y0, y0 + passo * 8))
                ya, yb = max(ya, 0), min(yb, h)
                xp = x + dx                                   # previsao pela inclinacao da linha
                xa, xb = int(max(xp - 6, 0)), int(min(xp + 6, w))
                pts = np.nonzero(mascara[ya:yb, xa:xb])
                if len(pts[0]) >= 2:
                    xn = xa + float(np.mean(pts[1]))
                    dx = 0.7 * dx + 0.3 * (xn - x) if k else 0.0
                    x = xn
                    ys += list(ya + pts[0])
                    xs += list(xa + pts[1])
                else:
                    x = xp                                    # falha da tracejada: segue a previsao
        if len(ys) < 10:
            return None
        p = np.polyfit(ys, xs, 2 if (max(ys) - min(ys)) > 120 else 1)
        yy = np.arange(min(ys), max(ys) + 1)
        return np.stack([np.polyval(p, yy), yy], 1).astype(np.int32)

    ce, cd = curva(base_e), curva(base_d)
    if ce is not None and cd is not None:
        camada = saida.copy()
        cv2.fillPoly(camada, [np.vstack([ce, cd[::-1]])], (0, 190, 0))
        saida = cv2.addWeighted(camada, 0.35, saida, 0.65, 0)
    for c, cor in ((ce, (255, 80, 0)), (cd, (0, 0, 255))):
        if c is not None:
            cv2.polylines(saida, [c], False, cor, 3)
    cv2.putText(saida, f'Hough: {len(segs)} seg. | faixa esq {"ok" if ce is not None else "-"} '
                       f'dir {"ok" if cd is not None else "-"}', (6, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (0, 0, 0), 1)
    return saida, mascara, bordas, (ce is not None, cd is not None)


def rotular(im, t):
    if im.ndim == 2:
        im = cv2.cvtColor(im, cv2.COLOR_GRAY2BGR)
    im = cv2.copyMakeBorder(im, 26, 0, 0, 0, cv2.BORDER_CONSTANT, value=(40, 40, 40))
    cv2.putText(im, t, (6, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (255, 255, 255), 1)
    return cv2.copyMakeBorder(im, 2, 2, 2, 2, cv2.BORDER_CONSTANT, value=(255, 255, 255))


def mosaico(imgs, titulos, colunas=4):
    b = [rotular(i, t) for i, t in zip(imgs, titulos)]
    linhas = [np.hstack(b[i:i + colunas]) for i in range(0, len(b), colunas)]
    return np.vstack(linhas)


# =========================== (B) FORMAS ===========================
def inserir_placas(bgr):
    """Placas sinteticas na margem da via (o MetaDrive nao tem placas de transito)."""
    img = bgr.copy()
    h, w = img.shape[:2]
    cx, cy, r = int(w * 0.86), int(h * 0.22), 17                      # circular: limite 40
    cv2.circle(img, (cx, cy), r, (0, 0, 220), -1)
    cv2.circle(img, (cx, cy), int(r * 0.7), (255, 255, 255), -1)
    cv2.putText(img, '40', (cx - 9, cy + 5), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (0, 0, 0), 1)
    tx, ty = int(w * 0.12), int(h * 0.30)                              # triangular: advertencia
    cv2.fillPoly(img, [np.array([[tx, ty - 20], [tx - 21, ty + 16], [tx + 21, ty + 16]], np.int32)], (0, 0, 220))
    cv2.fillPoly(img, [np.array([[tx, ty - 8], [tx - 11, ty + 10], [tx + 11, ty + 10]], np.int32)], (255, 255, 255))
    ox, oy, ro = int(w * 0.86), int(h * 0.72), 17                     # octogonal: PARE
    octo = np.array([[ox + ro * np.cos(np.pi / 8 + k * np.pi / 4), oy + ro * np.sin(np.pi / 8 + k * np.pi / 4)]
                     for k in range(8)], np.int32)
    cv2.fillPoly(img, [octo], (0, 0, 200))
    cv2.putText(img, 'PARE', (ox - 14, oy + 4), cv2.FONT_HERSHEY_SIMPLEX, 0.3, (255, 255, 255), 1)
    return img


def detectar_formas(bgr):
    saida = bgr.copy()
    cinza = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    sinal = cv2.inRange(hsv, (0, 110, 90), (12, 255, 255)) | cv2.inRange(hsv, (165, 110, 90), (180, 255, 255))
    sinal = cv2.morphologyEx(sinal, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))

    harris = cv2.cornerHarris(np.float32(cinza), 2, 3, 0.04)
    cantos = cv2.dilate(harris, None) > 0.05 * harris.max()

    circ = cv2.HoughCircles(cv2.medianBlur(cv2.bitwise_and(cinza, cinza, mask=sinal), 5), cv2.HOUGH_GRADIENT,
                            dp=1.2, minDist=25, param1=120, param2=16, minRadius=8, maxRadius=40)
    circ = [] if circ is None else np.round(circ[0]).astype(int)

    formas, n_circ = [], 0
    contornos, _ = cv2.findContours(sinal, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    for c in contornos:
        area = cv2.contourArea(c)
        if area < 60:
            continue
        peri = cv2.arcLength(c, True)
        apx = cv2.approxPolyDP(c, 0.03 * peri, True)
        x, y, bw, bh = cv2.boundingRect(c)
        (cx, cy), raio = cv2.minEnclosingCircle(c)
        n_h = int(np.count_nonzero(cantos[y:y + bh, x:x + bw]))
        # HoughCircle que coincide com o contorno (centro e raio compativeis)
        hc = [k for k in circ if np.hypot(k[0] - cx, k[1] - cy) < 0.3 * raio and 0.5 * raio < k[2] < 1.2 * raio]
        cheio = area / (np.pi * raio * raio + 1e-6)   # circulo ~1,00 | octogono regular ~0,90
        if len(apx) == 3:
            nome = 'triangulo'
        elif hc and cheio > 0.92:
            nome = 'circulo'
        elif 7 <= len(apx) <= 10:
            nome = 'octogono'
        elif hc:
            nome = 'circulo'
        else:
            nome = f'{len(apx)} vertices'
        formas.append(nome)
        if nome == 'circulo':
            k = hc[0]
            cv2.circle(saida, (k[0], k[1]), k[2] + 3, (0, 200, 0), 2)
            n_circ += 1
        else:
            cv2.drawContours(saida, [apx], -1, (255, 0, 255), 2)
        cv2.putText(saida, f'{nome}', (max(0, x - 8), max(10, y - 5)), cv2.FONT_HERSHEY_SIMPLEX, 0.38,
                    (0, 140, 0) if nome == 'circulo' else (160, 0, 160), 1)
        cv2.putText(saida, f'Harris {n_h}', (max(0, x - 8), min(saida.shape[0] - 3, y + bh + 12)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.33, (0, 0, 160), 1)
    # objetos de acidente do MetaDrive (cones/triangulos/barreiras) = cantos de Harris fora da sinalizacao
    obj = cantos & (sinal == 0) & (cv2.inRange(hsv, (0, 60, 40), (180, 255, 255)) > 0)
    saida[cantos] = (0, 0, 255)
    cv2.putText(saida, f'circulos {n_circ} | poligonos {len(formas)} | Harris {int(cantos.sum())}px',
                (6, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 0, 0), 1)
    return saida, sinal, formas, int(obj.sum())


# =========================== EXECUCAO ===========================
def main():
    # ---------- (A) faixas: via com retas e curvas ----------
    t0 = time.time()
    env = criar_env_bev(mapa='SCSCS', seed=3, trafego=0.05)
    env.reset()
    video = cv2.VideoWriter(os.path.join(SAIDA, 'faixas_detectadas.mp4'), cv2.VideoWriter_fourcc(*'mp4v'), 10,
                            (BEV_PX, BEV_PX))
    total = ok_e = ok_d = 0
    exemplos = []
    for i in range(420):
        _, _, term, trunc, _ = env.step([0, 0])
        if term or trunc:
            break
        if i < 5:
            continue
        bgr = quadro_bev(env)
        res, masc, bordas, (e, d) = detectar_faixas(bgr)
        video.write(res)
        total += 1
        ok_e += e
        ok_d += d
        if i in (40, 140, 240, 340):
            exemplos.append((i, bgr, masc, bordas, res))
    video.release()
    env.close()
    for k, (i, bgr, masc, bordas, res) in enumerate(exemplos):
        cv2.imwrite(os.path.join(SAIDA, f'faixas_mosaico_{k}.png'),
                    mosaico([bgr, masc, bordas, res], ['(1) camera BEV MetaDrive', '(a) mascara HSV',
                                                      '(b) Canny', '(c) Hough + faixa do ego']))
    print(f'[FAIXAS] {total} quadros em {time.time() - t0:.1f}s | faixa esquerda detectada em '
          f'{100 * ok_e / max(total, 1):.0f}% | direita em {100 * ok_d / max(total, 1):.0f}% dos quadros', flush=True)

    # ---------- (B) formas: via com acidentes (cones, triangulos, barreiras) + placas sinteticas ----------
    env = criar_env_bev(mapa='SSS', seed=11, trafego=0.05, acidentes=1.0)
    env.reset()
    salvos, prox = 0, 0
    for i in range(500):
        _, _, term, trunc, _ = env.step([0, 0])
        if term or trunc:
            env.reset()
            continue
        d = objeto_a_frente(env, alcance=(5.0, 25.0), largura=6.0)
        if d is not None and i >= prox and salvos < 4:
            bgr = inserir_placas(quadro_bev(env))
            res, sinal, formas, n_obj = detectar_formas(bgr)
            hr = cv2.cornerHarris(np.float32(cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)), 2, 3, 0.04)
            hr = cv2.normalize(np.maximum(hr, 0) ** 0.5, None, 0, 255, cv2.NORM_MINMAX).astype(np.uint8)
            hr = cv2.applyColorMap(cv2.dilate(hr, None), cv2.COLORMAP_JET)
            cv2.imwrite(os.path.join(SAIDA, f'formas_{salvos}.png'),
                        mosaico([bgr, sinal, hr, res], ['(1) BEV + placas sinteticas', '(2) mascara HSV vermelho',
                                                        '(3) resposta Harris', '(4) HoughCircles + Harris']))
            print(f'[FORMAS] passo {i}: objeto a {d:.1f} m | formas: {formas} | cantos Harris em objetos: {n_obj}px',
                  flush=True)
            salvos += 1
            prox = i + 25
    env.close()
    print(f'[FORMAS] {salvos} quadros salvos | total {time.time() - t0:.1f}s')


if __name__ == '__main__':
    main()
