"""comum.py - criacao do ambiente MetaDrive com camera RGB e funcoes de 'verdade de campo' (TP4)."""
import os

import numpy as np

SAIDA = '/media/sf_TP3/TP4/resultados/metadrive'
TRIANGULO_PX = int(os.environ.get('TP4_TRIANGULO_PX', '64'))
os.makedirs(SAIDA, exist_ok=True)


def _render_leve():
    """A VM nao tem GPU: renderizacao por software (llvmpipe). Desliga MSAA 8x do MetaDrive."""
    os.environ.setdefault('LIBGL_ALWAYS_SOFTWARE', '1')
    os.environ.setdefault('LP_NUM_THREADS', '4')  # deixa CPU livre para o resto da VM
    import metadrive.engine.core.engine_core  # noqa: F401  (carrega a config padrao do panda3d primeiro)
    from panda3d.core import loadPrcFileData
    loadPrcFileData('', 'framebuffer-multisample 0')
    loadPrcFileData('', 'multisamples 0')
    # terreno mais leve: triangulos maiores na malha do ShaderTerrainMesh e texturas sem filtro anisotropico
    from metadrive.engine.core import terrain as T
    from panda3d.core import Texture
    if not getattr(T.Terrain, '_tp4_leve', False):
        orig_mesh = T.Terrain._generate_mesh_vis_terrain
        orig_tex = T.Terrain._load_mesh_terrain_textures

        def mesh_leve(self, size, heightfield, attribute_tex, target_triangle_width=10, engine=None):
            return orig_mesh(self, size, heightfield, attribute_tex, target_triangle_width=TRIANGULO_PX, engine=engine)

        def tex_leve(self, engine, anisotropic_degree=16, filter_type=None):
            return orig_tex(self, engine, anisotropic_degree=1, filter_type=Texture.FTLinear)

        T.Terrain._generate_mesh_vis_terrain = mesh_leve
        T.Terrain._load_mesh_terrain_textures = tex_leve
        T.Terrain._tp4_leve = True


def criar_env(mapa='SSS', seed=0, n_cenarios=10, trafego=0.0, acidentes=0.0, w=400, h=225):
    """Ambiente MetaDrive com camera RGB sintetica e o carro dirigido pela politica IDM."""
    _render_leve()
    from metadrive.component.sensors.rgb_camera import RGBCamera
    from metadrive.envs.metadrive_env import MetaDriveEnv
    from metadrive.policy.idm_policy import IDMPolicy
    cfg = dict(
        use_render=False,
        image_observation=True,
        norm_pixel=False,
        stack_size=1,
        sensors={'rgb_camera': (RGBCamera, w, h)},
        vehicle_config=dict(image_source='rgb_camera'),
        map=mapa,
        start_seed=seed,
        num_scenarios=n_cenarios,
        traffic_density=trafego,
        accident_prob=acidentes,
        agent_policy=IDMPolicy,
        horizon=1500,
        log_level=50,
        # cenario leve para renderizacao por software na VM
        show_terrain=True,  # no MetaDrive 0.4 a pista e as faixas sao desenhadas pelo shader do terreno
        show_skybox=False,
        multi_thread_render=False,
        show_interface=False,
        window_size=(100, 75),  # janela offscreen principal minima: so a camera do carro importa
        show_logo=False,
        show_fps=False,
    )
    return MetaDriveEnv(cfg)


def frame_bgr(obs, cor_rgb=False):
    """Extrai o frame da camera (uint8). Se a camera entregar RGB, converte para BGR (OpenCV)."""
    img = obs['image']
    if img.ndim == 4:
        img = img[..., -1]
    img = np.ascontiguousarray(img).astype(np.uint8)
    if cor_rgb:
        img = img[..., ::-1].copy()
    return img


def objeto_a_frente(env, alcance=(3.0, 28.0), largura=2.6):
    """Distancia do objeto (veiculo, cone, triangulo...) mais proximo a frente do ego, ou None."""
    ego = env.agent
    pos = np.array(ego.position[:2], dtype=float)
    hd = float(ego.heading_theta)
    c, s = np.cos(-hd), np.sin(-hd)
    melhor = None
    try:
        objetos = env.engine.get_objects()
    except Exception:  # noqa: BLE001
        return None
    for obj in objetos.values():
        if obj is ego:
            continue
        try:
            p = np.array(obj.position[:2], dtype=float)
        except Exception:  # noqa: BLE001
            continue
        d = p - pos
        x = c * d[0] - s * d[1]
        y = s * d[0] + c * d[1]
        if alcance[0] < x < alcance[1] and abs(y) < largura:
            melhor = x if melhor is None else min(melhor, x)
    return melhor


def _no_de_cruzamento(no):
    # Nos dos blocos procedurais do MetaDrive levam a letra do bloco: X = cruzamento, T = em T
    return isinstance(no, str) and ('X' in no or 'T' in no)


def perto_de_cruzamento(env, antecedencia=30.0):
    """True se o ego esta dentro de um cruzamento ou a menos de `antecedencia` m dele."""
    ego = env.agent
    try:
        ini, fim, _ = ego.lane_index
    except Exception:  # noqa: BLE001
        return False
    if _no_de_cruzamento(ini) or _no_de_cruzamento(fim):
        return True
    try:
        rota = list(ego.navigation.checkpoints)
        if fim in rota:
            k = rota.index(fim)
            if k + 1 < len(rota) and _no_de_cruzamento(rota[k + 1]):
                lane = ego.lane
                longi, _ = lane.local_coordinates(ego.position)
                return (lane.length - longi) < antecedencia
    except Exception:  # noqa: BLE001
        pass
    return False


# ======================= Camera sintetica BEV (top-down) =======================
# Na VM (sem GPU) a camera RGB 3D do MetaDrive leva de 10 a 90 s por quadro (shader do terreno em llvmpipe)
# e chega a congelar a VM. Por isso o pipeline usa a camera sintetica BEV do MetaDrive (renderizador
# top-down em pygame): vista de cima centrada no carro, com o carro sempre apontando para cima.
BEV_PX = 320          # tamanho do quadro BEV (px)
BEV_ESCALA = 6        # px por metro -> 320 px = 53 m de alcance


def criar_env_bev(mapa='SSS', seed=0, n_cenarios=1, trafego=0.0, acidentes=0.0):
    os.environ.setdefault('SDL_VIDEODRIVER', 'dummy')
    from metadrive.envs.metadrive_env import MetaDriveEnv
    from metadrive.policy.idm_policy import IDMPolicy
    return MetaDriveEnv(dict(use_render=False, map=mapa, start_seed=seed, num_scenarios=n_cenarios,
                             traffic_density=trafego, accident_prob=acidentes, agent_policy=IDMPolicy,
                             horizon=1500, log_level=50))


def quadro_bev(env, px=BEV_PX):
    """Quadro BGR (px x px) da camera BEV semantica do MetaDrive, centrada no ego e com o ego para cima."""
    import cv2
    img = env.render(mode='topdown', window=False, target_agent_heading_up=True, film_size=(1600, 1600),
                     screen_size=(px, px), scaling=BEV_ESCALA, num_stack=1, draw_contour=True, semantic_map=True)
    return cv2.cvtColor(np.ascontiguousarray(img), cv2.COLOR_RGB2BGR)
