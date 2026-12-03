"""Projecao do alvo detectado no terreno — puro, sem ROS (issue #84, decisao do pesquisador em #46).

Dado o quadro de uma confirmacao (pose do drone + caixa do alvo no pixel) e os intrinsecos da camera de
`config/sim.yaml`, devolve onde esse alvo esta no mundo: o raio que passa pelo PE da caixa (centro-inferior)
e interceptado com o heightmap do terreno. A distancia desse ponto a vitima mais proxima (e nao a do drone)
e o criterio "confirmacao verdadeira projetada" da re-pontuacao suplementar da c01.

Convencoes
----------
* Mundo do Isaac (= frame local do PX4): x, y, z com z para cima; `yaw_deg` anti-horario a partir de +x
  (e o `pose.yaw_deg` gravado nas evidencias). Sem rolagem/arfagem do drone (so x, y, z, yaw sao gravados):
  vale a hipotese de drone nivelado, que e a do voo pairado em que o agente chama a percepcao.
* Corpo do drone: x frente, y esquerda, z cima. `sensors.camera.position` e o deslocamento da lente nesse
  corpo; `pitch_down_deg` inclina o eixo optico para baixo em torno de y.
* Camera optica: x direita, y para baixo, z frente; pixel (u, v) com origem no canto superior esquerdo,
  pinhole sem distorcao, ponto principal no centro da imagem, `fx = f / abertura_h * largura` (mm cancelam).

Interpolacao do heightmap: copia de `apps/isaac_app/standalone/scenario_people.terrain_z` (o pacote ROS nao
importa `apps/`; regra R2 de `docs`/`regras-arquitetura.md`). `tests/test_projecao_alvo.py` fixa a
paridade das duas funcoes: mudou uma, muda a outra.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Mapping, Sequence

# Vocabulario da classificacao por alvo (a ordem de `CLASSES` e a das colunas dos CSV).
VERDADEIRA_PROJETADA = "verdadeira_projetada"
PEDESTRE_PROVAVEL = "pedestre_provavel"
FALSO_POSITIVO_PROJETADO = "falso_positivo_projetado"
AMBIGUO = "ambiguo"
SEM_PROJECAO = "sem_projecao"
CLASSES = (VERDADEIRA_PROJETADA, PEDESTRE_PROVAVEL, FALSO_POSITIVO_PROJETADO, AMBIGUO, SEM_PROJECAO)
CLASSES_PONTUAVEIS = (VERDADEIRA_PROJETADA, PEDESTRE_PROVAVEL, FALSO_POSITIVO_PROJETADO)

# Motivos de ambiguidade (campo `ambiguo` das linhas).
AMBIGUO_SEM_CAIXA = "sem_caixa"
AMBIGUO_CAIXAS_MULTIPLAS = "caixas_multiplas"

RAIO_ALVO_PADRAO_M = 3.0
RAIO_PEDESTRE_M = 2.0
ALCANCE_MAX_M = 200.0   # `clipping_range_m` da camera no sim.yaml
TOL_BISSECAO_M = 1e-3
FOLGA_BORDA_PX = 2.0    # caixa cujo pe esta a <= 2 px da borda inferior do quadro esta truncada

Vec3 = tuple[float, float, float]
_CHAVES_CAMERA = ("width", "height", "focal_length_mm", "horizontal_aperture_mm", "vertical_aperture_mm",
                  "position", "pitch_down_deg")


@dataclass(frozen=True)
class CameraPinhole:
    """Intrinsecos (pixels) e montagem da camera no corpo do drone."""
    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float
    offset_corpo: Vec3          # lente no corpo (frente, esquerda, cima), m
    pitch_down_deg: float


def camera_de_sim_cfg(camera: Mapping[str, Any]) -> CameraPinhole:
    """Modelo pinhole a partir do dicionario `sensors.camera` do sim.yaml (nao le arquivo)."""
    faltam = [k for k in _CHAVES_CAMERA if camera.get(k) is None]
    if faltam:
        raise ValueError(f"sensors.camera sem {faltam}")
    w, h = int(camera["width"]), int(camera["height"])
    f, ah, av = (float(camera[k]) for k in ("focal_length_mm", "horizontal_aperture_mm", "vertical_aperture_mm"))
    pos = camera["position"]
    if w <= 0 or h <= 0 or f <= 0 or ah <= 0 or av <= 0 or len(pos) != 3:
        raise ValueError("sensors.camera com dimensao/focal/abertura invalida ou position != [x, y, z]")
    return CameraPinhole(w, h, f / ah * w, f / av * h, w / 2.0, h / 2.0,
                         (float(pos[0]), float(pos[1]), float(pos[2])), float(camera["pitch_down_deg"]))


def pe_da_caixa(bbox_xyxy: Sequence[float]) -> tuple[float, float]:
    """Pixel do pe do alvo: centro-inferior da caixa (x1+x2)/2, y2."""
    x1, y1, x2, y2 = (float(v) for v in bbox_xyxy)
    return (x1 + x2) / 2.0, max(y1, y2)


def caixa_truncada_embaixo(cam: CameraPinhole, bbox_xyxy: Sequence[float]) -> bool:
    """O pe esta na borda inferior do quadro: o pe real esta abaixo/mais perto, a projecao superestima a distancia."""
    return pe_da_caixa(bbox_xyxy)[1] >= cam.height - FOLGA_BORDA_PX


def _rot_yaw(yaw_deg: float, x: float, y: float) -> tuple[float, float]:
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return c * x - s * y, s * x + c * y


def raio_do_pixel(cam: CameraPinhole, pose: Mapping[str, float], u: float, v: float) -> tuple[Vec3, Vec3]:
    """(origem, direcao unitaria) no mundo do raio que passa pelo pixel (u, v) com o drone em `pose`.

    `pose`: x, y, z (m) e yaw_deg. Pose da camera = pose do drone + deslocamento (girado pelo yaw) e eixos da
    camera = corpo com pitch para baixo.
    """
    p = math.radians(cam.pitch_down_deg)
    frente = (math.cos(p), 0.0, -math.sin(p))   # eixo optico no corpo
    direita = (0.0, -1.0, 0.0)
    baixo = (-math.sin(p), 0.0, -math.cos(p))
    a, b = (u - cam.cx) / cam.fx, (v - cam.cy) / cam.fy
    corpo = tuple(a * direita[i] + b * baixo[i] + frente[i] for i in range(3))
    dx, dy = _rot_yaw(pose["yaw_deg"], corpo[0], corpo[1])
    n = math.sqrt(dx * dx + dy * dy + corpo[2] ** 2)
    ox, oy = _rot_yaw(pose["yaw_deg"], cam.offset_corpo[0], cam.offset_corpo[1])
    origem = (pose["x"] + ox, pose["y"] + oy, pose["z"] + cam.offset_corpo[2])
    return origem, (dx / n, dy / n, corpo[2] / n)


def _valor_na_celula(hm: Mapping[str, Any], i: int, j: int, x: float, y: float) -> float | None:
    """Bilinear DENTRO da celula (i, j) avaliada em (x, y); `None` se a celula sai da grade ou tem canto invalido."""
    if i < 0 or j < 0 or i + 1 >= hm["nx"] or j + 1 >= hm["ny"]:
        return None
    z, nx = hm["z"], hm["nx"]
    q = (z[j * nx + i], z[j * nx + i + 1], z[(j + 1) * nx + i], z[(j + 1) * nx + i + 1])
    if any(val is None for val in q):
        return None
    tx = (x - hm["x0"]) / hm["step"] - i
    ty = (y - hm["y0"]) / hm["step"] - j
    return (q[0] * (1 - tx) + q[1] * tx) * (1 - ty) + (q[2] * (1 - tx) + q[3] * tx) * ty


def altura_terreno(hm: Mapping[str, Any] | None, x: float, y: float) -> float | None:
    """Altura do solo em (x, y) por interpolacao bilinear; `None` fora da grade ou em celula invalida (buraco).

    Mesma regra de `scenario_people.terrain_z` COM heightmap (a parte sem mapa nao existe aqui: sem heightmap
    nao ha projecao).
    """
    i = int(math.floor((x - hm["x0"]) / hm["step"]))
    j = int(math.floor((y - hm["y0"]) / hm["step"]))
    return _valor_na_celula(hm, i, j, x, y)


def _quebras_por_celula(hm: Mapping[str, Any], o: Vec3, d: Vec3, alcance_m: float) -> list[float]:
    """Parametros t em [0, alcance] em que o raio cruza uma linha da grade (x ou y): entre dois consecutivos o
    raio fica numa unica celula."""
    ts = {0.0, alcance_m}
    for eixo, origem_grade, n in ((0, hm["x0"], hm["nx"]), (1, hm["y0"], hm["ny"])):
        if abs(d[eixo]) < 1e-12:
            continue
        f0 = (o[eixo] - origem_grade) / hm["step"]
        f1 = f0 + d[eixo] * alcance_m / hm["step"]
        for k in range(max(0, math.ceil(min(f0, f1))), min(n - 1, math.floor(max(f0, f1))) + 1):
            t = (origem_grade + k * hm["step"] - o[eixo]) / d[eixo]
            if 0.0 < t < alcance_m:
                ts.add(t)
    return sorted(ts)


def _primeiro_zero(f, ta: float, tb: float, fa: float, fb: float) -> float | None:
    """Primeira raiz de `f` (quadratica em t dentro de uma celula) em [ta, tb], com f(ta) > 0; None se nao ha.

    A quadratica tem no maximo um extremo: parte-se o intervalo nele e cada parte e monotona (uma raiz, bisseccao).
    """
    tm = (ta + tb) / 2.0
    fm = f(tm)
    a2 = 2.0 * fa - 4.0 * fm + 2.0 * fb
    b1 = -3.0 * fa + 4.0 * fm - fb
    cortes = [ta]
    if abs(a2) > 1e-12 and 0.0 < -b1 / (2.0 * a2) < 1.0:
        cortes.append(ta + (-b1 / (2.0 * a2)) * (tb - ta))
    cortes.append(tb)
    for lo, hi in zip(cortes, cortes[1:]):
        if f(lo) > 0.0 and f(hi) <= 0.0:
            while hi - lo > TOL_BISSECAO_M:
                meio = (lo + hi) / 2.0
                if f(meio) <= 0.0:
                    hi = meio
                else:
                    lo = meio
            return hi
    return None


def intersecta_heightmap(origem: Vec3, direcao: Vec3, hm: Mapping[str, Any],
                         alcance_m: float = ALCANCE_MAX_M) -> Vec3 | None:
    """Primeiro ponto em que o raio atravessa o terreno; `None` se nao ha interseccao.

    O raio e cortado nas linhas da grade; em cada trecho (uma celula bilinear, onde a altura do raio sobre o solo e
    uma quadratica exata em t) busca-se a primeira raiz, sem pular contato entre amostras. Trechos sem terreno
    (fora da grade, celula com canto invalido) NAO decidem nada e REINICIAM a busca: um raio que reaparece abaixo
    da superficie seguinte nao tem como saber onde cruzou (a lacuna) e devolve `None`, nunca um ponto na lacuna.
    Origem abaixo do solo (pose incoerente com o mapa) = `None`.
    """
    ts = _quebras_por_celula(hm, origem, direcao, alcance_m)
    continuo = False          # o trecho anterior era valido e terminou acima do solo
    for ta, tb in zip(ts, ts[1:]):
        tm = (ta + tb) / 2.0
        xm, ym = origem[0] + direcao[0] * tm, origem[1] + direcao[1] * tm
        i = int(math.floor((xm - hm["x0"]) / hm["step"]))
        j = int(math.floor((ym - hm["y0"]) / hm["step"]))

        def acima(t: float, i: int = i, j: int = j) -> float:
            zt = _valor_na_celula(hm, i, j, origem[0] + direcao[0] * t, origem[1] + direcao[1] * t)
            return origem[2] + direcao[2] * t - zt        # type: ignore[operator]  (celula validada abaixo)

        if _valor_na_celula(hm, i, j, xm, ym) is None:
            continuo = False
            continue
        fa, fb = acima(ta), acima(tb)
        if fa <= 0.0:
            if not continuo:
                return None   # entrou no mapa (ou reapareceu apos lacuna) abaixo da superficie
            t_hit = ta        # contato exatamente na aresta entre duas celulas (arredondamento)
        else:
            t_hit = _primeiro_zero(acima, ta, tb, fa, fb)
        if t_hit is not None:
            return tuple(origem[k] + direcao[k] * t_hit for k in range(3))  # type: ignore[return-value]
        continuo = True
    return None


def projetar_pixel(cam: CameraPinhole, pose: Mapping[str, float], u: float, v: float,
                   hm: Mapping[str, Any]) -> Vec3 | None:
    """Ponto 3D do terreno visto no pixel (u, v), ou `None` (raio sem interseccao: ceu, fora do mapa)."""
    origem, direcao = raio_do_pixel(cam, pose, u, v)
    return intersecta_heightmap(origem, direcao, hm)


def projetar_caixa(cam: CameraPinhole, pose: Mapping[str, float], bbox_xyxy: Sequence[float],
                   hm: Mapping[str, Any]) -> Vec3 | None:
    """Ponto 3D do terreno sob o pe da caixa."""
    u, v = pe_da_caixa(bbox_xyxy)
    return projetar_pixel(cam, pose, u, v, hm)


def selecionar_caixa(deteccoes: Sequence[Mapping[str, Any]],
                     vlm_identifica_instancia: bool = False) -> tuple[Mapping[str, Any] | None, str]:
    """(caixa, motivo_ambiguo). Maior confianca; com mais de uma caixa e sem o veredito identificar a instancia,
    a caixa escolhida e so uma hipotese: motivo `caixas_multiplas` (a linha nao pontua). Sem caixa: `sem_caixa`."""
    if not deteccoes:
        return None, AMBIGUO_SEM_CAIXA
    melhor = max(deteccoes, key=lambda d: float(d.get("confidence", 0.0)))
    if len(deteccoes) > 1 and not vlm_identifica_instancia:
        return melhor, AMBIGUO_CAIXAS_MULTIPLAS
    return melhor, ""


def _mais_proximo(ponto: Sequence[float], pontos: Sequence[Sequence[float]]) -> tuple[float, int | None]:
    melhor, idx = math.inf, None
    for i, q in enumerate(pontos):
        d = math.hypot(ponto[0] - q[0], ponto[1] - q[1])
        if d < melhor:
            melhor, idx = d, i
    return melhor, idx


@dataclass(frozen=True)
class Classificacao:
    classe: str
    dist_vitima_m: float | None      # horizontal, ao alvo (vitima) mais proximo
    vitima_idx: int | None
    dist_pedestre_m: float | None    # horizontal, ao spawn de pedestre mais proximo (so informativo)
    pedestre_idx: int | None


def classificar_ponto(ponto: Sequence[float] | None, vitimas: Sequence[Sequence[float]],
                      pedestres: Sequence[Sequence[float]], raio_alvo_m: float = RAIO_ALVO_PADRAO_M,
                      raio_pedestre_m: float = RAIO_PEDESTRE_M) -> Classificacao:
    """Classe de um ponto projetado (horizontal): `verdadeira_projetada` (vitima a <= raio), `pedestre_provavel`
    (spawn de pedestre a <= raio_pedestre; informativo, pedestres andam), senao `falso_positivo_projetado`;
    sem ponto, `sem_projecao`. Vitima prevalece sobre pedestre quando ambas servem."""
    if ponto is None:
        return Classificacao(SEM_PROJECAO, None, None, None, None)
    dv, iv = _mais_proximo(ponto, vitimas)
    dp, ip = _mais_proximo(ponto, pedestres)
    dv_ = None if iv is None else dv
    dp_ = None if ip is None else dp
    if dv_ is not None and dv_ <= raio_alvo_m:
        classe = VERDADEIRA_PROJETADA
    elif dp_ is not None and dp_ <= raio_pedestre_m:
        classe = PEDESTRE_PROVAVEL
    else:
        classe = FALSO_POSITIVO_PROJETADO
    return Classificacao(classe, dv_, iv, dp_, ip)
