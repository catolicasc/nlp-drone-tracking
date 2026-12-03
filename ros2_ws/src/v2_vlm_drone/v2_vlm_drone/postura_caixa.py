"""Postura (deitada x em pe) de uma caixa de pessoa — puro, sem ROS (issue #111, c02; decisao (b) do §0 do protocolo, #94).

`classificar_postura(box_px, frame_wh, pose_6dof, intrinsecos)` e a UNICA regra de postura dos bracos SEM VLM
(`yolo_only`, `varredura_fixa`; `confirmacao_instancia.por_yolo` e o baseline de varredura passam por ela). Duas fontes:

* **razao** (sem pose ou sem geometria utilizavel): razao largura/altura da caixa, limiares nomeados (`RAZAO_*`). Com a
  camera inclinada para baixo a orientacao no chao muda a forma da caixa (achado 4 do Codex em #92: 0/49 caixas da c01
  vieram `lying`); por isso esta e a fonte de reserva, nao a principal.
* **geometria** (com `pose_6dof` e `intrinsecos` do quadro): o pe da caixa vira um ponto no solo (plano `z_solo_m` ou o
  terreno, via `intersecta_solo`); o topo da caixa, lido na vertical desse ponto, da a ALTURA EQUIVALENTE `h` (quanto
  mediria uma pessoa EM PE com aquele pe), e o raio do topo, interceptado com o solo, da a extensao `s` no sentido da
  visada (quanto mediria uma pessoa DEITADA com a cabeca la). Em pe: `h` de 1,4 a 2 m e `s` grande (`s = d*h/(A-h)`, com
  `A` a altura da camera e `d` a distancia horizontal ao pe). Deitada: `s` e a largura lateral `w` da ordem do corpo
  (1-2 m) e `h` pequena. So a distancia, a altitude, a inclinacao e a orientacao da camera (quaternion 6-DoF) entram: o
  angulo de visada deixa de confundir a razao da caixa.

Constantes antropometricas A PRIORI (adulto 1,5-1,9 m); NAO foram ajustadas nos dados da c01 (`scripts/validar_postura.py`
mede, nao calibra). O classificador NUNCA le o GT por instancia (`instancias`, R8): recebe so a caixa, o quadro, a pose e
os intrinsecos; `tests/test_postura_caixa.py` confere por AST que o modulo nao o importa nem o recebe.

Convencoes (as de `projecao_alvo`): mundo ENU, corpo FLU, `quat_xyzw` = corpo -> mundo (`pose_6dof` da evidencia); sem
quaternion, `yaw_deg` com drone nivelado. Camera: `pitch_down_deg` em torno de y do corpo; optica x direita, y baixo,
z frente; pinhole sem distorcao. A montagem (`MontagemCamera`) NAO esta nos intrinsecos: vem do `sim.yaml`.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Callable, Mapping, Sequence

from .tool_defs import (
    POSTURA_GEO_INTRINSECOS_INVALIDOS,
    POSTURA_GEO_POSE_INVALIDA,
    POSTURA_GEO_POSE_NAO_ASSOCIADA,
    POSTURA_GEO_SEM_INTERSECAO,
    POSTURA_GEO_SEM_INTRINSECOS,
    POSTURA_GEO_SEM_MONTAGEM,
    POSTURA_GEO_SEM_POSE,
    POSTURA_LYING,
    POSTURA_MOTIVO_CAIXA_CORTADA,
    POSTURA_MOTIVO_CAIXA_INVALIDA,
    POSTURA_MOTIVO_GEOMETRIA,
    POSTURA_MOTIVO_GEOMETRIA_AMBIGUA,
    POSTURA_MOTIVO_RAZAO,
    POSTURA_MOTIVO_RAZAO_AMBIGUA,
    POSTURA_STANDING,
    POSTURA_UNKNOWN,
)

FrameWH = tuple[float, float]
Vec3 = tuple[float, float, float]
IntersectaSolo = Callable[[Vec3, Vec3], "Vec3 | None"]    # (origem, direcao unitaria) -> ponto no solo ou None

# ------------------------------------------------------------------ razao largura/altura (fonte de reserva)
RAZAO_DEITADA_MIN = 1.2     # r >= 1,2: pessoa deitada (corpo mais largo que alto no quadro)
RAZAO_EM_PE_MAX = 0.8       # r <= 0,8: pessoa em pe; entre os dois = unknown (abstencao)
FRACAO_BORDA = 0.01         # caixa a <= 1 % da dimensao do quadro de uma borda a toca (mesmo criterio de projecao_alvo)
TOL_LIMITE_PX = 1.0         # caixa do YOLO pode exceder o quadro por arredondamento; mais que isto = invalida

# ------------------------------------------------------------------ geometria (antropometria a priori)
ALTURA_PE_MIN_M = 1.2       # altura equivalente a partir da qual a caixa e de pessoa em pe (= projecao_alvo.ALTURA_EM_PE_MIN_M)
EXTENSAO_DEITADA_MIN_M = 1.0   # extensao no solo (diagonal largura lateral x sentido da visada) de uma pessoa deitada
EXTENSAO_DEITADA_MAX_M = 2.4   # adulto 1,9 m + bracos/margem; acima disso o corpo deitado NAO explica a caixa
LARGURA_PE_MAX_M = 1.5         # largura lateral acima da qual a caixa NAO e de UM adulto em pe (grupo, objeto largo)
ESPESSURA_DEITADA_M = 0.25     # espessura do tronco deitado: o topo da caixa de uma pessoa deitada esta a esta altura do solo
QUAT_NORMA_TOL = 1e-3       # |q| - 1 aceito (mesmo valor de `evidence.QUAT_NORMA_TOL`)
ALCANCE_PLANO_M = 200.0     # alcance maximo do raio no solo plano (= `clipping_range_m[1]` do sim.yaml)
CAMERA_PITCH_DOWN_DEG_PADRAO = 25.0   # `sensors.camera.pitch_down_deg` do sim.yaml (teste de paridade em test_postura_caixa)
ASSOCIACAO_ORIGEM = "origem"    # `pose_6dof.associacao` aceita (= `frame_pose.ASSOCIACAO_ORIGEM`; teste de paridade)


@dataclass(frozen=True)
class MontagemCamera:
    """Montagem da camera no corpo (nao esta na CameraInfo): inclinacao para baixo e deslocamento da lente (frente,
    esquerda, cima), do `sim.yaml` (`sensors.camera.pitch_down_deg` e `position`)."""
    pitch_down_deg: float
    offset_corpo: Vec3 = (0.0, 0.0, 0.0)


# ------------------------------------------------------------------ validacao da caixa (unica; `confirmacao_instancia` a reexporta)
def _finito(v: Any) -> bool:
    """Numero finito (nao bool). Inteiro gigante (overflow na conversao para float) = nao finito, nunca excecao."""
    if not isinstance(v, (int, float)) or isinstance(v, bool):
        return False
    try:
        return math.isfinite(v)
    except OverflowError:
        return False


def _caixa4(box: Any) -> tuple[float, float, float, float] | None:
    """`box` como 4 numeros finitos (x1, y1, x2, y2) ou None."""
    if not isinstance(box, (list, tuple)) or len(box) != 4 or not all(_finito(v) for v in box):
        return None
    try:
        out = (float(box[0]), float(box[1]), float(box[2]), float(box[3]))
    except OverflowError:
        return None
    return out if all(math.isfinite(v) for v in out) else None


def caixa_px_valida(box: Any, largura: float | None = None,
                    altura: float | None = None) -> tuple[float, float, float, float] | None:
    """UNICA validacao de caixa em PIXELS [x1, y1, x2, y2] (manifest, re-pontuacao, agente; o agregador a espelha):
    4 numeros finitos, x2 > x1, y2 > y1 (area > 0) e, com `largura`/`altura` do quadro, inteira dentro dele
    (tolerancia `TOL_LIMITE_PX`); senao None."""
    b = _caixa4(box)
    if b is None or not (b[2] > b[0] and b[3] > b[1]):
        return None
    if largura is not None and (b[0] < -TOL_LIMITE_PX or b[2] > largura + TOL_LIMITE_PX):
        return None
    if altura is not None and (b[1] < -TOL_LIMITE_PX or b[3] > altura + TOL_LIMITE_PX):
        return None
    return b


def bordas_tocadas(bbox_xyxy: Sequence[float], frame_wh: FrameWH) -> tuple[str, ...]:
    """Bordas do quadro que a caixa toca (`esquerda`, `direita`, `superior`, `inferior`)."""
    x1, y1, x2, y2 = (float(v) for v in bbox_xyxy)
    w, h = frame_wh
    out = []
    if x1 <= FRACAO_BORDA * w:
        out.append("esquerda")
    if x2 >= (1.0 - FRACAO_BORDA) * w:
        out.append("direita")
    if y1 <= FRACAO_BORDA * h:
        out.append("superior")
    if y2 >= (1.0 - FRACAO_BORDA) * h:
        out.append("inferior")
    return tuple(out)


def _saturar(x: float) -> float:
    return max(0.0, min(1.0, x))


# ------------------------------------------------------------------ fonte 1: razao largura/altura
def _por_razao(box: tuple[float, float, float, float], frame_wh: FrameWH | None) -> tuple[str, float, str]:
    """Razao r = largura/altura. Com `frame_wh`, caixa CORTADA pela borda nao decide: cortada em cima/embaixo, o corpo
    em pe parece mais largo (lying vira unknown); cortada nas laterais, o corpo deitado parece mais estreito (standing
    vira unknown). Confianca: 0,5 no limiar, ate 1 na margem de uma unidade de limiar; unknown = 0."""
    w, h = box[2] - box[0], box[3] - box[1]
    r = w / h
    bordas = bordas_tocadas(box, frame_wh) if frame_wh is not None else ()
    if r >= RAZAO_DEITADA_MIN:
        if "superior" in bordas or "inferior" in bordas:
            return POSTURA_UNKNOWN, 0.0, POSTURA_MOTIVO_CAIXA_CORTADA
        return POSTURA_LYING, 0.5 + 0.5 * _saturar((r - RAZAO_DEITADA_MIN) / RAZAO_DEITADA_MIN), POSTURA_MOTIVO_RAZAO
    if r <= RAZAO_EM_PE_MAX:
        if "esquerda" in bordas or "direita" in bordas:
            return POSTURA_UNKNOWN, 0.0, POSTURA_MOTIVO_CAIXA_CORTADA
        return POSTURA_STANDING, 0.5 + 0.5 * _saturar((RAZAO_EM_PE_MAX - r) / RAZAO_EM_PE_MAX), POSTURA_MOTIVO_RAZAO
    return POSTURA_UNKNOWN, 0.0, POSTURA_MOTIVO_RAZAO_AMBIGUA


# ------------------------------------------------------------------ fonte 2: geometria com pose 6-DoF e intrinsecos
@dataclass(frozen=True)
class _Camera:
    """Camera resolvida no mundo: origem da lente, matriz corpo -> mundo (linhas) e intrinsecos em pixels."""
    origem: Vec3
    R: tuple[Vec3, Vec3, Vec3]
    pitch_rad: float
    fx: float
    fy: float
    cx: float
    cy: float


def _quaternion(pose: Mapping[str, Any]) -> tuple[float, float, float, float] | None:
    """(x, y, z, w) unitario da pose: `quat_xyzw` (norma 1 +- `QUAT_NORMA_TOL`) ou, sem ele, o yaw (drone nivelado)."""
    q = pose.get("quat_xyzw")
    if q is not None:
        if not isinstance(q, (list, tuple)) or len(q) != 4 or not all(_finito(v) for v in q):
            return None
        n = math.sqrt(sum(float(v) ** 2 for v in q))
        if abs(n - 1.0) > QUAT_NORMA_TOL:
            return None
        return tuple(float(v) / n for v in q)    # type: ignore[return-value]
    yaw = pose.get("yaw_deg")
    if not _finito(yaw):
        return None
    meio = math.radians(float(yaw)) / 2.0
    return 0.0, 0.0, math.sin(meio), math.cos(meio)


def _matriz(q: tuple[float, float, float, float]) -> tuple[Vec3, Vec3, Vec3]:
    x, y, z, w = q
    return ((1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)),
            (2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)),
            (2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)))


def _aplicar(R: tuple[Vec3, Vec3, Vec3], v: Vec3) -> Vec3:
    return tuple(sum(R[i][j] * v[j] for j in range(3)) for i in range(3))   # type: ignore[return-value]


def _camera(pose: Any, intr: Any, montagem: MontagemCamera | None, frame_wh: FrameWH | None) -> tuple[_Camera | None, str]:
    """(camera, "") ou (None, `POSTURA_GEO_*`): tudo o que a geometria exige, validado antes de qualquer conta."""
    if pose is None:
        return None, POSTURA_GEO_SEM_POSE
    if intr is None:
        return None, POSTURA_GEO_SEM_INTRINSECOS
    if montagem is None:
        return None, POSTURA_GEO_SEM_MONTAGEM
    if not isinstance(pose, Mapping) or not all(_finito(pose.get(k)) for k in ("x", "y", "z")):
        return None, POSTURA_GEO_POSE_INVALIDA
    if "associacao" in pose and pose["associacao"] != ASSOCIACAO_ORIGEM:
        return None, POSTURA_GEO_POSE_NAO_ASSOCIADA     # pose casada so pela recepcao nao serve a geometria (#102)
    q = _quaternion(pose)
    if q is None:
        return None, POSTURA_GEO_POSE_INVALIDA
    if not isinstance(intr, Mapping) or not all(_finito(intr.get(k)) for k in ("fx", "fy", "cx", "cy", "width", "height")):
        return None, POSTURA_GEO_INTRINSECOS_INVALIDOS
    if intr["fx"] <= 0 or intr["fy"] <= 0 or intr["width"] <= 0 or intr["height"] <= 0:
        return None, POSTURA_GEO_INTRINSECOS_INVALIDOS
    if frame_wh is not None and (abs(float(intr["width"]) - frame_wh[0]) > 0.5 or abs(float(intr["height"]) - frame_wh[1]) > 0.5):
        return None, POSTURA_GEO_INTRINSECOS_INVALIDOS     # calibracao de outro tamanho de imagem
    if not _finito(montagem.pitch_down_deg) or len(montagem.offset_corpo) != 3 or not all(_finito(v) for v in montagem.offset_corpo):
        return None, POSTURA_GEO_SEM_MONTAGEM
    R = _matriz(q)
    ox, oy, oz = _aplicar(R, tuple(float(v) for v in montagem.offset_corpo))   # type: ignore[arg-type]
    origem = (float(pose["x"]) + ox, float(pose["y"]) + oy, float(pose["z"]) + oz)
    return _Camera(origem, R, math.radians(float(montagem.pitch_down_deg)),
                   float(intr["fx"]), float(intr["fy"]), float(intr["cx"]), float(intr["cy"])), ""


def _eixos_optica(cam: _Camera) -> tuple[Vec3, Vec3, Vec3]:
    """(direita, baixo, frente) da camera optica no mundo (corpo FLU com `pitch_down` em torno de y)."""
    s, c = math.sin(cam.pitch_rad), math.cos(cam.pitch_rad)
    return (_aplicar(cam.R, (0.0, -1.0, 0.0)), _aplicar(cam.R, (-s, 0.0, -c)), _aplicar(cam.R, (c, 0.0, -s)))


def _raio(cam: _Camera, u: float, v: float) -> Vec3:
    """Direcao unitaria no mundo do raio que passa pelo pixel (u, v)."""
    direita, baixo, frente = _eixos_optica(cam)
    a, b = (u - cam.cx) / cam.fx, (v - cam.cy) / cam.fy
    d = tuple(a * direita[i] + b * baixo[i] + frente[i] for i in range(3))
    n = math.sqrt(sum(c * c for c in d))
    return (d[0] / n, d[1] / n, d[2] / n)


def _solo_plano(z_solo_m: float) -> IntersectaSolo:
    def intersecta(origem: Vec3, d: Vec3) -> Vec3 | None:
        if d[2] >= -1e-9 or origem[2] <= z_solo_m:
            return None
        t = (z_solo_m - origem[2]) / d[2]
        if t > ALCANCE_PLANO_M:
            return None
        return (origem[0] + d[0] * t, origem[1] + d[1] * t, z_solo_m)
    return intersecta


def _medidas(cam: _Camera, box: tuple[float, float, float, float], solo: IntersectaSolo) -> tuple[float, float, float] | None:
    """(h, s, w): altura equivalente, extensao no sentido da visada e largura lateral (m) da caixa; None se o pe nao
    cai no solo ou o topo nao se le na vertical do pe (raio sem avanco horizontal)."""
    x1, y1, x2, y2 = box
    u = (x1 + x2) / 2.0
    d_pe, d_topo = _raio(cam, u, y2), _raio(cam, u, y1)
    pe = solo(cam.origem, d_pe)
    if pe is None:
        return None
    h2 = d_topo[0] ** 2 + d_topo[1] ** 2
    if h2 < 1e-12:
        return None
    t = ((pe[0] - cam.origem[0]) * d_topo[0] + (pe[1] - cam.origem[1]) * d_topo[1]) / h2
    if t <= 0.0:
        return None
    h = cam.origem[2] + d_topo[2] * t - pe[2]
    # o topo da caixa de uma pessoa DEITADA e a borda de cima do corpo (a `ESPESSURA_DEITADA_M` do solo): o raio do topo e
    # interceptado com o solo elevado dessa espessura (origem abaixada), senao `s` cresce em raios rasantes (+ e/tan(elevacao))
    topo_solo = solo((cam.origem[0], cam.origem[1], cam.origem[2] - ESPESSURA_DEITADA_M), d_topo)
    s = math.inf if topo_solo is None else math.hypot(topo_solo[0] - pe[0], topo_solo[1] - pe[1])
    frente = _eixos_optica(cam)[2]
    profundidade = sum((pe[i] - cam.origem[i]) * frente[i] for i in range(3))
    if profundidade <= 0.0:
        return None
    return h, s, (x2 - x1) * profundidade / cam.fx


def _por_geometria(medidas: tuple[float, float, float], bordas: Sequence[str],
                   razao: float) -> tuple[str, float, str]:
    """Decide por `(h, s, w)`. Deitada: nao cortada em cima/embaixo (o pe ou a cabeca fora do quadro falsificam `h` e `s`),
    `h` abaixo de pessoa em pe e extensao no solo de um corpo (`EXTENSAO_DEITADA_*`). Em pe: extensao no solo longa demais
    para um corpo deitado (`s`), altura de pessoa em pe e largura de UMA pessoa (`LARGURA_PE_MAX_M`); caixa cortada em CIMA so subestima `h` (e `s`), entao ali `h` nao
    exige o limiar e vale a regra da razao (`razao <= RAZAO_EM_PE_MAX`, a mesma da fonte de reserva)."""
    h, s, w = medidas
    cortada_vertical = "superior" in bordas or "inferior" in bordas
    extensao = math.hypot(w, s)
    if (not cortada_vertical and h < ALTURA_PE_MIN_M
            and EXTENSAO_DEITADA_MIN_M <= extensao <= EXTENSAO_DEITADA_MAX_M):
        return POSTURA_LYING, 0.5 + 0.5 * _saturar((ALTURA_PE_MIN_M - h) / ALTURA_PE_MIN_M), POSTURA_MOTIVO_GEOMETRIA
    if s > EXTENSAO_DEITADA_MAX_M and h >= ALTURA_PE_MIN_M and w <= LARGURA_PE_MAX_M:
        return POSTURA_STANDING, 0.5 + 0.5 * _saturar((h - ALTURA_PE_MIN_M) / ALTURA_PE_MIN_M), POSTURA_MOTIVO_GEOMETRIA
    if s > EXTENSAO_DEITADA_MAX_M and "superior" in bordas and "inferior" not in bordas and razao <= RAZAO_EM_PE_MAX:
        return POSTURA_STANDING, 0.5, POSTURA_MOTIVO_GEOMETRIA
    return POSTURA_UNKNOWN, 0.0, POSTURA_MOTIVO_GEOMETRIA_AMBIGUA


def classificar_postura(
    box_px: Any,
    frame_wh: FrameWH | None,
    pose_6dof: Mapping[str, Any] | None = None,
    intrinsecos: Mapping[str, Any] | None = None,
    *,
    montagem: MontagemCamera | None = None,
    intersecta_solo: IntersectaSolo | None = None,
    z_solo_m: float = 0.0,
) -> tuple[str, float, str]:
    """(postura, confianca, motivo) de UMA caixa [x1, y1, x2, y2] em pixels do quadro `frame_wh` = (largura, altura).

    `postura` em {lying, standing, unknown} (`tool_defs.POSTURA_*`); `confianca` em [0, 1] (0,5 no limiar de decisao,
    cresce com a margem; `unknown` = 0; NAO calibrada como probabilidade); `motivo` = `tool_defs.POSTURA_MOTIVO_*`
    (`geometria_pose`, `razao_caixa`, `razao_caixa|<POSTURA_GEO_*>` quando a geometria foi pedida e nao deu, ou o motivo
    de um `unknown`: caixa invalida, cortada, ambigua).

    Sem `pose_6dof`/`intrinsecos`: so a razao largura/altura (`RAZAO_*`). Com os dois (`pose_6dof` = `{x, y, z,
    quat_xyzw | yaw_deg, [associacao]}` da evidencia, so `associacao=origem`; `intrinsecos` = `{width, height, fx, fy,
    cx, cy}` associados ao MESMO quadro) e a `montagem` da camera: geometria (modulo). O solo e o plano `z = z_solo_m`
    (padrao 0: o piso do ponto de decolagem) ou, com `intersecta_solo(origem, direcao) -> ponto | None`, o terreno.
    Geometria pedida e inutilizavel (pose/intrinsecos invalidos, pe sem solo) = razao, com o detalhe no motivo: nunca
    uma decisao inventada nem excecao. Caixa invalida (nao finita, degenerada, fora do quadro) = `unknown`."""
    box = caixa_px_valida(box_px, *(frame_wh or (None, None)))
    if box is None:
        return POSTURA_UNKNOWN, 0.0, POSTURA_MOTIVO_CAIXA_INVALIDA
    if pose_6dof is None and intrinsecos is None:
        return _por_razao(box, frame_wh)
    cam, detalhe = _camera(pose_6dof, intrinsecos, montagem, frame_wh)
    if cam is None:
        return _com_detalhe(_por_razao(box, frame_wh), detalhe)
    quadro = frame_wh or (float(intrinsecos["width"]), float(intrinsecos["height"]))   # type: ignore[index]
    medidas = _medidas(cam, box, intersecta_solo or _solo_plano(z_solo_m))
    if medidas is None:
        return _com_detalhe(_por_razao(box, frame_wh), POSTURA_GEO_SEM_INTERSECAO)
    return _por_geometria(medidas, bordas_tocadas(box, quadro), (box[2] - box[0]) / (box[3] - box[1]))


def _com_detalhe(resultado: tuple[str, float, str], detalhe: str) -> tuple[str, float, str]:
    postura, conf, motivo = resultado
    return postura, conf, f"{motivo}|{detalhe}"


def medidas_geometricas(
    box_px: Any, frame_wh: FrameWH | None, pose_6dof: Mapping[str, Any] | None, intrinsecos: Mapping[str, Any] | None,
    *, montagem: MontagemCamera | None = None, intersecta_solo: IntersectaSolo | None = None, z_solo_m: float = 0.0,
) -> tuple[float, float, float] | None:
    """(h, s, w) em metros que a geometria de `classificar_postura` usa (altura equivalente, extensao no sentido da
    visada, largura lateral), ou None se ela nao se aplica. Diagnostico para a validacao e os testes."""
    box = caixa_px_valida(box_px, *(frame_wh or (None, None)))
    if box is None:
        return None
    cam, _ = _camera(pose_6dof, intrinsecos, montagem, frame_wh)
    return None if cam is None else _medidas(cam, box, intersecta_solo or _solo_plano(z_solo_m))


def pixel_do_ponto(
    ponto: Vec3, pose_6dof: Mapping[str, Any], intrinsecos: Mapping[str, Any], montagem: MontagemCamera,
    frame_wh: FrameWH | None = None,
) -> tuple[float, float, float] | None:
    """(u, v, profundidade_m) do ponto do mundo no quadro, pelo MESMO modelo de camera de `classificar_postura` (e o
    inverso de `_raio`); None se a camera for invalida ou o ponto estiver atras dela. Nao recorta ao quadro. Serve a
    validacao (cobertura do detector, varredura sintetica) e aos testes de ida e volta."""
    cam, _ = _camera(pose_6dof, intrinsecos, montagem, frame_wh)
    if cam is None:
        return None
    direita, baixo, frente = _eixos_optica(cam)
    rel = tuple(float(ponto[i]) - cam.origem[i] for i in range(3))
    zc = sum(rel[i] * frente[i] for i in range(3))
    if zc <= 1e-9:
        return None
    return (cam.cx + cam.fx * sum(rel[i] * direita[i] for i in range(3)) / zc,
            cam.cy + cam.fy * sum(rel[i] * baixo[i] for i in range(3)) / zc, zc)
