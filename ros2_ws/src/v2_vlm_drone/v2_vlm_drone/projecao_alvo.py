"""Projecao do alvo detectado no terreno — puro, sem ROS (issue #84, decisao do pesquisador em #46).

Dado o quadro de uma confirmacao (pose do drone + caixa do alvo no pixel) e os intrinsecos da camera de
`config/sim.yaml`, devolve onde esse alvo esta no mundo: o raio que passa pelo PE da caixa (centro-inferior)
e interceptado com o heightmap do terreno. A distancia desse ponto a vitima mais proxima (e nao a do drone)
e o criterio "confirmacao verdadeira projetada" da re-pontuacao suplementar da c01. O que se mede e a
FRACAO DE CAIXAS PONTUAVEIS A <= 3 m DE UMA VITIMA: nao e identificacao da vitima (a caixa pode envolver um
pedestre em pe vizinho; o pe da caixa tem vies geometrico, abaixo).

Convencoes
----------
* Mundo do Isaac (= frame local do PX4): x, y, z com z para cima; `yaw_deg` anti-horario a partir de +x
  (e o `pose.yaw_deg` gravado nas evidencias). Sem rolagem/arfagem do drone (so x, y, z, yaw sao gravados):
  vale a hipotese de drone nivelado, que e a do voo pairado em que o agente chama a percepcao.
* Corpo do drone: x frente, y esquerda, z cima. `sensors.camera.position` e o deslocamento da lente nesse
  corpo; `pitch_down_deg` inclina o eixo optico para baixo em torno de y.
* Camera optica: x direita, y para baixo, z frente; pixel (u, v) com origem no canto superior esquerdo,
  pinhole sem distorcao, ponto principal no centro da imagem, `fx = f / abertura_h * largura` (mm cancelam).

Associacao veredito <-> caixa, por braco (`REGRAS_ASSOCIACAO`; achado 1 da rodada 1 de #84): no hibrido o VLM
julga o quadro inteiro e nao aponta instancia, entao uma caixa unica NAO prova que o veredito se refere a ela;
nos bracos YOLO o alvo operacional e `yolo.best`, que e o que o scorer original pontua.

Vies do pe: a caixa do YOLO termina no contato real so se o pe esta visivel; 0,40 m de altura residual
(terreno elevado, contorno, caixa ate o joelho) deslocam o ponto em ~0,40 / tan(25 graus) = 0,86 m em terreno
plano e ~2 m em raios rasantes; `deslocamento_por_altura_residual` mede isso por confirmacao.

Interpolacao do heightmap: copia de `apps/isaac_app/standalone/scenario_people.terrain_z` (o pacote ROS nao
importa `apps/`; regra R2 de `docs`/`regras-arquitetura.md`). `tests/test_projecao_alvo.py` fixa a
paridade das duas funcoes: mudou uma, muda a outra.
"""

from __future__ import annotations

import hashlib
import json
import math
import re
import unicodedata
from dataclasses import dataclass, replace
from pathlib import Path
from typing import Any, Mapping, Sequence

from .confirmacao_instancia import caixa_px_valida, confirmacao_conta
from .frame_pose import ASSOCIACAO_ORIGEM, CAMPOS_INTRINSECOS_QUADRO
from .ground_truth import caminho_heightmap
from .status_events import MOTIVO_PROJECAO_CALIBRACAO_INDISPONIVEL, MOTIVO_PROJECAO_POSE_NAO_ASSOCIADA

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
AMBIGUO_ASSOCIACAO = "associacao_desconhecida"
MOTIVOS_AMBIGUO = (AMBIGUO_SEM_CAIXA, AMBIGUO_CAIXAS_MULTIPLAS, AMBIGUO_ASSOCIACAO)

# Braco = `confirmacoes[].backend` do manifest. Regras DECLARADAS (espelhadas em metricas.md, "Associacao por braco").
BACKEND_YOLO = "yolo"            # yolo_only e varredura_fixa
BACKEND_HIBRIDO = "yolo+vlm"     # hybrid
BACKEND_VLM = "vlm"              # vlm_only
ALVO_YOLO_BEST = "yolo.best"
ALVO_CAIXA_UNICA = "caixa_unica"
ALVO_HIPOTESE = "melhor_de_varias"
ALVO_CAIXA_ESCOLHIDA = "caixa_escolhida"   # c02 (#92): a confirmacao estruturada ja amarra o veredito a UMA caixa
REGRAS_ASSOCIACAO: Mapping[str, str] = {
    BACKEND_YOLO: "alvo operacional = yolo.best (e a deteccao que o scorer original pontua); pontua-se a melhor caixa "
                  "e `caixas_multiplas` fica so como indicador, nunca como ambiguidade",
    BACKEND_HIBRIDO: "o veredito do VLM e do quadro inteiro: caixa unica so pontua se nao ha conflito com a descricao "
                     "(`associacao_desconhecida` quando ela cita pessoa deitada/vitima e a caixa esta sobre pessoa em pe "
                     "- altura estimada >= ALTURA_EM_PE_MIN_M - ou quando cita mais pessoas que caixas); varias caixas = "
                     "`caixas_multiplas`",
    BACKEND_VLM: "sem caixa, sem pixel: ambiguo `sem_caixa` (nao pontuavel por projecao)",
}

RAIO_ALVO_PADRAO_M = 3.0
RAIO_PEDESTRE_M = 2.0
ALCANCE_MAX_M = 200.0   # `clipping_range_m[1]` da camera no sim.yaml (usado se o yaml nao traz a chave)
TOL_BISSECAO_M = 1e-3
TOL_CONTATO_M = 1e-9      # raio a menos disso do solo na entrada do trecho = contato exato (arredondamento)
FRACAO_BORDA = 0.01     # caixa a <= 1 % da dimensao do quadro de uma borda toca essa borda (0,99 * altura = 534,6 px)
ALTURA_RESIDUAL_PE_M = 0.40   # sensibilidade do vies do pe (`deslocamento_por_altura_residual`)
ALTURA_EM_PE_MIN_M = 1.2      # altura estimada da caixa a partir da qual a caixa e de pessoa em pe
ORIENTACOES_SUPORTADAS = ("forward_down",)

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
    orientation_mode: str = "forward_down"
    alcance_m: float = ALCANCE_MAX_M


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
    modo = str(camera.get("orientation_mode", "forward_down")).strip().lower()
    if modo not in ORIENTACOES_SUPORTADAS:
        raise ValueError(f"sensors.camera.orientation_mode={modo!r} nao suportado pela projecao (so {ORIENTACOES_SUPORTADAS})")
    clip = camera.get("clipping_range_m")
    alcance = ALCANCE_MAX_M if clip is None else float(clip[1])
    if alcance <= 0:
        raise ValueError(f"sensors.camera.clipping_range_m={clip!r} invalido")
    return CameraPinhole(w, h, f / ah * w, f / av * h, w / 2.0, h / 2.0,
                         (float(pos[0]), float(pos[1]), float(pos[2])), float(camera["pitch_down_deg"]), modo, alcance)


MOTIVO_SEM_CONTEXTO = "contexto de projecao nao fornecido (camera/heightmap)"
_CHAVES_HEIGHTMAP = ("nx", "ny", "x0", "y0", "step", "z")


@dataclass(frozen=True)
class ContextoProjecao:
    """Camera + heightmap com que o scorer projeta o pe de uma caixa (#96, manifest da c02). Montado por QUEM TEM o
    repositorio (o recorder, a reconstrucao); `motivo != ""` = indisponivel (`cam`/`hm` None) e a confirmacao sem
    GT por frame fica `nao_verificavel` com esse motivo. `terreno` e o sha256 do arquivo vao ao manifest."""
    cam: CameraPinhole | None = None
    hm: Mapping[str, Any] | None = None
    terreno: str = ""
    heightmap_sha256: str = ""
    motivo: str = MOTIVO_SEM_CONTEXTO

    @property
    def disponivel(self) -> bool:
        return self.cam is not None and self.hm is not None and not self.motivo

    def proveniencia(self) -> dict[str, Any]:
        """Bloco `config.projecao_alvo` do manifest: o que foi aplicado (ou por que nao deu)."""
        out: dict[str, Any] = {"disponivel": self.disponivel, "terreno": self.terreno,
                               "heightmap_sha256": self.heightmap_sha256, "motivo": self.motivo}
        if self.cam is not None:
            c = self.cam
            out["camera"] = {"width": c.width, "height": c.height, "fx": c.fx, "fy": c.fy, "cx": c.cx, "cy": c.cy,
                             "pitch_down_deg": c.pitch_down_deg, "offset_corpo": list(c.offset_corpo),
                             "alcance_m": c.alcance_m}
        return out


def _heightmap_valido(hm: Any) -> bool:
    if not isinstance(hm, dict) or any(k not in hm for k in _CHAVES_HEIGHTMAP):
        return False
    try:
        nx, ny = int(hm["nx"]), int(hm["ny"])
        return (nx > 1 and ny > 1 and float(hm["step"]) > 0 and isinstance(hm["z"], list) and len(hm["z"]) == nx * ny
                and all(math.isfinite(float(hm[k])) for k in ("x0", "y0")))
    except (TypeError, ValueError):
        return False


def contexto_de_projecao(sim_cfg: Mapping[str, Any] | None, project_root: Path, terrain: str | None) -> ContextoProjecao:
    """Resolve camera (`sensors.camera` do sim.yaml ja lido) e heightmap (`<root>/apps/isaac_app/standalone/assets/
    terrains/<terrain>/heightmap.json`, pelo caminho relativo ao `project_root`: o recorder roda no WSL com o repo em
    /mnt/c). Qualquer falta (sem terreno, arquivo ilegivel, camera incompleta/nao suportada) devolve um contexto
    INDISPONIVEL com o motivo, nunca levanta e nunca inventa um mapa plano."""
    nome = (terrain or "").strip()
    if not nome:
        return ContextoProjecao(terreno="", motivo="sem terreno em world.terrain (config)")
    caminho = caminho_heightmap(Path(project_root), nome)
    if caminho is None or not caminho.is_file():
        return ContextoProjecao(terreno=nome, motivo=f"heightmap do terreno {nome!r} ausente em {caminho}")
    try:
        bruto = caminho.read_bytes()
        hm = json.loads(bruto.decode("utf-8"))
    except (OSError, ValueError) as exc:
        return ContextoProjecao(terreno=nome, motivo=f"heightmap do terreno {nome!r} ilegivel: {exc}")
    sha = hashlib.sha256(bruto).hexdigest()
    if not _heightmap_valido(hm):
        return ContextoProjecao(terreno=nome, heightmap_sha256=sha, motivo=f"heightmap do terreno {nome!r} invalido")
    camera = ((sim_cfg or {}).get("sensors") or {}).get("camera") if isinstance(sim_cfg, Mapping) else None
    if not isinstance(camera, Mapping):
        return ContextoProjecao(terreno=nome, heightmap_sha256=sha, motivo="sim.yaml sem sensors.camera")
    try:
        cam = camera_de_sim_cfg(camera)
    except (ValueError, TypeError) as exc:
        return ContextoProjecao(terreno=nome, heightmap_sha256=sha, motivo=f"sensors.camera inutilizavel: {exc}")
    return ContextoProjecao(cam=cam, hm=hm, terreno=nome, heightmap_sha256=sha, motivo="")


def contexto_do_repositorio(project_root: Path, terrain: str | None, *, sim_yaml_sha256_da_run: str = "",
                            sim_yaml_bytes: bytes | None = None) -> ContextoProjecao:
    """`contexto_de_projecao` a partir de `<project_root>/config/sim.yaml` (camera) e do heightmap do `terrain`. Com
    `sim_yaml_sha256_da_run` (reconstrucao), um sim.yaml DIFERENTE do da run torna o contexto indisponivel: a camera
    de hoje nao e a da aquisicao. PyYAML ausente ou yaml ilegivel = indisponivel com o motivo. `sim_yaml_bytes`: o yaml da
    aquisicao quando o driver o editou por seed e o do repositorio ja nao e o da run (`logs/sim_seed<S>.yaml`, #123); a
    conferencia do sha256 continua valendo sobre ele."""
    raiz = Path(project_root)
    yaml_path = raiz / "config" / "sim.yaml"
    try:
        import yaml  # type: ignore

        bruto = sim_yaml_bytes if sim_yaml_bytes is not None else yaml_path.read_bytes()
        cfg = yaml.safe_load(bruto.decode("utf-8")) or {}
    except ImportError:
        return ContextoProjecao(terreno=(terrain or ""), motivo="PyYAML ausente: camera do sim.yaml nao lida")
    except (OSError, ValueError, yaml.YAMLError) as exc:
        return ContextoProjecao(terreno=(terrain or ""), motivo=f"sim.yaml ilegivel: {exc}")
    if sim_yaml_sha256_da_run and hashlib.sha256(bruto).hexdigest() != sim_yaml_sha256_da_run:
        return ContextoProjecao(terreno=(terrain or ""), motivo="sim.yaml atual difere do da run (camera de aquisicao desconhecida)")
    return contexto_de_projecao(cfg, raiz, terrain)


def motivo_sem_associacao(associacao_pose: Any, associacao_camera_info: Any) -> str:
    """"" se pose E CameraInfo estao associadas ao quadro (`origem`: mesma base temporal e atraso dentro da tolerancia,
    `frame_pose.associar_*`); senao o motivo do vocabulario (`status_events.MOTIVO_PROJECAO_*`). A projecao exige o instante
    do quadro: sem associacao confiavel a confirmacao e `nao_verificavel`, nunca `verdadeira` (#102). Valor ausente
    (resultado anterior a #102) conta como nao associado; a pose e conferida antes da calibracao."""
    if associacao_pose != ASSOCIACAO_ORIGEM:
        return MOTIVO_PROJECAO_POSE_NAO_ASSOCIADA
    if associacao_camera_info != ASSOCIACAO_ORIGEM:
        return MOTIVO_PROJECAO_CALIBRACAO_INDISPONIVEL
    return ""


TOL_REL_INTRINSECOS = 1e-3     # fx, fy, cx, cy do quadro x os do modelo do contexto: o que passa disso e outra camera


def contexto_com_intrinsecos_do_quadro(ctx: ContextoProjecao | None, intr: Any) -> tuple[ContextoProjecao | None, str]:
    """(contexto a projetar, detalhe): o contexto de projecao com os intrinsecos VALIDADOS do quadro (#110, achado 14).
    `intr` = `associacao_quadro.camera_info.intrinsecos` do resultado da tool (width, height, fx, fy, cx, cy da CameraInfo
    que a tool associou e validou ao quadro); a montagem (offset, pitch, alcance) e o terreno continuam os do contexto.
    Detalhe nao vazio = a projecao nao pode ser feita (o manifest registra `calibracao_indisponivel`): intrinsecos ausentes
    do resultado, malformados, ou de OUTRO modelo que o do contexto (dimensoes diferentes ou fx/fy/cx/cy fora de
    `TOL_REL_INTRINSECOS`), caso em que `config.projecao_alvo.camera` nao descreveria o que foi aplicado. Contexto
    indisponivel passa sem mudanca: `projetar_pe` devolve o motivo dele."""
    if ctx is None or not ctx.disponivel or ctx.cam is None:
        return ctx, ""
    if not isinstance(intr, Mapping) or any(k not in intr for k in CAMPOS_INTRINSECOS_QUADRO):
        return ctx, "intrinsecos do quadro ausentes do resultado da tool (calibracao sem os valores gravados)"
    try:
        w, h = intr["width"], intr["height"]
        valores = {k: float(intr[k]) for k in ("fx", "fy", "cx", "cy")}
    except (TypeError, ValueError):
        return ctx, "intrinsecos do quadro malformados"
    ints_ok = all(isinstance(v, int) and not isinstance(v, bool) and v > 0 for v in (w, h))
    if not ints_ok or not all(math.isfinite(v) for v in valores.values()) or valores["fx"] <= 0 or valores["fy"] <= 0:
        return ctx, "intrinsecos do quadro invalidos (dimensao, focal ou centro)"
    cam = ctx.cam
    if (w, h) != (cam.width, cam.height):
        return ctx, f"intrinsecos do quadro {w}x{h} divergem do modelo de camera do contexto {cam.width}x{cam.height}"
    modelo = {"fx": cam.fx, "fy": cam.fy, "cx": cam.cx, "cy": cam.cy}
    for k, v in valores.items():
        if abs(v - modelo[k]) > TOL_REL_INTRINSECOS * abs(modelo[k]):
            return ctx, f"{k} do quadro ({v:g}) diverge do modelo de camera do contexto ({modelo[k]:g})"
    return replace(ctx, cam=replace(cam, width=w, height=h, **valores)), ""


def projetar_pe(ctx: ContextoProjecao | None, pose: Any, bbox_xyxy: Sequence[float]) -> tuple[Vec3 | None, str]:
    """(ponto no terreno sob o pe da caixa, motivo): ponto None com o motivo quando nao ha projecao CONFIAVEL
    (contexto indisponivel, pose nao medida ou nao finita, raio sem interseccao com o heightmap)."""
    if ctx is None or not ctx.disponivel:
        return None, (ctx.motivo if ctx is not None and ctx.motivo else MOTIVO_SEM_CONTEXTO)
    if not isinstance(pose, Mapping) or any(
            not isinstance(pose.get(k), (int, float)) or isinstance(pose.get(k), bool) or not math.isfinite(pose[k])
            for k in ("x", "y", "z", "yaw_deg")):
        return None, "pose do frame nao medida (x, y, z, yaw_deg finitos)"
    ponto = projetar_caixa(ctx.cam, pose, bbox_xyxy, ctx.hm)    # type: ignore[arg-type]
    return (ponto, "") if ponto is not None else (None, "raio do pe da caixa sem interseccao com o terreno")


def pe_da_caixa(bbox_xyxy: Sequence[float]) -> tuple[float, float]:
    """Pixel do pe do alvo: centro-inferior da caixa (x1+x2)/2, y2."""
    x1, y1, x2, y2 = (float(v) for v in bbox_xyxy)
    return (x1 + x2) / 2.0, max(y1, y2)


def bordas_tocadas(cam: CameraPinhole, bbox_xyxy: Sequence[float]) -> tuple[str, ...]:
    """Bordas do quadro que a caixa toca (a <= `FRACAO_BORDA` da dimensao): superior, inferior, esquerda, direita.

    Caixa que toca a borda esta cortada: embaixo o pe real esta abaixo do que se ve (a projecao superestima a
    distancia); em cima a altura estimada e subestimada; nos lados a largura/postura e incerta.
    """
    x1, y1, x2, y2 = (float(v) for v in bbox_xyxy)
    fx_, fy_ = FRACAO_BORDA * cam.width, FRACAO_BORDA * cam.height
    tocadas = []
    if min(y1, y2) <= fy_:
        tocadas.append("superior")
    if max(y1, y2) >= cam.height - fy_:
        tocadas.append("inferior")
    if min(x1, x2) <= fx_:
        tocadas.append("esquerda")
    if max(x1, x2) >= cam.width - fx_:
        tocadas.append("direita")
    return tuple(tocadas)


def caixa_truncada_embaixo(cam: CameraPinhole, bbox_xyxy: Sequence[float]) -> bool:
    """O pe esta na borda inferior (y2 >= 0,99 * altura do quadro): o pe real esta abaixo/mais perto."""
    return "inferior" in bordas_tocadas(cam, bbox_xyxy)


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
            if hi >= tb:
                # raiz a menos de TOL do fim da celula: refina ate a precisao do float para que a raiz fique DENTRO
                # da celula (ex.: 0,9999 < 1) e nao no extremo, que pertence a celula seguinte (#87)
                while hi - lo > 1e-12:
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
    Origem abaixo do solo (pose incoerente com o mapa) = `None`. Limite de celula: um ponto na aresta pertence a
    celula da direita/de cima (a regra de `altura_terreno`); o ponto devolvido sempre tem `altura_terreno` valida.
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
        if fa <= TOL_CONTATO_M:
            if not continuo and fa < -TOL_CONTATO_M:
                return None   # entrou no mapa (ou reapareceu apos lacuna) ABAIXO da superficie
            # contato exato na entrada (apos lacuna ou na borda do mapa) ou na aresta entre duas celulas (#87)
            t_hit = ta
        else:
            t_hit = _primeiro_zero(acima, ta, tb, fa, fb)
        if t_hit is not None:
            ponto = tuple(origem[k] + direcao[k] * t_hit for k in range(3))
            # Regra do limite de celula (#86): o ponto devolvido tem de ter terreno SEGUNDO `altura_terreno`, que
            # entrega uma aresta a celula da direita/de cima. Raiz exatamente na aresta cuja celula seguinte e
            # lacuna/fora do mapa nao e ponto do terreno: reinicia a busca como qualquer outra lacuna.
            if altura_terreno(hm, ponto[0], ponto[1]) is None:
                continuo = False
                continue
            return ponto  # type: ignore[return-value]
        continuo = True
    return None


def projetar_pixel(cam: CameraPinhole, pose: Mapping[str, float], u: float, v: float,
                   hm: Mapping[str, Any]) -> Vec3 | None:
    """Ponto 3D do terreno visto no pixel (u, v), ou `None` (raio sem interseccao: ceu, fora do mapa)."""
    origem, direcao = raio_do_pixel(cam, pose, u, v)
    return intersecta_heightmap(origem, direcao, hm, cam.alcance_m)


def projetar_caixa(cam: CameraPinhole, pose: Mapping[str, float], bbox_xyxy: Sequence[float],
                   hm: Mapping[str, Any]) -> Vec3 | None:
    """Ponto 3D do terreno sob o pe da caixa."""
    u, v = pe_da_caixa(bbox_xyxy)
    return projetar_pixel(cam, pose, u, v, hm)


def deslocamento_por_altura_residual(cam: CameraPinhole, pose: Mapping[str, float], bbox_xyxy: Sequence[float],
                                     hm: Mapping[str, Any], altura_m: float = ALTURA_RESIDUAL_PE_M) -> float | None:
    """Distancia horizontal entre o ponto no terreno e o ponto num terreno `altura_m` mais alto (pe com altura
    residual: contorno, terreno elevado, caixa ate o joelho). Mede o vies geometrico do pe; None sem interseccao."""
    u, v = pe_da_caixa(bbox_xyxy)
    origem, direcao = raio_do_pixel(cam, pose, u, v)
    chao = intersecta_heightmap(origem, direcao, hm, cam.alcance_m)
    alto = intersecta_heightmap((origem[0], origem[1], origem[2] - altura_m), direcao, hm, cam.alcance_m)
    if chao is None or alto is None:
        return None
    return math.hypot(chao[0] - alto[0], chao[1] - alto[1])


def altura_estimada_m(cam: CameraPinhole, pose: Mapping[str, float], bbox_xyxy: Sequence[float],
                      ponto_pe: Sequence[float]) -> float | None:
    """Altura (m) da pessoa SE ela estivesse em pe sobre `ponto_pe`: o raio pelo topo da caixa (mesma coluna do
    pe) lido na vertical do pe. Pessoa deitada da altura pequena; em pe, ~1,5-1,9 m. Caixa cortada em cima
    subestima (so afirma `>=`). None se o raio do topo nao avanca para a vertical do pe."""
    x1, y1, x2, y2 = (float(v) for v in bbox_xyxy)
    origem, d = raio_do_pixel(cam, pose, (x1 + x2) / 2.0, min(y1, y2))
    h2 = d[0] * d[0] + d[1] * d[1]
    if h2 < 1e-12:
        return None
    t = ((ponto_pe[0] - origem[0]) * d[0] + (ponto_pe[1] - origem[1]) * d[1]) / h2
    if t <= 0.0:
        return None
    return origem[2] + d[2] * t - ponto_pe[2]


# ----------------------------------------------------------- associacao veredito <-> caixa
_PESSOA = r"(?:pessoas?|homens?|mulher(?:es)?|vitimas?|corpos?|persons?|people|men|women|man|woman|bod(?:y|ies)|victims?)"
_NUMERAIS = {"duas": 2, "dois": 2, "tres": 3, "quatro": 4, "two": 2, "three": 3, "four": 4}
_DEITADA = ("deitad", "caid", "ferid", "vitima", "no chao", "inconscien", "imovel", "estendid", "lying", "laid down", "prone",
            "fallen", "injured", "victim", "on the ground", "supine", "unconscious")


def _normalizar(texto: str) -> str:
    sem_acento = unicodedata.normalize("NFKD", texto or "").encode("ascii", "ignore").decode("ascii")
    return sem_acento.lower()


def menciona_deitada(descricao: str) -> bool:
    """A descricao do VLM cita pessoa deitada/caida/ferida ou vitima (palavras-chave PT/EN em `_DEITADA`)."""
    t = _normalizar(descricao)
    return any(k in t for k in _DEITADA)


def n_pessoas_descritas(descricao: str) -> int:
    """Quantas pessoas a descricao do VLM cita: numeral + substantivo ("duas pessoas" = 2), plural sem numeral
    (>= 2) ou cada ocorrencia de substantivo no singular ("pessoa ... outra pessoa" = 2). Conta a mais na duvida:
    o erro cai do lado da ambiguidade, nunca do da pontuacao."""
    t = _normalizar(descricao)
    maior = 0
    for m in re.finditer(rf"\b({'|'.join(_NUMERAIS)})\s+(?:\w+\s+)?{_PESSOA}\b", t):
        maior = max(maior, _NUMERAIS[m.group(1)])
    plurais = 2 if re.search(r"\b(?:pessoas|homens|mulheres|vitimas|corpos|persons|people|men|women|bodies|victims)\b", t) else 0
    return max(maior, plurais, len(re.findall(rf"\b{_PESSOA}\b", t)))


def conflito_veredito_caixa(descricao: str, n_caixas: int, altura_m: float | None) -> str:
    """Motivo (texto) de a caixa nao poder ser associada ao veredito do VLM no hibrido; "" se nao ha conflito.

    * descricao cita pessoa deitada/vitima e a caixa esta sobre pessoa em pe (altura estimada >= 1,2 m);
    * descricao cita mais pessoas que caixas (alguma pessoa descrita esta fora de qualquer caixa).
    """
    if altura_m is not None and altura_m >= ALTURA_EM_PE_MIN_M and menciona_deitada(descricao):
        return "descricao_deitada_caixa_em_pe"
    if n_pessoas_descritas(descricao) > max(n_caixas, 1):
        return "mais_pessoas_descritas_que_caixas"
    return ""


def caixa_escolhida(confirmacao: Any) -> Mapping[str, Any] | None:
    """Caixa da confirmacao ESTRUTURADA da c02 (`confirmacao.box`, em pixels) no formato de uma deteccao, ou None
    (c01, sem confirmacao, nao confirmada, ou caixa invalida). Em qualquer braco o veredito ja esta amarrado a essa
    instancia: nao ha ambiguidade de associacao (`REGRAS_ASSOCIACAO` vale so sem confirmacao estruturada)."""
    if not confirmacao_conta(confirmacao)[0]:      # a MESMA regra do manifest (found, lying, sem abstencao, caixa valida)
        return None
    box = caixa_px_valida(confirmacao["box"])
    return {"bbox_xyxy": list(box), "confidence": confirmacao.get("box_conf", 0.0)}   # type: ignore[arg-type]


def selecionar_caixa(deteccoes: Sequence[Mapping[str, Any]], backend: str,
                     best: Mapping[str, Any] | None = None) -> tuple[Mapping[str, Any] | None, str, str]:
    """(caixa, motivo_ambiguo, alvo) segundo `REGRAS_ASSOCIACAO[backend]`.

    * `vlm` ou sem deteccoes: (None, `sem_caixa`, "").
    * `yolo` (yolo_only, varredura_fixa): `yolo.best` (ou a de maior confianca se `best` faltar); nunca ambiguo.
    * `yolo+vlm` (hibrido): uma caixa = ("caixa_unica", sujeita a `conflito_veredito_caixa` depois da projecao);
      varias = a de maior confianca como HIPOTESE com `caixas_multiplas`.
    Backend sem regra = ValueError (nenhuma associacao inventada).
    """
    if backend not in REGRAS_ASSOCIACAO:
        raise ValueError(f"backend {backend!r} sem regra de associacao (conhecidos: {sorted(REGRAS_ASSOCIACAO)})")
    if backend == BACKEND_VLM or not deteccoes:
        return None, AMBIGUO_SEM_CAIXA, ""
    melhor = max(deteccoes, key=lambda d: float(d.get("confidence", 0.0)))
    if backend == BACKEND_YOLO:
        return (best if isinstance(best, Mapping) and best.get("bbox_xyxy") else melhor), "", ALVO_YOLO_BEST
    if len(deteccoes) > 1:
        return melhor, AMBIGUO_CAIXAS_MULTIPLAS, ALVO_HIPOTESE
    return melhor, "", ALVO_CAIXA_UNICA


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
