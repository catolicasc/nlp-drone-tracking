#!/usr/bin/env python3
"""Validacao do classificador de postura da caixa (issue #111; decisao (b) do §0 do protocolo c02, #94).

Mede `postura_caixa.classificar_postura` contra um conjunto de caixas com rotulo (vitima = `lying`, pedestre =
`standing`), imprime acuracia, matriz de confusao e quebras por condicao, aplica a regra do §0 e grava
`docs/validacao_postura.md` (texto) e `docs/validacao_postura.json` (a medicao que sustenta a constante
`confirmacao_instancia.POLITICA_POSTURA_SEM_VLM`; `tests/test_validar_postura.py` confere que as duas concordam).

FONTES do conjunto (a validacao NUNCA calibra o classificador: as constantes sao antropometricas a priori):

* `c01` (padrao): as caixas YOLO salvas em `runs/c01_deslizamento/evidencias/<run>/conf*.json` (indice.csv). A c01 e
  ANTERIOR ao GT por instancia (#93): nao ha `instancias` por quadro. O rotulo vem da re-pontuacao por projecao ja
  existente (`projecao_alvo`): pe da caixa a <= `--raio-alvo` (3 m) de uma vitima = `lying`; qualquer outra caixa =
  `standing` (nao-vitima: so ha vitimas e pedestres na cena). LIMITACAO DECLARADA: o rotulo por projecao diz onde a caixa
  esta, nao a postura de quem esta nela (um pedestre em pe a 3 m de uma vitima vira `lying`); `--rotulos` aplica as
  correcoes de inspecao visual do quadro (`docs/validacao_postura_rotulos.csv`). A pose tem so x, y, z e yaw (drone
  nivelado) e os intrinsecos sao o modelo do `sim.yaml` (evidencia anterior a #102).
* `--conjunto <jsonl>`: caixas de frames do Isaac com o anotador (#93): uma linha por caixa `{run, condicao, caixa,
  frame_wh, pose_6dof, intrinsecos, rotulo, [fonte]}`; `rotulo` = classe da INSTANCIA do GT (`vitima` -> lying,
  `pedestre` -> standing), `caixa` = bbox do anotador (classificador isolado do detector) ou do YOLO com IoU >= 0,5.
  SO esta fonte (>= `N_MIN_POR_CLASSE` por classe) pode validar a opcao (b); ver "Pendencias" do relatorio.

REGRA DO §0 (pre-registrada): acuracia >= 90 % -> (b) vigente; < 90 % -> (a) (`por_yolo` confirma qualquer pessoa).
Duas leituras, declaradas para o pesquisador conferir: `unknown` conta como ERRO (o classificador nao decidiu: nao
confirma); e, com as classes desbalanceadas, a acuracia agregada esconde uma classe sem acerto, entao (b) exige tambem
>= 90 % POR CLASSE (recall de lying e de standing) e >= `N_MIN_POR_CLASSE` amostras em cada classe. Sem isso a validacao e
INCONCLUSIVA e vale (a) ate haver dados (a opcao (b) nao se afirma sem medida).

Uso (precisa de PyYAML; no WSL):
    python3 scripts/validar_postura.py [runs/c01_deslizamento] [--conjunto frames_isaac.jsonl] [--sem-gravar]
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import sys
from collections import Counter, defaultdict
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Mapping, Sequence

_RAIZ = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(_RAIZ / "ros2_ws" / "src" / "v2_vlm_drone"))
sys.path.insert(0, str(_RAIZ / "scripts"))

import repontuar_projecao as rp  # noqa: E402  (wilson, camera do sim.yaml, heightmap por terreno)
from v2_vlm_drone import ground_truth as gtm  # noqa: E402
from v2_vlm_drone import postura_caixa as pc  # noqa: E402
from v2_vlm_drone import projecao_alvo as pa  # noqa: E402
from v2_vlm_drone.tool_defs import (  # noqa: E402
    POLITICA_POSTURA_CLASSIFICADOR,
    POLITICA_POSTURA_QUALQUER_PESSOA,
    POSTURA_LYING,
    POSTURA_STANDING,
    POSTURA_UNKNOWN,
)

LIMIAR_ACURACIA = 0.90          # §0: acuracia minima para (b)
N_MIN_POR_CLASSE = 30           # amostras minimas por classe para a medida valer (Wilson 95 % de 27/30 ja passa de 74 %)
RAIO_ALVO_M = pa.RAIO_ALVO_PADRAO_M
RAIO_PEDESTRE_M = pa.RAIO_PEDESTRE_M
CLASSES = (POSTURA_LYING, POSTURA_STANDING)
PREDICOES = (POSTURA_LYING, POSTURA_STANDING, POSTURA_UNKNOWN)
VARIANTE_RAZAO = "razao"                       # a regra de antes (largura/altura): referencia
VARIANTE_GEO_PLANO = "geometria_plano"         # pose + intrinsecos + solo plano z=0: o que o agente calcula em voo
VARIANTE_GEO_TERRENO = "geometria_terreno"     # idem, com o heightmap da cena: referencia (o agente nao o tem)
VARIANTES = (VARIANTE_RAZAO, VARIANTE_GEO_PLANO, VARIANTE_GEO_TERRENO)
VARIANTE_DECISORIA = VARIANTE_GEO_PLANO
ROTULO_PROJECAO = "projecao"
ROTULO_MANUAL = "manual"
ROTULO_INSTANCIA = "instancia"
STATUS_VALIDADA, STATUS_REPROVADA, STATUS_INCONCLUSIVA = "validada", "reprovada", "inconclusiva"
ARQ_MD, ARQ_JSON, ARQ_ROTULOS = "docs/validacao_postura.md", "docs/validacao_postura.json", "docs/validacao_postura_rotulos.csv"
FAIXAS_DIST_M = ((0.0, 6.0), (6.0, 12.0), (12.0, math.inf))
ROTULO_DE_CLASSE = {"vitima": POSTURA_LYING, "pedestre": POSTURA_STANDING}
ALTURA_CORPO_DEITADO_M = 0.15      # centro do corpo deitado acima do solo (cobertura do detector)


@dataclass(frozen=True)
class Amostra:
    """Uma caixa com rotulo. `terreno` (heightmap) so existe na fonte c01; `extra` leva as colunas de estratificacao."""
    fonte: str
    run: str
    condicao: str
    idx: int
    caixa: tuple[float, float, float, float]
    frame_wh: tuple[float, float]
    pose: Mapping[str, Any]
    intrinsecos: Mapping[str, Any]
    rotulo: str
    rotulo_origem: str
    terreno: Mapping[str, Any] | None = None
    extra: Mapping[str, Any] = field(default_factory=dict)


# ------------------------------------------------------------------ classificacao por variante
def predizer(a: Amostra, variante: str, montagem: pc.MontagemCamera) -> tuple[str, float, str]:
    """`(postura, confianca, motivo)` da caixa pela `variante` (a razao ignora pose e intrinsecos)."""
    if variante == VARIANTE_RAZAO:
        return pc.classificar_postura(a.caixa, a.frame_wh)
    solo = None
    if variante == VARIANTE_GEO_TERRENO and a.terreno is not None:
        hm = a.terreno
        solo = lambda o, d: pa.intersecta_heightmap(o, d, hm)   # noqa: E731  (mesmo raio do scorer)
    return pc.classificar_postura(a.caixa, a.frame_wh, a.pose, a.intrinsecos, montagem=montagem, intersecta_solo=solo)


# ------------------------------------------------------------------ metricas e regra do §0
@dataclass(frozen=True)
class Metricas:
    n: int
    n_por_classe: Mapping[str, int]
    confusao: Mapping[str, Mapping[str, int]]    # rotulo -> predicao -> contagem
    acuracia: float
    ic: tuple[float, float]
    recall: Mapping[str, float | None]
    acuracia_decidida: float | None
    taxa_abstencao: float | None


def metricas(rotulos: Sequence[str], predicoes: Sequence[str]) -> Metricas:
    """Acuracia (acertos / n; `unknown` = erro), IC de Wilson, recall por classe, acuracia entre as decididas, abstencao."""
    conf: dict[str, dict[str, int]] = {c: {p: 0 for p in PREDICOES} for c in CLASSES}
    for r, p in zip(rotulos, predicoes):
        conf[r][p] += 1
    n = len(rotulos)
    acertos = sum(conf[c][c] for c in CLASSES)
    n_cl = {c: sum(conf[c].values()) for c in CLASSES}
    decididas = n - sum(conf[c][POSTURA_UNKNOWN] for c in CLASSES)
    p, lo, hi = rp.wilson(acertos, n)
    return Metricas(
        n, n_cl, conf, p, (lo, hi),
        {c: (conf[c][c] / n_cl[c] if n_cl[c] else None) for c in CLASSES},
        (acertos / decididas if decididas else None),
        ((n - decididas) / n if n else None))


@dataclass(frozen=True)
class Decisao:
    status: str
    politica: str
    motivo: str


def decidir_politica(m: Metricas, limiar: float = LIMIAR_ACURACIA, n_min: int = N_MIN_POR_CLASSE) -> Decisao:
    """Regra do §0 (docstring do modulo): (b) so com amostras suficientes nas duas classes E acuracia, recall(lying) e
    recall(standing) >= `limiar`; classe sem amostras suficientes = inconclusiva (vale (a)); medida abaixo = reprovada ((a))."""
    faltam = [f"{c}: {m.n_por_classe[c]}/{n_min}" for c in CLASSES if m.n_por_classe[c] < n_min]
    if faltam:
        return Decisao(STATUS_INCONCLUSIVA, POLITICA_POSTURA_QUALQUER_PESSOA,
                       f"amostras insuficientes por classe ({'; '.join(faltam)}): a opcao (b) nao se afirma sem medida")
    abaixo = [nome for nome, v in (("acuracia", m.acuracia), *((f"recall({c})", m.recall[c]) for c in CLASSES))
              if v is None or v < limiar]
    if abaixo:
        return Decisao(STATUS_REPROVADA, POLITICA_POSTURA_QUALQUER_PESSOA,
                       f"abaixo de {limiar:.0%}: {', '.join(abaixo)}")
    return Decisao(STATUS_VALIDADA, POLITICA_POSTURA_CLASSIFICADOR, f"acuracia e recall por classe >= {limiar:.0%}")


# ------------------------------------------------------------------ fonte c01 (caixas YOLO + rotulo por projecao)
def ler_rotulos_manuais(path: Path | None) -> dict[tuple[str, int], tuple[str, str]]:
    """`(run, idx_caixa) -> (rotulo, observacao)` do CSV de inspecao visual; ausente = vazio."""
    if path is None or not path.is_file():
        return {}
    out: dict[tuple[str, int], tuple[str, str]] = {}
    with path.open(newline="", encoding="utf-8") as f:
        for linha in csv.DictReader(f):
            if linha["rotulo"] not in CLASSES:
                raise ValueError(f"{path}: rotulo invalido {linha['rotulo']!r} (use {CLASSES})")
            out[(linha["run"], int(linha["idx_caixa"]))] = (linha["rotulo"], linha.get("observacao", ""))
    return out


def _intrinsecos(cam: pa.CameraPinhole) -> dict[str, float]:
    return {"width": cam.width, "height": cam.height, "fx": cam.fx, "fy": cam.fy, "cx": cam.cx, "cy": cam.cy}


def _amostras_do_quadro(ev: Mapping[str, Any], linha: Mapping[str, str], gt: Mapping[str, Any], hm: Mapping[str, Any],
                        cam: pa.CameraPinhole, manuais: Mapping[tuple[str, int], tuple[str, str]],
                        raio_alvo_m: float) -> list[Amostra]:
    """As amostras (uma por caixa YOLO) de UM quadro da c01; quadro sem pose medida ou sem caixas = nenhuma."""
    pose = ev.get("pose") or {}
    if not ev.get("pose_medida") or any(not isinstance(pose.get(k), (int, float)) for k in ("x", "y", "z", "yaw_deg")):
        return []
    vitimas, pedestres = gtm.pessoas_alvo(gt), gtm.pedestres_spawn(gt)
    out = []
    for i, d in enumerate((ev.get("yolo") or {}).get("detections") or []):
        caixa = pc.caixa_px_valida(d.get("bbox_xyxy"), cam.width, cam.height)
        if caixa is None:
            continue
        ponto = pa.projetar_caixa(cam, pose, caixa, hm)
        cl = pa.classificar_ponto(ponto, vitimas, pedestres, raio_alvo_m, RAIO_PEDESTRE_M)
        rotulo = POSTURA_LYING if cl.classe == pa.VERDADEIRA_PROJETADA else POSTURA_STANDING
        origem = ROTULO_PROJECAO
        if (linha["run"], i) in manuais:
            rotulo, origem = manuais[(linha["run"], i)][0], ROTULO_MANUAL
        origem_cam, _ = pa.raio_do_pixel(cam, pose, *pa.pe_da_caixa(caixa))
        out.append(Amostra(
            "c01", linha["run"], linha["condicao"], i, caixa, (float(cam.width), float(cam.height)),
            {k: float(pose[k]) for k in ("x", "y", "z", "yaw_deg")}, _intrinsecos(cam), rotulo, origem, hm,
            {"classe_projetada": cl.classe, "dist_vitima_m": cl.dist_vitima_m,
             "dist_camera_m": math.dist(origem_cam, ponto) if ponto is not None else None}))
    return out


def carregar_c01(campanha: Path, raiz: Path, cam: pa.CameraPinhole, manuais: Mapping[tuple[str, int], tuple[str, str]],
                 raio_alvo_m: float = RAIO_ALVO_M) -> tuple[list[Amostra], list[dict[str, Any]], list[str]]:
    """(amostras, quadros, avisos): as caixas YOLO de `evidencias/indice.csv` e, por quadro, o que a cobertura do detector
    precisa (`quadros`: vitimas deitadas, pose, caixas)."""
    cenario, amostras, quadros, avisos = rp.Cenario(raiz), [], [], []
    indice = campanha / "evidencias" / "indice.csv"
    if not indice.is_file():
        raise rp.RepontuacaoErro(f"{indice} ausente (rode scripts/empacotar_evidencias.py)")
    with indice.open(newline="", encoding="utf-8") as f:
        linhas = list(csv.DictReader(f))
    for linha in linhas:
        ev = rp._ler_json(campanha / "evidencias" / linha["arquivo_json"])
        if "yolo" not in ev:        # vlm_only: o YOLO nao rodou, nao ha caixa nem cobertura a medir
            continue
        gt = rp._ler_json(campanha / linha["run"] / "ground_truth.json")
        m = rp._ler_json(campanha / linha["run"] / "manifest.json")
        hm = cenario.heightmap(str((m.get("config") or {}).get("terrain") or gt.get("terrain") or ""))
        achadas = _amostras_do_quadro(ev, linha, gt, hm, cam, manuais, raio_alvo_m)
        if not achadas and (ev.get("yolo") or {}).get("detections"):
            avisos.append(f"{linha['run']}: quadro sem pose medida ou caixas invalidas (fora do conjunto)")
        amostras += achadas
        quadros.append({"run": linha["run"], "pose": ev.get("pose"), "pose_medida": ev.get("pose_medida"),
                        "caixas": [tuple(float(v) for v in d["bbox_xyxy"]) for d in (ev["yolo"].get("detections") or [])
                                   if pc.caixa_px_valida(d.get("bbox_xyxy")) is not None],
                        "vitimas": [(float(v["x"]), float(v["y"]), float(v.get("z", 0.0))) for v in gt.get("victims") or []
                                    if v.get("pose") == "deitada"]})
    return amostras, quadros, avisos


# ------------------------------------------------------------------ fonte externa (frames do Isaac com o anotador)
CAMPOS_CONJUNTO = ("run", "condicao", "caixa", "frame_wh", "pose_6dof", "intrinsecos", "rotulo")


def carregar_conjunto(path: Path) -> list[Amostra]:
    """Caixas de frames do Isaac (`--conjunto`, JSONL; esquema no docstring do modulo). Linha invalida = erro explicito."""
    out: list[Amostra] = []
    for n, bruta in enumerate(path.read_text(encoding="utf-8").splitlines(), start=1):
        if not bruta.strip():
            continue
        j = json.loads(bruta)
        faltam = [k for k in CAMPOS_CONJUNTO if k not in j]
        rotulo = ROTULO_DE_CLASSE.get(j.get("rotulo"), j.get("rotulo"))
        caixa = pc.caixa_px_valida(j.get("caixa"))
        if faltam or rotulo not in CLASSES or caixa is None or len(j["frame_wh"]) != 2:
            raise ValueError(f"{path}:{n}: linha invalida (faltam {faltam}; rotulo={j.get('rotulo')!r}; caixa={j.get('caixa')!r})")
        out.append(Amostra(str(j.get("fonte", "isaac")), str(j["run"]), str(j["condicao"]), n, caixa,
                           (float(j["frame_wh"][0]), float(j["frame_wh"][1])), j["pose_6dof"], j["intrinsecos"],
                           rotulo, ROTULO_INSTANCIA, None, {"dist_camera_m": j.get("dist_camera_m")}))
    return out


# ------------------------------------------------------------------ cobertura do detector (limite a montante do classificador)
def cobertura_detector(quadros: Sequence[Mapping[str, Any]], cam: pa.CameraPinhole,
                       montagem: pc.MontagemCamera) -> dict[str, Any]:
    """Das vitimas DEITADAS do GT cujo ponto cai dentro do quadro, quantas ficam dentro de alguma caixa do YOLO. Mede o
    que o classificador nem chega a ver (achado 4 do Codex em #92): a caixa so existe se o detector a produz. Oclusao e
    ignorada (o ponto projetado pode estar atras de relevo): a contagem e um LIMITE SUPERIOR das visiveis."""
    visiveis = cobertas = quadros_com_vitima = 0
    intr = _intrinsecos(cam)
    for q in quadros:
        pose = q["pose"]
        if not q["pose_medida"] or not isinstance(pose, Mapping):
            continue
        no_quadro = 0
        for x, y, z in q["vitimas"]:
            px = pc.pixel_do_ponto((x, y, z + ALTURA_CORPO_DEITADO_M), pose, intr, montagem)
            if px is None or not (0.0 <= px[0] <= cam.width and 0.0 <= px[1] <= cam.height):
                continue
            no_quadro += 1
            visiveis += 1
            cobertas += any(b[0] <= px[0] <= b[2] and b[1] <= px[1] <= b[3] for b in q["caixas"])
        quadros_com_vitima += no_quadro > 0
    return {"quadros_analisados": len(quadros), "quadros_com_vitima_no_campo": quadros_com_vitima,
            "vitimas_no_campo": visiveis, "vitimas_dentro_de_caixa_yolo": cobertas}


# ------------------------------------------------------------------ varredura sintetica (consistencia geometrica)
def _prisma(centro_xy: tuple[float, float], comprimento: float, largura: float, altura: float, azimute_deg: float):
    """Os 8 cantos de um prisma sobre o solo (z de 0 a `altura`) com o comprimento a `azimute_deg` do eixo x."""
    a = math.radians(azimute_deg)
    ex, ey = math.cos(a), math.sin(a)
    for sc in (-0.5, 0.5):
        for sl in (-0.5, 0.5):
            for z in (0.0, altura):
                yield (centro_xy[0] + sc * comprimento * ex - sl * largura * ey,
                       centro_xy[1] + sc * comprimento * ey + sl * largura * ex, z)


def _caixa_do_prisma(cantos, pose, intr, montagem, frame_wh):
    """bbox dos cantos projetados, so se TODOS caem no quadro (sem caixa cortada); senao None."""
    pxs = [pc.pixel_do_ponto(c, pose, intr, montagem) for c in cantos]
    if any(p is None for p in pxs):
        return None
    us, vs = [p[0] for p in pxs], [p[1] for p in pxs]
    caixa = (min(us), min(vs), max(us), max(vs))
    return caixa if caixa[0] > 2 and caixa[1] > 2 and caixa[2] < frame_wh[0] - 2 and caixa[3] < frame_wh[1] - 2 else None


def varredura_sintetica(cam: pa.CameraPinhole, montagem: pc.MontagemCamera) -> dict[str, dict[str, Counter]]:
    """Adulto em pe (0,5 x 0,3 x 1,75 m) e deitado (1,8 x 0,5 x 0,25 m, em 6 azimutes) projetados pelo MESMO modelo de
    camera, a varias altitudes e distancias, drone nivelado: `{variante: {rotulo: Counter(predicao)}}` para a razao e a
    geometria. PROVA DE CONSISTENCIA do classificador com o modelo (nao de validade: o modelo e o mesmo nos dois lados);
    nao entra na decisao do §0."""
    intr, quadro = _intrinsecos(cam), (float(cam.width), float(cam.height))
    res: dict[str, dict[str, Counter]] = {v: {c: Counter() for c in CLASSES} for v in (VARIANTE_RAZAO, VARIANTE_GEO_PLANO)}
    for altitude in (3.0, 5.0, 8.0):
        pose = {"x": 0.0, "y": 0.0, "z": altitude, "yaw_deg": 0.0}
        for dist in (6.0, 9.0, 12.0, 16.0, 20.0, 30.0):
            for lateral in (-4.0, 0.0, 4.0):
                alvos = [(POSTURA_STANDING, (0.5, 0.3, 1.75, 0.0))] + [
                    (POSTURA_LYING, (1.8, 0.5, 0.25, az)) for az in (0.0, 30.0, 60.0, 90.0, 120.0, 150.0)]
                for rotulo, (comp, larg, alt, az) in alvos:
                    caixa = _caixa_do_prisma(list(_prisma((dist, lateral), comp, larg, alt, az)), pose, intr, montagem, quadro)
                    if caixa is None:
                        continue
                    for variante in res:
                        a = Amostra("sintetica", "-", "-", 0, caixa, quadro, pose, intr, rotulo, "sintetico")
                        res[variante][rotulo][predizer(a, variante, montagem)[0]] += 1
    return res


# ------------------------------------------------------------------ estratos
def _faixa(d: float | None) -> str:
    if d is None:
        return "sem_projecao"
    lo, hi = next((f for f in FAIXAS_DIST_M if f[0] <= d < f[1]), FAIXAS_DIST_M[-1])
    return f"{lo:g}-{hi:g} m" if math.isfinite(hi) else f">= {lo:g} m"


def estratos(amostras: Sequence[Amostra], predicoes: Sequence[str]) -> dict[str, dict[str, dict[str, int]]]:
    """`{estrato: {valor: {n, acertos, unknown}}}` por condicao, borda (cortada pelo quadro ou nao) e distancia a camera."""
    out: dict[str, dict[str, dict[str, int]]] = defaultdict(lambda: defaultdict(lambda: {"n": 0, "acertos": 0, "unknown": 0}))
    for a, p in zip(amostras, predicoes):
        bordas = pc.bordas_tocadas(a.caixa, a.frame_wh)
        for estrato, valor in (("condicao", a.condicao), ("borda", "cortada" if bordas else "inteira"),
                               ("distancia_camera", _faixa(a.extra.get("dist_camera_m")))):
            c = out[estrato][valor]
            c["n"] += 1
            c["acertos"] += p == a.rotulo
            c["unknown"] += p == POSTURA_UNKNOWN
    return {k: {v: dict(c) for v, c in sorted(d.items())} for k, d in out.items()}


# ------------------------------------------------------------------ relatorio
def avaliar(amostras: Sequence[Amostra], montagem: pc.MontagemCamera) -> dict[str, Any]:
    """Todas as variantes sobre o conjunto: `{variante: {metricas, predicoes, motivos}}`."""
    saida: dict[str, Any] = {}
    for v in VARIANTES:
        preds = [predizer(a, v, montagem) for a in amostras]
        saida[v] = {"metricas": metricas([a.rotulo for a in amostras], [p[0] for p in preds]),
                    "predicoes": [p[0] for p in preds], "motivos": Counter(p[2] for p in preds)}
    return saida


def _pct(v: float | None) -> str:
    return "n/d" if v is None else f"{100 * v:.1f} %".replace(".", ",")


def _tabela_variantes(res: Mapping[str, Any]) -> list[str]:
    linhas = ["| Variante | n | acurácia [IC 95 %] | recall lying | recall standing | abstenção (unknown) |",
              "| --- | ---: | --- | ---: | ---: | ---: |"]
    for v in VARIANTES:
        m: Metricas = res[v]["metricas"]
        linhas.append(f"| `{v}`{' (decisória)' if v == VARIANTE_DECISORIA else ''} | {m.n} | {_pct(m.acuracia)} "
                      f"[{_pct(m.ic[0])}; {_pct(m.ic[1])}] | {_pct(m.recall[POSTURA_LYING])} | "
                      f"{_pct(m.recall[POSTURA_STANDING])} | {_pct(m.taxa_abstencao)} |")
    return linhas


def _tabela_confusao(m: Metricas) -> list[str]:
    linhas = ["| rótulo \\ predição | lying | standing | unknown | n |", "| --- | ---: | ---: | ---: | ---: |"]
    for c in CLASSES:
        linhas.append(f"| {c} | " + " | ".join(str(m.confusao[c][p]) for p in PREDICOES) + f" | {m.n_por_classe[c]} |")
    return linhas


def _linhas_estratos(est: Mapping[str, Mapping[str, Mapping[str, int]]]) -> list[str]:
    linhas = ["| Estrato | Valor | n | acertos | unknown |", "| --- | --- | ---: | ---: | ---: |"]
    for estrato, valores in est.items():
        for valor, c in valores.items():
            linhas.append(f"| {estrato} | {valor} | {c['n']} | {c['acertos']} | {c['unknown']} |")
    return linhas


def _linhas_sintetico(sint: Mapping[str, Mapping[str, Counter]]) -> list[str]:
    linhas = ["| Variante | rótulo | n | lying | standing | unknown | erros (troca lying↔standing) |", "| --- | --- | ---: | ---: | ---: | ---: | ---: |"]
    for v, por_rotulo in sint.items():
        for c in CLASSES:
            k = por_rotulo[c]
            erro = k[POSTURA_STANDING if c == POSTURA_LYING else POSTURA_LYING]
            linhas.append(f"| `{v}` | {c} | {sum(k.values())} | {k[POSTURA_LYING]} | {k[POSTURA_STANDING]} | {k[POSTURA_UNKNOWN]} | {erro} |")
    return linhas


def montar_relatorio(ctx: Mapping[str, Any]) -> str:
    """Markdown de `docs/validacao_postura.md` a partir do contexto de `executar` (so dados; sem data/hora)."""
    res, dec = ctx["resultado"], ctx["decisao"]
    m: Metricas = res[VARIANTE_DECISORIA]["metricas"]
    cob = ctx["cobertura"]
    L = ["# Validação do classificador de postura (#111)", "",
         f"Gerado por `{ctx['comando']}`. Núcleo: `postura_caixa.classificar_postura`; regra do §0 do protocolo c02 (#94).", "",
         f"## Decisão: política efetiva dos braços sem VLM = **`{dec.politica}`** — validação **{dec.status}**", "",
         f"- {dec.motivo}.",
         *([f"- A leitura LITERAL do §0 (só a acurácia agregada) daria (b): {_pct(m.acuracia)} ≥ {LIMIAR_ACURACIA:.0%}. NÃO foi "
            "aplicada: o conjunto não tem vítima nenhuma (todas as caixas são de pedestres), então o número mede especificidade, "
            "não a tarefa. Pesquisador: confirmar a leitura por classe (n ≥ "
            f"{N_MIN_POR_CLASSE} cada) ou dispensá-la."] if dec.status == STATUS_INCONCLUSIVA and m.acuracia >= LIMIAR_ACURACIA else []),
         f"- Regra (§0): acurácia ≥ {LIMIAR_ACURACIA:.0%} → (b) `classificador`; < {LIMIAR_ACURACIA:.0%} → (a) `qualquer_pessoa`. "
         f"Leituras declaradas: `unknown` conta como erro; (b) exige também ≥ {LIMIAR_ACURACIA:.0%} por classe e ≥ "
         f"{N_MIN_POR_CLASSE} amostras em cada classe (classes desbalanceadas escondem uma classe sem acerto na média).",
         f"- Variante decisória: `{VARIANTE_DECISORIA}` (pose 6-DoF + intrínsecos + solo plano z = 0 — o que o agente calcula em voo).",
         f"- Acurácia agregada medida: **{_pct(m.acuracia)}** (n = {m.n}); recall `lying` = {_pct(m.recall[POSTURA_LYING])} "
         f"(n = {m.n_por_classe[POSTURA_LYING]}), recall `standing` = {_pct(m.recall[POSTURA_STANDING])} "
         f"(n = {m.n_por_classe[POSTURA_STANDING]}).", "",
         "## 1. Conjunto de validação", "",
         f"Fonte: {ctx['fonte_texto']}", "", *ctx["limitacoes"], "",
         "## 2. Resultado por variante", "", *_tabela_variantes(res), "",
         f"Matriz de confusão da variante decisória (`{VARIANTE_DECISORIA}`):", "", *_tabela_confusao(m), "",
         "Motivos devolvidos pelo classificador (variante decisória): "
         + ", ".join(f"`{k}` × {v}" for k, v in sorted(res[VARIANTE_DECISORIA]["motivos"].items())) + ".", "",
         "## 3. Por condição", "", *_linhas_estratos(ctx["estratos"]), ""]
    if cob is not None:
        L += ["## 4. Cobertura do detector (limite a montante do classificador)", "",
              f"Nos {cob['quadros_analisados']} quadros da c01 com YOLO, {cob['quadros_com_vitima_no_campo']} têm ao menos uma vítima "
              f"deitada do GT dentro do campo de visão (limite superior: oclusão ignorada); das {cob['vitimas_no_campo']} vítimas "
              f"no campo, **{cob['vitimas_dentro_de_caixa_yolo']}** ficam dentro de alguma caixa do YOLO. A caixa só existe "
              "se o detector a produz: um classificador perfeito não confirma uma vítima que o YOLOv8n não enquadra "
              "(achado 4 do Codex em #92; o classificador é o gargalo só DEPOIS da detecção).", ""]
    L += ["## 5. Varredura sintética (consistência geométrica; NÃO entra na decisão)", "",
          "Adulto em pé e deitado (6 azimutes) projetados pelo mesmo modelo de câmera a 3 altitudes × 6 distâncias × 3 posições "
          "laterais, drone nivelado, só caixas inteiras no quadro. Mostra a falha da razão com a câmera inclinada e que a "
          "geometria não troca as classes dentro do modelo; é prova de consistência, não de validade (o modelo é o mesmo "
          "dos dois lados).", "", *_linhas_sintetico(ctx["sintetico"]), "",
          "## 6. Pendências", "", *ctx["pendencias"], "",
          "## 7. Reprodução", "", "```bash", ctx["comando"], "```", ""]
    return "\n".join(L)


PENDENCIAS_PADRAO = [
    "- **Frames do Isaac com o anotador (#93)** para validar a opção (b): ≥ "
    f"{N_MIN_POR_CLASSE} caixas de vítima deitada e ≥ {N_MIN_POR_CLASSE} de pedestre em pé, variando orientação da vítima no "
    "chão, distância (6–30 m), altitude (3–9 m), inclinação e borda do quadro. Cada linha do `--conjunto` (JSONL): "
    "`{run, condicao, caixa, frame_wh, pose_6dof, intrinsecos, rotulo, [dist_camera_m]}` com `rotulo` = classe da "
    "instância do GT (`vitima`/`pedestre`), `caixa` = bbox do anotador (isola o classificador do detector) e, num segundo "
    "conjunto, a caixa do YOLO com IoU ≥ 0,5 com a instância (mede o conjunto detector + classificador); `pose_6dof` e "
    "`intrinsecos` vêm da evidência do quadro (associados, `associacao_quadro`), `rotulo` do `gt_frames.jsonl` da run.",
    "- Enquanto isso a política efetiva é **(a) provisória**: trocar para (b) é UMA edição "
    "(`confirmacao_instancia.POLITICA_POSTURA_SEM_VLM`) junto com a regravação de `docs/validacao_postura.json` por este script.",
]


def executar(campanha: Path, raiz: Path, sim_yaml: Path, rotulos: Path | None, conjunto: Path | None,
             raio_alvo_m: float, comando: str) -> dict[str, Any]:
    """Monta o conjunto, mede, decide e devolve o contexto do relatorio (nada e gravado aqui)."""
    cam, _ = rp.carregar_camera(sim_yaml)
    montagem = pc.MontagemCamera(cam.pitch_down_deg, cam.offset_corpo)
    avisos: list[str] = []
    if conjunto is not None:
        amostras, quadros, cobertura = carregar_conjunto(conjunto), [], None
        fonte = f"`{conjunto.name}`: caixas de frames do Isaac com o anotador (rótulo = classe da instância do GT)."
        limitacoes = ["Rótulo pela classe da INSTÂNCIA do GT por frame (`vitima` = lying, `pedestre` = standing)."]
    else:
        manuais = ler_rotulos_manuais(rotulos)
        amostras, quadros, avisos = carregar_c01(campanha, raiz, cam, manuais, raio_alvo_m)
        cobertura = cobertura_detector(quadros, cam, montagem)
        fonte = (f"caixas YOLO salvas em `{campanha.name}/evidencias` ({len(quadros)} quadros com YOLO, {len(amostras)} caixas); "
                 "rótulo pela re-pontuação por projeção (pé da caixa ≤ "
                 f"{raio_alvo_m:g} m de vítima = `lying`; demais = `standing`) com as correções de inspeção visual de "
                 f"`{ARQ_ROTULOS}` ({sum(a.rotulo_origem == ROTULO_MANUAL for a in amostras)} caixas).")
        limitacoes = [
            "- **Limitação (declarada):** a c01 é anterior ao GT por instância (#93); não há `instancias` por quadro. O rótulo "
            "por projeção diz ONDE a caixa está, não a postura de quem está nela: um pedestre em pé a ≤ 3 m de uma vítima vira "
            "`lying`. Nas caixas assim rotuladas a inspeção visual do quadro (executor e Codex em #92) mostrou pedestres em pé, com a "
            "vítima deitada visível FORA da caixa — ver `docs/validacao_postura_rotulos.csv`.",
            "- Pose da evidência = x, y, z e yaw (drone nivelado, sem quaternion: evidência anterior a #102); intrínsecos = modelo "
            "do `sim.yaml` (não a CameraInfo do quadro). O terreno da c01 é quase plano (z ≈ 0,1 m), por isso `geometria_plano` "
            "≈ `geometria_terreno`.",
            "- O conjunto não tem amostra confiável de `lying` (ver a cobertura do detector): **a sensibilidade do classificador "
            "a vítimas deitadas NÃO foi medida**; só a especificidade em pedestres."]
    resultado = avaliar(amostras, montagem)
    decisao = decidir_politica(resultado[VARIANTE_DECISORIA]["metricas"])
    return {"resultado": resultado, "decisao": decisao, "estratos": estratos(amostras, resultado[VARIANTE_DECISORIA]["predicoes"]),
            "cobertura": cobertura, "sintetico": varredura_sintetica(cam, montagem), "fonte_texto": fonte,
            "limitacoes": limitacoes, "pendencias": PENDENCIAS_PADRAO, "avisos": avisos, "comando": comando,
            "n_amostras": len(amostras)}


def para_json(ctx: Mapping[str, Any]) -> dict[str, Any]:
    """`docs/validacao_postura.json`: a medicao que sustenta a politica efetiva (o teste a compara com a constante)."""
    m: Metricas = ctx["resultado"][VARIANTE_DECISORIA]["metricas"]
    d: Decisao = ctx["decisao"]
    return {"issue": 111, "variante_decisoria": VARIANTE_DECISORIA, "limiar_acuracia": LIMIAR_ACURACIA,
            "n_min_por_classe": N_MIN_POR_CLASSE, "status": d.status, "politica": d.politica, "motivo": d.motivo,
            "n": m.n, "n_por_classe": dict(m.n_por_classe), "acuracia": m.acuracia, "recall": dict(m.recall),
            "taxa_abstencao": m.taxa_abstencao, "confusao": {c: dict(v) for c, v in m.confusao.items()},
            "cobertura_detector": ctx["cobertura"], "comando": ctx["comando"]}


def _imprimir(ctx: Mapping[str, Any]) -> None:
    res: Mapping[str, Any] = ctx["resultado"]
    print(f"conjunto: {ctx['n_amostras']} caixas")
    for linha in _tabela_variantes(res):
        print(linha)
    print()
    for linha in _tabela_confusao(res[VARIANTE_DECISORIA]["metricas"]):
        print(linha)
    d: Decisao = ctx["decisao"]
    print(f"\nregra do §0 -> {d.status}: politica efetiva `{d.politica}` ({d.motivo})")
    if ctx["cobertura"] is not None:
        c = ctx["cobertura"]
        print(f"cobertura do detector: {c['vitimas_dentro_de_caixa_yolo']}/{c['vitimas_no_campo']} vitimas deitadas no campo "
              "dentro de alguma caixa YOLO")
    for a in ctx["avisos"]:
        print("  ~", a)


def comando_de(conjunto: Path | None) -> str:
    """O comando que reproduz o relatorio (vai no `.md` e no `.json`)."""
    return "python3 scripts/validar_postura.py" + (f" --conjunto {conjunto}" if conjunto else " runs/c01_deslizamento")


def main(argv: Sequence[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("campanha", type=Path, nargs="?", default=_RAIZ / "runs" / "c01_deslizamento")
    ap.add_argument("--conjunto", type=Path, help="JSONL de frames do Isaac com o anotador (substitui a fonte c01)")
    ap.add_argument("--rotulos", type=Path, default=_RAIZ / ARQ_ROTULOS, help="correcoes manuais de rotulo (fonte c01)")
    ap.add_argument("--raio-alvo", type=float, default=RAIO_ALVO_M)
    ap.add_argument("--sim-yaml", type=Path, default=_RAIZ / "config" / "sim.yaml")
    ap.add_argument("--raiz", type=Path, default=_RAIZ)
    ap.add_argument("--saida-md", type=Path, default=_RAIZ / ARQ_MD)
    ap.add_argument("--saida-json", type=Path, default=_RAIZ / ARQ_JSON)
    ap.add_argument("--sem-gravar", action="store_true", help="so imprime (nao grava docs/validacao_postura.*)")
    a = ap.parse_args(argv)
    comando = comando_de(a.conjunto)
    try:
        ctx = executar(a.campanha.resolve(), a.raiz, a.sim_yaml, a.rotulos, a.conjunto, a.raio_alvo, comando)
    except (rp.RepontuacaoErro, ValueError, OSError) as e:
        print(f"erro: {e}", file=sys.stderr)
        return 2
    _imprimir(ctx)
    if not a.sem_gravar:
        a.saida_md.write_text(montar_relatorio(ctx), encoding="utf-8")
        a.saida_json.write_text(json.dumps(para_json(ctx), indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
        print(f"gravados: {a.saida_md}, {a.saida_json}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
