"""Nucleo PURO da verificacao do GT dinamico (issue #105): projecao dos alvos no quadro e erro da caixa publicada.

Sem ROS, sem Isaac, sem rede: o `scripts/v2_gt_dinamico_check.py` coleta (caixas do anotador, `/people/poses`, pose do
drone) e usa estas funcoes; `tests/test_gt_overlay.py` as cobre com ida e volta (o modelo de camera e o MESMO de
`postura_caixa`, que o agente usa no voo).

A verificacao e INDEPENDENTE do anotador: o centro da caixa publicada para um alvo e comparado com a projecao no quadro
da posicao do alvo vinda de outra fonte (`/people/poses`, lida do agente de comportamento do IRA, ou o ground truth
da vitima) por uma pose da camera medida a parte. Alvo em movimento exige o mesmo instante: a serie de poses e
interpolada no carimbo do quadro e `melhor_deslocamento` mede o desvio temporal entre as duas bases de tempo.
"""

from __future__ import annotations

import math
import statistics
from typing import Any, Mapping, Sequence

from v2_vlm_drone import postura_caixa as pc

Vec3 = tuple[float, float, float]
Serie = Sequence[tuple[float, Vec3]]     # (t_s, (x, y, z)) ordenada por t

ALTURA_PEDESTRE_M = 1.75       # altura de um adulto em pe (centro da caixa: metade)
CENTRO_VITIMA_M = 0.20         # altura do centro de uma pessoa deitada sobre o solo
MARGEM_BORDA_PX = 2            # caixa a menos disso da borda esta cortada (nao entra na medida)
VISIBILIDADE_MIN = 0.5


def interpolar(serie: Serie, t: float, janela_max_s: float = 2.0) -> Vec3 | None:
    """Posicao no instante `t` por interpolacao linear entre as duas amostras que o cercam; None se `t` esta fora da serie
    ou as amostras vizinhas distam mais que `janela_max_s` (nunca extrapola nem atravessa um buraco)."""
    if len(serie) < 2 or t < serie[0][0] or t > serie[-1][0]:
        return None
    lo, hi = 0, len(serie) - 1
    while hi - lo > 1:
        meio = (lo + hi) // 2
        if serie[meio][0] <= t:
            lo = meio
        else:
            hi = meio
    (t0, p0), (t1, p1) = serie[lo], serie[hi]
    if t == t0:
        return p0                 # amostra exata: vale mesmo que a seguinte esteja longe
    if t1 - t0 > janela_max_s:
        return None
    a = 0.0 if t1 == t0 else (t - t0) / (t1 - t0)
    return tuple(p0[i] + a * (p1[i] - p0[i]) for i in range(3))   # type: ignore[return-value]


def pose_mais_proxima(amostras: Sequence[tuple[float, dict[str, Any]]], t: float, tol_s: float) -> tuple[dict[str, Any], float] | None:
    """(pose, dt) da amostra de `amostras` (ordenada por t) mais proxima de `t`, ou None se a mais proxima dista mais que
    `tol_s`. `dt` = t_amostra - t (negativo = a pose e anterior ao quadro)."""
    if not amostras:
        return None
    lo, hi = 0, len(amostras)
    while lo < hi:
        meio = (lo + hi) // 2
        if amostras[meio][0] < t:
            lo = meio + 1
        else:
            hi = meio
    melhor = None
    for i in (lo - 1, lo):
        if 0 <= i < len(amostras):
            dt = amostras[i][0] - t
            if melhor is None or abs(dt) < abs(melhor[1]):
                melhor = (amostras[i][1], dt)
    return melhor if melhor is not None and abs(melhor[1]) <= tol_s else None


def centro_projetado(ponto: Vec3, pose: Mapping[str, Any], intr: Mapping[str, Any], montagem: pc.MontagemCamera,
                     frame_wh: tuple[float, float]) -> tuple[float, float, float] | None:
    """(u, v, profundidade_m) do ponto no quadro, ou None se a camera e invalida ou o ponto esta atras dela."""
    return pc.pixel_do_ponto(ponto, pose, intr, montagem, frame_wh)


def alvo_pode_ser_medido(caixa: Sequence[float], visibilidade: float, frame_wh: tuple[float, float]) -> bool:
    """Caixa inteira no quadro (nao cortada pela borda) e pouco ocluida: so ela compara centro com centro."""
    x0, y0, x1, y1 = (float(v) for v in caixa)
    w, h = frame_wh
    return (visibilidade >= VISIBILIDADE_MIN and x0 > MARGEM_BORDA_PX and y0 > MARGEM_BORDA_PX
            and x1 < w - MARGEM_BORDA_PX and y1 < h - MARGEM_BORDA_PX)


def erro_do_centro(caixa: Sequence[float], ponto_centro: Vec3, pose: Mapping[str, Any], intr: Mapping[str, Any],
                   montagem: pc.MontagemCamera, frame_wh: tuple[float, float]) -> dict[str, float] | None:
    """Erro do centro da caixa publicada contra a projecao do centro do alvo: `{du, dv, dist, rel}` em pixels (`du`/`dv` =
    publicado - projetado; `rel` = `dist` / altura da caixa); None se o alvo nao projeta (atras da camera)."""
    p = centro_projetado(ponto_centro, pose, intr, montagem, frame_wh)
    if p is None:
        return None
    x0, y0, x1, y1 = (float(v) for v in caixa)
    du, dv = (x0 + x1) / 2.0 - p[0], (y0 + y1) / 2.0 - p[1]
    dist = math.hypot(du, dv)
    return {"du": du, "dv": dv, "dist": dist, "rel": dist / max(y1 - y0, 1.0), "profundidade_m": p[2]}


def iou_xyxy(a: Sequence[float], b: Sequence[float]) -> float:
    ax0, ay0, ax1, ay1 = (float(v) for v in a)
    bx0, by0, bx1, by1 = (float(v) for v in b)
    inter = max(0.0, min(ax1, bx1) - max(ax0, bx0)) * max(0.0, min(ay1, by1) - max(ay0, by0))
    uniao = (ax1 - ax0) * (ay1 - ay0) + (bx1 - bx0) * (by1 - by0) - inter
    return inter / uniao if uniao > 0 else 0.0


def caixa_de_pe_em_pe(posicao: Vec3, pose: Mapping[str, Any], intr: Mapping[str, Any], montagem: pc.MontagemCamera,
                      frame_wh: tuple[float, float], altura_m: float = ALTURA_PEDESTRE_M,
                      largura_m: float = 0.5) -> tuple[float, float, float, float] | None:
    """Caixa esperada de um adulto em pe (pe em `posicao`, topo a `altura_m`, `largura_m` de ombro a ombro) projetada no
    quadro, ou None se pe ou topo estao atras da camera. Serve ao IoU APROXIMADO contra a caixa justa do anotador
    (a justa e a dos pixels visiveis; a projetada e um prisma ideal)."""
    pe = centro_projetado(posicao, pose, intr, montagem, frame_wh)
    topo = centro_projetado((posicao[0], posicao[1], posicao[2] + altura_m), pose, intr, montagem, frame_wh)
    if pe is None or topo is None:
        return None
    meia = 0.5 * float(intr["fx"]) * largura_m / max((pe[2] + topo[2]) / 2.0, 1e-6)
    uc = (pe[0] + topo[0]) / 2.0
    return (uc - meia, min(pe[1], topo[1]), uc + meia, max(pe[1], topo[1]))


def resumo(valores: Sequence[float]) -> dict[str, float | int | None]:
    """n, mediana, p90 e maximo (None se vazio): o formato de todas as tabelas do relatorio."""
    v = sorted(float(x) for x in valores if math.isfinite(x))
    if not v:
        return {"n": 0, "mediana": None, "p90": None, "max": None}
    return {"n": len(v), "mediana": statistics.median(v), "p90": v[min(len(v) - 1, int(math.ceil(0.9 * len(v))) - 1)],
            "max": v[-1]}


def melhor_deslocamento(erros_por_deslocamento: Mapping[float, Sequence[float]]) -> tuple[float, float] | None:
    """(deslocamento_s, mediana_do_erro_px) que MINIMIZA a mediana do erro: o desvio entre a base de tempo das poses do
    alvo e a do carimbo do quadro. Deslocamento sem amostra nao entra; nenhum = None. Empate = o de menor modulo."""
    candidatos = [(s, statistics.median(e)) for s, e in erros_por_deslocamento.items() if len(e) > 0]
    if not candidatos:
        return None
    return min(candidatos, key=lambda c: (c[1], abs(c[0])))
