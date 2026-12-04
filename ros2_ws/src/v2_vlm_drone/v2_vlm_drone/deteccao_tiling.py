"""Tiling do detector de pessoa (issue #113): grade de recortes, fusao com NMS global e leitura do texto `LxC[@sobreposicao]`.

Nucleo puro (stdlib): o detector real (`yolo_detector.YoloPersonDetector`) so recorta o quadro com estes retangulos, roda o
modelo em cada recorte e devolve as caixas a `fundir_recortes`. O formato do campo `config.detector.tiling`
(`{linhas, colunas, sobreposicao}`) e de `detector_info`; esta e a unica implementacao do que ele descreve.

Por que fundir com cuidado: com sobreposicao, uma pessoa na emenda de dois recortes sai INTEIRA de um e CORTADA do outro. A
caixa cortada nao some por IoU (cobre so parte da inteira), viraria falso positivo. `fundir_recortes` descarta primeiro a caixa
que encosta numa emenda interna e esta quase toda dentro de uma caixa de OUTRO recorte, e so entao aplica o NMS global por IoU.
"""

from __future__ import annotations

import re
from typing import Any, Sequence

from .detector_info import TILING_COLUNAS, TILING_LINHAS, TILING_SOBREPOSICAO

SOBREPOSICAO_PADRAO = 0.2      # fracao do lado do recorte (o padrao do SAHI); a caixa de pessoa deitada a 30 m e pequena
IOS_CORTADA = 0.7              # fracao da area da caixa cortada que cai dentro de uma caixa de outro recorte
MARGEM_EMENDA_PX = 2.0         # a caixa "encosta" na emenda se a borda dela esta a esta distancia da borda do recorte

Retangulo = tuple[int, int, int, int]            # x0, y0, x1, y1 (pixels, x1/y1 exclusivos)
_TEXTO = re.compile(r"^\s*(\d+)\s*[xX]\s*(\d+)\s*(?:@\s*([0-9]*\.?[0-9]+))?\s*$")


def tiling_de_texto(texto: str | None) -> dict[str, Any] | None:
    """`YOLO_TILING`: vazio/`none`/`off`/`0` = sem tiling (None); `2x2` ou `2x2@0.25` (linhas x colunas @ sobreposicao).
    Texto invalido levanta ValueError (nao ha tiling "meio configurado")."""
    t = (texto or "").strip().lower()
    if t in ("", "none", "off", "0", "nao", "false"):
        return None
    m = _TEXTO.match(t)
    if not m:
        raise ValueError(f"YOLO_TILING invalido: {texto!r} (esperado vazio ou LxC[@sobreposicao], ex. 2x2 ou 2x2@0.2)")
    linhas, colunas = int(m.group(1)), int(m.group(2))
    sobre = float(m.group(3)) if m.group(3) is not None else SOBREPOSICAO_PADRAO
    if linhas < 1 or colunas < 1 or not 0.0 <= sobre < 1.0:
        raise ValueError(f"YOLO_TILING invalido: {texto!r} (linhas, colunas >= 1; sobreposicao em [0, 1))")
    if linhas == 1 and colunas == 1:
        return None
    return {TILING_LINHAS: linhas, TILING_COLUNAS: colunas, TILING_SOBREPOSICAO: sobre}


def _eixo(total: int, n: int, sobreposicao: float) -> list[tuple[int, int]]:
    """`n` intervalos de `total` px; cada um com `sobreposicao` do seu lado em comum com o vizinho; o ultimo termina em `total`."""
    if n == 1:
        return [(0, total)]
    lado = total / (1.0 + (n - 1) * (1.0 - sobreposicao))
    passo = lado * (1.0 - sobreposicao)
    out = []
    for i in range(n):
        a = round(i * passo)
        b = total if i == n - 1 else min(total, round(i * passo + lado))
        out.append((a, b))
    return out


def grade_recortes(largura: int, altura: int, tiling: dict[str, Any]) -> list[Retangulo]:
    """Recortes (x0, y0, x1, y1) em ordem de linha, que cobrem o quadro inteiro."""
    ys = _eixo(int(altura), int(tiling[TILING_LINHAS]), float(tiling[TILING_SOBREPOSICAO]))
    xs = _eixo(int(largura), int(tiling[TILING_COLUNAS]), float(tiling[TILING_SOBREPOSICAO]))
    return [(x0, y0, x1, y1) for (y0, y1) in ys for (x0, x1) in xs]


def _area(b: Sequence[float]) -> float:
    return max(0.0, b[2] - b[0]) * max(0.0, b[3] - b[1])


def _inter(a: Sequence[float], b: Sequence[float]) -> float:
    return _area((max(a[0], b[0]), max(a[1], b[1]), min(a[2], b[2]), min(a[3], b[3])))


def iou_xyxy(a: Sequence[float], b: Sequence[float]) -> float:
    i = _inter(a, b)
    u = _area(a) + _area(b) - i
    return i / u if u > 0 else 0.0


def nms_global(deteccoes: list[dict[str, Any]], iou_limiar: float) -> list[dict[str, Any]]:
    """NMS guloso por `confidence` (todas as caixas sao de `person`): descarta a que tem IoU > `iou_limiar` com uma ja mantida."""
    mantidas: list[dict[str, Any]] = []
    for d in sorted(deteccoes, key=lambda x: x["confidence"], reverse=True):
        if all(iou_xyxy(d["bbox_xyxy"], m["bbox_xyxy"]) <= iou_limiar for m in mantidas):
            mantidas.append(d)
    return mantidas


def _encosta_na_emenda(b: Sequence[float], r: Retangulo, largura: int, altura: int) -> bool:
    """A caixa (coordenadas do quadro) toca uma borda do recorte que NAO e borda do quadro (emenda interna)."""
    x0, y0, x1, y1 = r
    return ((x0 > 0 and b[0] <= x0 + MARGEM_EMENDA_PX) or (x1 < largura and b[2] >= x1 - MARGEM_EMENDA_PX)
            or (y0 > 0 and b[1] <= y0 + MARGEM_EMENDA_PX) or (y1 < altura and b[3] >= y1 - MARGEM_EMENDA_PX))


def fundir_recortes(por_recorte: Sequence[tuple[Retangulo, list[dict[str, Any]]]], largura: int, altura: int,
                    iou_limiar: float) -> list[dict[str, Any]]:
    """Caixas de todos os recortes -> caixas do quadro. `por_recorte` = [(retangulo, deteccoes no sistema do RECORTE)], cada
    deteccao com `bbox_xyxy` e `confidence` (demais campos passam adiante). Devolve novas deteccoes em coordenadas do quadro,
    sem a caixa cortada por emenda (ver o docstring do modulo) e com o NMS global aplicado."""
    todas: list[tuple[int, dict[str, Any]]] = []
    for k, (r, dets) in enumerate(por_recorte):
        for d in dets:
            bx = d["bbox_xyxy"]
            todas.append((k, {**d, "bbox_xyxy": [bx[0] + r[0], bx[1] + r[1], bx[2] + r[0], bx[3] + r[1]]}))
    sobreviventes = []
    for k, d in todas:
        b = d["bbox_xyxy"]
        cortada = _encosta_na_emenda(b, por_recorte[k][0], largura, altura) and any(
            k2 != k and _area(b) > 0 and _inter(b, d2["bbox_xyxy"]) / _area(b) >= IOS_CORTADA and _area(d2["bbox_xyxy"]) > _area(b)
            for k2, d2 in todas)
        if not cortada:
            sobreviventes.append(d)
    return nms_global(sobreviventes, iou_limiar)
