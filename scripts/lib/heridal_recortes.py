"""Recortes do HERIDAL (4000x3000, Pascal VOC) em janelas do tamanho da camera do simulador (#113): puro (stdlib).

Cada imagem real vira `k` janelas 960x540 NA ESCALA NATIVA (pixels nao sao reamostrados; pessoas de 30-70 px, perto do que a
vitima a 20-30 m ocupa no quadro do simulador) centradas ao acaso em torno de uma pessoa anotada, mais, se houver espaco, uma
janela de fundo sem ninguem. Classe unica `person` (id 0). A semente fixa torna o recorte reproduzivel.
"""
from __future__ import annotations

import random
import xml.etree.ElementTree as ET
from typing import Sequence

Caixa = tuple[float, float, float, float]            # xmin, ymin, xmax, ymax (pixels da imagem original)
FRACAO_MIN_VISIVEL = 0.5                              # caixa cortada pela janela so vira rotulo se resta >= 50 % da area


def caixas_voc(xml_texto: str) -> list[Caixa]:
    """Caixas `person` do XML Pascal VOC (o HERIDAL tem so essa classe)."""
    out = []
    for obj in ET.fromstring(xml_texto).iter("object"):
        if (obj.findtext("name") or "").strip() != "person":
            continue
        bb = obj.find("bndbox")
        x0, x1, y0, y1 = (float(bb.findtext(k)) for k in ("xmin", "xmax", "ymin", "ymax"))
        out.append((x0, y0, x1, y1))
    return out


def janela_em_torno(caixa: Caixa, largura: int, altura: int, w: int, h: int, rng: random.Random) -> tuple[int, int]:
    """Canto (x0, y0) de uma janela w x h que contem a caixa inteira, em posicao aleatoria, dentro da imagem."""
    cx0, cy0, cx1, cy1 = caixa
    lo_x, hi_x = max(0, int(cx1) - w), min(largura - w, int(cx0))
    lo_y, hi_y = max(0, int(cy1) - h), min(altura - h, int(cy0))
    return rng.randint(min(lo_x, hi_x), max(lo_x, hi_x)), rng.randint(min(lo_y, hi_y), max(lo_y, hi_y))


def rotulos_da_janela(caixas: Sequence[Caixa], x0: int, y0: int, w: int, h: int) -> list[str]:
    """Linhas YOLO (`0 cx cy w h`, normalizadas) das caixas que ficam >= `FRACAO_MIN_VISIVEL` dentro da janela."""
    out = []
    for bx0, by0, bx1, by1 in caixas:
        ix0, iy0, ix1, iy1 = max(bx0, x0), max(by0, y0), min(bx1, x0 + w), min(by1, y0 + h)
        area, vis = (bx1 - bx0) * (by1 - by0), max(0.0, ix1 - ix0) * max(0.0, iy1 - iy0)
        if area <= 0 or vis / area < FRACAO_MIN_VISIVEL:
            continue
        out.append(f"0 {((ix0 + ix1) / 2 - x0) / w:.6f} {((iy0 + iy1) / 2 - y0) / h:.6f} {(ix1 - ix0) / w:.6f} {(iy1 - iy0) / h:.6f}")
    return out


def janelas_da_imagem(caixas: Sequence[Caixa], largura: int, altura: int, w: int, h: int, k: int, rng: random.Random
                      ) -> list[tuple[int, int, list[str]]]:
    """Ate `k` janelas com pessoa (uma por pessoa sorteada, sem repetir) + 1 janela de fundo se achar uma sem nenhuma pessoa.
    Devolve [(x0, y0, linhas_yolo)]; imagem menor que a janela nao produz nada."""
    if largura < w or altura < h:
        return []
    out = []
    pessoas = list(caixas)
    rng.shuffle(pessoas)
    for caixa in pessoas[:k]:
        x0, y0 = janela_em_torno(caixa, largura, altura, w, h, rng)
        linhas = rotulos_da_janela(caixas, x0, y0, w, h)
        if linhas:
            out.append((x0, y0, linhas))
    for _ in range(20):                                   # fundo: sorteia ate achar uma janela sem nenhuma caixa tocada
        x0, y0 = rng.randint(0, largura - w), rng.randint(0, altura - h)
        if all(min(c[2], x0 + w) <= max(c[0], x0) or min(c[3], y0 + h) <= max(c[1], y0) for c in caixas):
            out.append((x0, y0, []))
            break
    return out
