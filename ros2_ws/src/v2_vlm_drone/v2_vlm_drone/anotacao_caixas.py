"""Desenho de caixas NUMERADAS sobre um quadro RGB (issue #92, hibrido) — puro, so numpy.

O VLM do hibrido recebe o quadro com as caixas do YOLO marcadas 1..N e escolhe UMA pelo numero. Sem OpenCV (o nucleo
nao importa `cv2`): retangulos e digitos de uma fonte 5x7 embutida sao pintados direto no array. O numero fica
sobre um rotulo preenchido no canto superior esquerdo da caixa (acima dela, ou dentro se a caixa encosta no topo).

O rotulo fica SEMPRE inteiro dentro do quadro e nunca sobrepoe o rotulo de outra caixa (#96): sem espaco no canto
preferido, tenta outros cantos da caixa e, por fim, varre o quadro ate achar um lugar livre; os rotulos sao pintados
depois de todas as molduras, para nenhuma caixa apagar o numero de outra.
"""

from __future__ import annotations

from typing import Sequence

import numpy as np

# Fonte 5 colunas x 7 linhas dos digitos 0-9 (1 = pixel aceso).
_FONTE = {
    "0": ("01110", "10001", "10011", "10101", "11001", "10001", "01110"),
    "1": ("00100", "01100", "00100", "00100", "00100", "00100", "01110"),
    "2": ("01110", "10001", "00001", "00010", "00100", "01000", "11111"),
    "3": ("11110", "00001", "00001", "01110", "00001", "00001", "11110"),
    "4": ("00010", "00110", "01010", "10010", "11111", "00010", "00010"),
    "5": ("11111", "10000", "11110", "00001", "00001", "10001", "01110"),
    "6": ("00110", "01000", "10000", "11110", "10001", "10001", "01110"),
    "7": ("11111", "00001", "00010", "00100", "01000", "01000", "01000"),
    "8": ("01110", "10001", "10001", "01110", "10001", "10001", "01110"),
    "9": ("01110", "10001", "10001", "01111", "00001", "00010", "01100"),
}
# cores (RGB) por numero, ciclicas; vermelho/amarelo/ciano/magenta/verde: contrastam com lama, grama e roupas
CORES = ((255, 0, 0), (255, 255, 0), (0, 255, 255), (255, 0, 255), (0, 255, 0))


def _retangulo(img: np.ndarray, x1: int, y1: int, x2: int, y2: int, cor: tuple[int, int, int], esp: int) -> None:
    h, w = img.shape[:2]
    x1, x2 = max(0, min(w - 1, x1)), max(0, min(w - 1, x2))
    y1, y2 = max(0, min(h - 1, y1)), max(0, min(h - 1, y2))
    img[y1: min(y1 + esp, h), x1: x2 + 1] = cor
    img[max(y2 - esp + 1, 0): y2 + 1, x1: x2 + 1] = cor
    img[y1: y2 + 1, x1: min(x1 + esp, w)] = cor
    img[y1: y2 + 1, max(x2 - esp + 1, 0): x2 + 1] = cor


def _numero(img: np.ndarray, x: int, y: int, texto: str, cor: tuple[int, int, int], escala: int) -> None:
    """Rotulo preenchido com `cor` e o `texto` em preto, canto superior esquerdo em (x, y); recortado ao quadro."""
    h, w = img.shape[:2]
    larg = (len(texto) * 6 + 1) * escala
    alt = 9 * escala
    x0, y0 = max(0, x), max(0, y)
    img[y0: min(y + alt, h), x0: min(x + larg, w)] = cor
    for k, ch in enumerate(texto):
        for r, linha in enumerate(_FONTE[ch]):
            for c, bit in enumerate(linha):
                if bit != "1":
                    continue
                px = x + (1 + k * 6 + c) * escala
                py = y + (1 + r) * escala
                if 0 <= px < w and 0 <= py < h:
                    img[py: min(py + escala, h), px: min(px + escala, w)] = (0, 0, 0)


Ret = tuple[int, int, int, int]   # x, y, largura, altura do rotulo


def _livre(r: Ret, usados: Sequence[Ret]) -> bool:
    return all(r[0] + r[2] <= u[0] or u[0] + u[2] <= r[0] or r[1] + r[3] <= u[1] or u[1] + u[3] <= r[1] for u in usados)


def _dentro(x: int, y: int, larg: int, alt: int, w: int, h: int) -> tuple[int, int]:
    """(x, y) com o rotulo inteiro no quadro (se o rotulo for maior que o quadro, cola em 0)."""
    return max(0, min(x, w - larg)), max(0, min(y, h - alt))


def posicoes_dos_rotulos(caixas_int: Sequence[tuple[int, int, int, int] | None], w: int, h: int,
                         escala: int = 3) -> list[Ret | None]:
    """Retangulo (x, y, larg, alt) do rotulo de cada caixa 1..N (None para caixa ignorada): inteiro no quadro e sem
    sobreposicao com os anteriores. Preferencia: canto superior esquerdo acima da caixa, depois dentro dela, depois
    os cantos da direita/de baixo; esgotados, varre o quadro em blocos do tamanho do rotulo."""
    usados: list[Ret] = []
    out: list[Ret | None] = []
    for i, caixa in enumerate(caixas_int, start=1):
        if caixa is None:
            out.append(None)
            continue
        x1, y1, x2, y2 = caixa
        larg, alt = (len(str(i)) * 6 + 1) * escala, 9 * escala
        brutos = [(x1, y1 - alt), (x1, y1), (x2 - larg, y1 - alt), (x2 - larg, y1), (x1, y2 - alt), (x2 - larg, y2 - alt)]
        brutos += [(xx, yy) for yy in range(0, max(h - alt, 0) + 1, alt) for xx in range(0, max(w - larg, 0) + 1, larg)]
        escolhido = next((r for r in ((*_dentro(bx, by, larg, alt, w, h), larg, alt) for bx, by in brutos)
                          if _livre(r, usados)), None)
        if escolhido is None:       # quadro sem lugar livre: o ultimo canto preferido (colisao inevitavel)
            escolhido = (*_dentro(x1, y1 - alt, larg, alt, w, h), larg, alt)
        usados.append(escolhido)
        out.append(escolhido)
    return out


def desenhar_caixas_numeradas(rgb: np.ndarray, caixas_xyxy: Sequence[Sequence[float]], *, espessura: int = 3,
                              escala: int = 3) -> np.ndarray:
    """Copia de `rgb` (H x W x 3, uint8) com as caixas desenhadas e numeradas 1..N (ordem de `caixas_xyxy`).
    Caixas com coordenadas nao finitas sao ignoradas (o numero continua a ordem da lista). O rotulo de cada caixa
    fica inteiro no quadro e sem colidir com os outros (`posicoes_dos_rotulos`)."""
    if rgb.ndim != 3 or rgb.shape[2] != 3:
        raise ValueError(f"rgb deve ser HxWx3, veio {rgb.shape}")
    out = np.array(rgb, dtype=np.uint8, copy=True)
    h, w = out.shape[:2]
    inteiras: list[tuple[int, int, int, int] | None] = []
    for i, caixa in enumerate(caixas_xyxy, start=1):
        try:
            x1, y1, x2, y2 = (int(round(float(v))) for v in caixa)
        except (TypeError, ValueError, OverflowError):
            inteiras.append(None)
            continue
        _retangulo(out, x1, y1, x2, y2, CORES[(i - 1) % len(CORES)], max(1, int(espessura)))
        inteiras.append((x1, y1, x2, y2))
    for i, r in enumerate(posicoes_dos_rotulos(inteiras, w, h, escala), start=1):
        if r is not None:
            _numero(out, r[0], r[1], str(i), CORES[(i - 1) % len(CORES)], escala)
    return out
