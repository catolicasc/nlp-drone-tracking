"""Metricas do detector de pessoa contra o anotador de instancias (#113): puro (stdlib).

Por quadro: deteccoes (`caixa`, `confianca`) x instancias do indice (`dataset_detector.linha_indice`). Casamento guloso por
confianca decrescente, IoU >= `IOU_MIN` (0,5), uma deteccao por instancia: a deteccao casa primeiro com uma instancia-ROTULO ainda
livre (qualquer classe: o detector e de pessoa); se nao ha, com uma instancia a IGNORAR (pouco visivel/minuscula), e entao nao conta
nem como acerto nem como falso positivo; senao e falso positivo. Metrica principal: recall de `vitima` (rotulo) por instancia.
"""
from __future__ import annotations

import math
from collections import defaultdict
from typing import Any, Iterable, Sequence

IOU_MIN = 0.5
FAIXAS_DIST_M = ((0.0, 12.0), (12.0, 20.0), (20.0, 35.0), (35.0, math.inf))     # distancia da camera ao alvo (indice)


def iou_xyxy(a: Sequence[float], b: Sequence[float]) -> float:
    ix = max(0.0, min(a[2], b[2]) - max(a[0], b[0]))
    iy = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    i = ix * iy
    u = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - i
    return i / u if u > 0 else 0.0


def faixa_de_distancia(d: float | None) -> str:
    if d is None:
        return "sem_distancia"
    for lo, hi in FAIXAS_DIST_M:
        if lo <= d < hi:
            return f"{lo:g}-{hi:g} m" if math.isfinite(hi) else f">={lo:g} m"
    return "sem_distancia"


def casar_quadro(deteccoes: Sequence[dict[str, Any]], instancias: Sequence[dict[str, Any]], iou_min: float = IOU_MIN) -> dict[str, Any]:
    """Casa as deteccoes de UM quadro. Devolve `{achadas: [idx das instancias-rotulo detectadas], tp, fp, ignoradas}`."""
    rotulos = [k for k, i in enumerate(instancias) if i["rotulo"]]
    ignorar = [k for k, i in enumerate(instancias) if not i["rotulo"]]
    livres = set(rotulos)
    achadas: list[int] = []
    tp = fp = ign = 0
    for d in sorted(deteccoes, key=lambda x: x["confianca"], reverse=True):
        melhor, melhor_iou = None, iou_min
        for k in livres:
            v = iou_xyxy(d["caixa"], instancias[k]["caixa"])
            if v >= melhor_iou:
                melhor, melhor_iou = k, v
        if melhor is not None:
            livres.discard(melhor)
            achadas.append(melhor)
            tp += 1
        elif any(iou_xyxy(d["caixa"], instancias[k]["caixa"]) >= iou_min for k in ignorar):
            ign += 1
        else:
            fp += 1
    return {"achadas": sorted(achadas), "tp": tp, "fp": fp, "ignoradas": ign}


def wilson(k: int, n: int, z: float = 1.96) -> tuple[float | None, float | None]:
    """IC de Wilson 95 % de k/n (as instancias vem de quadros consecutivos dos mesmos alvos: o IC e otimista)."""
    if n == 0:
        return None, None
    p = k / n
    den = 1 + z * z / n
    c = (p + z * z / (2 * n)) / den
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / den
    return round(max(0.0, c - h), 4), round(min(1.0, c + h), 4)


def _taxa(k: int, n: int) -> dict[str, Any]:
    lo, hi = wilson(k, n)
    return {"k": k, "n": n, "taxa": None if n == 0 else round(k / n, 4), "ic95": [lo, hi]}


def agregar(quadros: Iterable[tuple[Sequence[dict[str, Any]], Sequence[dict[str, Any]]]]) -> dict[str, Any]:
    """`quadros` = [(deteccoes, instancias)] -> recall por classe e por faixa de distancia, precisao, FP/quadro."""
    n_q = tp = fp = ign = 0
    por_classe: dict[str, list[int]] = defaultdict(lambda: [0, 0])          # classe -> [achadas, total]
    vit_faixa: dict[str, list[int]] = defaultdict(lambda: [0, 0])
    q_vit = q_vit_ok = 0
    for dets, insts in quadros:
        n_q += 1
        r = casar_quadro(dets, insts)
        tp, fp, ign = tp + r["tp"], fp + r["fp"], ign + r["ignoradas"]
        achadas = set(r["achadas"])
        vit = [k for k, i in enumerate(insts) if i["rotulo"] and i["classe"] == "vitima"]
        for k, i in enumerate(insts):
            if not i["rotulo"]:
                continue
            por_classe[i["classe"]][1] += 1
            por_classe[i["classe"]][0] += k in achadas
            if i["classe"] == "vitima":
                f = vit_faixa[faixa_de_distancia(i.get("dist_camera_m"))]
                f[1] += 1
                f[0] += k in achadas
        if vit:
            q_vit += 1
            q_vit_ok += any(k in achadas for k in vit)
    todas = [sum(v[0] for v in por_classe.values()), sum(v[1] for v in por_classe.values())]
    return {
        "quadros": n_q,
        "recall_vitima": _taxa(*por_classe["vitima"]) if "vitima" in por_classe else _taxa(0, 0),
        "recall_pedestre": _taxa(*por_classe["pedestre"]) if "pedestre" in por_classe else _taxa(0, 0),
        "recall_pessoa": _taxa(*todas),
        "recall_vitima_por_faixa": {f: _taxa(*v) for f, v in sorted(vit_faixa.items())},
        "quadros_com_vitima": {"quadros": q_vit, "com_ao_menos_uma_achada": q_vit_ok, "taxa": None if not q_vit else round(q_vit_ok / q_vit, 4)},
        "precisao": _taxa(tp, tp + fp),
        "deteccoes": {"tp": tp, "fp": fp, "ignoradas": ign},
        "fp_por_quadro": round(fp / n_q, 4) if n_q else None,
    }
