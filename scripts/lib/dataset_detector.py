"""Formato dos conjuntos de treino/avaliacao do detector (#113): rotulo YOLO, indice JSONL e regra de amostragem.

Puro (stdlib): `scripts/gravar_dataset_detector.py` (WSL, ROS) grava; `scripts/avaliar_detector.py` e
`scripts/treinar_detector.py` leem. Uma pasta de conjunto tem `images/<nome>.png`, `labels/<nome>.txt` (YOLO, classes
`CLASSES`) e `indice.jsonl` (uma linha por quadro). A classe vem da INSTANCIA do anotador (#93): `vitima` (deitada) ou `pedestre`.
"""
from __future__ import annotations

from typing import Any, Sequence

CLASSES = ("vitima", "pedestre")             # id YOLO = posicao; `person` unica = `CLASSE_PESSOA`
CLASSE_PESSOA = "person"
VISIBILIDADE_MIN = 0.3                       # abaixo disto a instancia vira "ignorar" (nao e rotulo, nao pune deteccao)
LADO_MIN_PX = 3.0                            # caixa menor que isto em qualquer lado tambem e "ignorar"
SEEDS_DA_C02 = tuple(range(1, 13))           # 1-12: da campanha; NUNCA entram em treino nem em avaliacao


def nome_do_quadro(seed: int, carimbo_ns: int) -> str:
    return f"s{int(seed)}_{int(carimbo_ns)}"


def recortar_caixa(caixa: Sequence[float], largura: int, altura: int) -> list[float]:
    """Caixa xyxy limitada ao quadro."""
    x0, y0, x1, y1 = (float(v) for v in caixa)
    return [min(max(x0, 0.0), largura), min(max(y0, 0.0), altura), min(max(x1, 0.0), largura), min(max(y1, 0.0), altura)]


def instancia_e_rotulo(inst: dict[str, Any]) -> bool:
    """Entra no `.txt` YOLO (e conta no recall) so se visivel o bastante e com tamanho minimo; o resto e regiao a ignorar."""
    x0, y0, x1, y1 = inst["caixa"]
    return inst["visibilidade"] >= VISIBILIDADE_MIN and (x1 - x0) >= LADO_MIN_PX and (y1 - y0) >= LADO_MIN_PX


def linhas_yolo(instancias: Sequence[dict[str, Any]], largura: int, altura: int, *, uma_classe: bool = False) -> list[str]:
    """Linhas `<classe> cx cy w h` (normalizadas) das instancias-rotulo. `uma_classe`: tudo vira o id 0 (`person`)."""
    out = []
    for inst in instancias:
        if not instancia_e_rotulo(inst):
            continue
        x0, y0, x1, y1 = recortar_caixa(inst["caixa"], largura, altura)
        if x1 - x0 <= 0 or y1 - y0 <= 0:
            continue
        cid = 0 if uma_classe else CLASSES.index(inst["classe"])
        out.append(f"{cid} {(x0 + x1) / 2 / largura:.6f} {(y0 + y1) / 2 / altura:.6f} {(x1 - x0) / largura:.6f} {(y1 - y0) / altura:.6f}")
    return out


def linha_indice(*, arquivo: str, seed: int, conjunto: str, carimbo_ns: int, frame_wh: Sequence[int], pose: dict[str, Any] | None,
                 instancias: Sequence[dict[str, Any]]) -> dict[str, Any]:
    """Uma linha do `indice.jsonl`: carimbo, pose 6-DoF (ou None sem associacao) e as instancias com o rotulo do anotador."""
    return {"arquivo": arquivo, "seed": int(seed), "conjunto": conjunto, "carimbo_ns": int(carimbo_ns),
            "t_sim_s": round(carimbo_ns / 1e9, 3), "frame_wh": [int(frame_wh[0]), int(frame_wh[1])], "pose_6dof": pose,
            "instancias": [{"prim": i["prim"], "classe": i["classe"], "caixa": [round(float(v), 2) for v in i["caixa"]],
                            "visibilidade": round(float(i["visibilidade"]), 3),
                            "dist_camera_m": None if i.get("dist_camera_m") is None else round(float(i["dist_camera_m"]), 2),
                            "rotulo": instancia_e_rotulo(i)} for i in instancias]}


def deve_gravar(t_s: float, ultimo_com_alvo_s: float, ultimo_vazio_s: float, tem_alvo: bool, intervalo_s: float, intervalo_vazio_s: float) -> bool:
    """Amostragem: quadro com alvo a cada `intervalo_s` de simulacao; quadro SEM alvo (fundo, falso positivo em potencial) a cada
    `intervalo_vazio_s` (0 = nunca grava vazio)."""
    if tem_alvo:
        return t_s - ultimo_com_alvo_s >= intervalo_s
    return intervalo_vazio_s > 0 and t_s - ultimo_vazio_s >= intervalo_vazio_s


def seed_permitida(seed: int) -> bool:
    """Seeds 1-12 sao da c02: o gravador recusa grava-las neste conjunto."""
    return int(seed) not in SEEDS_DA_C02
