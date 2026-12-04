#!/usr/bin/env python3
"""Avalia um detector de pessoa num conjunto do anotador (issue #113; WSL, via scripts/avaliar_detector.sh).

Roda `YoloPersonDetector.detectar_bgr` (o MESMO caminho do agente: imgsz, tiling, NMS) sobre as imagens de um ou mais conjuntos
(`--conjunto DIR`, cada um com `indice.jsonl` + `images/`; formato de `scripts/lib/dataset_detector.py`) e pontua pelo anotador
(`scripts/lib/metricas_detector.py`: recall de vitima com IoU >= 0,5, precisao, FP/quadro, por faixa de distancia).
Roda UMA vez no menor `--conf` da lista e deriva os maiores filtrando (o NMS nao muda); mede ms/quadro no dispositivo pedido.

Seeds 1-12 sao da c02: recusadas, salvo `--permitir-seeds-c02` (so para sanidade, nunca para decisao).

Uso: avaliar_detector.py --nome n8_640 --pesos yolov8n.pt --imgsz 640 [--tiling 2x2@0.2] --conf 0.25 0.5 --conjunto DIR [DIR..]
        [--device 0|cpu] [--saida runs/c02_detector/resultados] [--amostra-tempo 60]
"""
from __future__ import annotations

import argparse
import json
import os
import statistics
import sys
import time
from pathlib import Path

RAIZ = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RAIZ / "ros2_ws" / "src" / "v2_vlm_drone"))
sys.path.insert(0, str(RAIZ / "scripts" / "lib"))
import metricas_detector as md  # noqa: E402
from dataset_detector import seed_permitida  # noqa: E402


def carregar(conjuntos: list[str], permitir_c02: bool) -> list[tuple[Path, dict]]:
    quadros = []
    for pasta in conjuntos:
        p = Path(pasta)
        for linha in (p / "indice.jsonl").read_text(encoding="utf-8").splitlines():
            if not linha.strip():
                continue
            q = json.loads(linha)
            if not permitir_c02 and not seed_permitida(q["seed"]):
                raise SystemExit(f"RECUSADO: quadro da seed {q['seed']} (c02) em {p}; use --permitir-seeds-c02 so para sanidade")
            quadros.append((p, q))
    return quadros


def _medir(det, imgs: list, repeticoes: int = 1) -> dict:
    """ms por quadro (mediana e p90) de `detectar_bgr`; 3 quadros de aquecimento fora da medida."""
    for im in imgs[:3]:
        det.detectar_bgr(im)
    tempos = []
    for _ in range(repeticoes):
        for im in imgs:
            t0 = time.perf_counter()
            det.detectar_bgr(im)
            tempos.append((time.perf_counter() - t0) * 1000.0)
    tempos.sort()
    return {"n": len(tempos), "mediana_ms": round(statistics.median(tempos), 1), "p90_ms": round(tempos[int(0.9 * (len(tempos) - 1))], 1),
            "media_ms": round(statistics.fmean(tempos), 1)}


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--nome", required=True)
    ap.add_argument("--pesos", required=True)
    ap.add_argument("--imgsz", type=int, default=640)
    ap.add_argument("--tiling", default="")
    ap.add_argument("--conf", type=float, nargs="+", default=[0.25, 0.5])
    ap.add_argument("--iou-nms", type=float, default=0.7)
    ap.add_argument("--conjunto", nargs="+", required=True)
    ap.add_argument("--device", default="0", help="dispositivo da avaliacao (`0` = GPU, `cpu`)")
    ap.add_argument("--tempo-cpu", action="store_true", help="mede tambem ms/quadro na CPU (YOLO_DEVICE=cpu) numa amostra")
    ap.add_argument("--amostra-tempo", type=int, default=60, help="quadros da medida de tempo da CPU")
    ap.add_argument("--saida", default=str(RAIZ / "runs" / "c02_detector" / "resultados"))
    ap.add_argument("--permitir-seeds-c02", action="store_true")
    a = ap.parse_args()

    import cv2  # noqa: PLC0415  (so o CLI: ultralytics traz o opencv)

    from v2_vlm_drone.deteccao_tiling import tiling_de_texto  # noqa: PLC0415
    from v2_vlm_drone.yolo_detector import YoloPersonDetector  # noqa: PLC0415

    quadros = carregar(a.conjunto, a.permitir_seeds_c02)
    tiling = tiling_de_texto(a.tiling)
    os.environ["YOLO_DEVICE"] = a.device
    det = YoloPersonDetector(a.pesos, conf=min(a.conf), imgsz=a.imgsz, iou_nms=a.iou_nms, tiling=tiling)
    brutas: list[list[dict]] = []
    imgs = []
    t_total = []
    for k, (pasta, q) in enumerate(quadros):
        im = cv2.imread(str(pasta / q["arquivo"]), cv2.IMREAD_COLOR)
        if im is None:
            raise SystemExit(f"imagem ilegivel: {pasta / q['arquivo']}")
        if k < 3:
            det.detectar_bgr(im)                                    # aquecimento (cuDNN, alocacoes)
        t0 = time.perf_counter()
        dets = det.detectar_bgr(im)
        t_total.append((time.perf_counter() - t0) * 1000.0)
        brutas.append([{"caixa": d.bbox_xyxy, "confianca": d.confidence} for d in dets])
        if k % 12 == 0 and len(imgs) < a.amostra_tempo:
            imgs.append(im)
    t_total.sort()
    gpu_ou_dev = {"device": a.device, "n": len(t_total), "mediana_ms": round(statistics.median(t_total), 1),
                  "p90_ms": round(t_total[int(0.9 * (len(t_total) - 1))], 1), "media_ms": round(statistics.fmean(t_total), 1)}
    tempo_cpu = None
    if a.tempo_cpu:
        os.environ["YOLO_DEVICE"] = "cpu"
        det_cpu = YoloPersonDetector(a.pesos, conf=min(a.conf), imgsz=a.imgsz, iou_nms=a.iou_nms, tiling=tiling)
        tempo_cpu = {"device": "cpu", **_medir(det_cpu, imgs)}
    resultados = {}
    for conf in sorted(a.conf):
        pares = [([d for d in dets if d["confianca"] >= conf], q["instancias"]) for dets, (_p, q) in zip(brutas, quadros)]
        resultados[f"{conf:g}"] = md.agregar(pares)
    saida = Path(a.saida)
    saida.mkdir(parents=True, exist_ok=True)
    cfg = det.descricao()
    doc = {"nome": a.nome, "config_detector": cfg, "conjuntos": a.conjunto, "seeds": sorted({q["seed"] for _p, q in quadros}),
           "quadros": len(quadros), "tempo_dispositivo": gpu_ou_dev, "tempo_cpu": tempo_cpu, "metricas_por_conf": resultados}
    (saida / f"{a.nome}.json").write_text(json.dumps(doc, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    (saida / f"{a.nome}.deteccoes.json").write_text(json.dumps(
        {"conf_min": min(a.conf), "quadros": [{"arquivo": q["arquivo"], "seed": q["seed"], "deteccoes": [
            {"caixa": [round(v, 1) for v in d["caixa"]], "confianca": round(d["confianca"], 4)} for d in dets]}
            for dets, (_p, q) in zip(brutas, quadros)]}), encoding="utf-8")
    for conf, m in resultados.items():
        rv = m["recall_vitima"]
        print(f"[aval] {a.nome} conf {conf}: recall vitima {rv['k']}/{rv['n']} = {rv['taxa']} | precisao {m['precisao']['taxa']} | "
              f"FP/quadro {m['fp_por_quadro']} | {gpu_ou_dev['mediana_ms']} ms/quadro ({a.device})"
              + (f" | {tempo_cpu['mediana_ms']} ms (cpu)" if tempo_cpu else ""), flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
