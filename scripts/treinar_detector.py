#!/usr/bin/env python3
"""Fine-tune do YOLOv8s para pessoa deitada/em pe vista do ar (issue #113; WSL, GPU, via scripts/treinar_detector.sh).

Dados (classe unica `person`, id 0: vitimas E pedestres, porque o que o detector precisa entregar ao classificador de postura e
a pessoa; a classe vem do anotador e fica no indice):
  * quadros do anotador (`scripts/gravar_dataset_detector.py`) das seeds `--seeds-treino` (treino) e `--seeds-val` (validacao
    durante o treino, escolha do melhor ponto); seeds 1-12 (c02) e as de avaliacao (111-112) sao RECUSADAS aqui;
  * opcional `--heridal DIR`: recortes 960x540 de um subconjunto do HERIDAL (CC BY 3.0, Zenodo 5662351; ver docs/detector_historico.md).
Depois do treino copia o melhor ponto para `--saida-pesos` e escreve o sidecar `<pesos>.treino.json` (formato da #114:
`{dataset, seeds, commit}` + hiperparametros, epocas, seed do treino, sha256 e contagens).

Uso: treinar_detector.py --conjunto-sintetico runs/c02_detector/dados/treino --seeds-treino 101 .. 108 --seeds-val 109 110
        [--heridal ~/dados_publicos/heridal] --saida-pesos models/c02_yolov8s_person.pt [--epocas 60] [--imgsz 960]
"""
from __future__ import annotations

import argparse
import datetime
import hashlib
import json
import random
import shutil
import subprocess
import sys
from pathlib import Path

RAIZ = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RAIZ / "scripts" / "lib"))
import dataset_detector as dd  # noqa: E402
import heridal_recortes as hr  # noqa: E402

SEEDS_AVALIACAO = (111, 112)
JANELA = (960, 540)


def preparar_workdir(destino: Path) -> Path:
    """Diretorio onde o dataset sera MONTADO: so um destino novo (ou vazio). Nunca apaga nada (#117, achado 3 do Codex): o CLI
    apagava o `--workdir` preexistente, que podia ser o proprio conjunto de origem. Destino ocupado = recusa com a instrucao."""
    destino = Path(destino)
    if destino.exists() and (not destino.is_dir() or any(destino.iterdir())):
        raise SystemExit(f"RECUSADO: --workdir {destino} ja existe e nao esta vazio; nada foi apagado. Informe um destino novo "
                         f"(sugestao: {destino}_{datetime.datetime.now():%Y%m%d_%H%M%S}) ou remova o diretorio voce mesmo.")
    destino.mkdir(parents=True, exist_ok=True)
    return destino


def _checar_seeds(seeds: list[int]) -> None:
    ruins = [s for s in seeds if not dd.seed_permitida(s) or s in SEEDS_AVALIACAO]
    if ruins:
        raise SystemExit(f"RECUSADO: seeds {ruins} sao da c02 (1-12) ou da avaliacao (111-112)")


def _copiar_sintetico(origem: Path, seeds: list[int], destino: Path, parte: str) -> dict[int, int]:
    """Copia imagens (PNG) e rotulos de classe unica das `seeds` para `destino/{images,labels}/<parte>`; devolve quadros por seed."""
    (destino / "images" / parte).mkdir(parents=True, exist_ok=True)
    (destino / "labels" / parte).mkdir(parents=True, exist_ok=True)
    n: dict[int, int] = {}
    for linha in (origem / "indice.jsonl").read_text(encoding="utf-8").splitlines():
        q = json.loads(linha)
        if q["seed"] not in seeds:
            continue
        nome = Path(q["arquivo"]).stem
        shutil.copy2(origem / q["arquivo"], destino / "images" / parte / f"{nome}.png")
        w, h = q["frame_wh"]
        rot = dd.linhas_yolo([i for i in q["instancias"]], w, h, uma_classe=True)
        (destino / "labels" / parte / f"{nome}.txt").write_text("\n".join(rot) + ("\n" if rot else ""), encoding="utf-8")
        n[q["seed"]] = n.get(q["seed"], 0) + 1
    return n


def _recortes_heridal(base: Path, destino: Path, k: int, seed: int) -> dict[str, int]:
    import cv2  # noqa: PLC0415  (venv do YOLO)

    rng = random.Random(seed)
    val = set((base / "escolhidas_val.txt").read_text().split())
    cont = {"train": 0, "val": 0, "imagens": 0}
    for nome in (base / "escolhidas.txt").read_text().split():
        xml, jpg = base / "Annotations" / f"{nome}.xml", base / "JPEGImages" / f"{nome}.jpg"
        if not (xml.is_file() and jpg.is_file()):
            continue
        im = cv2.imread(str(jpg), cv2.IMREAD_COLOR)
        h_im, w_im = im.shape[:2]
        parte = "val" if nome in val else "train"
        for j, (x0, y0, linhas) in enumerate(hr.janelas_da_imagem(hr.caixas_voc(xml.read_text(encoding="utf-8")), w_im, h_im, *JANELA, k, rng)):
            n = f"heridal_{nome}_{j}"
            (destino / "images" / parte).mkdir(parents=True, exist_ok=True)
            (destino / "labels" / parte).mkdir(parents=True, exist_ok=True)
            cv2.imwrite(str(destino / "images" / parte / f"{n}.jpg"), im[y0:y0 + JANELA[1], x0:x0 + JANELA[0]], [cv2.IMWRITE_JPEG_QUALITY, 95])
            (destino / "labels" / parte / f"{n}.txt").write_text("\n".join(linhas) + ("\n" if linhas else ""), encoding="utf-8")
            cont[parte] += 1
        cont["imagens"] += 1
    return cont


def _commit() -> str | None:
    try:
        return subprocess.run(["git", "-C", str(RAIZ), "rev-parse", "HEAD"], capture_output=True, text=True, check=True).stdout.strip()
    except (OSError, subprocess.CalledProcessError):
        return None


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--conjunto-sintetico", required=True, help="pasta do conjunto de treino (indice.jsonl + images/)")
    ap.add_argument("--seeds-treino", type=int, nargs="+", required=True)
    ap.add_argument("--seeds-val", type=int, nargs="+", required=True)
    ap.add_argument("--heridal", default="", help="pasta do subconjunto do HERIDAL (JPEGImages, Annotations, escolhidas*.txt)")
    ap.add_argument("--heridal-janelas", type=int, default=2, help="janelas com pessoa por imagem do HERIDAL")
    ap.add_argument("--base", default="yolov8s.pt")
    ap.add_argument("--workdir", default=str(Path.home() / "dados_detector" / f"ds_c02_{datetime.datetime.now():%Y%m%d_%H%M%S}"),
                    help="dataset montado (sistema de arquivos do WSL); deve ser NOVO ou vazio, nunca e apagado (padrao: ds_c02_<data_hora>)")
    ap.add_argument("--saida-pesos", required=True)
    ap.add_argument("--epocas", type=int, default=60)
    ap.add_argument("--imgsz", type=int, default=960)
    ap.add_argument("--batch", type=int, default=16)
    ap.add_argument("--seed-treino", type=int, default=113)
    ap.add_argument("--nome", default="c02_yolov8s_person")
    a = ap.parse_args()
    _checar_seeds(a.seeds_treino + a.seeds_val)
    if set(a.seeds_treino) & set(a.seeds_val):
        raise SystemExit("seeds de treino e validacao se sobrepoem")

    origem = Path(a.conjunto_sintetico)
    ds = preparar_workdir(Path(a.workdir))
    n_tr = _copiar_sintetico(origem, a.seeds_treino, ds, "train")
    n_va = _copiar_sintetico(origem, a.seeds_val, ds, "val")
    n_her = _recortes_heridal(Path(a.heridal).expanduser(), ds, a.heridal_janelas, a.seed_treino) if a.heridal else None
    (ds / "data.yaml").write_text(f"path: {ds}\ntrain: images/train\nval: images/val\nnames:\n  0: person\n", encoding="utf-8")
    print(f"[treino] sintetico treino {n_tr} val {n_va}; heridal {n_her}", flush=True)

    from ultralytics import YOLO  # noqa: PLC0415

    hip = {"epochs": a.epocas, "imgsz": a.imgsz, "batch": a.batch, "seed": a.seed_treino, "deterministic": True, "optimizer": "auto",
           "flipud": 0.5, "fliplr": 0.5, "mosaic": 1.0, "cache": "ram", "patience": 20, "workers": 8, "device": 0}
    proj = RAIZ / "runs" / "c02_detector" / "treino"
    r = YOLO(a.base).train(data=str(ds / "data.yaml"), project=str(proj), name=a.nome, exist_ok=True, plots=True, **hip)
    melhor = Path(r.save_dir) / "weights" / "best.pt"
    destino = RAIZ / a.saida_pesos
    destino.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(melhor, destino)
    sha = hashlib.sha256(destino.read_bytes()).hexdigest()
    base_sha = hashlib.sha256((RAIZ / a.base).read_bytes()).hexdigest() if (RAIZ / a.base).is_file() else None
    fonte = "quadros do anotador de instancias (#93), seeds " + ", ".join(map(str, a.seeds_treino)) + " (treino) e " + ", ".join(
        map(str, a.seeds_val)) + " (validacao do treino)"
    if n_her:
        fonte += (f"; HERIDAL (Bozic-Stulic et al., IJCV 2019; copia Zenodo 5662351 v0.0.1, CC BY 3.0): {n_her['imagens']} imagens, "
                  f"{n_her['train']} janelas de treino e {n_her['val']} de validacao 960x540 em escala nativa")
    sidecar = {"dataset": f"{fonte}; ajuste fino de {a.base} (COCO, AGPL-3.0), classe unica person", "seeds": a.seeds_treino + a.seeds_val,
               "commit": _commit(), "sha256": sha, "base": a.base, "base_sha256": base_sha, "hiperparametros": hip, "epocas_pedidas": a.epocas,
               "seed_treino": a.seed_treino, "quadros_sinteticos": {"treino": n_tr, "validacao": n_va}, "heridal": n_her,
               "avaliacao_seeds": list(SEEDS_AVALIACAO), "melhor_ponto": str(melhor.relative_to(RAIZ)) if melhor.is_relative_to(RAIZ) else str(melhor)}
    Path(str(destino) + ".treino.json").write_text(json.dumps(sidecar, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print(f"[treino] pesos {destino} sha256 {sha}", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
