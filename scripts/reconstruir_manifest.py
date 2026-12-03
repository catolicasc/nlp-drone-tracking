#!/usr/bin/env python3
"""Reconstroi o `manifest.json` de uma run gravada, a partir do que o recorder deixou no disco.

Entradas (todas dentro do diretorio da run, que NUNCA e alterado alem do manifest/backup):
  status.log        eventos de /v2/status com `_t`/`_m`/`_ts` (carimbos de parede, monotonico e simulacao)
  ground_truth.json snapshot do GT usado na run
  pose.csv          trajetoria
  range_down.csv    AGL (opcional)
  manifest.json     (opcional) manifest anterior: so a configuracao que o status.log nao guarda
                    (`config`, `commit_tracking`, `condicao`, qualidade do /clock) e reaproveitada

A pontuacao e a validade vem SEMPRE de `run_manifest.build_manifest`, a mesma funcao do recorder:
reconstruir apos uma correcao de regra (ex.: #62, VLM indisponivel invalida a run) e reaplicar a regra
nova sobre a evidencia bruta, sem editar a mao.

Uso:
    python3 scripts/reconstruir_manifest.py runs/c01_deslizamento/run_011_3            # reescreve (backup antes)
    python3 scripts/reconstruir_manifest.py runs/c01_deslizamento/run_011_3 --saida /tmp/m.json
    python3 scripts/reconstruir_manifest.py runs/c01_deslizamento/run_011_3 --dry-run   # so imprime o resumo
"""

from __future__ import annotations

import argparse
import csv
import json
import shutil
import sys
from datetime import datetime
from pathlib import Path
from typing import Any

_RAIZ = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(_RAIZ / "ros2_ws" / "src" / "v2_vlm_drone"))

from v2_vlm_drone.run_manifest import (  # noqa: E402
    CLOCK_CHAVE_SEM_TELEMETRIA, CONF_MIN_C01, ORCAMENTO_S_C01, build_manifest,
)

BACKUP = "manifest.anterior.json"
PREFIXO_MOTIVO_GT = "ground_truth: "  # motivo que o recorder decide ANTES do builder (sessao do GT) e que o disco nao guarda
CLOCK_SEM_TELEMETRIA = {"mensagens": 0, "regressoes": 0, "congelado_s": None, "pausa_max_s": 0.0}


class ReconstrucaoErro(RuntimeError):
    pass


def ler_eventos(status_log: Path) -> list[dict[str, Any]]:
    eventos: list[dict[str, Any]] = []
    for n, linha in enumerate(status_log.read_text(encoding="utf-8").splitlines(), 1):
        if not linha.strip():
            continue
        try:
            ev = json.loads(linha)
        except json.JSONDecodeError as exc:
            raise ReconstrucaoErro(f"{status_log.name}:{n}: JSON invalido ({exc})") from exc
        if isinstance(ev, dict):
            eventos.append(ev)
    return eventos


def _num(valor: str | None) -> float | None:
    try:
        return float(valor) if valor is not None and valor.strip() != "" else None
    except ValueError:
        return None


def ler_pose(pose_csv: Path) -> list[dict[str, Any]]:
    with pose_csv.open(encoding="utf-8", newline="") as f:
        return [
            {"t_s": _num(r["t_s"]), "t_sim_s": _num(r.get("t_sim_s")),
             "x": float(r["x"]), "y": float(r["y"]), "z": float(r["z"])}
            for r in csv.DictReader(f)
        ]


def ler_range(range_csv: Path) -> list[dict[str, Any]]:
    if not range_csv.is_file():
        return []
    with range_csv.open(encoding="utf-8", newline="") as f:
        return [{"t_s": _num(r["t_s"]), "range": _num(r.get("range_m"))} for r in csv.DictReader(f)]


def _carimbos(eventos: list[dict[str, Any]]) -> dict[str, Any]:
    """Tempos do builder a partir de `started` (abertura) e do terminal (fechamento), como o recorder os grava."""
    started = next((e for e in eventos if e.get("event") == "started"), None)
    terminal = next((e for e in reversed(eventos) if e.get("event") in ("finished", "error")), None)
    if started is None or terminal is None:
        raise ReconstrucaoErro("status.log sem `started` ou sem evento terminal (finished/error)")
    for ev, nome in ((started, "started"), (terminal, "terminal")):
        if not isinstance(ev.get("_t"), (int, float)):
            raise ReconstrucaoErro(f"evento {nome} sem carimbo `_t`")
    return {
        "t0_wall": float(started["_t"]), "t1_wall": float(terminal["_t"]),
        "t0_mono": started.get("_m"), "t1_mono": terminal.get("_m"),
        "t0_sim": started.get("_ts"), "t1_sim": terminal.get("_ts"),
    }


def reconstruir(
    run_dir: Path, *, yolo_conf_min: float | None = CONF_MIN_C01, fp_raio_m: float | None = None,
    orcamento_s: float | None = None, condicao: str | None = None,
) -> dict[str, Any]:
    """Monta o manifest da run em `run_dir` (nao grava nada).

    `condicao` vem do manifest anterior, do evento `started` ou deste argumento; sem nenhuma das tres a
    reconstrucao falha (nao ha como adivinha-la do `perception_mode`: `varredura_fixa` tambem e `yolo_only`)."""
    run_dir = Path(run_dir)
    eventos = ler_eventos(run_dir / "status.log")
    antigo: dict[str, Any] = {}
    if (run_dir / "manifest.json").is_file():
        antigo = json.loads((run_dir / "manifest.json").read_text(encoding="utf-8"))
    gt_path = run_dir / "ground_truth.json"
    gt = json.loads(gt_path.read_text(encoding="utf-8")) if gt_path.is_file() else None
    t = _carimbos(eventos)
    started = next(e for e in eventos if e.get("event") == "started")

    config = dict(antigo.get("config") or {})
    clock = config.get("clock") if isinstance(config.get("clock"), dict) else None
    origem_clock = "manifest_anterior" if clock else "sem_telemetria"
    if clock:
        clock = {k: clock.get(k) for k in CLOCK_SEM_TELEMETRIA}
    else:  # sem a telemetria original nao da para verificar o /clock: o scorer o declara indeterminado
        clock = {**CLOCK_SEM_TELEMETRIA, CLOCK_CHAVE_SEM_TELEMETRIA: True}
    config.pop("clock", None)  # o builder recompoe `config.clock` a partir de `clock` + problema
    config["reconstrucao"] = {
        "script": "scripts/reconstruir_manifest.py",
        "em": datetime.now().astimezone().isoformat(timespec="seconds"),
        "config_de": "manifest_anterior" if antigo else "started",
        "clock_de": origem_clock,
    }
    terminal = next(e for e in reversed(eventos) if e.get("event") in ("finished", "error"))
    nome_condicao = str(antigo.get("condicao") or started.get("condicao") or condicao or "")
    if not nome_condicao:
        raise ReconstrucaoErro("condicao desconhecida: sem manifest anterior nem `condicao` em started; passe --condicao")
    gt_problema = next((m[len(PREFIXO_MOTIVO_GT):] for m in str(antigo.get("motivo_invalida") or "").split("; ")
                        if m.startswith(PREFIXO_MOTIVO_GT)), "")  # a validade do GT nao pode se perder na reescrita
    seed = antigo.get("seed")
    if seed is None:
        seed = int(run_dir.name.rsplit("_", 1)[-1])
    arquivos = antigo.get("arquivos") or [n for n in ("pose.csv", "range_down.csv", "status.log", "ground_truth.json")
                                           if (run_dir / n).is_file()]
    return build_manifest(
        campanha=str(antigo.get("campanha") or run_dir.parent.name),
        run=run_dir.name,
        seed=int(seed),
        condicao=nome_condicao,
        eventos=eventos,
        pose_rows=ler_pose(run_dir / "pose.csv"),
        range_rows=ler_range(run_dir / "range_down.csv"),
        ground_truth=gt,
        config=config,
        commit_tracking=str(antigo.get("commit_tracking") or ""),
        gt_problema=gt_problema,
        invalida_motivo=str(terminal.get("error") or "") if terminal.get("sintetico") else "",
        clock=clock,
        fp_raio_m=float(fp_raio_m if fp_raio_m is not None else (antigo.get("deteccao") or {}).get("raio_fp_m", 15.0)),
        orcamento_s=float(orcamento_s if orcamento_s is not None else config.get("orcamento_s", ORCAMENTO_S_C01)),
        yolo_conf_min=yolo_conf_min,
        arquivos=arquivos,
        **t,
    )


def gravar(run_dir: Path, manifest: dict[str, Any], saida: Path | None = None) -> Path:
    """Grava o manifest; ao reescrever o da propria run, guarda o anterior em `manifest.anterior.json` (1a vez)."""
    run_dir = Path(run_dir)
    alvo = Path(saida) if saida else run_dir / "manifest.json"
    if saida is None and alvo.is_file() and not (run_dir / BACKUP).exists():
        shutil.copy2(alvo, run_dir / BACKUP)
    alvo.write_text(json.dumps(manifest, ensure_ascii=False, indent=2), encoding="utf-8")
    return alvo


def resumo(manifest: dict[str, Any]) -> dict[str, Any]:
    r = manifest["resultado"]
    return {"run": manifest["run"], "valida": manifest["valida"], "motivo_invalida": manifest["motivo_invalida"],
            "sucesso": r["sucesso"], "termino": r["termino"], "passos": r["passos"]}


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("run_dir", type=Path, nargs="+", help="diretorio(s) de run (runs/<campanha>/run_NNN_<seed>)")
    ap.add_argument("--saida", type=Path, help="grava aqui em vez de <run>/manifest.json (so com 1 run)")
    ap.add_argument("--dry-run", action="store_true", help="nao grava; imprime o resumo")
    ap.add_argument("--condicao", help="condicao da run quando nao ha manifest anterior (ex. vlm_only, hibrido, yolo_only)")
    ap.add_argument("--yolo-conf-min", type=float, default=CONF_MIN_C01, help="piso do protocolo (0 = pilotos)")
    args = ap.parse_args(argv)
    if args.saida and len(args.run_dir) != 1:
        ap.error("--saida exige exatamente uma run")
    codigo = 0
    for rd in args.run_dir:
        try:
            m = reconstruir(rd, yolo_conf_min=args.yolo_conf_min or None, condicao=args.condicao)
        except (ReconstrucaoErro, OSError, KeyError, ValueError) as exc:
            print(f"[reconstruir_manifest] {rd}: ERRO {exc}", file=sys.stderr)
            codigo = 1
            continue
        if not args.dry_run:
            gravar(rd, m, args.saida)
        print(json.dumps(resumo(m), ensure_ascii=False))
    return codigo


if __name__ == "__main__":
    sys.exit(main())
