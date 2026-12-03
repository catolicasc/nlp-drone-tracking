"""Montagem do manifest.json de uma execucao (sem dependencia de ROS).

Entrada: a lista de eventos de /v2/status (dicts JSON com carimbo de tempo),
as amostras de pose e de range e o ground truth das pessoas. Saida: o dict do
manifest no schema de `.zcode/skills/experimentos/references/manifest-schema.md`.

Mantido puro (stdlib) para ser testado com pytest fora do ROS e reutilizado
pelo script de campanha. O no `v2_run_recorder` so coleta e chama `build_manifest`.
"""

from __future__ import annotations

import hashlib
import json
import math
import subprocess
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

SCHEMA = 1
TOOLS_DETECCAO = ("search_for_target", "scan_for_people", "detect_person_in_frame")


# ---------------------------------------------------------------- utilitarios
def sha256_arquivo(path: Path | None) -> str:
    if not path or not Path(path).is_file():
        return ""
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def commit_curto(repo: Path) -> str:
    try:
        out = subprocess.run(
            ["git", "-C", str(repo), "rev-parse", "--short", "HEAD"],
            capture_output=True, text=True, timeout=10, check=False,
        )
        return out.stdout.strip() if out.returncode == 0 else ""
    except Exception:  # noqa: BLE001
        return ""


def iso_local(ts: float) -> str:
    return datetime.fromtimestamp(ts, tz=timezone.utc).astimezone().isoformat(timespec="seconds")


def proximo_run(campanha_dir: Path, seed: int) -> str:
    """run_NNN_<seed>: NNN = maior existente + 1 (nunca sobrescreve)."""
    n = 0
    if campanha_dir.is_dir():
        for p in campanha_dir.iterdir():
            if p.is_dir() and p.name.startswith("run_"):
                try:
                    n = max(n, int(p.name.split("_")[1]))
                except (IndexError, ValueError):
                    continue
    return f"run_{n + 1:03d}_{seed}"


def _json_result(ev: dict[str, Any]) -> dict[str, Any]:
    r = ev.get("result")
    if isinstance(r, dict):
        return r
    if isinstance(r, str):
        try:
            parsed = json.loads(r)
            return parsed if isinstance(parsed, dict) else {}
        except json.JSONDecodeError:
            return {}
    return {}


def distancia_trajetoria(pose_rows: list[dict[str, float]]) -> float:
    d = 0.0
    for a, b in zip(pose_rows, pose_rows[1:]):
        d += math.dist((a["x"], a["y"], a["z"]), (b["x"], b["y"], b["z"]))
    return round(d, 2)


def pessoas_do_ground_truth(gt: dict[str, Any] | None) -> list[tuple[float, float, float]]:
    """Posicoes (x, y, z) de vitimas e pessoas estaticas do ground_truth_<seed>.json."""
    if not gt:
        return []
    out: list[tuple[float, float, float]] = []
    for chave in ("victims", "people_static"):
        for p in gt.get(chave) or []:
            try:
                out.append((float(p["x"]), float(p["y"]), float(p.get("z", 0.0))))
            except (KeyError, TypeError, ValueError):
                continue
    return out


def erro_posicao(pose: dict[str, Any] | None, pessoas: list[tuple[float, float, float]]) -> float | None:
    """Distancia horizontal do drone (no momento da confirmacao) a pessoa real mais proxima."""
    if not pose or not pessoas:
        return None
    try:
        x, y = float(pose["x"]), float(pose["y"])
    except (KeyError, TypeError, ValueError):
        return None
    return round(min(math.hypot(x - px, y - py) for px, py, _ in pessoas), 2)


# ---------------------------------------------------------------- deteccoes
def extrair_confirmacoes(eventos: list[dict[str, Any]], t0: float) -> list[dict[str, Any]]:
    """Uma entrada por confirmacao positiva reportada pelas tools de deteccao.

    search_for_target/scan_for_people devolvem `found` + `observations` (com pose);
    detect_person_in_frame devolve `found`/`person_detected` sem observations.
    """
    conf: list[dict[str, Any]] = []
    for ev in eventos:
        if ev.get("event") != "tool_result" or ev.get("tool") not in TOOLS_DETECCAO:
            continue
        r = _json_result(ev)
        found = bool(r.get("found") or r.get("person_detected"))
        if not found:
            continue
        pose = None
        obs = r.get("observations") or []
        if obs:
            ultima = obs[-1] if isinstance(obs[-1], dict) else {}
            pose = ultima.get("pose")
        if pose is None and isinstance(r.get("pose"), dict):
            pose = r["pose"]
        ev_path = None
        evid = r.get("evidence")
        if isinstance(evid, dict):
            ev_path = evid.get("meta_path")
        conf.append({
            "t_s": round(float(ev.get("_t", t0)) - t0, 2),
            "tool": ev.get("tool"),
            "pose": pose,
            "confidence": r.get("confidence"),
            "evidencia": ev_path,
        })
    return conf


# ---------------------------------------------------------------- manifest
def build_manifest(
    *,
    campanha: str,
    run: str,
    seed: int,
    condicao: str,
    eventos: list[dict[str, Any]],
    pose_rows: list[dict[str, float]],
    range_rows: list[dict[str, float]],
    ground_truth: dict[str, Any] | None,
    config: dict[str, Any],
    gt_problema: str = "",
    invalida_motivo: str = "",
    commit_tracking: str,
    t0_wall: float,
    t1_wall: float,
    t0_sim: float | None = None,
    t1_sim: float | None = None,
    fp_raio_m: float = 15.0,
    arquivos: list[str] | None = None,
) -> dict[str, Any]:
    """Monta o manifest. `eventos` sao os dicts de /v2/status com `_t` (tempo de parede, s)."""
    started = next((e for e in eventos if e.get("event") == "started"), {})
    finished = next((e for e in reversed(eventos) if e.get("event") in ("finished", "error")), {})
    stats = next((e for e in reversed(eventos) if e.get("event") == "mission_stats"), {})

    passos = max((int(e.get("step", 0)) for e in eventos if e.get("event") == "vlm_step"), default=0)
    max_steps = int(started.get("max_steps") or next((e.get("max_steps") for e in eventos if e.get("event") == "vlm_step"), 0) or 0)

    contagem: dict[str, int] = {}
    for e in eventos:
        if e.get("event") == "tool_result":
            contagem[str(e.get("tool"))] = contagem.get(str(e.get("tool")), 0) + 1

    # termino
    takeoffs = [_json_result(e) for e in eventos if e.get("event") == "tool_result" and e.get("tool") == "takeoff"]
    decolou = any(r.get("ok") for r in takeoffs)
    if finished.get("event") == "error":
        termino = "erro"
    elif contagem.get("safe_abort") or finished.get("aborted"):
        termino = "land_seguranca"
    elif takeoffs and not decolou:
        termino = "falha_decolagem"
    elif contagem.get("complete_task"):
        termino = "complete_task"
    elif max_steps and passos >= max_steps:
        termino = "timeout_passos"
    elif any(e.get("event") == "no_tool_call" for e in eventos):
        termino = "sem_tool_call"
    else:
        termino = "timeout_tempo"

    pessoas = pessoas_do_ground_truth(ground_truth)
    confirmacoes = extrair_confirmacoes(eventos, t0_wall)
    erros = [erro_posicao(c["pose"], pessoas) for c in confirmacoes]
    verdadeiras = sum(1 for d in erros if d is not None and d <= fp_raio_m)
    fp = sum(1 for d in erros if d is not None and d > fp_raio_m)
    sem_gt = sum(1 for d in erros if d is None)

    # Ground truth obrigatorio: sem ele (ausente, de outra seed/terreno/sessao, incompleto ou sem
    # pessoas) a run e falha de INFRAESTRUTURA — excluida da c01, nunca pontuada pelo autorrelato.
    motivos_invalida: list[str] = []
    if invalida_motivo:
        motivos_invalida.append(invalida_motivo)
    if gt_problema:
        motivos_invalida.append(f"ground_truth: {gt_problema}")
    elif ground_truth is None:
        motivos_invalida.append("ground_truth: ausente")
    elif not pessoas:
        motivos_invalida.append("ground_truth: sem pessoas estaticas (vitimas/people_static vazios)")

    sucesso_agente = bool(finished.get("success", False))
    # criterio do protocolo c01: confirmacao a <= fp_raio_m de pessoa real E complete_task no orcamento
    sucesso = bool(termino == "complete_task" and verdadeiras >= 1)
    criterio = f"confirmacao_a_<={fp_raio_m:g}m_de_pessoa_real_e_complete_task_em_{max_steps or 'N'}_passos"
    if motivos_invalida:
        sucesso = False
        criterio += "|run_invalida"

    t_missao = round(t1_wall - t0_wall, 2)
    usa_sim = t0_sim is not None and t1_sim is not None and t1_sim > t0_sim
    sim_rate = round((t1_sim - t0_sim) / max(t1_wall - t0_wall, 1e-6), 3) if usa_sim else None

    agl = [r["range"] for r in range_rows if r.get("range") is not None and math.isfinite(r["range"])]
    # AGL minima so faz sentido em voo: ignora leituras antes da decolagem (<0.3 m)
    agl_voo = [v for v in agl if v >= 0.3]

    manifest: dict[str, Any] = {
        "schema": SCHEMA,
        "campanha": campanha,
        "run": run,
        "seed": int(seed),
        "valida": not motivos_invalida,
        "motivo_invalida": "; ".join(motivos_invalida),
        "inicio": iso_local(t0_wall),
        "fim": iso_local(t1_wall),
        "commit_tracking": commit_tracking,
        "config": {
            **config,
            "vlm_model": config.get("vlm_model") or started.get("model") or "",
            "yolo_model": config.get("yolo_model") or started.get("yolo_model") or "",
            "limites": config.get("limites") or started.get("limits") or {},
            "max_steps": max_steps,
            "perception_mode": started.get("perception_mode", config.get("perception_mode", "")),
            "sim_rate": sim_rate,
            "tempo_base": "simulacao(/clock)" if usa_sim else "parede",
        },
        "tarefa": str(started.get("task", "")),
        "condicao": condicao,
        "resultado": {
            "sucesso": sucesso,
            "sucesso_agente": sucesso_agente,
            "criterio": criterio,
            "passos": passos,
            "t_primeira_deteccao_s": confirmacoes[0]["t_s"] if confirmacoes else None,
            "t_missao_s": round(t1_sim - t0_sim, 2) if usa_sim else t_missao,
            "t_missao_parede_s": t_missao,
            "termino": termino,
            "resumo_agente": str(finished.get("summary") or finished.get("error") or ""),
        },
        "tools": {"contagem": contagem},
        "vlm": {
            "chamadas": int(stats.get("vlm_calls", 0) or 0),
            "latencias_ms": list(stats.get("vlm_latencies_ms") or []),
        },
        "trajetoria": {"distancia_m": distancia_trajetoria(pose_rows), "arquivo": "pose.csv", "amostras": len(pose_rows)},
        "seguranca": {
            "agl_min_m": round(min(agl_voo), 2) if agl_voo else None,
            "obst_min_m": None,
            "colisoes": None,
            "setpoints_recusados": 0,
            "setpoints_clampados": int(stats.get("setpoints_clamped", 0) or 0),
        },
        "deteccao": {
            "confirmadas": len(confirmacoes),
            "verdadeiras": verdadeiras,
            "falsos_positivos": fp,
            "sem_ground_truth": sem_gt,
            "raio_fp_m": fp_raio_m,
            "evidencias": [c["evidencia"] for c in confirmacoes if c.get("evidencia")],
            "erro_pos_m": [d for d in erros if d is not None],
            "pessoas_reais": len(pessoas),
        },
        "arquivos": arquivos or ["pose.csv", "range_down.csv", "status.log"],
    }
    return manifest
