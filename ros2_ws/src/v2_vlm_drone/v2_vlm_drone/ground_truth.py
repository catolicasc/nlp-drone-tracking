"""Proveniencia do ground truth (pessoas reais) — puro, so stdlib.

Usado pelos DOIS processos: o app Isaac (escritor, `apps/isaac_app/standalone/main.py`,
importa este modulo pelo caminho do repositorio) e o `v2_run_recorder` (leitor, WSL).
Assim ambos resolvem a mesma configuracao: cenario, seed efetiva e diretorio.

Contrato (issue #32, achados C1/C3 do parecer Codex):
  * arquivo `ground_truth_<cenario>_<seed>.json` (cenario = `world.terrain` ou `plano`),
    escrito de forma atomica (tmp + rename);
  * o app grava um marcador `completo=false` no INICIO do boot e o snapshot final no
    fim: um arquivo de boot anterior nunca sobrevive a um boot novo com a mesma
    configuracao, e um boot que falhou no meio fica marcado como incompleto;
  * o snapshot traz `session_id`, `terrain`, `seed` (efetiva) e as posicoes dos
    prims efetivamente criados; `spawn.incompleto` + `spawn.diagnostico` registram
    vitimas/pessoas pedidas e nao criadas;
  * o recorder valida seed/terreno/completude em `started` e recusa o que nao bater.
"""

from __future__ import annotations

import json
import os
import re
import uuid
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

SCHEMA_GT = 2
SEED_PADRAO_VITIMAS = 7  # o RNG de vitimas usa `victims.seed` com este default (main.py)


# ----------------------------------------------------------------- configuracao
def cenario_id(terrain: str | None) -> str:
    """`world.terrain` vazio = chao plano (cenario A)."""
    t = (terrain or "").strip()
    return re.sub(r"[^A-Za-z0-9_.-]", "_", t) if t else "plano"


def vitimas_configuradas(people_cfg: dict[str, Any] | None) -> bool:
    """True quando o app tentara gerar vitimas estaticas (mesma regra de `_setup_victims`)."""
    vic = (people_cfg or {}).get("victims") or {}
    try:
        count = int(vic.get("count", 0) or 0)
    except (TypeError, ValueError):
        return False
    zones = [z for z in (vic.get("zones") or []) if isinstance(z, dict) and z.get("x") and z.get("y")]
    return count > 0 and bool(zones)


def seed_efetiva(people_cfg: dict[str, Any] | None) -> tuple[int | None, str]:
    """Seed que de fato alimenta o RNG das pessoas reais e a origem dela.

    Com vitimas configuradas vale `people.victims.seed` (default 7, como no RNG de
    `_setup_victims`); senao vale `people.seed` (pessoas estaticas do plano). Sem
    nenhuma, `None`: as posicoes nao sao reproduziveis.
    """
    cfg = people_cfg or {}
    if vitimas_configuradas(cfg):
        vic = cfg.get("victims") or {}
        if vic.get("seed") is None:
            return SEED_PADRAO_VITIMAS, "victims.seed(default)"
        return int(vic["seed"]), "victims.seed"
    if cfg.get("seed") is not None:
        return int(cfg["seed"]), "people.seed"
    return None, "sem_seed"


def resolver_dir(env_dir: str | None, cfg_dir: str | None, project_root: Path) -> Path:
    """Diretorio do ground truth: env V2_GROUND_TRUTH_DIR > world.ground_truth_dir > runs/ground_truth."""
    root = Path(project_root)
    for valor in (env_dir, cfg_dir):
        v = (valor or "").strip()
        if v:
            p = Path(v)
            return p if p.is_absolute() else root / p
    return root / "runs" / "ground_truth"


def nome_arquivo(terrain: str | None, seed: int | None) -> str:
    return f"ground_truth_{cenario_id(terrain)}_{seed if seed is not None else 'semseed'}.json"


def caminho_gt(env_dir: str | None, cfg_dir: str | None, project_root: Path, terrain: str | None, seed: int | None) -> Path:
    return resolver_dir(env_dir, cfg_dir, project_root) / nome_arquivo(terrain, seed)


# ----------------------------------------------------------------- escritor
def nova_sessao() -> str:
    return uuid.uuid4().hex


def _pessoas(prefixo: str, posicoes: list[tuple[float, float, float]]) -> list[dict[str, Any]]:
    return [
        {"prim": f"{prefixo}{i}", "x": round(x, 3), "y": round(y, 3), "z": round(z, 3)}
        for i, (x, y, z) in enumerate(posicoes, start=1)
    ]


def montar_payload(
    *,
    people_cfg: dict[str, Any] | None,
    world_cfg: dict[str, Any] | None,
    drone_spawn: list[float] | None,
    session_id: str,
    vitimas: list[tuple[float, float, float]],
    pessoas_estaticas: list[tuple[float, float, float]],
    vitimas_pedidas: int | None = None,
    pessoas_pedidas: int | None = None,
    ira_carregado: bool = False,
    completo: bool,
    agora: datetime | None = None,
) -> dict[str, Any]:
    """Snapshot do ground truth. `vitimas`/`pessoas_estaticas` = so prims efetivamente criados."""
    people = people_cfg or {}
    world = world_cfg or {}
    seed, origem = seed_efetiva(people)
    vic = people.get("victims") or {}
    v_pedidas = int(vitimas_pedidas) if vitimas_pedidas is not None else (
        int(vic.get("count", 0) or 0) if vitimas_configuradas(people) else 0
    )
    p_pedidas = int(pessoas_pedidas) if pessoas_pedidas is not None else 0
    diag: list[str] = []
    if len(vitimas) < v_pedidas:
        diag.append(f"vitimas: {len(vitimas)} criadas de {v_pedidas} pedidas")
    if len(pessoas_estaticas) < p_pedidas:
        diag.append(f"pessoas_estaticas: {len(pessoas_estaticas)} criadas de {p_pedidas} pedidas")
    if seed is None:
        diag.append("sem seed (people.seed ausente): posicoes nao reproduziveis")
    if not completo:
        diag.append("boot em andamento ou interrompido antes do fim do spawn")
    agora = agora or datetime.now(timezone.utc)
    return {
        "schema": SCHEMA_GT,
        "session_id": session_id,
        "completo": bool(completo),
        "gerado_em": agora.astimezone().isoformat(timespec="seconds"),
        "gerado_em_epoch": round(agora.timestamp(), 3),
        "terrain": str(world.get("terrain", "") or ""),
        "cenario": cenario_id(world.get("terrain")),
        "seed": seed,
        "seed_origem": origem,
        "frame": "mundo do Isaac (= frame local do PX4 com o drone na origem)",
        "victims": _pessoas("/World/Victims/victim_", vitimas),
        "people_static": _pessoas("/World/People/person_", pessoas_estaticas),
        # IRA nao publica posicoes: so a contagem de agentes realmente carregados.
        "people_animated_count": int(people.get("count", 0) or 0) if ira_carregado else 0,
        "spawn": {
            "vitimas_pedidas": v_pedidas,
            "vitimas_criadas": len(vitimas),
            "pessoas_estaticas_pedidas": p_pedidas,
            "pessoas_estaticas_criadas": len(pessoas_estaticas),
            "incompleto": bool(len(vitimas) < v_pedidas or len(pessoas_estaticas) < p_pedidas),
            "diagnostico": diag,
        },
        "drone_spawn": list(drone_spawn or [0.0, 0.0, 0.0]),
    }


def escrever_atomico(path: Path, payload: dict[str, Any]) -> Path:
    """Escreve em arquivo temporario do mesmo diretorio e renomeia (leitor nunca ve JSON parcial)."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(f".{path.name}.{os.getpid()}.tmp")
    try:
        tmp.write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
        os.replace(tmp, path)
    finally:
        if tmp.exists():
            try:
                tmp.unlink()
            except OSError:
                pass
    return path


# ----------------------------------------------------------------- leitor
def validar(gt: Any, *, seed: int, terrain: str | None) -> str:
    """Motivo (string nao vazia) pelo qual o ground truth NAO serve a esta execucao; "" se serve."""
    if not isinstance(gt, dict):
        return "ground truth nao e um objeto JSON"
    if int(gt.get("schema", 0) or 0) < SCHEMA_GT or not gt.get("session_id"):
        return "ground truth legado, sem session_id (regrave subindo o Isaac com este commit)"
    if not gt.get("completo"):
        return "ground truth incompleto (boot do Isaac em andamento ou interrompido)"
    if gt.get("seed") is None:
        return "ground truth sem seed (defina people.seed ou people.victims.seed no sim.yaml)"
    if int(gt["seed"]) != int(seed):
        return f"seed do ground truth ({gt['seed']}) difere da execucao ({seed})"
    if cenario_id(gt.get("terrain")) != cenario_id(terrain):
        return f"terreno do ground truth ({gt.get('terrain') or 'plano'}) difere do sim.yaml ({terrain or 'plano'})"
    spawn = gt.get("spawn") or {}
    if spawn.get("incompleto"):
        return "spawn incompleto: " + "; ".join(spawn.get("diagnostico") or ["pessoas pedidas nao criadas"])
    return ""


def carregar(
    candidatos: list[Path], *, seed: int, terrain: str | None
) -> tuple[dict[str, Any] | None, Path | None, str]:
    """Primeiro candidato LEGIVEL e VALIDO. Retorna (gt, caminho, problema).

    Em falha, `problema` junta o motivo de cada candidato existente (ou diz que nenhum existe);
    nunca cai silenciosamente em arquivo de outra seed/terreno/sessao.
    """
    motivos: list[str] = []
    for p in candidatos:
        p = Path(p)
        if not p.is_file():
            continue
        try:
            gt = json.loads(p.read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError) as exc:
            motivos.append(f"{p.name}: ilegivel ({exc})")
            continue
        motivo = validar(gt, seed=seed, terrain=terrain)
        if not motivo:
            return gt, p, ""
        motivos.append(f"{p.name}: {motivo}")
    if not motivos:
        alvo = ", ".join(str(p) for p in candidatos) or "(sem caminhos)"
        return None, None, f"ground truth nao encontrado em {alvo}"
    return None, None, " | ".join(motivos)


def proveniencia(gt: dict[str, Any] | None, path: Path | None) -> dict[str, Any]:
    """Resumo do ground truth para o manifest (`config.ground_truth`)."""
    if not gt:
        return {"arquivo": str(path) if path else "", "session_id": "", "seed": None, "terrain": "", "gerado_em": ""}
    return {
        "arquivo": str(path) if path else "",
        "session_id": str(gt.get("session_id", "")),
        "seed": gt.get("seed"),
        "seed_origem": gt.get("seed_origem", ""),
        "terrain": str(gt.get("terrain", "")),
        "gerado_em": str(gt.get("gerado_em", "")),
    }
