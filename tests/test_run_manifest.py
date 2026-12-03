"""Testes do run_manifest (puro, sem ROS): manifest a partir de eventos de /v2/status.

Roda em qualquer Python 3.10+: `python3 -m pytest tests/test_run_manifest.py -q`.
Tambem valida o manifest gerado com o agregar_runs.py --validar da skill
analise-resultados (criterio de pronto da issue #4), quando o repositorio pai existe.
"""

from __future__ import annotations

import json
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2_ws" / "src" / "v2_vlm_drone"))

from v2_vlm_drone import run_manifest as rm  # noqa: E402

T0 = 1_000_000.0


def _tool(t: float, tool: str, result: dict) -> dict:
    return {"event": "tool_result", "tool": tool, "result": json.dumps(result), "_t": T0 + t}


def eventos_sucesso() -> list[dict]:
    return [
        {"event": "started", "task": "take off, search for people", "max_steps": 25, "model": "Inkling-2-Mini",
         "limits": {"min_alt_m": 0.5, "max_alt_m": 10.0, "max_radius_m": 15.0}, "_t": T0},
        {"event": "vlm_step", "step": 1, "max_steps": 25, "_t": T0 + 1},
        _tool(5, "takeoff", {"ok": True}),
        {"event": "vlm_step", "step": 2, "max_steps": 25, "_t": T0 + 6},
        _tool(48.2, "search_for_target", {"ok": True, "found": True, "confidence": "high",
                                          "observations": [{"step": 3, "pose": {"x": 4.0, "y": 3.0, "z": 5.0}}],
                                          "evidence": {"meta_path": "runs/search_evidence/s1/target_step_003.json"}}),
        {"event": "vlm_step", "step": 3, "max_steps": 25, "_t": T0 + 50},
        _tool(52, "complete_task", {"ok": True, "success": True, "summary": "pessoa encontrada"}),
        {"event": "mission_stats", "vlm_calls": 4, "vlm_latencies_ms": [800, 790, 1210, 600], "setpoints_clamped": 1, "_t": T0 + 52.5},
        {"event": "finished", "success": True, "summary": "pessoa encontrada", "_t": T0 + 53},
    ]


GT = {"seed": 7, "victims": [{"x": 5.0, "y": 4.0, "z": 0.3}, {"x": 40.0, "y": -30.0, "z": 1.0}], "people_static": []}
POSES = [{"t_s": 0, "x": 0, "y": 0, "z": 0}, {"t_s": 5, "x": 0, "y": 0, "z": 3}, {"t_s": 10, "x": 4, "y": 3, "z": 5}]
RANGES = [{"t_s": 0, "range": 0.1}, {"t_s": 5, "range": 2.9}, {"t_s": 10, "range": 4.8}]


def _build(eventos, gt=GT, **kw):
    return rm.build_manifest(
        campanha="c00_piloto", run="run_001_7", seed=7, condicao="hibrido", eventos=eventos,
        pose_rows=POSES, range_rows=RANGES, ground_truth=gt, config={"terrain": "cenario_deslizamento"},
        commit_tracking="abc1234", t0_wall=T0, t1_wall=T0 + 53, **kw,
    )


def test_sucesso_com_ground_truth():
    m = _build(eventos_sucesso())
    r = m["resultado"]
    assert r["sucesso"] is True and r["sucesso_agente"] is True
    assert r["termino"] == "complete_task" and r["passos"] == 3
    assert r["t_primeira_deteccao_s"] == pytest.approx(48.2)
    assert r["t_missao_s"] == pytest.approx(53.0)
    assert m["deteccao"] == {
        "confirmadas": 1, "verdadeiras": 1, "falsos_positivos": 0, "sem_ground_truth": 0, "raio_fp_m": 15.0,
        "evidencias": ["runs/search_evidence/s1/target_step_003.json"],
        "erro_pos_m": [pytest.approx(1.41, abs=0.01)], "pessoas_reais": 2,
    }
    assert m["tools"]["contagem"] == {"takeoff": 1, "search_for_target": 1, "complete_task": 1}
    assert m["vlm"] == {"chamadas": 4, "latencias_ms": [800, 790, 1210, 600]}
    assert m["seguranca"]["agl_min_m"] == 2.9 and m["seguranca"]["setpoints_clampados"] == 1
    assert m["trajetoria"]["distancia_m"] == pytest.approx(3 + (16 + 9 + 4) ** 0.5, abs=0.01)
    assert m["config"]["vlm_model"] == "Inkling-2-Mini" and m["config"]["limites"]["max_radius_m"] == 15.0
    assert m["tarefa"] == "take off, search for people"


def test_falso_positivo_quando_longe_de_pessoa_real():
    ev = eventos_sucesso()
    ev[4] = _tool(48.2, "search_for_target", {"ok": True, "found": True,
                                              "observations": [{"pose": {"x": -20.0, "y": 20.0, "z": 5.0}}]})
    m = _build(ev)
    assert m["deteccao"]["falsos_positivos"] == 1 and m["deteccao"]["verdadeiras"] == 0
    assert m["resultado"]["sucesso"] is False  # agente achou que sim, protocolo diz que nao
    assert m["resultado"]["sucesso_agente"] is True


def test_sem_ground_truth_invalida_a_run_e_nao_usa_o_autorrelato():
    """C2/C3: GT obrigatorio ausente = falha de infraestrutura (valida=false), sucesso nunca vem do agente."""
    m = _build(eventos_sucesso(), gt=None)
    assert m["valida"] is False and "ground_truth: ausente" in m["motivo_invalida"]
    assert m["deteccao"]["sem_ground_truth"] == 1 and m["deteccao"]["pessoas_reais"] == 0
    assert m["resultado"]["sucesso"] is False and m["resultado"]["sucesso_agente"] is True
    assert m["resultado"]["criterio"].endswith("|run_invalida")
    m2 = _build(eventos_sucesso(), gt=None, gt_problema="seed do ground truth (3) difere da execucao (7)")
    assert "difere da execucao" in m2["motivo_invalida"]
    vazio = _build(eventos_sucesso(), gt={"seed": 7, "victims": [], "people_static": []})
    assert vazio["valida"] is False and "sem pessoas" in vazio["motivo_invalida"]


def test_termino_safe_abort_e_timeout_e_erro():
    base = eventos_sucesso()[:3]
    ab = base + [_tool(30, "safe_abort", {"ok": True, "aborted": True}), {"event": "finished", "success": False, "aborted": True, "_t": T0 + 31}]
    assert _build(ab)["resultado"]["termino"] == "land_seguranca"
    to = base + [{"event": "vlm_step", "step": 25, "max_steps": 25, "_t": T0 + 40}, {"event": "finished", "success": False, "_t": T0 + 41}]
    m = _build(to)
    assert m["resultado"]["termino"] == "timeout_passos" and m["resultado"]["sucesso"] is False
    er = base + [{"event": "error", "success": False, "error": "VLM HTTP 500", "_t": T0 + 20}]
    m = _build(er)
    assert m["resultado"]["termino"] == "erro" and m["resultado"]["resumo_agente"] == "VLM HTTP 500"


def test_falha_de_decolagem_vira_termino_proprio():
    ev = eventos_sucesso()[:2] + [
        _tool(5, "takeoff", {"ok": False, "error": "MAVROS nao conectado"}),
        {"event": "finished", "success": False, "summary": "decolagem falhou", "_t": T0 + 6},
    ]
    m = _build(ev)
    assert m["resultado"]["termino"] == "falha_decolagem" and m["resultado"]["sucesso"] is False
    # takeoff que falha e depois funciona nao e falha de decolagem
    ev2 = eventos_sucesso()
    ev2.insert(2, _tool(3, "takeoff", {"ok": False, "error": "tentativa 1"}))
    assert _build(ev2)["resultado"]["termino"] == "complete_task"


def test_tempo_de_simulacao_quando_ha_clock():
    m = _build(eventos_sucesso(), t0_sim=100.0, t1_sim=110.6)
    assert m["resultado"]["t_missao_s"] == pytest.approx(10.6)
    assert m["resultado"]["t_missao_parede_s"] == pytest.approx(53.0)
    assert m["config"]["sim_rate"] == pytest.approx(0.2)
    assert m["config"]["tempo_base"] == "simulacao(/clock)"


def test_proximo_run_nunca_sobrescreve(tmp_path):
    assert rm.proximo_run(tmp_path, 7) == "run_001_7"
    (tmp_path / "run_001_7").mkdir()
    (tmp_path / "run_004_2").mkdir()
    assert rm.proximo_run(tmp_path, 7) == "run_005_7"


def test_manifest_valida_no_agregar_runs(tmp_path):
    """Criterio de pronto da issue #4: agregar_runs.py --validar le a execucao sem erro."""
    script = ROOT.parent / ".zcode" / "skills" / "analise-resultados" / "scripts" / "agregar_runs.py"
    if not script.is_file():
        pytest.skip("repositorio pai (npl-drone-mestrado) nao disponivel")
    camp = tmp_path / "c00_piloto"
    run = camp / "run_001_7"
    run.mkdir(parents=True)
    (run / "manifest.json").write_text(json.dumps(_build(eventos_sucesso()), ensure_ascii=False, indent=2), encoding="utf-8")
    out = subprocess.run([sys.executable, "-X", "utf8", str(script), str(camp), "--validar"], capture_output=True, text=True, encoding="utf-8")
    assert out.returncode == 0, out.stdout + out.stderr
    assert "run_001_7" not in (out.stdout + out.stderr) or "ok" in (out.stdout + out.stderr).lower()
