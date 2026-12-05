"""Testes do run_manifest (puro, sem ROS): manifest a partir de eventos de /v2/status.

Roda em qualquer Python 3.10+: `python3 -m pytest tests/test_run_manifest.py -q`.
Tambem valida o manifest gerado com o agregar_runs.py --validar da skill
analise-resultados (criterio de pronto da issue #4), quando o repositorio pai existe.
Rigor da pontuacao (issue #33): achados C2, C5, C7, C10 e C11 do parecer Codex.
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
from v2_vlm_drone.ground_truth import PREFIXO_PROBLEMA_SPAWN  # noqa: E402

T0 = 1_000_000.0


def _tool(t: float, tool: str, result, **extra) -> dict:
    res = result if isinstance(result, str) else json.dumps(result)
    return {"event": "tool_result", "tool": tool, "result": res, "_t": T0 + t, **extra}


def obs(step: int, found: bool, x: float, y: float, *, t: float = 47.9, backend: str = "yolo+vlm",
        vlm_confirmed=None, pose_medida: bool = True, conf_yolo: float | None = 0.8, evidence: str | None = None,
        t_sim: float | None = None) -> dict:
    """Uma observacao de scan/search como as tools a emitem (pose medida no frame)."""
    o = {
        "step": step, "ok": True, "found": found, "backend": backend,
        "vlm_confirmed": found if vlm_confirmed is None else vlm_confirmed,
        "pose": {"x": x, "y": y, "z": 5.0, "yaw_deg": 0.0} if pose_medida else None, "pose_medida": pose_medida,
        "frame_t_wall": T0 + t, "frame_t_sim": t_sim,
    }
    if conf_yolo is not None:
        o["yolo"] = {"ok": True, "found": True, "best": {"confidence": conf_yolo}}
    if evidence:
        o["evidence"] = {"meta_path": evidence}
    return o


def eventos_sucesso(perception_mode: str = "hybrid", **start) -> list[dict]:
    visao = 0 if perception_mode == "yolo_only" else 1  # yolo_only: so planejamento textual
    ev = [
        {"event": "started", "task": "take off, search for people", "max_steps": 25, "model": "Inkling-2-Mini",
         "limits": {"min_alt_m": 0.5, "max_alt_m": 10.0, "max_radius_m": 15.0},
         "perception_mode": perception_mode, "yolo_conf": 0.5, "_t": T0, **start},
        {"event": "vlm_step", "step": 1, "max_steps": 25, "_t": T0 + 1},
        _tool(5, "takeoff", {"ok": True}),
        {"event": "vlm_step", "step": 2, "max_steps": 25, "_t": T0 + 6},
        _tool(48.2, "search_for_target", {
            "ok": True, "found": True, "confidence": "high",
            "observations": [obs(3, True, 4.0, 3.0, t_sim=47.9, evidence="runs/search_evidence/s1/target_step_003.json")],
        }),
        {"event": "vlm_step", "step": 3, "max_steps": 25, "_t": T0 + 50},
        _tool(52, "complete_task", {"ok": True, "success": True, "summary": "pessoa encontrada", "terminal_tool": "complete_task"}),
        {"event": "mission_stats", "vlm_calls": 3 + visao, "vlm_latencies_ms": [800, 790, 1210, 600][: 3 + visao],
         "vlm_calls_planning": 3, "vlm_calls_vision": visao, "vlm_latencies_planning_ms": [800, 790, 1210],
         "vlm_latencies_vision_ms": [600][:visao], "vlm_errors": {}, "setpoints_clamped": 1, "_t": T0 + 52.5},
        {"event": "finished", "success": True, "summary": "pessoa encontrada", "terminal_tool": "complete_task", "_t": T0 + 53},
    ]
    return ev


GT = {"seed": 7, "victims": [{"x": 5.0, "y": 4.0, "z": 0.3}, {"x": 40.0, "y": -30.0, "z": 1.0}], "people_static": [],
      "people_animated_count": 0}
POSES = [{"t_s": 0, "x": 0, "y": 0, "z": 0}, {"t_s": 5, "x": 0, "y": 0, "z": 3}, {"t_s": 10, "x": 4, "y": 3, "z": 5}]
RANGES = [{"t_s": 0, "range": 0.1}, {"t_s": 5, "range": 2.9}, {"t_s": 10, "range": 4.8}]


CLOCK_SIM_OK = {"mensagens": 100, "regressoes": 0, "congelado_s": 0.0, "pausa_max_s": 0.2}


def _build(eventos, gt=GT, ranges=RANGES, sem_clock=False, **kw):
    """Por padrao a run tem /clock confiavel (base simulada, 53 s); `sem_clock=True` = so parede (fallback)."""
    if not sem_clock and "t0_sim" not in kw:
        kw.update(t0_sim=0.0, t1_sim=53.0, clock=CLOCK_SIM_OK)
    return rm.build_manifest(
        campanha="c00_piloto", run="run_001_7", seed=7, condicao="hibrido", eventos=eventos,
        pose_rows=POSES, range_rows=ranges, ground_truth=gt, config={"terrain": "cenario_deslizamento"},
        commit_tracking="abc1234", t0_wall=T0, t1_wall=T0 + 53, **kw,
    )


def _com_deteccao(observacoes: list[dict], perception_mode: str = "hybrid", **start) -> list[dict]:
    ev = eventos_sucesso(perception_mode, **start)
    ev[4] = _tool(48.2, "search_for_target", {"ok": True, "found": any(o["found"] for o in observacoes),
                                              "observations": observacoes})
    return ev


def test_sucesso_com_ground_truth():
    m = _build(eventos_sucesso())
    r = m["resultado"]
    assert m["valida"] is True
    assert r["sucesso"] is True and r["sucesso_agente"] is True
    assert r["termino"] == "complete_task" and r["passos"] == 3
    assert r["t_primeira_deteccao_s"] == pytest.approx(47.9)  # instante do FRAME, nao o fim da tool
    assert r["t_missao_s"] == pytest.approx(53.0) and m["config"]["tempo_base"] == "simulacao(/clock)"
    d = m["deteccao"]
    assert (d["confirmadas"], d["verdadeiras"], d["falsos_positivos"], d["nao_verificaveis"]) == (1, 1, 0, 0)
    assert d["evidencias"] == ["runs/search_evidence/s1/target_step_003.json"]
    assert d["erro_pos_m"] == [pytest.approx(1.41, abs=0.01)] and d["pessoas_reais"] == 2
    assert d["confirmacoes"][0]["classe"] == "verdadeira" and d["candidatos"] == []
    assert m["tools"]["contagem"] == {"takeoff": 1, "search_for_target": 1, "complete_task": 1}
    assert m["seguranca"]["agl_min_m"] == 2.9 and m["seguranca"]["setpoints_clampados"] == 1
    assert m["trajetoria"]["distancia_m"] == pytest.approx(3 + (16 + 9 + 4) ** 0.5, abs=0.01)
    assert m["config"]["vlm_model"] == "Inkling-2-Mini" and m["config"]["limites"]["max_radius_m"] == 15.0
    assert m["config"]["yolo_conf"] == 0.5
    assert m["tarefa"] == "take off, search for people"


def test_cada_confirmacao_carrega_missao_carimbo_do_frame_e_evidencia():
    """#86: pareamento confirmacao <-> evidencia pelas chaves da propria confirmacao (nao por indice nem status.log)."""
    observacoes = [
        obs(3, True, 4.0, 3.0, t=40.0, t_sim=39.5, evidence="runs/search_evidence/s1/target_step_003.json"),
        obs(4, True, 4.1, 3.0, t=44.0, t_sim=None, evidence="runs/search_evidence/s1/target_step_004.json"),
        obs(5, True, 4.2, 3.0, t=46.0, t_sim=45.5),                       # sem evidencia gravada
    ]
    ev = _com_deteccao(observacoes)
    ev[4]["mission_id"] = "mis_a"
    d = _build(ev)["deteccao"]
    cs = d["confirmacoes"]
    assert [(c["frame_t_wall"], c["frame_t_sim"], c["evidencia"], c["mission_id"]) for c in cs] == [
        (T0 + 40.0, 39.5, "runs/search_evidence/s1/target_step_003.json", "mis_a"),
        (T0 + 44.0, None, "runs/search_evidence/s1/target_step_004.json", "mis_a"),
        (T0 + 46.0, 45.5, None, "mis_a"),
    ]
    # `deteccao.evidencias` continua a lista compactada, na mesma ordem das confirmacoes que tem evidencia
    assert d["evidencias"] == [c["evidencia"] for c in cs if c["evidencia"]]


def test_confirmacao_sem_carimbo_do_frame_grava_nulo_e_nao_o_tempo_do_evento():
    o = obs(3, True, 4.0, 3.0)
    del o["frame_t_wall"], o["frame_t_sim"]
    c = _build(_com_deteccao([o]))["deteccao"]["confirmacoes"][0]
    assert c["frame_t_wall"] is None and c["frame_t_sim"] is None and c["evidencia"] is None and c["mission_id"] is None


def test_telemetria_vlm_conta_tentativas_por_tipo_e_distingue_ausente_de_zero():
    """C11: tentativas (nao so respostas), planejamento x visao, erros por desfecho; ausente != 0."""
    ev = eventos_sucesso()
    ev[-2].update(vlm_calls=3, vlm_latencies_ms=[100, 200, 300], vlm_calls_planning=2, vlm_calls_vision=1,
                  vlm_latencies_planning_ms=[100, 300], vlm_latencies_vision_ms=[200], vlm_errors={"http_400": 1})
    v = _build(ev)["vlm"]
    assert v["chamadas"] == 3 and v["chamadas_planejamento"] == 2 and v["chamadas_visao"] == 1
    assert v["latencias_ms"] == [100, 200, 300] and v["erros"] == {"http_400": 1} and v["telemetria_ausente"] is False
    sem = _build([e for e in ev if e["event"] != "mission_stats"])["vlm"]
    assert sem["chamadas"] is None and sem["telemetria_ausente"] is True and sem["latencias_ms"] == []
    zero = eventos_sucesso()
    zero[-2].update(vlm_calls=0, vlm_latencies_ms=[], vlm_calls_planning=0, vlm_calls_vision=0)
    assert _build(zero)["vlm"]["chamadas"] == 0 and _build(zero)["vlm"]["telemetria_ausente"] is False


def test_falso_positivo_quando_longe_de_pessoa_real():
    m = _build(_com_deteccao([obs(3, True, -20.0, 20.0)]))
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
    ab = base + [_tool(30, "safe_abort", {"ok": True, "aborted": True, "terminal_tool": "safe_abort"}),
                 {"event": "finished", "success": False, "aborted": True, "terminal_tool": "safe_abort", "_t": T0 + 31}]
    assert _build(ab)["resultado"]["termino"] == "land_seguranca"
    # safe_abort com RTL e LAND recusados (ok=false) nao e pouso de seguranca
    ab_recusado = base + [_tool(30, "safe_abort", {"ok": False, "aborted": True}),
                          {"event": "finished", "success": False, "aborted": True, "_t": T0 + 31}]
    assert _build(ab_recusado)["resultado"]["termino"] == "abort_recusado"
    to = base + [{"event": "vlm_step", "step": 25, "max_steps": 25, "_t": T0 + 40}, {"event": "finished", "success": False, "_t": T0 + 41}]
    m = _build(to)
    assert m["resultado"]["termino"] == "timeout_passos" and m["resultado"]["sucesso"] is False
    er = base + [{"event": "error", "success": False, "error": "VLM HTTP 500", "_t": T0 + 20}]
    m = _build(er)
    assert m["resultado"]["termino"] == "erro" and m["resultado"]["resumo_agente"] == "VLM HTTP 500"
    prazo = base + [{"event": "finished", "success": False, "timeout": "tempo", "_t": T0 + 41}]
    assert _build(prazo)["resultado"]["termino"] == "timeout_tempo"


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
    ev = _com_deteccao([obs(3, True, 4.0, 3.0, t=48.0, t_sim=104.0)])
    m = _build(ev, t0_sim=100.0, t1_sim=110.6, clock={"mensagens": 50, "regressoes": 0, "congelado_s": 0.1})
    assert m["resultado"]["t_missao_s"] == pytest.approx(10.6)
    assert m["resultado"]["t_missao_sim_s"] == pytest.approx(10.6) and m["resultado"]["t_missao_parede_s"] == pytest.approx(53.0)
    assert m["resultado"]["t_primeira_deteccao_s"] == pytest.approx(4.0)  # TTD na MESMA base (sim)
    assert m["resultado"]["t_primeira_deteccao_parede_s"] == pytest.approx(48.0)
    assert m["config"]["sim_rate"] == pytest.approx(0.2)
    assert m["config"]["tempo_base"] == "simulacao(/clock)" and m["valida"] is True


def test_proximo_run_nunca_sobrescreve(tmp_path):
    assert rm.proximo_run(tmp_path, 7) == "run_001_7"
    (tmp_path / "run_001_7").mkdir()
    (tmp_path / "run_004_2").mkdir()
    assert rm.proximo_run(tmp_path, 7) == "run_005_7"


def _agregar(campanha: Path, *args: str):
    script = ROOT.parent / ".zcode" / "skills" / "analise-resultados" / "scripts" / "agregar_runs.py"
    if not script.is_file():
        pytest.skip("repositorio pai (npl-drone-mestrado) nao disponivel")
    return subprocess.run([sys.executable, "-X", "utf8", str(script), str(campanha), *args], capture_output=True, text=True, encoding="utf-8")


def test_campos_aditivos_da_66_no_manifest_e_validados_pelo_agregador(tmp_path):
    """#66: `config.ground_truth.problema` e `config.yolo_conf_min` saem do builder e o agregador os valida."""
    ok = _build(eventos_sucesso())
    assert ok["config"]["ground_truth"]["problema"] == "" and ok["config"]["yolo_conf_min"] == rm.CONF_MIN_C01
    ruim = _build(eventos_sucesso(), gt_problema="sessao desatualizada")
    assert ruim["valida"] is False and ruim["config"]["ground_truth"]["problema"] == "sessao desatualizada"
    assert "ground_truth: sessao desatualizada" in ruim["motivo_invalida"]
    piloto = _build(eventos_sucesso(), yolo_conf_min=None)
    assert piloto["config"]["yolo_conf_min"] is None
    # o `config.ground_truth` do recorder (proveniencia) continua ao lado do problema
    com_prov = rm.build_manifest(
        campanha="c", run="run_001_7", seed=7, condicao="hibrido", eventos=eventos_sucesso(), pose_rows=POSES,
        range_rows=RANGES, ground_truth=GT, config={"ground_truth": {"session_id": "s1", "seed": 7}},
        commit_tracking="abc", t0_wall=T0, t1_wall=T0 + 53, t0_sim=0.0, t1_sim=53.0, clock=CLOCK_SIM_OK)
    assert com_prov["config"]["ground_truth"] == {"session_id": "s1", "seed": 7, "problema": ""}
    camp = tmp_path / "c00_piloto"
    for nome, m in (("run_001_7", ok), ("run_002_7", ruim), ("run_003_7", piloto)):
        (camp / nome).mkdir(parents=True)
        (camp / nome / "manifest.json").write_text(json.dumps(m, ensure_ascii=False), encoding="utf-8")
    out = _agregar(camp, "--validar")
    assert out.returncode == 0, out.stdout + out.stderr
    adulterado = json.loads(json.dumps(ruim))
    adulterado["valida"], adulterado["motivo_invalida"] = True, ""                      # problema sem a run invalida
    (camp / "run_002_7" / "manifest.json").write_text(json.dumps(adulterado, ensure_ascii=False), encoding="utf-8")
    out = _agregar(camp, "--validar")
    assert out.returncode != 0 and "ground_truth.problema" in out.stdout + out.stderr


def test_manifest_valida_no_agregar_runs(tmp_path):
    """Criterio de pronto da issue #4: agregar_runs.py --validar le a execucao sem erro."""
    camp = tmp_path / "c00_piloto"
    run = camp / "run_001_7"
    run.mkdir(parents=True)
    (run / "manifest.json").write_text(json.dumps(_build(eventos_sucesso()), ensure_ascii=False, indent=2), encoding="utf-8")
    out = _agregar(camp, "--validar")
    assert out.returncode == 0, out.stdout + out.stderr


def test_chaves_de_pareamento_do_manifest_passam_e_tipo_errado_reprova_no_agregador(tmp_path):
    """#86: `mission_id`/`frame_t_*`/`evidencia` por confirmacao sao aditivos; o validador confere o tipo."""
    ev = _com_deteccao([obs(3, True, 4.0, 3.0, evidence="runs/search_evidence/s1/target_step_003.json")])
    ev[4]["mission_id"] = "mis_a"
    m = _build(ev)
    camp = tmp_path / "c00_piloto"
    (camp / "run_001_7").mkdir(parents=True)
    mf = camp / "run_001_7" / "manifest.json"
    mf.write_text(json.dumps(m, ensure_ascii=False), encoding="utf-8")
    out = _agregar(camp, "--validar")
    assert out.returncode == 0, out.stdout + out.stderr
    m["deteccao"]["confirmacoes"][0]["frame_t_wall"] = "ontem"
    mf.write_text(json.dumps(m, ensure_ascii=False), encoding="utf-8")
    out = _agregar(camp, "--validar")
    assert out.returncode != 0 and "frame_t_wall" in out.stdout + out.stderr


def test_agregador_exclui_runs_marcadas_invalidas(tmp_path):
    camp = tmp_path / "c00_piloto"
    for nome, gt in (("run_001_7", GT), ("run_002_7", None)):
        (camp / nome).mkdir(parents=True)
        (camp / nome / "manifest.json").write_text(
            json.dumps(_build(eventos_sucesso(), gt=gt), ensure_ascii=False), encoding="utf-8")
    out = _agregar(camp)
    txt = out.stdout + out.stderr
    assert "marcadas invalidas" in txt and "run_002_7" in txt
    assert "[hibrido] n=1 " in txt  # so a run valida entra na agregacao


# ---------------------------------------------------------------- C2/C5/C7/C10
def _tools_em(ev: list[dict], i: int, tool: str, result) -> list[dict]:
    ev = list(ev)
    ev[i] = _tool(ev[i]["_t"] - T0, tool, result)
    return ev


CASOS = {
    # nome: (eventos, kwargs, valida, sucesso, termino, classe_da_1a_confirmacao)
    "complete_task_invalido": (
        lambda: [*eventos_sucesso()[:6],
                 _tool(52, "complete_task", {"ok": False, "error": "complete_task exige summary"}),
                 {"event": "mission_stats", "vlm_calls": 1, "vlm_latencies_ms": [1], "_t": T0 + 52.5},
                 {"event": "finished", "success": False, "_t": T0 + 53}],
        {}, True, False, "timeout_tempo", "verdadeira"),
    "complete_task_nao_json": (
        lambda: [*eventos_sucesso()[:6], _tool(52, "complete_task", "isto nao e json"),
                 {"event": "mission_stats", "vlm_calls": 1, "vlm_latencies_ms": [1], "_t": T0 + 52.5},
                 {"event": "finished", "success": False, "_t": T0 + 53}],
        {}, True, False, "timeout_tempo", "verdadeira"),
    "positivo_sem_pose_medida": (
        lambda: _com_deteccao([obs(1, True, 0, 0, pose_medida=False)]),
        {}, True, False, "complete_task", "sem_pose_medida"),
    "scan_positivo_12m_e_ultima_negativa_a_18m": (
        lambda: _com_deteccao([obs(1, True, 17.0, 4.0, evidence="ev/positivo.json"), obs(2, False, 23.0, 4.0, vlm_confirmed=False)]),
        {}, True, True, "complete_task", "verdadeira"),
    "scan_positivo_a_18m_e_ultima_negativa_a_12m": (
        lambda: _com_deteccao([obs(1, True, 23.0, 4.0), obs(2, False, 17.0, 4.0, vlm_confirmed=False)]),
        {}, True, False, "complete_task", "falso_positivo"),
    "distancia_15_000": (lambda: _com_deteccao([obs(1, True, 20.0, 4.0)]), {}, True, True, "complete_task", "verdadeira"),
    "distancia_15_004": (lambda: _com_deteccao([obs(1, True, 20.004, 4.0)]), {}, True, False, "complete_task", "falso_positivo"),
    "found_string_false": (
        lambda: _com_deteccao([{**obs(1, True, 4.0, 3.0), "found": "false"}]),
        {}, True, False, "complete_task", None),
    "hibrido_candidato_yolo_sem_confirmacao": (
        lambda: _com_deteccao([obs(1, True, 4.0, 3.0, backend="hybrid_sem_confirmacao", vlm_confirmed=False)]),
        {}, True, False, "complete_task", None),
    "yolo_only_conf_042": (
        lambda: _com_deteccao([obs(1, True, 4.0, 3.0, backend="yolo_only", vlm_confirmed=False, conf_yolo=0.42)], "yolo_only"),
        {}, True, False, "complete_task", None),
    "yolo_only_conf_062": (
        lambda: _com_deteccao([obs(1, True, 4.0, 3.0, backend="yolo_only", vlm_confirmed=False, conf_yolo=0.62)], "yolo_only"),
        {}, True, True, "complete_task", "verdadeira"),
    "yolo_conf_efetivo_abaixo_do_protocolo": (
        lambda: eventos_sucesso(yolo_conf=0.35), {}, False, False, "complete_task", "verdadeira"),
    "yolo_conf_nao_registrado": (
        lambda: [{k: v for k, v in e.items() if k != "yolo_conf"} for e in eventos_sucesso()], {}, False, False, "complete_task", "verdadeira"),
    "clock_congelado": (
        lambda: eventos_sucesso(), {"t0_sim": 100.0, "t1_sim": 101.0, "clock": {"mensagens": 9, "regressoes": 0, "congelado_s": 40.0}},
        False, False, "complete_task", "verdadeira"),
    "clock_regressivo": (
        lambda: eventos_sucesso(), {"t0_sim": 100.0, "t1_sim": 130.0, "clock": {"mensagens": 9, "regressoes": 1, "congelado_s": 0.0}},
        False, False, "complete_task", "verdadeira"),
    "fora_do_orcamento_sim": (
        lambda: eventos_sucesso(), {"t0_sim": 100.0, "t1_sim": 760.0, "clock": {"mensagens": 90, "regressoes": 0, "congelado_s": 0.1}},
        True, False, "complete_task", "verdadeira"),
}


@pytest.mark.parametrize("nome", list(CASOS))
def test_manifest_exige_confirmacao_verificavel_e_complete_task_executado(nome):
    fabrica, kw, valida, sucesso, termino, classe = CASOS[nome]
    m = _build(fabrica(), **kw)
    assert m["valida"] is valida, m["motivo_invalida"]
    assert m["resultado"]["sucesso"] is sucesso, (m["resultado"]["criterio"], m["deteccao"])
    assert m["resultado"]["termino"] == termino
    if classe:
        assert m["deteccao"]["confirmacoes"][0]["classe"] == classe
    else:
        assert m["deteccao"]["confirmadas"] == 0
    if not valida:
        assert m["motivo_invalida"] and m["resultado"]["criterio"].endswith("|run_invalida")


def test_scan_usa_a_evidencia_e_a_pose_do_positivo_nao_da_ultima_observacao():
    m = _build(_com_deteccao([obs(1, True, 17.0, 4.0, evidence="ev/positivo.json"), obs(2, False, 23.0, 4.0, vlm_confirmed=False)]))
    assert m["deteccao"]["evidencias"] == ["ev/positivo.json"]
    assert m["deteccao"]["erro_pos_m"] == [12.0]
    assert m["deteccao"]["falsos_positivos"] == 0


def test_resultado_sem_ok_nao_vira_confirmacao():
    ev = eventos_sucesso()
    ev[4] = _tool(48.2, "search_for_target", {"ok": False, "found": True, "observations": [obs(1, True, 4.0, 3.0)]})
    m = _build(ev)
    assert m["deteccao"]["confirmadas"] == 0 and m["resultado"]["sucesso"] is False


def test_clock_congelado_deixa_o_tempo_indeterminado_na_base_simulada():
    m = _build(eventos_sucesso(), t0_sim=100.0, t1_sim=101.0, clock={"mensagens": 9, "regressoes": 0, "congelado_s": 40.0})
    assert m["config"]["tempo_base"] == "indeterminado" and m["config"]["clock"]["problema"] == "congelado"
    r = m["resultado"]
    assert r["t_missao_s"] is None and r["t_primeira_deteccao_s"] is None and r["t_missao_sim_s"] is None
    assert r["t_missao_parede_s"] == pytest.approx(53.0)  # a parede continua medida, em campo proprio
    assert m["config"]["sim_rate"] is None and "clock_sim: congelado" in m["motivo_invalida"]


def test_range_nao_finito_e_agl_so_com_valores_elegiveis():
    rr = [{"t_s": 0, "range": float("nan")}, {"t_s": 1, "range": float("inf")}, {"t_s": 2, "range": float("-inf")},
          {"t_s": 3, "range": 0.1}, {"t_s": 4, "range": 4.2}, {"t_s": 5, "range": 3.1}]
    assert _build(eventos_sucesso(), ranges=rr)["seguranca"]["agl_min_m"] == 3.1
    assert _build(eventos_sucesso(), ranges=rr[:4])["seguranca"]["agl_min_m"] is None


def test_cenario_com_pedestres_confirmacao_longe_das_estaticas_e_nao_verificavel():
    """Regra provisoria da issue #36: no cenario B ninguem vira FP por estar longe das vitimas estaticas."""
    gt_b = {**GT, "people_animated_count": 10}
    longe = _build(_com_deteccao([obs(1, True, 30.0, 30.0)]), gt=gt_b)
    d = longe["deteccao"]
    assert (d["verdadeiras"], d["falsos_positivos"], d["nao_verificaveis"]) == (0, 0, 1)
    assert d["confirmacoes"][0]["classe"] == "nao_verificavel" and d["pessoas_animadas"] == 10
    assert longe["resultado"]["sucesso"] is False and "cenario_com_pedestres" in longe["resultado"]["criterio"]
    # vitima estatica a <= 15 m continua sendo TP e da sucesso
    perto = _build(_com_deteccao([obs(1, True, 4.0, 3.0)]), gt=gt_b)
    assert perto["deteccao"]["verdadeiras"] == 1 and perto["resultado"]["sucesso"] is True
    # cenario A (sem pedestres): a mesma confirmacao longe E falso positivo
    assert _build(_com_deteccao([obs(1, True, 30.0, 30.0)]))["deteccao"]["falsos_positivos"] == 1


def test_isolamento_yolo_only_e_baseline_invalida_run_com_chamada_de_visao():
    """C6: em yolo_only so o planejador textual pode usar o VLM; chamada de VISAO invalida a run."""
    ev = _com_deteccao([obs(1, True, 4.0, 3.0, backend="yolo", vlm_confirmed=False, conf_yolo=0.8)], "yolo_only")
    limpo = _build(ev)
    assert limpo["valida"] is True and limpo["resultado"]["sucesso"] is True
    ev_vis = list(ev)
    ev_vis[-2] = {**ev[-2], "vlm_calls_vision": 2, "vlm_calls_planning": 3}
    sujo = _build(ev_vis)
    assert sujo["valida"] is False and "isolamento: yolo_only com 2 chamada(s) VLM de visao" in sujo["motivo_invalida"]
    assert sujo["resultado"]["sucesso"] is False
    # zero chamadas de visao + planejamento > 0 e o esperado de yolo_only
    ev_ok = list(ev)
    ev_ok[-2] = {**ev[-2], "vlm_calls": 3, "vlm_calls_vision": 0, "vlm_calls_planning": 3}
    assert _build(ev_ok)["valida"] is True
    # baseline: nenhuma chamada ao VLM, de nenhum tipo
    base = _com_deteccao([obs(1, True, 4.0, 3.0, backend="yolo", vlm_confirmed=False, conf_yolo=0.8)], "yolo_only", baseline="varredura_fixa")
    base[-2] = {**base[-2], "vlm_calls": 0, "vlm_calls_planning": 0, "vlm_calls_vision": 0, "vlm_latencies_ms": []}
    assert _build(base)["valida"] is True
    base[-2] = {**base[-2], "vlm_calls": 1, "vlm_calls_planning": 1}
    assert "baseline sem VLM" in _build(base)["motivo_invalida"]


def test_manifest_marca_backend_trocado_e_nao_vaza_chaves():
    """#38: a run que usou o fallback fica marcada (`vlm.backend_trocado`) para a analise excluir/separar."""
    ev = eventos_sucesso()
    ev[0]["vlm_pool"] = [{"nome": "primary", "api_base": "https://g/v1", "model": "gemini", "chaves": 2},
                         {"nome": "fallback_0", "api_base": "https://o/v1", "model": "gpt-4o-mini", "chaves": 1}]
    ev[-2].update(vlm_backend_trocado=True, vlm_backend_usado="fallback_0", vlm_modelos_usados=["gpt-4o-mini"],
                  vlm_trocas_chave=1, vlm_trocas_backend=1, vlm_chaves_usadas=[0],
                  vlm_erros_por_chave={"primary:0": {"http_429": 2}},
                  vlm_eventos_pool=[{"tipo": "backend_trocado", "de": "primary", "para": "fallback_0", "modelo": "gpt-4o-mini"}])
    m = _build(ev)
    v = m["vlm"]
    assert v["backend_trocado"] is True and v["backend_usado"] == "fallback_0" and v["modelos_usados"] == ["gpt-4o-mini"]
    assert (v["trocas_chave"], v["trocas_backend"], v["chaves_usadas"]) == (1, 1, [0])
    assert v["erros_por_chave"] == {"primary:0": {"http_429": 2}} and v["eventos_pool"][0]["tipo"] == "backend_trocado"
    assert m["config"]["vlm_pool"][1]["model"] == "gpt-4o-mini" and m["valida"] is True  # sinalizada, nao invalidada
    limpo = _build(eventos_sucesso())["vlm"]
    assert limpo["backend_trocado"] is False and limpo["trocas_chave"] == 0
    sem_stats = _build([e for e in eventos_sucesso() if e["event"] != "mission_stats"])["vlm"]
    assert sem_stats["backend_trocado"] is None and sem_stats["trocas_chave"] is None  # ausente != falso


def test_manifest_registra_o_modelo_efetivo_do_corpo_e_o_hash_do_corpo_por_backend_122():
    """#122: `config.vlm_pool` (do `started`) carrega `model_corpo`, `extra_body_chaves` e `corpo_sha256`, e `vlm.modelos_usados` e o modelo
    enviado no corpo: a conformidade com o protocolo se verifica pelo artefato, nao pela configuracao.
    ATENCAO: este teste cobre so o GRAVADOR (o digest e injetado no `started` ja publicado). O trecho que o destruia, o redator de segredos do
    agente, e coberto de ponta a ponta em `test_agent_node.py` (`started` -> redator real -> manifest, 64 hex nos dois pools)."""
    ev = eventos_sucesso()
    pool = [{"nome": "primary", "api_base": "https://g/v1", "model": "gemini-2.5-flash", "chaves": 1,
             "model_corpo": "gemini-2.5-flash", "extra_body_chaves": [], "corpo_sha256": "a" * 64},
            {"nome": "fallback_0", "api_base": "https://z/v1", "model": "glm-4.6v", "chaves": 1,
             "model_corpo": "glm-4.6v", "extra_body_chaves": [], "corpo_sha256": "b" * 64}]
    ev[0]["vlm_pool"] = pool
    ev[-2].update(vlm_modelos_usados=["gemini-2.5-flash"])
    m = _build(ev)
    assert m["config"]["vlm_pool"] == pool
    assert m["vlm"]["modelos_usados"] == ["gemini-2.5-flash"] and m["vlm"]["backend_trocado"] is False
    # uma run antiga (sem os campos novos) continua a ser lida: os campos sao aditivos
    ev_antigo = eventos_sucesso()
    ev_antigo[0]["vlm_pool"] = [{"nome": "primary", "api_base": "https://g/v1", "model": "m", "chaves": 1}]
    assert "model_corpo" not in _build(ev_antigo)["config"]["vlm_pool"][0]


# ------------------------------------------------------------------- #47 achado 3: alvos e fallback em B
def test_b_degradado_com_confirmacao_perto_do_substituto_nao_da_sucesso():
    """Caso do revisor: GT aceito pelo leitor, confirmacao perto do substituto e longe da vitima = sucesso falso."""
    gt_b = {"seed": 7, "terrain": "cenario_deslizamento", "victims": [{"x": 40.0, "y": -30.0, "z": 1.0}],
            "people_static": [{"x": 4.0, "y": 3.0, "z": 0.0, "classe": "pedestre_substituto"}],
            "people_animated_count": 0,
            "spawn": {"incompleto": False, "degradado": True, "degradado_motivo": "IRA indisponivel", "diagnostico": []}}
    m = _build(_com_deteccao([obs(1, True, 4.0, 3.0)]), gt=gt_b)
    assert m["valida"] is False and "spawn degradado no cenario B" in m["motivo_invalida"]
    assert m["resultado"]["sucesso"] is False


def test_b_so_vitimas_pontuam_mesmo_sem_degradacao():
    """Pessoa estatica no GT de B (animated=false, p. ex.) nao e alvo: confirmar perto dela nao e TP."""
    gt_b = {"seed": 7, "terrain": "cenario_deslizamento", "victims": [{"x": 40.0, "y": -30.0, "z": 1.0}],
            "people_static": [{"x": 4.0, "y": 3.0, "z": 0.0, "classe": "pessoa_estatica"}], "people_animated_count": 0,
            "spawn": {"incompleto": False, "degradado": False, "diagnostico": []}}
    m = _build(_com_deteccao([obs(1, True, 4.0, 3.0)]), gt=gt_b)
    assert m["deteccao"]["verdadeiras"] == 0 and m["deteccao"]["falsos_positivos"] == 1
    assert m["deteccao"]["pessoas_reais"] == 1 and m["resultado"]["sucesso"] is False
    # cenario A (sem terreno): as pessoas estaticas SAO os alvos
    gt_a = {**gt_b, "terrain": ""}
    a = _build(_com_deteccao([obs(1, True, 4.0, 3.0)]), gt=gt_a)
    assert a["deteccao"]["verdadeiras"] == 1 and a["deteccao"]["pessoas_reais"] == 2


def test_gt_com_spawn_incompleto_invalida_a_run_mesmo_sem_gt_problema():
    gt_i = {**GT, "spawn": {"incompleto": True, "diagnostico": ["pedestres_ira: 0 compostos de 10 pedidos"]}}
    m = _build(eventos_sucesso(), gt=gt_i)
    assert m["valida"] is False and "0 compostos de 10" in m["motivo_invalida"] and m["resultado"]["sucesso"] is False


def test_spawn_com_varios_diagnosticos_gera_um_motivo_por_diagnostico_nao_um_por_pedaco():
    """#75: o motivo do spawn nao contem o separador de motivos; os leitores que partem `motivo_invalida` contam certo."""
    diag = ["pedestres_ira: 0 compostos de 10 pedidos", "vitimas: 1 de 3", "props: faltou rochas"]
    gt_i = {**GT, "spawn": {"incompleto": True, "diagnostico": diag}}
    m = _build(eventos_sucesso(), gt=gt_i)
    motivos = m["motivo_invalida"].split(rm.SEPARADOR_MOTIVOS)
    assert len(motivos) == 1 and motivos[0].startswith(rm.PREFIXO_MOTIVO_GT + PREFIXO_PROBLEMA_SPAWN)
    assert all(d in motivos[0] for d in diag) and rm.gt_motivo_recalculavel(motivos[0][len(rm.PREFIXO_MOTIVO_GT):])


# ---------------------------------------------------------------- #50 C5: distancia sem arredondar antes do criterio
def test_distancia_de_15_0004_m_nao_conta_como_dentro_do_raio():
    """Caso do revisor: a pose serializada com 3 casas (15,0004 -> 15,000) e o round de saida contavam como <= 15."""
    gt = {**GT, "victims": [{"x": 0.0, "y": 0.0, "z": 0.0}]}
    for x, classe, ok in ((15.0004, "falso_positivo", False), (14.9996, "verdadeira", True), (15.0, "verdadeira", True)):
        m = _build(_com_deteccao([obs(1, True, x, 0.0)]), gt=gt)
        c = m["deteccao"]["confirmacoes"][0]
        assert c["classe"] == classe, (x, c)
        assert (m["deteccao"]["verdadeiras"] == 1) is ok
    m = _build(_com_deteccao([obs(1, True, 15.0004, 0.0)]), gt=gt)
    assert m["deteccao"]["confirmacoes"][0]["dist_m"] == 15.0 and m["deteccao"]["falsos_positivos"] == 1  # so a saida arredonda


# ---------------------------------------------------------------- #50 C7: limiar efetivo nao finito
@pytest.mark.parametrize("conf", [float("nan"), float("inf"), float("-inf")])
def test_limiar_yolo_nao_finito_invalida_a_run(conf):
    m = _build(_com_deteccao([obs(1, True, 4.0, 3.0)], yolo_conf=conf))
    assert m["valida"] is False and "limiar efetivo nao finito" in m["motivo_invalida"] and m["resultado"]["sucesso"] is False


def test_piso_do_protocolo_nao_finito_invalida_a_run():
    m = _build(_com_deteccao([obs(1, True, 4.0, 3.0)]), yolo_conf_min=float("nan"))
    assert m["valida"] is False and "piso do protocolo nao finito" in m["motivo_invalida"]


# ---------------------------------------------------------------- #50 C10: orcamento em tempo simulado, sem arredondar
@pytest.mark.parametrize("t1_sim,criterio,sucesso", [
    (600.0, "ok", True), (600.004, "fora_do_orcamento", False), (599.996, "ok", True), (760.0, "fora_do_orcamento", False),
])
def test_orcamento_compara_a_duracao_sem_arredondar(t1_sim, criterio, sucesso):
    """Caso do revisor: 600,004 s simulados virava t_missao_s=600,0 e era pontuado dentro do orcamento."""
    m = _build(eventos_sucesso(), t0_sim=0.0, t1_sim=t1_sim, clock=CLOCK_SIM_OK)
    r = m["resultado"]
    assert r["criterio_tempo"] == criterio and r["sucesso"] is sucesso
    if criterio == "fora_do_orcamento":
        assert "fora_do_orcamento" in r["criterio"] and r["sucesso_sem_tempo"] is True
    assert (r["t_missao_s"] == 600.0) or t1_sim != 600.004                           # a SAIDA arredonda, o criterio nao


def test_sem_clock_o_orcamento_de_600s_nao_e_pontuado_como_simulado():
    """Sem /clock: `relogio=parede` e criterio de tempo `nao_verificavel` (sucesso nao pode ser afirmado)."""
    m = _build(eventos_sucesso(), sem_clock=True)
    r = m["resultado"]
    assert m["config"]["relogio"] == "parede" and m["valida"] is True              # o fallback segue legitimo
    assert r["criterio_tempo"] == "nao_verificavel" and r["sucesso"] is False
    assert r["sucesso_sem_tempo"] is True and "tempo_nao_verificavel" in r["criterio"]
    assert r["t_missao_s"] == pytest.approx(53.0)                                    # a duracao de parede continua medida


def test_clock_com_pausa_no_meio_deixa_a_base_indeterminada():
    m = _build(eventos_sucesso(), t0_sim=0.0, t1_sim=53.0,
               clock={"mensagens": 90, "regressoes": 0, "congelado_s": 0.1, "pausa_max_s": 40.0})
    assert m["config"]["tempo_base"] == "indeterminado" and m["config"]["clock"]["problema"] == "pausa_no_meio"
    assert m["resultado"]["criterio_tempo"] == "nao_verificavel" and m["valida"] is False


# ---------------------------------------------------------------- #55 C10: limite do /clock inclusivo e bruto
@pytest.mark.parametrize("campo", ["pausa_max_s", "congelado_s"])
@pytest.mark.parametrize("valor,valida", [(9.996, True), (10.0, False), (10.004, False)])
def test_pausa_e_congelamento_do_clock_no_limite_do_protocolo(campo, valor, valida):
    clock = {"mensagens": 90, "regressoes": 0, "congelado_s": 0.1, "pausa_max_s": 0.2, campo: valor}
    m = _build(eventos_sucesso(), t0_sim=0.0, t1_sim=53.0, clock=clock)
    assert m["valida"] is valida
    assert m["config"]["clock"]["problema"] == ("" if valida else ("pausa_no_meio" if campo == "pausa_max_s" else "congelado"))
    assert m["config"]["tempo_base"] == ("simulacao(/clock)" if valida else "indeterminado")


# ---------------------------------------------------------------- #56 C5: frame_t_sim nulo explicito nao herda o tick do evento
def _com_deteccao_ts(o: dict, ts: float) -> list[dict]:
    ev = _com_deteccao([o])
    ev[4]["_ts"] = ts  # tempo simulado na recepcao do evento da tool (apos a retomada do /clock)
    return ev


def test_frame_t_sim_nulo_explicito_deixa_ttd_sim_nulo_com_motivo_apos_pausa_curta():
    """Pausa de 6 s (< 10 s do protocolo): run valida; o frame veio sem carimbo simulado e o evento chegou a 19,8 s."""
    clock = {**CLOCK_SIM_OK, "pausa_max_s": 6.0}
    m = _build(_com_deteccao_ts(obs(3, True, 4.0, 3.0, t_sim=None), 19.8), clock=clock, t0_sim=0.0, t1_sim=53.0)
    r = m["resultado"]
    assert m["valida"] is True and m["config"]["tempo_base"] == "simulacao(/clock)"
    assert r["t_primeira_deteccao_sim_s"] is None and r["t_primeira_deteccao_s"] is None
    assert r["t_primeira_deteccao_sim_motivo_nulo"] == "frame_sem_t_sim"
    assert r["t_primeira_deteccao_parede_s"] == pytest.approx(47.9)     # o relogio de parede segue medido


def test_registro_legado_sem_frame_t_sim_ainda_usa_o_tick_do_evento():
    o = obs(3, True, 4.0, 3.0)
    del o["frame_t_sim"]  # campo ausente (registro legado) != nulo explicito
    m = _build(_com_deteccao_ts(o, 19.8))
    r = m["resultado"]
    assert r["t_primeira_deteccao_sim_s"] == pytest.approx(19.8) and r["t_primeira_deteccao_sim_motivo_nulo"] is None


def test_frame_t_sim_presente_preserva_o_carimbo_do_frame():
    m = _build(_com_deteccao_ts(obs(3, True, 4.0, 3.0, t_sim=19.0), 19.8))
    assert m["resultado"]["t_primeira_deteccao_sim_s"] == pytest.approx(19.0)
    assert m["resultado"]["t_primeira_deteccao_sim_motivo_nulo"] is None

# ---------------------------------------------------------------- VLM indisponivel = infraestrutura (issue #62)

def _stats_com(tentativas: list[str]) -> dict:
    return {"event": "mission_stats", "vlm_calls": len(tentativas), "vlm_latencies_ms": [1.0] * len(tentativas),
            "vlm_calls_planning": len(tentativas), "vlm_calls_vision": 0, "vlm_latencies_planning_ms": [1.0] * len(tentativas),
            "vlm_latencies_vision_ms": [], "setpoints_clamped": 0, "_t": T0 + 20,
            "vlm_errors": {o: tentativas.count(o) for o in set(tentativas) if o != "ok"},
            "vlm_attempts": [{"kind": "planejamento", "outcome": o, "ms": 1.0, "backend": "primary", "key": 0, "model": "m"}
                             for o in tentativas]}


def _erro(tentativas: list[str], **terminal) -> list[dict]:
    base = eventos_sucesso()[:3]
    return base + [_stats_com(tentativas),
                   {"event": "error", "success": False, "error": "VLM HTTP 503: UNAVAILABLE", "_t": T0 + 21, **terminal}]


def test_erro_infra_vlm_marcado_pelo_agente_invalida_a_run_com_o_motivo():
    m = _build(_erro(["ok", "http_503", "http_503"], erro_tipo=rm.ERRO_TIPO_INFRA_VLM, vlm_tipo="http_503"))
    assert m["valida"] is False and m["motivo_invalida"] == f"{rm.MOTIVO_INFRA_VLM} (http_503)"
    assert m["motivo_invalida"].startswith("infra: vlm indisponivel")
    assert m["resultado"]["termino"] == "erro" and m["resultado"]["sucesso"] is False
    assert m["vlm"]["erros"] == {"http_503": 2}


def test_erro_infra_vlm_sem_vlm_tipo_usa_o_ultimo_desfecho_das_tentativas():
    m = _build(_erro(["ok", "timeout"], erro_tipo=rm.ERRO_TIPO_INFRA_VLM))
    assert m["motivo_invalida"] == f"{rm.MOTIVO_INFRA_VLM} (timeout)"


def test_erro_legado_sem_erro_tipo_cuja_ultima_tentativa_foi_5xx_tambem_invalida():
    """Runs gravadas antes do #62 (c01 run_011_3): `error` sem `erro_tipo`, ultima tentativa http_503."""
    m = _build(_erro(["ok", "ok", "http_503"]))
    assert m["valida"] is False and m["motivo_invalida"] == f"{rm.MOTIVO_INFRA_VLM} (http_503)"


@pytest.mark.parametrize("tentativas", [["ok", "http_400"], ["http_503", "ok"], ["ok", "resposta_nao_json"], ["http_429", "ok"],
                                        ["ok", "http_401"], ["ok", "resposta_invalida"]])
def test_erro_que_nao_e_indisponibilidade_do_vlm_continua_valido(tentativas):
    m = _build(_erro(tentativas))
    assert m["valida"] is True and m["motivo_invalida"] == ""


# ---- #123: cota esgotada (429 em todo o pool) e VLM indisponivel, tambem em run LEGADA sem `erro_tipo`

TEXTO_POOL_429 = ("VLM HTTP 429: corpo JSON (283 caracteres; campos: error; corpo omitido) "
                  "(pool esgotado apos 2 tentativa(s); quarentena: ['fallback_0:0', 'primary:0'])")


def test_erro_legado_com_ultima_tentativa_429_invalida_por_infra_mesmo_sem_erro_tipo():
    """Run c02 (run_016_4..): `termino=erro`, `vlm.erros={'http_429': 2}`, `erro_tipo=None` ficou `valida=True`."""
    m = _build(_erro(["ok", "ok", "http_429", "http_429"]))
    assert m["valida"] is False and m["motivo_invalida"] == f"{rm.MOTIVO_INFRA_VLM} (http_429)"
    assert m["resultado"]["termino"] == "erro" and m["resultado"]["sucesso"] is False and m["vlm"]["erros"] == {"http_429": 2}


def test_erro_novo_marcado_como_infra_vlm_http_429_invalida_igual():
    m = _build(_erro(["ok", "http_429", "http_429"], erro_tipo=rm.ERRO_TIPO_INFRA_VLM, vlm_tipo="http_429"))
    assert m["valida"] is False and m["motivo_invalida"] == f"{rm.MOTIVO_INFRA_VLM} (http_429)"


def test_erro_legado_so_com_o_texto_de_pool_esgotado_sem_tentativas_tambem_invalida():
    ev = _erro([])
    ev[-1]["error"] = TEXTO_POOL_429
    m = _build(ev)
    assert m["valida"] is False and m["motivo_invalida"] == f"{rm.MOTIVO_INFRA_VLM} (http_429)"


def test_erro_legado_com_tudo_em_quarentena_sem_tentativas_invalida_com_tipo_quarentena():
    ev = _erro([])
    ev[-1]["error"] = "VLM: todas as chaves dos 2 backend(s) estao em quarentena (2 chave(s); a primeira libera em 120s)"
    m = _build(ev)
    assert m["valida"] is False and m["motivo_invalida"] == f"{rm.MOTIVO_INFRA_VLM} ({rm.TIPO_INFRA_QUARENTENA})"


def test_pool_esgotado_por_401_nao_e_cota():
    ev = _erro(["ok"])
    ev[-1]["error"] = "VLM HTTP 401: corpo JSON (10 caracteres; corpo omitido) (pool esgotado apos 2 tentativa(s); quarentena: ['primary:0'])"
    assert _build(ev)["valida"] is True                         # 401 = configuracao, nao cota


def test_termino_nao_erro_com_429_absorvido_nao_invalida():
    ev = eventos_sucesso()
    ev.insert(-1, _stats_com(["http_429", "ok"]))   # a rotacao resolveu e a missao terminou bem
    assert "infra: vlm" not in _build(ev)["motivo_invalida"]


def test_infra_vlm_so_vale_para_termino_em_erro():
    ev = eventos_sucesso()
    ev.insert(-1, _stats_com(["ok", "http_503", "ok"]))  # 503 absorvido por retentativa e a missao terminou bem
    m = _build(ev)
    assert "infra: vlm" not in m["motivo_invalida"]


def test_manifest_infra_vlm_valida_no_agregar_runs(tmp_path):
    camp = tmp_path / "c00_piloto"
    (camp / "run_001_7").mkdir(parents=True)
    m = _build(_erro(["ok", "http_503"], erro_tipo=rm.ERRO_TIPO_INFRA_VLM, vlm_tipo="http_503"))
    (camp / "run_001_7" / "manifest.json").write_text(json.dumps(m, ensure_ascii=False), encoding="utf-8")
    out = _agregar(camp, "--validar")
    assert out.returncode == 0, out.stdout + out.stderr


def test_prefixo_do_agregador_espelha_o_motivo_de_infra_vlm_e_o_grupo_reexecutar_aparece(tmp_path):
    """#63 item 7: `agregar_runs.PREFIXO_INFRA_VLM` (leitor) == `rm.MOTIVO_INFRA_VLM` (escritor), via a CLI."""
    camp = tmp_path / "c00_piloto"
    (camp / "run_001_7").mkdir(parents=True)
    (camp / "run_002_7").mkdir(parents=True)
    ev = _erro(["ok", "http_503"], erro_tipo=rm.ERRO_TIPO_INFRA_VLM, vlm_tipo="http_503")
    m = _build(ev)
    assert m["valida"] is False and m["motivo_invalida"].startswith(rm.MOTIVO_INFRA_VLM)
    (camp / "run_001_7" / "manifest.json").write_text(json.dumps(m, ensure_ascii=False), encoding="utf-8")
    m2 = _build(ev, gt=None)  # GT ausente + infra: o grupo aparece mesmo com outra causa junto
    assert "ground_truth: ausente" in m2["motivo_invalida"] and rm.MOTIVO_INFRA_VLM in m2["motivo_invalida"]
    (camp / "run_002_7" / "manifest.json").write_text(json.dumps(m2, ensure_ascii=False), encoding="utf-8")
    out = _agregar(camp, "--validar")
    linha = next((l for l in out.stdout.splitlines() if "re-executar" in l), "")
    assert "run_001_7" in linha and "run_002_7" in linha, out.stdout + out.stderr


# ---------------------------------------------------------------- #61 (guardiao 4): motivo do TTD simulado nulo, fonte unica
@pytest.mark.parametrize("primeira,usa_sim,t_det,esperado", [
    (None, True, None, None),                                                    # sem deteccao
    ({"t_sim": 1.0}, False, None, None),                                         # base nao e a simulacao
    ({"t_sim": 1.0}, True, 0.5, None),                                           # ha TTD
    ({"t_sim": None}, True, None, rm.MOTIVO_FRAME_SEM_T_SIM),
    ({"t_wall": 1.0}, True, None, rm.MOTIVO_FRAME_SEM_T_SIM),                    # sem a chave t_sim
    ({"t_sim": 1.0}, True, None, rm.MOTIVO_T0_SIM_AUSENTE),
])
def test_motivo_ttd_sim_nulo(primeira, usa_sim, t_det, esperado):
    assert rm.motivo_ttd_sim_nulo(primeira, usa_sim, t_det) == esperado
    assert esperado is None or esperado in rm.MOTIVOS_TTD_SIM_NULO


@pytest.mark.parametrize("motivo", sorted(rm.MOTIVOS_TTD_SIM_NULO))
def test_manifest_com_cada_motivo_ttd_sim_nulo_valida_no_agregador(tmp_path, motivo):
    """Amarra o escritor ao leitor: o vocabulario do agregador (`--validar`) aceita cada valor do escritor."""
    clock = {**CLOCK_SIM_OK, "pausa_max_s": 6.0}
    m = _build(_com_deteccao_ts(obs(3, True, 4.0, 3.0, t_sim=None), 19.8), clock=clock, t0_sim=0.0, t1_sim=53.0)
    if motivo == rm.MOTIVO_FRAME_SEM_T_SIM:                                      # caminho real do escritor
        assert m["resultado"]["t_primeira_deteccao_sim_motivo_nulo"] == motivo
    else:                                                                        # `t0_sim_ausente` nao e alcancavel com /clock confiavel
        m["resultado"]["t_primeira_deteccao_sim_motivo_nulo"] = motivo
    assert m["resultado"]["t_primeira_deteccao_sim_s"] is None
    camp = tmp_path / "c00_piloto"
    (camp / "run_001_7").mkdir(parents=True)
    (camp / "run_001_7" / "manifest.json").write_text(json.dumps(m, ensure_ascii=False), encoding="utf-8")
    out = _agregar(camp, "--validar")
    assert out.returncode == 0, out.stdout + out.stderr
    assert "motivo_nulo" not in out.stdout + out.stderr


def test_agregador_rejeita_motivo_ttd_sim_nulo_fora_do_vocabulario_do_escritor(tmp_path):
    m = _build(_com_deteccao_ts(obs(3, True, 4.0, 3.0, t_sim=None), 19.8),
               clock={**CLOCK_SIM_OK, "pausa_max_s": 6.0}, t0_sim=0.0, t1_sim=53.0)
    m["resultado"]["t_primeira_deteccao_sim_motivo_nulo"] = "motivo_inventado"
    camp = tmp_path / "c00_piloto"
    (camp / "run_001_7").mkdir(parents=True)
    (camp / "run_001_7" / "manifest.json").write_text(json.dumps(m, ensure_ascii=False), encoding="utf-8")
    out = _agregar(camp, "--validar")
    assert "motivo_nulo" in out.stdout + out.stderr and "motivo_inventado" in out.stdout + out.stderr


# ---------------------------------------------------------------- #68: termino do aborto, clock reconstruido, vocabularios espelhados
def _aborto(**resultado):
    base = eventos_sucesso()[:3]
    return base + [_tool(30, "safe_abort", {"aborted": True, "terminal_tool": "safe_abort", **resultado}),
                   {"event": "finished", "success": False, "aborted": True, "terminal_tool": "safe_abort", "_t": T0 + 31}]


@pytest.mark.parametrize("resultado,esperado", [
    ({"ok": True, "rtl_aceito": True, "rtl_confirmado_px4": True}, rm.TERMINO_LAND_SEGURANCA),
    ({"ok": True, "rtl_aceito": False, "land_aceito": True, "land_confirmado_px4": True}, rm.TERMINO_LAND_SEGURANCA),
    # aceito pelo servico, nenhum modo observado no PX4
    ({"ok": False, "rtl_aceito": True, "rtl_confirmado_px4": False, "land_aceito": True, "land_confirmado_px4": False},
     rm.TERMINO_ABORT_NAO_CONFIRMADO),
    ({"ok": False, "rtl_aceito": False, "land_aceito": True, "land_confirmado_px4": False}, rm.TERMINO_ABORT_NAO_CONFIRMADO),
    ({"ok": False, "aceito_pelo_servico": True}, rm.TERMINO_ABORT_NAO_CONFIRMADO),
    # nenhum aceito: recusado ou excecao do servico
    ({"ok": False, "rtl_aceito": False, "land_aceito": False, "rtl_erro_servico": "caiu"}, rm.TERMINO_ABORT_RECUSADO),
    ({"ok": False, "rtl_aceito": False, "land_aceito": None}, rm.TERMINO_ABORT_RECUSADO),
    ({"ok": False}, rm.TERMINO_ABORT_RECUSADO),  # resultado sem os campos (log antigo)
])
def test_termino_do_aborto_distingue_confirmado_aceito_sem_confirmacao_e_recusado(resultado, esperado):
    m = _build(_aborto(**resultado))
    assert m["resultado"]["termino"] == esperado and esperado in rm.TERMINOS
    assert m["resultado"]["sucesso"] is False


def test_termino_com_aborto_declarado_sem_tool_result_legivel_e_recusado():
    ev = eventos_sucesso()[:3] + [{"event": "finished", "success": False, "aborted": True, "abort_recusado": True, "_t": T0 + 31}]
    assert _build(ev)["resultado"]["termino"] == rm.TERMINO_ABORT_RECUSADO


def _eventos_por_ramo_do_termino() -> dict[str, list[dict]]:
    """Um cenario por ramo de `_termino`, indexado pelo termino ESPERADO (cada ramo tem de aparecer)."""
    base = eventos_sucesso()[:3]
    sem_decolar = eventos_sucesso()[:2] + [_tool(5, "takeoff", {"ok": False, "error": "MAVROS nao conectado"}),
                                           {"event": "finished", "success": False, "_t": T0 + 6}]
    return {
        rm.TERMINO_COMPLETE_TASK: eventos_sucesso(),
        rm.TERMINO_LAND_SEGURANCA: _aborto(ok=True, rtl_aceito=True, rtl_confirmado_px4=True),
        rm.TERMINO_ABORT_NAO_CONFIRMADO: _aborto(ok=False, rtl_aceito=True, rtl_confirmado_px4=False),
        rm.TERMINO_ABORT_RECUSADO: _aborto(ok=False),
        rm.TERMINO_FALHA_DECOLAGEM: sem_decolar,
        rm.TERMINO_TIMEOUT_PASSOS: base + [{"event": "vlm_step", "step": 25, "max_steps": 25, "_t": T0 + 40},
                                           {"event": "finished", "success": False, "_t": T0 + 41}],
        rm.TERMINO_TIMEOUT_TEMPO: base + [{"event": "finished", "success": False, "timeout": "tempo", "_t": T0 + 41}],
        rm.TERMINO_SEM_TOOL_CALL: base + [{"event": "no_tool_call", "_t": T0 + 20},
                                          {"event": "finished", "success": False, "_t": T0 + 41}],
        rm.TERMINO_ERRO: base + [{"event": "error", "success": False, "error": "VLM HTTP 500", "_t": T0 + 20}],
    }


def test_o_vocabulario_do_termino_cobre_o_que_o_builder_emite():
    casos = _eventos_por_ramo_do_termino()
    emitido = {esperado: _build(ev)["resultado"]["termino"] for esperado, ev in casos.items()}
    assert emitido == {t: t for t in casos}  # cada cenario cai no ramo previsto
    assert set(emitido.values()) == rm.TERMINOS  # nenhum termino fora do vocabulario, nenhum do vocabulario sem ramo


def test_avaliar_clock_considera_t1_sim_como_evidencia_de_clock():
    # /clock iniciado depois de `started`: sem t0_sim, mas com t1_sim -> houve /clock, base nao confiavel
    assert rm.avaliar_clock({"mensagens": 0}, None, 5.0) == ("indeterminado", rm.PROBLEMA_CLOCK_SEM_AVANCO)
    assert rm.avaliar_clock({"mensagens": 0}, None, None) == ("parede", "")  # nunca houve /clock
    sem_tel = {"mensagens": 0, rm.CLOCK_RECONSTRUIDO_SEM_TELEMETRIA: True}
    assert rm.avaliar_clock(sem_tel, None, 5.0) == ("indeterminado", rm.PROBLEMA_CLOCK_SEM_TELEMETRIA)
    assert rm.avaliar_clock(sem_tel, 0.0, 5.0) == ("indeterminado", rm.PROBLEMA_CLOCK_SEM_TELEMETRIA)


def test_avaliar_clock_le_as_chaves_declaradas_em_clock_campos():
    """#75: o scorer le `config.clock` pelas MESMAS constantes que o recorder escreve (e o json do manifest guarda)."""
    assert rm.CLOCK_CAMPOS == ("mensagens", "regressoes", "congelado_s", "pausa_max_s")  # formato gravado nos manifests da c01
    msg = {rm.CLOCK_MENSAGENS: 5}
    assert rm.avaliar_clock({**msg, rm.CLOCK_REGRESSOES: 1}, 0.0, 9.0)[1] == rm.PROBLEMA_CLOCK_REGRESSIVO
    assert rm.avaliar_clock({**msg, rm.CLOCK_CONGELADO: 10.0}, 0.0, 9.0)[1] == rm.PROBLEMA_CLOCK_CONGELADO
    assert rm.avaliar_clock({**msg, rm.CLOCK_PAUSA_MAX: 10.0}, 0.0, 9.0)[1] == rm.PROBLEMA_CLOCK_PAUSA
    assert rm.avaliar_clock(rm.CLOCK_SEM_MENSAGENS, None, None) == ("parede", "")


def test_todo_problema_de_clock_emitido_esta_em_problemas_clock():
    casos = [({"mensagens": 5, "regressoes": 1}, 0.0, 9.0), ({"mensagens": 5}, 0.0, 0.0), ({"mensagens": 5, "congelado_s": 10.0}, 0.0, 9.0),
             ({"mensagens": 5, "pausa_max_s": 10.0}, 0.0, 9.0), ({"mensagens": 5, rm.CLOCK_RECONSTRUIDO_SEM_TELEMETRIA: True}, 0.0, 9.0),
             ({"mensagens": 5}, 0.0, 9.0), ({}, None, None)]
    assert {rm.avaliar_clock(*c)[1] for c in casos} == rm.PROBLEMAS_CLOCK


def test_o_campo_do_clock_reconstruido_chega_ao_manifest_e_o_motivo_usa_as_constantes():
    m = _build(eventos_sucesso(), t0_sim=0.0, t1_sim=53.0, clock={**CLOCK_SIM_OK, rm.CLOCK_RECONSTRUIDO_SEM_TELEMETRIA: True})
    assert m["config"]["clock"][rm.CLOCK_RECONSTRUIDO_SEM_TELEMETRIA] is True
    assert m["config"]["clock"]["problema"] == rm.PROBLEMA_CLOCK_SEM_TELEMETRIA and m["valida"] is False
    gt = _build(eventos_sucesso(), gt=None, gt_problema="")
    assert gt["motivo_invalida"].startswith(f"{rm.PREFIXO_MOTIVO_GT}ausente")
    dois = _build(eventos_sucesso(), gt=None, invalida_motivo="outro")
    assert dois["motivo_invalida"].split(rm.SEPARADOR_MOTIVOS)[:2] == ["outro", f"{rm.PREFIXO_MOTIVO_GT}ausente"]


def _agregador():
    import importlib.util

    script = ROOT.parent / ".zcode" / "skills" / "analise-resultados" / "scripts" / "agregar_runs.py"
    if not script.is_file():
        pytest.skip("repositorio pai (npl-drone-mestrado) nao disponivel")
    spec = importlib.util.spec_from_file_location("agregar_runs_espelho", script)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def test_agregador_espelha_os_vocabularios_do_escritor():
    ar = _agregador()
    assert ar.SEPARADOR_MOTIVOS == rm.SEPARADOR_MOTIVOS and ar.PREFIXO_MOTIVO_GT == rm.PREFIXO_MOTIVO_GT
    assert set(ar.PROBLEMAS_CLOCK) == set(rm.PROBLEMAS_CLOCK) and set(ar.TERMINOS) == set(rm.TERMINOS)
    assert ar.PREFIXO_INFRA_VLM == rm.MOTIVO_INFRA_VLM


def test_agregador_espelha_a_grade_da_baseline_e_o_campo_que_o_gravador_escreve():
    """#130, rodada 5 (menor 3): a grade da c02 (`GRADE_PROTOCOLO_C02`) e o caminho do campo (`CAMPO_BASELINE_GRADE`, `pontos_percorridos`) existem DOS DOIS LADOS: o
    gravador/baseline escreve, o agregador exige. Se uma emenda futura mudar a grade, ou o nome do campo, a constante do agregador tem de mudar junto; antes nada
    falhava se discordassem (o validador reprovaria toda run boa, ou aceitaria a grade errada)."""
    from v2_vlm_drone import baseline as bl

    ar = _agregador()
    assert ar.CAMPO_BASELINE_GRADE == rm.CAMPO_BASELINE_GRADE
    assert ar.REGRA_PARADA_GRADE_COMPLETA == bl.REGRA_PARADA_GRADE_COMPLETA and ar.REGRA_PARADA_PRIMEIRA_DETECCAO == bl.REGRA_PARADA_PRIMEIRA_DETECCAO
    # a grade que o baseline DESCREVE para o padrao do protocolo (alturas 3/6/9 m, passo de 45 graus, limites do voo) e a que o validador exige
    grade = bl.grade_varredura([3.0, 6.0, 9.0], 45.0, min_alt_m=0.5, max_alt_m=10.0)
    assert bl.descricao_grade(grade, 45.0) == ar.GRADE_PROTOCOLO_C02
    # o campo que o gravador escreve (`started.amostragem.baseline_grade` + `finished.grade_pontos_percorridos`) e o que o agregador le para a metrica
    am = rm._campo_amostragem({}, {"amostragem": {rm.CAMPO_BASELINE_GRADE: dict(ar.GRADE_PROTOCOLO_C02)}}, {"grade_pontos_percorridos": 7})
    manifest = {"config": am}
    caminho, unidade, so_sucesso = ar.METRICAS_GRADE["grade_pontos_percorridos"]
    assert caminho == ("config", "amostragem", rm.CAMPO_BASELINE_GRADE, "pontos_percorridos") and ar._get(manifest, caminho) == 7
    assert ar.validar_aditivos({"resultado": {}, "config": am})[0] == []                      # o que o gravador escreve passa no tipo/coerencia do agregador


def test_validar_aditivos_confere_tipo_e_vocabulario_do_clock_e_do_termino():
    ar = _agregador()
    ok = _build(eventos_sucesso(), t0_sim=0.0, t1_sim=53.0, clock={**CLOCK_SIM_OK, rm.CLOCK_RECONSTRUIDO_SEM_TELEMETRIA: True})
    assert ar.validar_aditivos(json.loads(json.dumps(ok)))[0] == []
    ruim = json.loads(json.dumps(ok))
    ruim["config"]["clock"][rm.CLOCK_RECONSTRUIDO_SEM_TELEMETRIA] = "sim"
    ruim["config"]["clock"]["problema"] = "inventado"
    ruim["resultado"]["termino"] = "abortou"
    prob = " ".join(ar.validar_aditivos(ruim)[0])
    assert "reconstruido_sem_telemetria" in prob and "clock.problema" in prob and "resultado.termino" in prob
