"""Ciclo de vida do gravador (issue #35, C9): correlacao por mission_id, terminais orfaos, run incompleto.

Puro (sem ROS): usa o `RunRecorderCore`, a mesma logica que o no `v2_run_recorder` chama.
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2_ws" / "src" / "v2_vlm_drone"))

from v2_vlm_drone.run_manifest import validar_sequencia  # noqa: E402
from v2_vlm_drone.run_recorder_core import RunRecorderCore  # noqa: E402

GT = {"schema": 2, "session_id": "s1", "completo": True, "seed": 7, "terrain": "", "spawn": {"incompleto": False},
      "victims": [{"x": 5.0, "y": 4.0, "z": 0.3}], "people_static": [], "people_animated_count": 0}


def novo(tmp_path, **kw):
    return RunRecorderCore(
        campanha_dir=tmp_path / "c", campanha="c", seed=7, condicao="hibrido", config={"terrain": ""}, commit="abc",
        carregar_gt=lambda: (GT, tmp_path / "gt.json", ""), **kw,
    )


def started(mid, **kw):
    return {"event": "started", "task": "t", "max_steps": 25, "perception_mode": "hybrid", "yolo_conf": 0.5,
            "mission_id": mid, **kw}


def stats(mid):
    return {"event": "mission_stats", "vlm_calls": 1, "vlm_latencies_ms": [10.0], "mission_id": mid}


def fim(mid, **kw):
    return {"event": "finished", "success": False, "summary": "fim " + mid, "mission_id": mid, **kw}


def manifest(tmp_path, nome):
    return json.loads((tmp_path / "c" / nome / "manifest.json").read_text(encoding="utf-8"))


def test_recorder_correlaciona_eventos_e_invalida_run_incompleto(tmp_path):
    core = novo(tmp_path)
    t = iter(range(100, 1000))

    # 1) terminal orfao (sem run aberto): nao inventa run; fica no diagnostico da campanha
    core.on_status(fim("X"), next(t))
    assert core.run_dir is None
    assert [d["tipo"] for d in core.diagnosticos] == ["terminal_orfao"]
    linha = json.loads((tmp_path / "c" / "diagnostico.jsonl").read_text(encoding="utf-8").splitlines()[0])
    assert linha["tipo"] == "terminal_orfao" and linha["evento"]["mission_id"] == "X" and linha["run_aberto"] is None
    assert not list((tmp_path / "c").glob("run_*"))

    # 2) inicio A, 3) inicio B sem terminal de A: A fecha invalida COM o erro sintetico na propria trilha
    core.on_status(started("A"), next(t))
    core.on_status({"event": "tool_result", "tool": "takeoff", "result": json.dumps({"ok": True}), "mission_id": "A"}, next(t))
    core.on_status(started("B"), next(t))
    mA = manifest(tmp_path, "run_001_7")
    assert mA["valida"] is False and "started recebido antes de finished" in mA["motivo_invalida"]
    assert mA["resultado"]["termino"] == "erro" and mA["mission_id"] == "A"
    log_a = [json.loads(x) for x in (tmp_path / "c" / "run_001_7" / "status.log").read_text(encoding="utf-8").splitlines()]
    assert log_a[-1]["event"] == "error" and log_a[-1]["sintetico"] is True
    assert core.run_dir.name == "run_002_7" and core.mission_id == "B"

    # 4) terminal ATRASADO de A com B aberto: nao fecha B, vai para o diagnostico
    core.on_status(fim("A"), next(t))
    assert core.run_dir is not None and core.run_dir.name == "run_002_7"
    assert [d["tipo"] for d in core.diagnosticos] == ["terminal_orfao", "evento_de_outra_missao"]
    assert not (tmp_path / "c" / "run_002_7" / "manifest.json").exists()

    # 5) terminal de B: fecha UMA vez, so com os eventos de B
    core.on_status({"event": "tool_result", "tool": "takeoff", "result": json.dumps({"ok": True}), "mission_id": "B"}, next(t))
    core.on_status(stats("B"), next(t))
    core.on_status(fim("B"), next(t))
    mB = manifest(tmp_path, "run_002_7")
    assert mB["valida"] is True and mB["mission_id"] == "B" and mB["resultado"]["resumo_agente"] == "fim B"
    assert mB["tools"]["contagem"] == {"takeoff": 1}  # o takeoff de A nao vazou para B
    assert core.run_dir is None
    core.on_status(fim("B"), next(t))  # duplicata depois de fechar: orfa, nada novo
    assert len(list((tmp_path / "c").glob("run_*"))) == 2 and core.diagnosticos[-1]["tipo"] == "terminal_orfao"


def test_shutdown_marca_exatamente_o_run_aberto_com_numeracao_acima_de_999(tmp_path):
    camp = tmp_path / "c"
    for n in (998, 999):  # lexicalmente "run_999" > "run_1000"
        (camp / f"run_{n}_7").mkdir(parents=True)
        (camp / f"run_{n}_7" / "manifest.json").write_text(json.dumps({"valida": True, "n": n}), encoding="utf-8")
    core = novo(tmp_path)
    core.on_status(started("M"), 10.0)
    assert core.run_dir.name == "run_1000_7"
    core.on_status({"event": "tool_result", "tool": "takeoff", "result": json.dumps({"ok": True}), "mission_id": "M"}, 11.0)
    core.shutdown()
    m = manifest(tmp_path, "run_1000_7")
    assert m["valida"] is False and "recorder encerrado antes de finished" in m["motivo_invalida"]
    assert m["tools"]["contagem"] == {"takeoff": 1} and m["resultado"]["termino"] == "erro"
    for n in (998, 999):
        assert manifest(tmp_path, f"run_{n}_7") == {"valida": True, "n": n}  # intocados
    assert core.run_dir is None
    core.shutdown()  # idempotente


def test_eventos_sem_mission_id_continuam_atribuidos_ao_run_aberto(tmp_path):
    """Logs antigos (sem mission_id) seguem funcionando; a correlacao so atua quando ha id."""
    core = novo(tmp_path)
    core.on_status({**started(None)}, 1.0)
    core.on_status({"event": "mission_stats", "vlm_calls": 0, "vlm_latencies_ms": []}, 2.0)
    core.on_status({"event": "finished", "success": False}, 3.0)
    assert manifest(tmp_path, "run_001_7")["valida"] is True and core.diagnosticos == []


@pytest.mark.parametrize("eventos,motivo", [
    ([started("A"), fim("A")], "sem mission_stats"),
    ([started("A"), stats("A")], "0 eventos terminais"),
    ([stats("A"), fim("A")], "0 eventos `started`"),
    ([started("A"), started("A"), stats("A"), fim("A")], "2 eventos `started`"),
    ([started("A"), stats("B"), fim("A")], "mission_id inconsistente"),
])
def test_validar_sequencia_detecta_run_incompleta_ou_misturada(eventos, motivo):
    assert any(motivo in m for m in validar_sequencia(eventos))
    assert validar_sequencia([started("A"), stats("A"), fim("A")]) == []


def test_telemetria_ausente_distinta_de_zero_no_fechamento_por_recorder(tmp_path):
    """Sem mission_stats o VLM nao pode aparecer como `0 chamadas`: vira null + telemetria_ausente."""
    core = novo(tmp_path)
    core.on_status(started("A"), 1.0)
    core.shutdown()
    v = manifest(tmp_path, "run_001_7")["vlm"]
    assert v["chamadas"] is None and v["telemetria_ausente"] is True
