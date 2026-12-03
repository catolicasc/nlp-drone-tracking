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

sys.path.insert(0, str(ROOT / "scripts"))

import reconstruir_manifest as rec  # noqa: E402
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


# ---------------------------------------------------------------- #50 C9: terminal sem mission_id nao fecha run identificado
def test_finished_sem_mission_id_nao_fecha_run_com_mission_id(tmp_path):
    core = novo(tmp_path)
    core.on_status(started("A"), 100.0)
    core.on_status(stats("A"), 101.0)
    sem_id = {"event": "finished", "success": True, "summary": "terminal de uma missao desconhecida"}
    core.on_status(sem_id, 102.0)
    assert core.run_dir is not None and core.run_dir.name == "run_001_7"           # segue aberto
    assert [d["tipo"] for d in core.diagnosticos] == ["terminal_sem_mission_id"]
    assert core.diagnosticos[0]["missao_aberta"] == "A"
    core.on_status({"event": "error", "error": "x"}, 103.0)                         # error sem id tambem
    assert core.run_dir is not None and len(core.diagnosticos) == 2
    core.on_status(fim("A"), 104.0)                                                 # o terminal da PROPRIA missao fecha
    assert core.run_dir is None and manifest(tmp_path, "run_001_7")["valida"] is True
    linhas = (tmp_path / "c" / "diagnostico.jsonl").read_text(encoding="utf-8").splitlines()
    assert [json.loads(x)["tipo"] for x in linhas] == ["terminal_sem_mission_id"] * 2


def test_run_legado_sem_mission_id_continua_aceitando_terminal_sem_id(tmp_path):
    core = novo(tmp_path)
    core.on_status({"event": "started", "task": "t", "max_steps": 25, "perception_mode": "hybrid", "yolo_conf": 0.5}, 100.0)
    core.on_status({"event": "mission_stats", "vlm_calls": 0, "vlm_latencies_ms": []}, 101.0)
    core.on_status({"event": "finished", "success": False, "summary": "legado"}, 102.0)
    assert core.run_dir is None and not core.diagnosticos


# ---------------------------------------------------------------- #50 C10: pausa do /clock no MEIO da run
def _run_com_clock(tmp_path, ticks):
    """ticks = [(t_mono, sim_s)] entregues ao /clock entre o started e o finished."""
    core = novo(tmp_path)
    core.on_clock(1000.0, 99.0)                                                    # clock vivo antes do started
    core.on_status(started("A"), 100.0, 100.0)
    core.on_status(stats("A"), 100.5, 100.5)
    for t_mono, sim in ticks:
        core.on_clock(sim, t_mono)
    core.on_status(fim("A"), 200.0, 200.0)
    return manifest(tmp_path, "run_001_7")


def test_pausa_do_clock_no_meio_da_run_invalida_mesmo_com_o_fim_vivo(tmp_path):
    """Caso do revisor: pausa de 40 s seguida de retomada era aceita (so o congelamento NO FIM era medido)."""
    ticks = [(101.0 + i, 1001.0 + i) for i in range(10)]                           # avanca ate t=110
    ticks += [(150.0, 1011.0)]                                                     # retoma 40 s depois da ultima mensagem
    ticks += [(151.0 + i, 1012.0 + i) for i in range(48)]                          # e segue avancando ate o fim
    m = _run_com_clock(tmp_path, ticks)
    clock = m["config"]["clock"]
    assert clock["pausa_max_s"] == pytest.approx(40.0) and clock["congelado_s"] < 10.0   # o fim esta vivo
    assert m["config"]["tempo_base"] == "indeterminado" and clock["problema"] == "pausa_no_meio"
    assert m["valida"] is False and "clock_sim: pausa_no_meio" in m["motivo_invalida"]
    assert m["resultado"]["t_missao_s"] is None and m["resultado"]["sucesso"] is False


def test_clock_continuo_nao_e_invalidado(tmp_path):
    m = _run_com_clock(tmp_path, [(101.0 + i, 1001.0 + i) for i in range(98)])
    assert m["config"]["clock"]["pausa_max_s"] <= 1.0 and m["config"]["tempo_base"] == "simulacao(/clock)"
    assert m["valida"] is True


def test_pausa_anterior_ao_started_nao_conta_para_a_run(tmp_path):
    core = novo(tmp_path)
    core.on_clock(1000.0, 10.0)
    core.on_clock(1001.0, 500.0)                                                   # pausa de 490 s ANTES do started
    core.on_status(started("A"), 510.0, 510.0)
    core.on_status(stats("A"), 510.5, 510.5)
    for i in range(30):
        core.on_clock(1002.0 + i, 511.0 + i)
    core.on_status(fim("A"), 541.0, 541.0)
    m = manifest(tmp_path, "run_001_7")
    assert m["config"]["clock"]["pausa_max_s"] <= 1.5 and m["valida"] is True


@pytest.mark.parametrize("pausa_s,valida", [(9.996, True), (10.0, False), (10.004, False), (10.006, False)])
def test_pausa_do_clock_no_limite_e_inclusiva_e_sem_arredondar(tmp_path, pausa_s, valida):
    """#55 C10: 10,004 s chegava ao scorer como 10,00 s e 10,000 s passava por `>` estrito; agora o gravador entrega
    o valor bruto e o scorer rejeita >= 10 s."""
    ticks = [(101.0 + i, 1001.0 + i) for i in range(10)]                           # ultima mensagem em t_mono=110
    ticks += [(110.0 + pausa_s, 1011.0)]                                           # retoma `pausa_s` depois
    ticks += [(111.0 + pausa_s + i, 1012.0 + i) for i in range(80)]                # e segue avancando ate o fim
    m = _run_com_clock(tmp_path, ticks)
    clock = m["config"]["clock"]
    assert abs(clock["pausa_max_s"] - pausa_s) < 1e-6                              # bruto, nao 10.0
    assert m["valida"] is valida
    assert clock["problema"] == ("" if valida else "pausa_no_meio")


# ---------------------------------------------------------------- #63 itens 6 e 8: reconstrucao equivalente ao recorder
def _pausa_de(tmp_path, pausa_s):
    ticks = [(101.0 + i, 1001.0 + i) for i in range(10)]
    ticks += [(110.0 + pausa_s, 1011.0)]
    ticks += [(111.0 + pausa_s + i, 1012.0 + i) for i in range(80)]
    return _run_com_clock(tmp_path, ticks), tmp_path / "c" / "run_001_7"


def test_reconstrucao_sem_manifest_anterior_declara_relogio_indeterminado_em_vez_de_aceitar(tmp_path):
    m0, run = _pausa_de(tmp_path, 10.0)
    assert m0["valida"] is False and m0["config"]["clock"]["problema"] == "pausa_no_meio"   # o original
    # com a telemetria (manifest anterior) a reconstrucao preserva o limite inclusivo de 10 s
    com = rec.reconstruir(run)
    assert com["valida"] is False and com["config"]["clock"]["problema"] == "pausa_no_meio"
    (run / "manifest.json").unlink()
    sem = rec.reconstruir(run, condicao="hibrido")
    assert sem["valida"] is False and sem["config"]["tempo_base"] == "indeterminado"
    assert sem["config"]["clock"]["problema"] == "sem_telemetria" and "clock_sim: sem_telemetria" in sem["motivo_invalida"]
    assert sem["config"]["reconstrucao"]["clock_de"] == "sem_telemetria"


def test_reconstrucao_sem_clock_nenhum_continua_parede_e_valida(tmp_path):
    core = novo(tmp_path)
    core.on_status(started("A"), 100.0, 100.0)
    core.on_status(stats("A"), 100.5, 100.5)
    core.on_status(fim("A"), 130.0, 130.0)
    run = tmp_path / "c" / "run_001_7"
    (run / "manifest.json").unlink()
    m = rec.reconstruir(run, condicao="hibrido")
    assert m["config"]["tempo_base"] == "parede" and m["valida"] is True


def test_agl_min_igual_no_recorder_e_na_reconstrucao_com_leitura_de_0_2996(tmp_path):
    core = novo(tmp_path)
    core.on_clock(1000.0, 99.0)
    core.on_status(started("A"), 100.0, 100.0)
    core.on_status(stats("A"), 100.5, 100.5)
    for i in range(98):
        core.on_clock(1001.0 + i, 101.0 + i)
    core.on_range(0.2996, 120.0)
    core.on_range(2.5, 121.0)
    core.on_status(fim("A"), 200.0, 200.0)
    run = tmp_path / "c" / "run_001_7"
    original = manifest(tmp_path, "run_001_7")
    recon = rec.reconstruir(run)
    assert original["seguranca"]["agl_min_m"] == recon["seguranca"]["agl_min_m"] == 0.3


def test_recorder_le_camera_e_render_do_sim_yaml_para_config_amostragem(tmp_path):
    """#89: `_ler_config_sim` entrega `amostragem.camera_hz` (sensors.camera.frequency) e `render_hz` (world.render_hz)."""
    pytest.importorskip("rclpy")
    pytest.importorskip("yaml")
    from v2_vlm_drone.v2_run_recorder import _ler_config_sim
    (tmp_path / "config").mkdir()
    (tmp_path / "config" / "sim.yaml").write_text(
        "world:\n  terrain: ''\n  render_hz: 30\nsensors:\n  camera:\n    frequency: 15\npeople:\n  count: 0\n", encoding="utf-8")
    assert _ler_config_sim(tmp_path)["amostragem"] == {"camera_hz": 15, "render_hz": 30}
