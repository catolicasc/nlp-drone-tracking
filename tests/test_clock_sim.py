"""Relogio de simulacao (issue #45 do repo pai): /clock do Isaac, manifest e orcamentos em tempo simulado.

Puro (sem Isaac/PX4): `python3 -m pytest tests/test_clock_sim.py -q`. Os testes das tools exigem o ROS
instalado (como test_perception_mode.py) e sao pulados sem ele.
"""

from __future__ import annotations

import sys
import time
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2_ws" / "src" / "v2_vlm_drone"))
sys.path.insert(0, str(ROOT / "apps" / "isaac_app" / "standalone"))
sys.path.insert(0, str(Path(__file__).resolve().parent))

import clock as isaac_clock  # noqa: E402
from test_run_manifest import T0, _build, _com_deteccao, eventos_sucesso, obs  # noqa: E402

from v2_vlm_drone import run_manifest as rm  # noqa: E402

CLOCK_OK = {"mensagens": 500, "regressoes": 0, "congelado_s": 0.1}


# ------------------------------------------------------------ grafo /clock do Isaac (parte pura)
def test_grafo_clock_desligado_por_padrao_e_quando_ros2_off():
    assert isaac_clock.clock_graph_spec({}) is None
    assert isaac_clock.clock_graph_spec({"ros2": {"enabled": True}}) is None  # chave ausente = desligado
    assert isaac_clock.clock_graph_spec({"ros2": {"enabled": False, "publish_clock": True}}) is None
    assert isaac_clock.setup_clock({"ros2": {"publish_clock": False}}) is None  # nao importa omni


def test_grafo_clock_segue_o_padrao_da_doc_do_isaac():
    spec = isaac_clock.clock_graph_spec({"ros2": {"enabled": True, "publish_clock": True}})
    tipos = dict(spec["nodes"])
    assert tipos["ReadSimTime"] == "isaacsim.core.nodes.IsaacReadSimulationTime"
    assert tipos["PublishClock"] == "isaacsim.ros2.bridge.ROS2PublishClock"
    assert tipos["OnPlaybackTick"] == "omni.graph.action.OnPlaybackTick"
    assert ("ReadSimTime.outputs:simulationTime", "PublishClock.inputs:timeStamp") in spec["connect"]
    assert ("OnPlaybackTick.outputs:tick", "PublishClock.inputs:execIn") in spec["connect"]
    assert ("Context.outputs:context", "PublishClock.inputs:context") in spec["connect"]
    assert ("PublishClock.inputs:topicName", "clock") in spec["values"]
    assert spec["graph_path"] == "/Graph/ROS_Clock"
    # toda ponta de conexao referencia um no criado
    nomes = set(tipos)
    assert all(p.split(".")[0] in nomes for par in spec["connect"] for p in par)


def test_grafo_clock_topico_e_caminho_configuraveis():
    spec = isaac_clock.clock_graph_spec(
        {"ros2": {"publish_clock": True, "clock_topic": "sim_clock", "clock_graph_path": "/Graph/X", "clock_reset_on_stop": False}}
    )
    assert ("PublishClock.inputs:topicName", "sim_clock") in spec["values"]
    assert ("ReadSimTime.inputs:resetOnStop", False) in spec["values"]
    assert spec["graph_path"] == "/Graph/X"


def test_sim_yaml_liga_publish_clock():
    import yaml

    cfg = yaml.safe_load((ROOT / "config" / "sim.yaml").read_text(encoding="utf-8"))
    assert cfg["ros2"]["publish_clock"] is True
    assert isaac_clock.clock_graph_spec(cfg) is not None


# ------------------------------------------------------------ manifest: `relogio`, t_sim, sim_rate
def _com_t_sim():
    # pose.csv/eventos em tempo de parede 48 s <-> simulacao 104 s (clock comecou em 100 s)
    return _com_deteccao([obs(3, True, 4.0, 3.0, t=48.0, t_sim=104.0)])


def test_relogio_sim_registra_tempos_e_taxa_na_mesma_base():
    m = _build(_com_t_sim(), t0_sim=100.0, t1_sim=110.6, clock=CLOCK_OK)
    assert m["config"]["relogio"] == "sim"
    r = m["resultado"]
    assert r["t_missao_sim_s"] == pytest.approx(10.6) and r["t_missao_parede_s"] == pytest.approx(53.0)
    assert r["t_missao_s"] == pytest.approx(10.6)  # a base da run e a simulacao
    assert r["t_primeira_deteccao_sim_s"] == pytest.approx(4.0)
    assert r["t_primeira_deteccao_s"] == pytest.approx(4.0)
    assert r["t_primeira_deteccao_parede_s"] == pytest.approx(48.0)  # parede preservada
    assert m["config"]["sim_rate"] == pytest.approx(0.2)  # 10.6 s sim / 53 s parede
    assert m["valida"] is True


def test_relogio_parede_fallback_declarado_sem_clock():
    m = _build(_com_t_sim(), sem_clock=True)  # nenhum /clock
    assert m["config"]["relogio"] == "parede" and m["config"]["tempo_base"] == "parede"
    r = m["resultado"]
    assert r["t_missao_sim_s"] is None and r["t_primeira_deteccao_sim_s"] is None
    assert r["t_missao_s"] == pytest.approx(53.0) and r["t_primeira_deteccao_s"] == pytest.approx(48.0)
    assert m["config"]["sim_rate"] is None
    assert m["valida"] is True  # fallback e legitimo (so deve estar declarado), nao invalida a run


def test_relogio_indeterminado_com_clock_congelado_nao_inventa_tempo_sim():
    m = _build(_com_t_sim(), t0_sim=100.0, t1_sim=101.0, clock={"mensagens": 9, "regressoes": 0, "congelado_s": 40.0})
    assert m["config"]["relogio"] == "indeterminado"
    r = m["resultado"]
    assert r["t_missao_sim_s"] is None and r["t_primeira_deteccao_sim_s"] is None and r["t_missao_s"] is None
    assert m["valida"] is False and "clock_sim" in m["motivo_invalida"]


def test_orcamento_conta_em_tempo_simulado_quando_ha_clock():
    # 690 s de parede (acima de 600) mas so 138 s simulados (0,2x): dentro do orcamento de 600 s simulados
    ev = eventos_sucesso()
    kw = {"t0_mono": 5000.0, "t1_mono": 5690.0}  # duracao de parede medida em tempo monotonico
    m = _build(ev, t0_sim=100.0, t1_sim=238.0, clock=CLOCK_OK, **kw)
    assert m["config"]["relogio"] == "sim" and m["resultado"]["t_missao_sim_s"] == pytest.approx(138.0)
    assert m["resultado"]["sucesso"] is True and "fora_do_orcamento" not in m["resultado"]["criterio"]
    assert m["config"]["sim_rate"] == pytest.approx(0.2)
    # a mesma run sem /clock vale em parede e estoura o orcamento de 600 s
    # (C10) sem /clock o orcamento de 600 s nao pode ser pontuado como simulado: criterio de tempo nao verificavel
    sem = _build(ev, sem_clock=True, **kw)
    assert sem["config"]["relogio"] == "parede" and "tempo_nao_verificavel" in sem["resultado"]["criterio"]
    assert sem["resultado"]["criterio_tempo"] == "nao_verificavel" and sem["resultado"]["sucesso"] is False


def test_t_primeira_deteccao_sim_ausente_se_o_frame_nao_tem_t_sim():
    m = _build(_com_deteccao([obs(3, True, 4.0, 3.0, t=48.0, t_sim=None)]), t0_sim=100.0, t1_sim=110.6, clock=CLOCK_OK)
    assert m["resultado"]["t_primeira_deteccao_sim_s"] is None


@pytest.mark.parametrize(
    "base,esperado",
    [("simulacao(/clock)", "sim"), ("parede", "parede"), ("indeterminado", "indeterminado")],
)
def test_relogio_do_manifest(base, esperado):
    assert rm.relogio_do_manifest(base) == esperado


# ------------------------------------------------------------ tools: search_timeout_sec em tempo simulado
def _tools_com_clock(sim_now: float | None):
    pytest.importorskip("rclpy")
    from test_perception_mode import make_tools

    t = make_tools("hybrid", yolo_found=False, vlm_found=False)
    t._search_timeout_sec = 180.0
    t._sim_now = sim_now
    t._sim_recv_wall = time.monotonic()
    return t


def test_search_timeout_em_tempo_simulado_nao_estoura_por_parede():
    t = _tools_com_clock(1000.0)
    # 300 s de PAREDE desde o inicio da busca, mas so 60 s simulados (0,2x): ainda dentro dos 180 s
    t0_real = time.monotonic() - 300.0
    t._search_mark = (t0_real, 1000.0)
    t._sim_now, t._sim_recv_wall = 1060.0, time.monotonic()
    assert t._search_elapsed(t0_real) == (pytest.approx(60.0), "simulacao")
    ok, motivo, cat = t._safety_status(t0_real)
    assert ok is True, motivo


def test_search_timeout_estoura_em_tempo_simulado_com_motivo_na_base():
    t = _tools_com_clock(1000.0)
    t0 = t._mark_search()
    t._sim_now, t._sim_recv_wall = 1000.0 + 181.0, time.monotonic()
    ok, motivo, cat = t._safety_status(t0)
    assert ok is False and cat == "tempo" and "180s simulacao" in motivo


def test_search_timeout_cai_para_parede_sem_clock_ou_com_clock_parado():
    t = _tools_com_clock(None)  # sem /clock
    t0 = t._mark_search()
    assert t._search_elapsed(t0)[1] == "parede"
    ok, motivo, cat = t._safety_status(t0 - 181.0)
    assert ok is False and cat == "tempo" and "180s parede" in motivo
    # havia /clock no inicio mas parou de chegar (>5 s de parede): volta a contar parede
    t = _tools_com_clock(1000.0)
    t0 = t._mark_search()
    t._sim_recv_wall = time.monotonic() - 60.0
    assert t._search_elapsed(t0)[1] == "parede"
