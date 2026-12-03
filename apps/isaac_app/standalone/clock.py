"""Publicacao do tempo de simulacao do Isaac em `/clock` (issue #45 do repo pai).

O Isaac nao publica `/clock` sozinho. Sem ele o agente e o recorder so conhecem o
tempo de PAREDE e, com a simulacao a ~0,2x (RTX + PX4 lockstep), o orcamento de 600 s,
o `search_timeout_sec` e o TTD ficariam em segundos de parede (5x menos tempo simulado).

Grafo de acao (padrao da doc/testes do Isaac 6.x, `isaacsim.ros2.nodes/.../test_clock.py`):

    OnPlaybackTick --tick--> ROS2PublishClock <--simulationTime-- IsaacReadSimulationTime
    ROS2Context  ----context-^

`IsaacReadSimulationTime` le o tempo da timeline (avanca por `rendering_dt` a cada passo,
nao por segundo de parede), que e o mesmo que o PX4 (lockstep) enxerga.

A parte pura (`clock_graph_spec`) nao importa `omni` e e testada em `tests/test_clock_sim.py`;
`setup_clock` so monta o grafo e precisa do Isaac (validacao ao vivo: `ros2 topic hz /clock`).
"""
from __future__ import annotations

from typing import Any

DEFAULT_GRAPH_PATH = "/Graph/ROS_Clock"
DEFAULT_TOPIC = "clock"


def clock_enabled(config: dict[str, Any] | None) -> bool:
    """`ros2.enabled` (padrao true) E `ros2.publish_clock` (padrao false: configs antigas nao mudam)."""
    ros2 = (config or {}).get("ros2", {}) or {}
    return bool(ros2.get("enabled", True)) and bool(ros2.get("publish_clock", False))


def clock_graph_spec(config: dict[str, Any] | None) -> dict[str, Any] | None:
    """Especificacao do grafo (nos, valores, conexoes) ou None se `/clock` esta desligado.

    Chaves opcionais em `ros2`: `clock_topic` (padrao `clock` => `/clock`), `clock_graph_path`,
    `clock_reset_on_stop` (padrao true: o tempo volta a 0 ao parar a timeline; o recorder trata
    regressao de /clock como run invalida, entao nao pare/reinicie a timeline durante uma run).
    """
    if not clock_enabled(config):
        return None
    ros2 = (config or {}).get("ros2", {}) or {}
    topic = str(ros2.get("clock_topic", DEFAULT_TOPIC) or DEFAULT_TOPIC)
    return {
        "graph_path": str(ros2.get("clock_graph_path", DEFAULT_GRAPH_PATH) or DEFAULT_GRAPH_PATH),
        "topic": topic,
        "nodes": [
            ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
            ("Context", "isaacsim.ros2.bridge.ROS2Context"),
            ("ReadSimTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
            ("PublishClock", "isaacsim.ros2.bridge.ROS2PublishClock"),
        ],
        "values": [
            ("ReadSimTime.inputs:resetOnStop", bool(ros2.get("clock_reset_on_stop", True))),
            ("PublishClock.inputs:topicName", topic),
        ],
        "connect": [
            ("OnPlaybackTick.outputs:tick", "PublishClock.inputs:execIn"),
            ("Context.outputs:context", "PublishClock.inputs:context"),
            ("ReadSimTime.outputs:simulationTime", "PublishClock.inputs:timeStamp"),
        ],
    }


def setup_clock(config: dict[str, Any] | None) -> str | None:
    """Cria o grafo `/Graph/ROS_Clock`. Retorna o path do grafo, ou None (desligado/indisponivel).

    Nunca levanta: falha no bridge so desliga o `/clock` (o agente cai para tempo de parede e o
    manifest registra `relogio: "parede"`)."""
    spec = clock_graph_spec(config)
    if spec is None:
        print("[clock] ros2.publish_clock desligado; /clock nao sera publicado (agente usa tempo de parede)")
        return None
    try:
        import omni.graph.core as og
        from omni.usd import get_context, get_stage_next_free_path

        graph_path = get_stage_next_free_path(get_context().get_stage(), spec["graph_path"], "")
        keys = og.Controller.Keys
        og.Controller.edit(
            {"graph_path": graph_path, "evaluator_name": "execution"},
            {
                keys.CREATE_NODES: spec["nodes"],
                keys.SET_VALUES: spec["values"],
                keys.CONNECT: spec["connect"],
            },
        )
    except Exception as e:  # noqa: BLE001
        print(f"[clock] falha ao criar o grafo de /clock ({e}); tempo de simulacao NAO sera publicado")
        return None
    print(f"[clock] publicando tempo de simulacao em /{spec['topic'].lstrip('/')} (grafo {graph_path})")
    return graph_path
