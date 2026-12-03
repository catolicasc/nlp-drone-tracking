"""Laco do agente (v2_vlm_agent_node) com tools e VLM falsos: mission_id, orcamento e telemetria (issues #33/#35)."""

from __future__ import annotations

import json
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2_ws" / "src" / "v2_vlm_drone"))

pytest.importorskip("rclpy")
pytest.importorskip("mavros_msgs")

from v2_vlm_drone import run_manifest as rm  # noqa: E402
from v2_vlm_drone.memory import V2Memory  # noqa: E402
from v2_vlm_drone.v2_vlm_agent_node import V2VlmAgentNode  # noqa: E402
from v2_vlm_drone.vlm_client import VlmIndisponivelError  # noqa: E402

PARAMS = {"max_steps": 25, "min_alt_m": 0.5, "max_alt_m": 10.0, "max_radius_m": 15.0,
          "mission_deadline_s": 600.0, "mission_wall_cap_s": 3600.0, "search_timeout_sec": 180.0}


def chamada(nome, **args):
    return {"role": "assistant", "content": "", "tool_calls": [
        {"id": "c1", "function": {"name": nome, "arguments": json.dumps(args)}}]}


class VlmFalso:
    model, api_base = "m", "http://x"

    def __init__(self, roteiro):
        self.roteiro = list(roteiro)
        self.reset_stats()

    on_event = None

    def describe(self):
        return [{"nome": "primary", "api_base": "http://x", "model": "m", "chaves": 1}]

    def reset_stats(self):
        self.calls, self.latencies_ms, self.attempts = 0, [], []

    def chat(self, messages, **kw):
        if self.roteiro and isinstance(self.roteiro[0], Exception):
            self.attempts.append({"kind": "planejamento", "outcome": "http_503", "ms": 1.0})
            raise self.roteiro.pop(0)
        self.calls += 1
        self.latencies_ms.append(1.0)
        self.attempts.append({"kind": "planejamento", "outcome": "ok", "ms": 1.0})
        return {"choices": [{"message": self.roteiro.pop(0)}]}

    assistant_message = staticmethod(lambda r: r["choices"][0]["message"])

    def stats(self):
        return {"vlm_calls": self.calls, "vlm_latencies_ms": list(self.latencies_ms), "vlm_calls_planning": self.calls,
                "vlm_calls_vision": 0, "vlm_latencies_planning_ms": list(self.latencies_ms), "vlm_latencies_vision_ms": [],
                "vlm_errors": {}, "vlm_attempts": []}


class ToolsFalsas:
    perception_mode, yolo_conf, yolo_confirm_vlm, setpoints_clamped = "yolo_only", 0.5, False, 0

    def __init__(self, estoura_no_passo=None):
        self.estoura_no_passo, self.passo, self._done, self._result = estoura_no_passo, 0, False, None

    task_done = property(lambda self: self._done)
    task_result = property(lambda self: self._result)

    def reset_task(self):
        self._done, self._result = False, None

    def start_mission(self, *a, **k):
        pass

    def deadline_exceeded(self):
        self.passo += 1
        return (self.estoura_no_passo is not None and self.passo >= self.estoura_no_passo), "orcamento de tempo excedido (601s)"

    def mission_elapsed(self):
        return 12.0, "parede"

    def execute(self, name, args):
        self.chamadas = getattr(self, "chamadas", []) + [(name, args)]
        if name == "safe_abort":
            self._done, self._result = True, {"summary": "abortada", "success": False, "aborted": True, "terminal_tool": "safe_abort"}
            return json.dumps({"ok": True, **self._result})
        if name == "complete_task":
            if not isinstance(args.get("summary"), str) or not isinstance(args.get("success"), bool):
                return json.dumps({"ok": False, "error": "complete_task exige summary e success"})
            self._done, self._result = True, {"summary": args["summary"], "success": args["success"], "terminal_tool": "complete_task"}
            return json.dumps({"ok": True, **self._result})
        return json.dumps({"ok": True})


def _no(vlm, tools):
    node = V2VlmAgentNode.__new__(V2VlmAgentNode)
    node._vlm, node._tools, node._memory = vlm, tools, V2Memory()
    node._mission_id, node._busy, node._native_tools_supported = None, True, True
    import threading

    node._lock = threading.Lock()
    node.eventos = []
    node._status_pub = SimpleNamespace(publish=lambda m: node.eventos.append(json.loads(m.data)))
    node.get_parameter = lambda nome: SimpleNamespace(value=PARAMS[nome])
    node.get_logger = lambda: SimpleNamespace(info=lambda *_: None, error=lambda *_: None, warning=lambda *_: None)
    return node


def _manifest(eventos):
    ev = [{**e, "_t": 1_000_000.0 + i} for i, e in enumerate(eventos)]
    gt = {"seed": 7, "victims": [{"x": 5.0, "y": 4.0, "z": 0.3}], "people_static": [], "people_animated_count": 0}
    return rm.build_manifest(
        campanha="c", run="run_001_7", seed=7, condicao="yolo_only", eventos=ev, pose_rows=[], range_rows=[],
        ground_truth=gt, config={}, commit_tracking="x", t0_wall=1_000_000.0, t1_wall=1_000_000.0 + len(ev),
    )


def test_missao_publica_mission_id_em_todos_os_eventos_e_complete_task_invalido_nao_encerra():
    vlm = VlmFalso([chamada("takeoff", z=3), chamada("complete_task", success=True),  # invalido: sem summary
                    chamada("complete_task", summary="ok", success=True)])
    tools = ToolsFalsas()
    node = _no(vlm, tools)
    node._run_task("procure pessoas")
    ev = node.eventos
    ids = {e.get("mission_id") for e in ev}
    assert len(ids) == 1 and None not in ids
    assert [e["event"] for e in ev][0] == "started" and ev[0]["yolo_conf"] == 0.5 and ev[0]["mission_deadline_s"] == 600.0
    assert [e["event"] for e in ev][-2:] == ["mission_stats", "finished"]
    assert ev[-1]["terminal_tool"] == "complete_task" and ev[-2]["vlm_calls_planning"] == 3
    resultados = [json.loads(e["result"]) for e in ev if e["event"] == "tool_result" and e["tool"] == "complete_task"]
    assert [r["ok"] for r in resultados] == [False, True]  # o 1o complete_task invalido NAO terminou a missao
    m = _manifest(ev)
    assert m["valida"] is True and m["resultado"]["sucesso"] is False  # sequencia completa; sem confirmacao nao ha sucesso
    assert m["resultado"]["termino"] == "complete_task" and m["mission_id"] == ids.pop()
    assert node._busy is False


def test_orcamento_de_tempo_encerra_o_laco_com_timeout_tempo():
    vlm = VlmFalso([chamada("takeoff", z=3), chamada("hover", duration_sec=1), chamada("hover", duration_sec=1)])
    node = _no(vlm, ToolsFalsas(estoura_no_passo=3))
    node._run_task("procure pessoas")
    ev = node.eventos
    assert ev[-1]["event"] == "finished" and ev[-1]["timeout"] == "tempo" and ev[-1]["success"] is False
    assert any(e["event"] == "timeout_tempo" for e in ev)
    assert len({e.get("mission_id") for e in ev}) == 1
    assert vlm.calls == 2  # o 3o passo nem chegou a consultar o VLM
    assert _manifest(ev)["resultado"]["termino"] == "timeout_tempo"


def test_missoes_seguidas_tem_mission_id_diferente():
    node = _no(VlmFalso([chamada("complete_task", summary="a", success=False)]), ToolsFalsas())
    node._run_task("t1")
    primeiro = node.eventos[0]["mission_id"]
    node.eventos.clear()
    node._busy = True
    node._vlm.roteiro = [chamada("complete_task", summary="b", success=False)]
    node._run_task("t2")
    assert node.eventos[0]["mission_id"] != primeiro


def test_vlm_indisponivel_encerra_com_erro_tipo_infra_vlm_tenta_safe_abort_e_a_run_sai_invalida():
    vlm = VlmFalso([chamada("takeoff", z=3), VlmIndisponivelError("VLM indisponivel (http_503): UNAVAILABLE", "http_503")])
    tools = ToolsFalsas()
    node = _no(vlm, tools)
    node._run_task("procure pessoas")
    ev = node.eventos
    assert [e["event"] for e in ev][-3:] == ["tool_result", "mission_stats", "error"]
    erro = ev[-1]
    assert erro["erro_tipo"] == "infra_vlm" and erro["vlm_tipo"] == "http_503" and erro["success"] is False
    assert [n for n, _ in tools.chamadas if n == "safe_abort"] == ["safe_abort"]
    assert "http_503" in dict(tools.chamadas)["safe_abort"]["reason"]
    assert ev[-3]["tool"] == "safe_abort"
    m = _manifest(ev)
    assert m["valida"] is False and m["motivo_invalida"].startswith("infra: vlm indisponivel (http_503)")
    assert m["resultado"]["termino"] == "erro" and m["resultado"]["sucesso"] is False
    assert node._busy is False


def test_vlm_indisponivel_encerra_mesmo_se_o_safe_abort_falhar():
    class ToolsSemAbort(ToolsFalsas):
        def execute(self, name, args):
            if name == "safe_abort":
                raise RuntimeError("MAVROS fora")
            return super().execute(name, args)

    node = _no(VlmFalso([VlmIndisponivelError("x", "timeout")]), ToolsSemAbort())
    node._run_task("procure pessoas")
    assert node.eventos[-1]["event"] == "error" and node.eventos[-1]["erro_tipo"] == "infra_vlm"
    abort = next(e for e in node.eventos if e.get("tool") == "safe_abort")
    assert json.loads(abort["result"])["ok"] is False


def test_erro_comum_do_laco_nao_vira_infra_vlm():
    node = _no(VlmFalso([RuntimeError("bug")]), ToolsFalsas())
    node._run_task("procure pessoas")
    assert node.eventos[-1]["event"] == "error" and "erro_tipo" not in node.eventos[-1]
