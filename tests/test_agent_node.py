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

from test_detector_info import detector_exemplo  # noqa: E402
from test_vlm_client import FORMAS_CHAVE_SUBCLASSE, FORMAS_SUBCLASSE_STR  # noqa: E402
from v2_vlm_drone import run_manifest as rm  # noqa: E402
from v2_vlm_drone.status_events import ERRO_TIPO_INFRA_VLM, ERROS_TIPO, TOOL_DESCONHECIDA  # noqa: E402
from v2_vlm_drone.memory import V2Memory  # noqa: E402
from v2_vlm_drone.v2_vlm_agent_node import V2VlmAgentNode  # noqa: E402
from v2_vlm_drone.vlm_client import (  # noqa: E402
    PrazoMissaoExcedido, VlmClientError, VlmIndisponivelError, VlmRequisicaoError, redigir_segredos,
)

PARAMS = {"max_steps": 25, "min_alt_m": 0.5, "max_alt_m": 10.0, "max_radius_m": 15.0,
          "mission_deadline_s": 600.0, "mission_wall_cap_s": 3600.0, "search_timeout_sec": 180.0, "setpoint_rate_hz": 20.0}


def chamada(nome, **args):
    return {"role": "assistant", "content": "", "tool_calls": [
        {"id": "c1", "function": {"name": nome, "arguments": json.dumps(args)}}]}


class VlmFalso:
    model, api_base = "m", "http://x"

    def __init__(self, roteiro):
        self.roteiro = list(roteiro)
        self.reset_stats()

    on_event = None
    prazo = "nao ligado"

    def ligar_prazo(self, prazo):
        self.prazo = prazo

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
    redigir = staticmethod(redigir_segredos)

    def redigir_valores(self, valor, preservar=frozenset(), caminhos_preservados=frozenset(), caminhos_digest=frozenset()):
        from v2_vlm_drone.vlm_client import VlmClient
        return VlmClient.redigir_valores(self, valor, preservar, caminhos_preservados, caminhos_digest)

    def credencial_configurada(self, valor):
        return False

    def stats(self):
        return {"vlm_calls": self.calls, "vlm_latencies_ms": list(self.latencies_ms), "vlm_calls_planning": self.calls,
                "vlm_calls_vision": 0, "vlm_latencies_planning_ms": list(self.latencies_ms), "vlm_latencies_vision_ms": [],
                "vlm_errors": {}, "vlm_attempts": []}


class ToolsFalsas:
    perception_mode, yolo_conf, yolo_confirm_vlm, setpoints_clamped = "yolo_only", 0.5, False, 0
    image_max_age_s = 3.0
    yolo_model = "yolov8n.pt"

    @staticmethod
    def descricao_detector():
        return detector_exemplo()

    @staticmethod
    def amostragem_associacao():
        return {"pose_dt_max_s": 0.1, "camera_info_dt_max_s": 0.5}

    def __init__(self, estoura_no_passo=None):
        self.estoura_no_passo, self.passo, self._done, self._result = estoura_no_passo, 0, False, None
        self.estourou = False  # prazo estourado "por fora" (relogio simulado avancou durante o backoff)

    task_done = property(lambda self: self._done)
    task_result = property(lambda self: self._result)

    def reset_task(self):
        self._done, self._result = False, None

    def start_mission(self, *a, **k):
        pass

    def deadline_exceeded(self):
        self.passo += 1
        if self.estourou:
            return True, "orcamento de tempo excedido (601s simulacao > 600s)"
        return (self.estoura_no_passo is not None and self.passo >= self.estoura_no_passo), "orcamento de tempo excedido (601s)"

    def deadline_remaining(self):
        return 1.0

    @property
    def prazo_missao(self):
        return self
    excedido = lambda self: self.deadline_exceeded()  # noqa: E731
    restante = lambda self: self.deadline_remaining()  # noqa: E731

    def mission_elapsed(self):
        return 12.0, "simulacao" if self.estourou else "parede"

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
    node = _no(vlm, ToolsFalsas(estoura_no_passo=5))  # 2 conferencias por passo (laco + antes da tool)
    node._run_task("procure pessoas")
    ev = node.eventos
    assert ev[-1]["event"] == "finished" and ev[-1]["timeout"] == "tempo" and ev[-1]["success"] is False
    assert any(e["event"] == "timeout_tempo" for e in ev)
    assert len({e.get("mission_id") for e in ev}) == 1
    assert vlm.calls == 2  # o 3o passo nem chegou a consultar o VLM
    assert _manifest(ev)["resultado"]["termino"] == "timeout_tempo"
    assert vlm.prazo is None  # desligado no finally de _run_task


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
    assert erro["erro_tipo"] == ERRO_TIPO_INFRA_VLM and erro["erro_tipo"] in ERROS_TIPO and erro["vlm_tipo"] == "http_503" and erro["success"] is False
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
    assert node.eventos[-1]["event"] == "error" and node.eventos[-1]["erro_tipo"] == ERRO_TIPO_INFRA_VLM
    abort = next(e for e in node.eventos if e.get("tool") == "safe_abort")
    assert json.loads(abort["result"])["ok"] is False


def test_pool_esgotado_por_429_com_o_cliente_real_segue_o_caminho_infra_vlm_123():
    """#123 (c02, run_016_4): primario e fallback em 429 -> `event=error` SEM `erro_tipo` e sem safe_abort (o drone ficava no ar) e a
    run saia valida. Aqui o cliente REAL (pool primario + fallback, HTTP local) e o agente: 1 passo ok, depois 429 em tudo."""
    from test_vlm_client import FakeServer, OK_BODY
    from v2_vlm_drone.vlm_client import VlmBackend, VlmClient, VlmConfig

    ok = {"choices": [{"message": chamada("takeoff", z=3)}]}
    chamadas: list[str] = []

    def regra(tok, corpo):
        chamadas.append(tok)
        return (200, ok, 0) if len(chamadas) == 1 else (429, {"error": {"message": "quota exceeded"}}, 0)

    primario, reserva = FakeServer(regra=regra), FakeServer(regra=lambda tok, b: (429, {"error": {"message": "insufficient_quota"}}, 0))
    try:
        fb = VlmBackend(nome="fallback_0", api_base=reserva.url, api_keys=("OPENAI-KEY",), model="gpt-5-mini", timeout_sec=5.0)
        vlm = VlmClient(VlmConfig(api_base=primario.url, api_key="KEY-A", model="gemini", timeout_sec=5.0, fallbacks=(fb,)),
                        sleep=lambda s: None)
        tools = ToolsFalsas()
        node = _no(vlm, tools)
        node._run_task("procure pessoas")
    finally:
        primario.close()
        reserva.close()
    ev = node.eventos
    erro = ev[-1]
    assert erro["event"] == "error" and erro["erro_tipo"] == ERRO_TIPO_INFRA_VLM and erro["vlm_tipo"] == "http_429"
    assert "pool esgotado apos 2 tentativa(s)" in erro["error"]
    assert [n for n, _ in tools.chamadas if n == "safe_abort"] == ["safe_abort"]       # o drone pousa, nao fica no ar
    assert "http_429" in dict(tools.chamadas)["safe_abort"]["reason"]
    m = _manifest(ev)
    assert m["valida"] is False and m["motivo_invalida"] == "infra: vlm indisponivel (http_429)"
    assert m["resultado"]["sucesso"] is False and m["resultado"]["termino"] == "erro" and m["vlm"]["erros"] == {"http_429": 2}
    assert "KEY-A" not in json.dumps(ev) and "OPENAI-KEY" not in json.dumps(ev)
    assert node._busy is False


def test_erro_comum_do_laco_nao_vira_infra_vlm():
    node = _no(VlmFalso([RuntimeError("bug")]), ToolsFalsas())
    node._run_task("procure pessoas")
    assert node.eventos[-1]["event"] == "error" and "erro_tipo" not in node.eventos[-1]


# ------------------------------------------------------------ #63: prazo dentro das retentativas (item 2)

def test_prazo_estourado_durante_o_chat_nao_despacha_a_tool_e_publica_timeout_tempo_com_a_base():
    tools = ToolsFalsas()

    class VlmQueEstoura(VlmFalso):
        def chat(self, messages, **kw):
            r = super().chat(messages, **kw)
            tools.estourou = True  # o backoff do cliente fez o relogio simulado passar de 600 s
            return r

    node = _no(VlmQueEstoura([chamada("complete_task", summary="ok", success=True)]), tools)
    node._run_task("procure pessoas")
    ev = node.eventos
    assert not hasattr(tools, "chamadas")  # nenhuma tool executada
    t = next(e for e in ev if e["event"] == "timeout_tempo")
    assert t["base"] == "simulacao" and "601s" in t["motivo"]
    assert ev[-1]["event"] == "finished" and ev[-1]["timeout"] == "tempo" and ev[-1]["success"] is False
    assert ev[-2]["event"] == "mission_stats" and ev[-2]["vlm_calls"] == 1  # desfecho VLM preservado
    assert _manifest(ev)["resultado"]["termino"] == "timeout_tempo"


def test_prazo_estourado_dentro_do_cliente_encerra_como_timeout_tempo_sem_infra():
    tools = ToolsFalsas()
    node = _no(VlmFalso([PrazoMissaoExcedido("orcamento de tempo excedido (601s simulacao > 600s)")]), tools)
    node._run_task("procure pessoas")
    assert not hasattr(tools, "chamadas")
    assert node.eventos[-1]["timeout"] == "tempo" and "erro_tipo" not in node.eventos[-1]
    assert any(e["event"] == "timeout_tempo" for e in node.eventos)


# ------------------------------------------------------------ #63: infra antes do modo JSON (item 4) e chaves (item 3)

def test_503_com_texto_de_compatibilidade_nao_aciona_o_modo_json_e_segue_o_caminho_infra_vlm():
    texto = "does not support tools"
    vlm = VlmFalso([VlmIndisponivelError(f"VLM indisponivel (http_503): {texto}", "http_503"),
                    chamada("complete_task", summary="x", success=True)])
    node = _no(vlm, ToolsFalsas())
    node._run_task("procure pessoas")
    assert not any(e["event"] == "tool_mode" for e in node.eventos)
    assert node.eventos[-1]["erro_tipo"] == ERRO_TIPO_INFRA_VLM and vlm.roteiro  # a 2a resposta nunca foi pedida


def test_4xx_de_requisicao_sem_tools_ainda_troca_para_o_modo_json():
    vlm = VlmFalso([VlmRequisicaoError("VLM HTTP 400: does not support tools", 400),
                    chamada("complete_task", summary="x", success=False)])
    node = _no(vlm, ToolsFalsas())
    node._run_task("procure pessoas")
    assert any(e["event"] == "tool_mode" for e in node.eventos) and node._native_tools_supported is False
    assert node.eventos[-1]["terminal_tool"] == "complete_task"
    # texto igual em erro que NAO e de requisicao (generico ou 5xx) nao troca
    assert V2VlmAgentNode._tools_not_supported(VlmClientError("does not support tools")) is False
    assert V2VlmAgentNode._tools_not_supported(VlmRequisicaoError("does not support tools", 503)) is False


def test_erro_do_laco_sai_em_status_sem_token_com_aparencia_de_chave():
    segredo = "AIzaSyFICTICIA0123456789abcdefghijk"
    node = _no(VlmFalso([RuntimeError(f"algo falhou com {segredo}")]), ToolsFalsas())
    node._run_task("procure pessoas")
    assert segredo not in json.dumps(node.eventos) and "[chave]" in node.eventos[-1]["error"]


# ------------------------------------------------------------ #68: ponto unico de saida, aborto, nome do predicado
def test_publish_status_e_o_ponto_unico_de_saida_sem_chave_em_qualquer_evento():
    segredo = "AIzaSyFICTICIA0123456789abcdefghijk"
    node = _no(VlmFalso([]), ToolsFalsas())
    node._publish_status({"event": "tool_result", "tool": "x", "result": json.dumps({"ok": False, "error": f"401 {segredo}"}),
                          "aninhado": {"lista": [f"Bearer {segredo}"]}})
    texto = json.dumps(node.eventos)
    assert segredo not in texto and "[chave]" in node.eventos[0]["result"] and node.eventos[0]["aninhado"]["lista"] == ["[chave]"]


def test_tool_que_devolve_chave_no_resultado_nao_a_publica_no_tool_result():
    segredo = "AIzaSyFICTICIA0123456789abcdefghijk"

    class ToolQueVaza(ToolsFalsas):
        def execute(self, name, args):
            if name == "takeoff":
                return json.dumps({"ok": False, "error": f"MAVROS devolveu {segredo}"})
            return super().execute(name, args)

    node = _no(VlmFalso([chamada("takeoff", z=3), chamada("complete_task", summary="ok", success=True)]), ToolQueVaza())
    node._run_task("procure pessoas")
    assert segredo not in json.dumps(node.eventos)
    assert any(e["event"] == "tool_result" and "[chave]" in e["result"] for e in node.eventos)


def test_falha_do_safe_abort_apos_infra_nao_loga_nem_publica_chave():
    segredo = "AIzaSyFICTICIA0123456789abcdefghijk"
    avisos = []

    class ToolsAbortaMal(ToolsFalsas):
        def execute(self, name, args):
            raise RuntimeError(f"servico caiu: {segredo}")

    node = _no(VlmFalso([VlmIndisponivelError("VLM indisponivel (http_503)", "http_503")]), ToolsAbortaMal())
    node.get_logger = lambda: SimpleNamespace(info=lambda *_: None, error=lambda *_: None, warning=lambda m: avisos.append(m))
    node._run_task("procure pessoas")
    assert avisos and all(segredo not in a for a in avisos) and segredo not in json.dumps(node.eventos)
    assert node.eventos[-1]["erro_tipo"] == ERRO_TIPO_INFRA_VLM


def test_o_predicado_que_encerra_a_missao_tem_nome_de_acao():
    assert not hasattr(V2VlmAgentNode, "_prazo_estourado") and hasattr(V2VlmAgentNode, "_encerrar_se_prazo_estourou")
    node = _no(VlmFalso([]), ToolsFalsas(estoura_no_passo=1))
    assert node._encerrar_se_prazo_estourou() is True
    assert node.eventos[-1]["event"] == "finished" and node.eventos[-1]["timeout"] == "tempo"
    ok = _no(VlmFalso([]), ToolsFalsas())
    assert ok._encerrar_se_prazo_estourou() is False and ok.eventos == []


def test_prazo_cruzado_na_ultima_falha_do_cliente_encerra_como_timeout_tempo_e_nao_como_infra():
    """#68 item 2, ponta do agente: a excecao de prazo (e nao a de infra) chega e vira `timeout_tempo`."""
    tools = ToolsFalsas()
    node = _no(VlmFalso([PrazoMissaoExcedido("orcamento de tempo excedido (601s simulacao > 600s)")]), tools)
    node._run_task("procure pessoas")
    assert not any(e.get("erro_tipo") for e in node.eventos) and not hasattr(tools, "chamadas")  # sem safe_abort
    assert any(e["event"] == "timeout_tempo" for e in node.eventos)


# ------------------------------------------------------------ #77: identificadores intactos; tool_result.result como estrutura
class VlmFalsoComChaves(VlmFalso):
    """Redator real do cliente (chaves configuradas de qualquer comprimento) no lugar do `redigir_segredos` puro."""

    def __init__(self, chaves, roteiro):
        super().__init__(roteiro)
        from v2_vlm_drone.vlm_client import VlmClient, VlmConfig
        self._real = VlmClient(VlmConfig(api_base="http://x/v1", api_key=chaves[0], model="m", api_keys_extra=tuple(chaves[1:])))

    def redigir(self, texto):
        return self._real.redigir(texto)

    def credencial_configurada(self, valor):
        return self._real.credencial_configurada(valor)


def test_chave_igual_ao_nome_de_evento_nao_reescreve_event_e_o_manifest_continua_valido():
    vlm = VlmFalsoComChaves(["finished-demo"], [chamada("takeoff", z=3), chamada("complete_task", summary="ok finished-demo", success=True)])
    node = _no(vlm, ToolsFalsas())
    node._run_task("procure pessoas")
    assert [e["event"] for e in node.eventos if e["event"] in ("finished", "mission_stats")] == ["mission_stats", "finished"]
    assert all(e["event"] != "[chave]" and e.get("tool") != "[chave]" for e in node.eventos)
    assert "finished-demo" not in json.dumps(node.eventos)
    assert _manifest(node.eventos)["resultado"]["termino"] == "complete_task"


def test_chave_igual_ao_nome_de_campo_do_tool_result_preserva_o_campo_e_redige_o_valor():
    class ToolComErro(ToolsFalsas):
        def execute(self, name, args):
            if name == "land":
                return json.dumps({"ok": False, "error": "falhou com error-demo agora", "n": 2})
            return super().execute(name, args)

    vlm = VlmFalsoComChaves(["error-demo"], [chamada("land"), chamada("complete_task", summary="ok", success=True)])
    node = _no(vlm, ToolComErro())
    node._run_task("procure pessoas")
    res = next(e for e in node.eventos if e["event"] == "tool_result" and e["tool"] == "land")
    assert isinstance(res["result"], str) and json.loads(res["result"]) == {"ok": False, "error": "falhou com [chave] agora", "n": 2}
    assert "error-demo" not in json.dumps(node.eventos)
    assert _manifest(node.eventos)["resultado"]["termino"] == "complete_task"


def test_chave_igual_ao_nome_do_campo_error_nao_vira_chave_no_json_do_resultado():
    node = _no(VlmFalsoComChaves(["error"], []), ToolsFalsas())
    node._publish_status({"event": "tool_result", "tool": "hover", "result": json.dumps({"error": "x error y", "ok": True})})
    assert json.loads(node.eventos[0]["result"]) == {"error": "x [chave] y", "ok": True}


def test_tool_result_que_nao_e_json_e_redigido_como_texto():
    node = _no(VlmFalsoComChaves(["k3y-x1"], []), ToolsFalsas())
    node._publish_status({"event": "tool_result", "tool": "hover", "result": "nao json xx_k3y-x1 fim"})
    assert node.eventos[0]["result"] == "nao json xx_[chave] fim"


def test_identificadores_do_protocolo_nunca_passam_pelo_redator():
    node = _no(VlmFalsoComChaves(["mission", "step", "tool"], []), ToolsFalsas())
    node._mission_id = "m-1"
    node._publish_status({"event": "tool_result", "tool": "takeoff", "step": 3, "result": "{}"})
    assert node.eventos[0]["event"] == "tool_result" and node.eventos[0]["tool"] == "takeoff" and node.eventos[0]["mission_id"] == "m-1"


# ------------------------------------------------------------ #117 (achado 1 do Codex): excecao do detector SO no caminho dele
SHA_SINTETICO = "0123456789abcdef" * 4
COMMIT_SINTETICO = "abcdef0123456789abcdef0123456789abcdef01"
DATASET_SINTETICO = "DATASET-FICTICIO-SEGREDO-0001"


def _detector_sintetico():
    return detector_exemplo(SHA_SINTETICO, treino={"dataset": DATASET_SINTETICO, "seeds": [101], "commit": COMMIT_SINTETICO})


def _no_com_chaves_do_detector():
    # o redator real conhece como CHAVES os mesmos valores que o bloco do detector carrega: a unica diferenca e o caminho
    return _no(VlmFalsoComChaves([SHA_SINTETICO, COMMIT_SINTETICO, DATASET_SINTETICO], []), ToolsFalsas())


@pytest.mark.parametrize("evento", ["ready", "started"])
def test_bloco_detector_de_ready_e_started_chega_integro_mesmo_com_a_chave_igual_ao_sha(evento):
    node = _no_com_chaves_do_detector()
    det = _detector_sintetico()
    node._publish_status({"event": evento, "detector": det})
    publicado = node.eventos[0]["detector"]
    assert publicado == det and publicado["sha256"] == SHA_SINTETICO
    assert publicado["treino"]["commit"] == COMMIT_SINTETICO and publicado["treino"]["dataset"] == DATASET_SINTETICO


def test_dataset_commit_e_sha256_fora_do_caminho_do_detector_sao_redigidos():
    """A mesma chave sintetica configurada em `tool_result.result` (qualquer campo/profundidade) e em outros eventos sai `[chave]`."""
    node = _no_com_chaves_do_detector()
    resultado = {"ok": True, "dataset": DATASET_SINTETICO, "x": {"commit": COMMIT_SINTETICO, "sha256": SHA_SINTETICO,
                                                              "y": [{"dataset": DATASET_SINTETICO, "pesos": SHA_SINTETICO}]},
                 "detector": _detector_sintetico()}
    node._publish_status({"event": "tool_result", "tool": "hover", "result": json.dumps(resultado)})
    res = json.loads(node.eventos[0]["result"])
    assert res["dataset"] == res["x"]["commit"] == res["x"]["sha256"] == res["x"]["y"][0]["dataset"] == res["x"]["y"][0]["pesos"] == "[chave]"
    assert res["detector"]["sha256"] == res["detector"]["treino"]["commit"] == res["detector"]["treino"]["dataset"] == "[chave]"
    # campo solto do evento e bloco `detector` em evento que nao e ready/started
    node._publish_status({"event": "finished", "detector": _detector_sintetico(), "dataset": DATASET_SINTETICO, "commit": COMMIT_SINTETICO})
    fim = node.eventos[1]
    assert fim["dataset"] == fim["commit"] == "[chave]" and fim["detector"]["sha256"] == "[chave]"
    for chave in (SHA_SINTETICO, COMMIT_SINTETICO, DATASET_SINTETICO):
        assert chave not in json.dumps(node.eventos)


def test_started_da_missao_real_preserva_o_detector_e_a_chave_nao_vaza_em_tool_result():
    class ToolVaza(ToolsFalsas):
        descricao_detector = staticmethod(_detector_sintetico)

        def execute(self, name, args):
            if name == "land":
                return json.dumps({"ok": True, "dataset": DATASET_SINTETICO, "aninhado": {"commit": COMMIT_SINTETICO}})
            return super().execute(name, args)

    vlm = VlmFalsoComChaves([SHA_SINTETICO, COMMIT_SINTETICO, DATASET_SINTETICO], [chamada("land"), chamada("complete_task", summary="ok", success=True)])
    node = _no(vlm, ToolVaza())
    node._run_task("procure pessoas")
    assert node.eventos[0]["event"] == "started" and node.eventos[0]["detector"] == _detector_sintetico()
    res = next(e for e in node.eventos if e["event"] == "tool_result" and e["tool"] == "land")
    assert json.loads(res["result"]) == {"ok": True, "dataset": "[chave]", "aninhado": {"commit": "[chave]"}}
    assert _manifest(node.eventos)["config"]["detector"] == _detector_sintetico()


# ------------------------------------------------------------ #78: vocabulario local preservado; nome de tool validado
class _VlmComTentativas(VlmFalsoComChaves):
    def stats(self):
        return {**super().stats(), "vlm_attempts": [dict(a, backend="primary", key=0, model="m") for a in self.attempts]}


def _logs(node):
    linhas = []
    node.get_logger = lambda: SimpleNamespace(info=linhas.append, error=linhas.append, warning=linhas.append)
    return linhas


def test_chave_igual_a_yolo_nao_reescreve_perception_mode_e_o_manifest_continua_valido():
    vlm = VlmFalsoComChaves(["yolo"], [chamada("takeoff", z=3), chamada("complete_task", summary="ok", success=True)])
    node = _no(vlm, ToolsFalsas())
    node._run_task("procure pessoas")
    started = next(e for e in node.eventos if e["event"] == "started")
    assert started["perception_mode"] == "yolo_only"
    assert "[chave]_only" not in json.dumps(node.eventos)
    manifest = _manifest(node.eventos)
    assert manifest["resultado"]["termino"] == "complete_task" and rm.validar_sequencia(node.eventos) == []


def test_chave_igual_a_ok_nao_reescreve_vlm_attempts_outcome_em_mission_stats():
    vlm = _VlmComTentativas(["ok"], [chamada("takeoff", z=3), chamada("complete_task", summary="feito", success=True)])
    node = _no(vlm, ToolsFalsas())
    node._run_task("procure pessoas")
    stats = next(e for e in node.eventos if e["event"] == "mission_stats")
    assert stats["vlm_attempts"] and all(a["outcome"] == "ok" and a["backend"] == "primary" and a["kind"] == "planejamento"
                                         for a in stats["vlm_attempts"])
    assert _manifest(node.eventos)["resultado"]["termino"] == "complete_task"


def test_texto_livre_continua_redigido_ao_lado_do_vocabulario_local_preservado():
    node = _no(VlmFalsoComChaves(["ok"], []), ToolsFalsas())
    node._publish_status({"event": "finished", "summary": "ok mesmo", "detalhe": {"outcome": "ok", "error": "ok"}})
    ev = node.eventos[0]
    assert ev["summary"] == "[chave] mesmo" and ev["detalhe"] == {"outcome": "ok", "error": "[chave]"}


def test_tool_desconhecida_do_provedor_nao_vai_ao_topico_nem_ao_log_e_o_despacho_a_rejeita():
    class ToolsRejeita(ToolsFalsas):
        def execute(self, name, args):
            if name == "xx_k3y-x1":
                self.chamadas = getattr(self, "chamadas", []) + [(name, args)]
                return json.dumps({"ok": False, "error": f"tool desconhecida: {name}"})
            return super().execute(name, args)

    vlm = VlmFalsoComChaves(["k3y-x1"], [chamada("xx_k3y-x1", a=1), chamada("complete_task", summary="ok", success=True)])
    tools = ToolsRejeita()
    node = _no(vlm, tools)
    linhas = _logs(node)
    node._run_task("procure pessoas")
    res = [e for e in node.eventos if e["event"] == "tool_result"]
    assert res[0]["tool"] == TOOL_DESCONHECIDA and json.loads(res[0]["result"])["ok"] is False
    assert res[1]["tool"] == "complete_task"                       # tool conhecida segue com o nome
    assert "xx_k3y-x1" not in json.dumps(node.eventos) and "k3y-x1" not in json.dumps(node.eventos)
    assert "k3y-x1" not in "\n".join(linhas) and TOOL_DESCONHECIDA in "\n".join(linhas)
    assert tools.chamadas[0][0] == "xx_k3y-x1"                      # o despacho ainda recebeu (e rejeitou) o nome
    resumo = node._memory.summary()
    assert "k3y-x1" not in resumo and "xx_[chave]" in resumo        # so na memoria local, redigido


def test_started_registra_a_amostragem_efetiva_e_o_manifest_a_leva_com_a_camera_do_recorder():
    """#89: `started.amostragem` (agente) + `config.amostragem` do recorder (camera/render do sim.yaml) viram
    `manifest.config.amostragem`; o evento vence e o manifest nao perde o que o recorder trouxe."""
    node = _no(VlmFalso([chamada("complete_task", summary="ok", success=True)]), ToolsFalsas())
    node._run_task("procure pessoas")
    am = node.eventos[0]["amostragem"]
    assert {"settle_sec_padrao", "step_deg_padrao", "search_timeout_sec", "max_steps", "image_max_age_s",
            "yolo_model", "yolo_conf", "vlm_model", "vlm_pool"} <= set(am)
    assert (am["settle_sec_padrao"], am["step_deg_padrao"], am["search_timeout_sec"], am["max_steps"]) == (1.0, 45.0, 180.0, 25)
    assert am["image_max_age_s"] == 3.0 and am["yolo_conf"] == 0.5
    assert (am["pose_dt_max_s"], am["camera_info_dt_max_s"]) == (0.1, 0.5)      # #102: tolerancias de associacao do quadro
    # #92: a regra de postura/IoU da confirmacao por instancia fica registrada na run
    assert (am["razao_deitada_min"], am["razao_em_pe_max"], am["iou_instancia_min"]) == (1.2, 0.8, 0.5)
    ev = [{**e, "_t": 1_000_000.0 + i} for i, e in enumerate(node.eventos)]
    gt = {"seed": 7, "victims": [{"x": 5.0, "y": 4.0, "z": 0.3}], "people_static": [], "people_animated_count": 0}
    m = rm.build_manifest(
        campanha="c", run="run_001_7", seed=7, condicao="yolo_only", eventos=ev, pose_rows=[], range_rows=[],
        ground_truth=gt, config={"amostragem": {"camera_hz": 15, "render_hz": 30}}, commit_tracking="x",
        t0_wall=1_000_000.0, t1_wall=1_000_000.0 + len(ev),
    )
    assert m["config"]["amostragem"] == {**am, "camera_hz": 15, "render_hz": 30}


def test_started_leva_o_config_detector_das_tools_e_o_manifest_o_registra():
    """#114: o agente publica em `started` o MESMO dict que as tools descrevem (fonte unica) e o manifest o grava em `config.detector`."""
    node = _no(VlmFalso([chamada("complete_task", summary="ok", success=True)]), ToolsFalsas())
    node._run_task("procure pessoas")
    started = node.eventos[0]
    assert started["detector"] == detector_exemplo() and started["yolo_model"] == "yolov8n.pt"
    assert started["amostragem"]["yolo_model"] == "yolov8n.pt"
    ev = [{**e, "_t": 1_000_000.0 + i} for i, e in enumerate(node.eventos)]
    m = rm.build_manifest(
        campanha="c", run="run_001_7", seed=7, condicao="yolo_only", eventos=ev, pose_rows=[], range_rows=[],
        ground_truth={"seed": 7, "victims": [{"x": 5.0, "y": 4.0, "z": 0.3}], "people_static": [], "people_animated_count": 0},
        config={}, commit_tracking="x", t0_wall=1_000_000.0, t1_wall=1_000_000.0 + len(ev),
    )
    assert m["config"]["detector"] == detector_exemplo()


def test_mission_id_do_agente_vai_para_as_tools_e_para_a_evidencia():
    """#92: o mesmo `mission_id` dos eventos de /v2/status e gravado no JSON da evidencia (pareamento por missao)."""
    tools = ToolsFalsas()
    node = _no(VlmFalso([chamada("complete_task", summary="ok", success=True)]), tools)
    node._run_task("procure pessoas")
    assert tools.mission_id == node._mission_id and node._mission_id
    assert {e["mission_id"] for e in node.eventos if "mission_id" in e} == {node._mission_id}


# ------------------------------------------------------------ #122 (rodada 2): `corpo_sha256` sobrevive ao redator ate o manifest
class _VlmRealComPool(VlmFalsoComChaves):
    """Cliente REAL no `describe()` (pool primario + fallback, com `extra_body` e `max_tokens`) e no redator: o digest que o manifest
    recebe e o que `describe()` calcula depois de passar por `_publish_status` (o teste da rodada 1 injetava o digest direto no gravador)."""

    def __init__(self, chaves, roteiro):
        super().__init__(chaves, roteiro)
        from v2_vlm_drone.vlm_client import VlmBackend, VlmClient, VlmConfig
        fallback = VlmBackend(nome="fallback_0", api_base="http://z/v1", api_keys=("zk-fallback-1",), model="glm-4.6v",
                              max_tokens=512, extra_body={"chat_template_kwargs": {"x": 1}})
        self._real = VlmClient(VlmConfig(api_base="http://x/v1", api_key=chaves[0], model="gemini-2.5-flash",
                                         api_keys_extra=tuple(chaves[1:]), fallbacks=(fallback,)))

    def describe(self):
        return self._real.describe()


def test_corpo_sha256_chega_ao_manifest_com_64_hex_nos_dois_pools_depois_do_redator_real():
    vlm = _VlmRealComPool(["chave-primaria-do-teste-001"], [chamada("complete_task", summary="ok", success=True)])
    esperado = {b["nome"]: b["corpo_sha256"] for b in vlm.describe()}
    assert all(len(h) == 64 and set(h) <= set("0123456789abcdef") for h in esperado.values()) and len(set(esperado.values())) == 2
    node = _no(vlm, ToolsFalsas())
    node._run_task("procure pessoas")
    started = node.eventos[0]
    assert started["event"] == "started"
    m = _manifest(node.eventos)
    for onde, pool in (("config.vlm_pool", m["config"]["vlm_pool"]), ("config.amostragem.vlm_pool", m["config"]["amostragem"]["vlm_pool"])):
        assert {b["nome"]: b["corpo_sha256"] for b in pool} == esperado, onde
        assert [b["model_corpo"] for b in pool] == ["gemini-2.5-flash", "glm-4.6v"], onde
        assert pool[1]["extra_body_chaves"] == ["chat_template_kwargs"], onde            # so os NOMES do extra_body; nunca valores


def test_corpo_sha256_so_e_preservado_em_ready_e_started_e_so_neste_campo():
    """Mesma regra do detector (#117): a excecao e por CAMINHO. A chave configurada igual ao digest segue `[chave]` em qualquer outro lugar, e os
    demais campos do pool (`api_base`, `model`, `extra_body_chaves`) nao ganham excecao nenhuma."""
    digest = "0123456789abcdef" * 4
    vlm = VlmFalsoComChaves(["qx7-sem-relacao-com-o-digest-001", "api-base-secreta-0123456789abcdefghij"], [])   # o digest NAO e credencial (rodada 3)
    node = _no(vlm, ToolsFalsas())
    pool = [{"nome": "primary", "api_base": "api-base-secreta-0123456789abcdefghij", "model": "m", "chaves": 1, "model_corpo": "m",
             "extra_body_chaves": [digest], "corpo_sha256": digest}]
    node._publish_status({"event": "started", "vlm_pool": pool, "amostragem": {"vlm_pool": pool}})
    node._publish_status({"event": "finished", "vlm_pool": pool, "corpo_sha256": digest, "amostragem": {"vlm_pool": pool}})
    node._publish_status({"event": "tool_result", "tool": "hover", "result": json.dumps({"vlm_pool": pool, "corpo_sha256": digest})})
    inicio, fim, res = node.eventos
    for pool_pub in (inicio["vlm_pool"], inicio["amostragem"]["vlm_pool"]):
        assert pool_pub[0]["corpo_sha256"] == digest
        assert pool_pub[0]["api_base"] == "[chave]" and pool_pub[0]["extra_body_chaves"] == ["[chave]"]   # nada alem do digest foi aberto
    assert fim["vlm_pool"][0]["corpo_sha256"] == fim["corpo_sha256"] == fim["amostragem"]["vlm_pool"][0]["corpo_sha256"] == "[chave]"
    r = json.loads(res["result"])
    assert r["vlm_pool"][0]["corpo_sha256"] == r["corpo_sha256"] == "[chave]"


# ------------------------------------------------------------ #122 (rodada 3): a excecao do digest preserva SO um digest local valido
class _VlmComCredencialIgualAoDigest(_VlmRealComPool):
    """Cliente REAL cuja credencial (do primario) e IGUAL ao `corpo_sha256` que o proprio `describe()` calcula: o digest nao depende das
    chaves (`corpo_fixo` so tem modelo, max_tokens e extra_body), entao o calculo previo vale para o cliente final."""

    def __init__(self, roteiro):
        digest_primario = _VlmRealComPool(["chave-provisoria-do-teste-001"], []).describe()[0]["corpo_sha256"]
        super().__init__([digest_primario], roteiro)
        self.digest_primario = digest_primario


def test_credencial_igual_ao_digest_calculado_sai_chave_no_topico_no_log_e_no_manifest_e_o_outro_pool_segue_com_o_digest():
    vlm = _VlmComCredencialIgualAoDigest([chamada("complete_task", summary="ok", success=True)])
    descritos = {b["nome"]: b["corpo_sha256"] for b in vlm.describe()}
    assert vlm.digest_primario == descritos["primary"] and descritos["primary"] != descritos["fallback_0"]   # a colisao e REAL, nao sintetica
    node = _no(vlm, ToolsFalsas())
    linhas = _logs(node)
    node._run_task("procure pessoas")
    started = node.eventos[0]
    assert started["event"] == "started"
    m = _manifest(node.eventos)
    for onde, pool in (("topico started.vlm_pool", started["vlm_pool"]), ("topico started.amostragem.vlm_pool", started["amostragem"]["vlm_pool"]),
                       ("manifest config.vlm_pool", m["config"]["vlm_pool"]),
                       ("manifest config.amostragem.vlm_pool", m["config"]["amostragem"]["vlm_pool"])):
        assert {b["nome"]: b["corpo_sha256"] for b in pool} == {"primary": "[chave]", "fallback_0": descritos["fallback_0"]}, onde
    assert vlm.digest_primario not in json.dumps(node.eventos) and vlm.digest_primario not in "\n".join(linhas)
    assert descritos["fallback_0"] in "\n".join(linhas)                          # o digest legitimo do outro backend segue no log


def test_sem_colisao_o_digest_valido_continua_chegando_ao_topico_e_ao_log():
    vlm = _VlmRealComPool(["chave-primaria-do-teste-001"], [chamada("complete_task", summary="ok", success=True)])
    esperado = {b["nome"]: b["corpo_sha256"] for b in vlm.describe()}
    node = _no(vlm, ToolsFalsas())
    linhas = _logs(node)
    node._run_task("procure pessoas")
    assert {b["nome"]: b["corpo_sha256"] for b in node.eventos[0]["vlm_pool"]} == esperado
    assert all(h in "\n".join(linhas) for h in esperado.values())


def test_valor_que_nao_e_digest_local_valido_no_campo_corpo_sha256_sai_chave():
    """Inserido DIRETO no campo (o que o Codex fez): so 64 hexadecimais minusculos passam; o resto vira `[chave]`, mesmo texto inofensivo."""
    node = _no(VlmFalsoComChaves(["qx7-sem-relacao-001"], []), ToolsFalsas())
    valido = "0123456789abcdef" * 4
    casos = {"valido": (valido, valido), "63": (valido[:-1], "[chave]"), "65": (valido + "0", "[chave]"), "maiusculo": (valido.upper(), "[chave]"),
             "nao_hex": ("g" * 64, "[chave]"), "texto_inofensivo": ("sem segredo aqui", "[chave]"), "vazio": ("", "[chave]"),
             "com_espaco": (valido[:32] + " " + valido[33:], "[chave]"), "quebra_de_linha": (valido + "\n", "[chave]")}
    for nome, (entrada, esperado) in casos.items():
        node.eventos.clear()
        node._publish_status({"event": "started", "vlm_pool": [{"nome": "primary", "corpo_sha256": entrada}],
                              "amostragem": {"vlm_pool": [{"nome": "primary", "corpo_sha256": entrada}]}})
        inicio = node.eventos[0]
        assert inicio["vlm_pool"][0]["corpo_sha256"] == inicio["amostragem"]["vlm_pool"][0]["corpo_sha256"] == esperado, nome


def test_credencial_configurada_que_contem_o_digest_tambem_sai_chave():
    digest = "0123456789abcdef" * 4
    node = _no(VlmFalsoComChaves(["prefixo-" + digest + "-sufixo"], []), ToolsFalsas())
    node._publish_status({"event": "started", "vlm_pool": [{"nome": "primary", "corpo_sha256": digest}]})
    assert node.eventos[0]["vlm_pool"][0]["corpo_sha256"] == "[chave]"


# ------------------------------------------------------------ #122 (rodada 4): credencial CONTIDA no digest (o sentido inverso da rodada 3)
class _VlmComCredencialContidaNoDigest(_VlmRealComPool):
    """Cliente REAL cuja credencial do primario e um TRECHO do `corpo_sha256` que o proprio `describe()` calcula (o digest nao depende das chaves,
    entao o calculo previo vale para o cliente final): o caso que a rodada 3 deixava passar inteiro no topico, no log e nos dois pools."""

    def __init__(self, tamanho, roteiro, inicio=7):
        digest_primario = _VlmRealComPool(["chave-provisoria-do-teste-001"], []).describe()[0]["corpo_sha256"]
        chave = digest_primario[inicio:inicio + tamanho]
        assert len(chave) == tamanho and chave in digest_primario
        super().__init__([chave], roteiro)
        self.digest_primario, self.chave = digest_primario, chave


@pytest.mark.parametrize("tamanho", [32, 6, 2, 1])
def test_credencial_contida_no_digest_sai_chave_no_topico_no_log_e_nos_dois_pools_do_manifest(tamanho):
    vlm = _VlmComCredencialContidaNoDigest(tamanho, [chamada("complete_task", summary="ok", success=True)])
    descritos = {b["nome"]: b["corpo_sha256"] for b in vlm.describe()}
    assert vlm.chave in descritos["primary"]                              # a contencao e REAL, calculada pelo cliente, nao injetada
    # o digest de um backend sai `[chave]` se alguma credencial do pool esta contida nele; so os que nao a contem seguem intactos
    esperado = {nome: ("[chave]" if vlm.chave in d else d) for nome, d in descritos.items()}
    assert esperado["primary"] == "[chave]"
    node = _no(vlm, ToolsFalsas())
    linhas = _logs(node)
    node._run_task("procure pessoas")
    started = node.eventos[0]
    assert started["event"] == "started"
    m = _manifest(node.eventos)
    for onde, pool in (("topico started.vlm_pool", started["vlm_pool"]), ("topico started.amostragem.vlm_pool", started["amostragem"]["vlm_pool"]),
                       ("manifest config.vlm_pool", m["config"]["vlm_pool"]),
                       ("manifest config.amostragem.vlm_pool", m["config"]["amostragem"]["vlm_pool"])):
        assert {b["nome"]: b["corpo_sha256"] for b in pool} == esperado, onde
    publicado, log = json.dumps(node.eventos), chr(10).join(linhas)
    for nome, d in descritos.items():
        if esperado[nome] == "[chave]":
            assert d not in publicado and d not in log and d not in json.dumps(m), nome
    if tamanho >= 6:                                                      # chave de 1-2 caracteres aparece em qualquer texto; a de 6+ nao
        assert vlm.chave not in publicado and vlm.chave not in log and vlm.chave not in json.dumps(m)


@pytest.mark.parametrize("tamanho", [32, 6, 2, 1])
def test_credencial_contida_no_digest_inserido_direto_no_campo_tambem_sai_chave(tamanho):
    """Mesmo caso sem passar por `describe()`: o digest inserido DIRETO em `started`, com o redator real do cliente."""
    digest = "0123456789abcdef" * 4
    node = _no(VlmFalsoComChaves([digest[9:9 + tamanho]], []), ToolsFalsas())
    node._publish_status({"event": "started", "vlm_pool": [{"nome": "primary", "corpo_sha256": digest}],
                          "amostragem": {"vlm_pool": [{"nome": "primary", "corpo_sha256": digest}]}})
    inicio = node.eventos[0]
    assert inicio["vlm_pool"][0]["corpo_sha256"] == inicio["amostragem"]["vlm_pool"][0]["corpo_sha256"] == "[chave]"


# ------------------------------------------------ #122 (rodada 5): valor de TIPO INESPERADO no campo do digest sai `[chave]`, nunca o valor
_CHAVE_R5 = "chave-sintetica-do-teste-r5-7788"
_CHAVE_NUMERICA_R5 = 123456789012345

CASOS_DIGEST_INESPERADO = {
    "objeto_com_chave": lambda: {"perception_mode": _CHAVE_R5},
    "lista_contendo_o_objeto": lambda: [{"perception_mode": _CHAVE_R5}],
    "inteiro_igual_a_chave_numerica": lambda: _CHAVE_NUMERICA_R5,
    "none": lambda: None,
    "bool_true": lambda: True,
    "bool_false": lambda: False,
    "float": lambda: 1.5,
    "dict_aninhado_em_profundidade": lambda: {"a": {"b": {"c": [{"d": {"e": _CHAVE_R5}}]}}},
    "lista_vazia": lambda: [],
    "objeto_vazio": lambda: {},
}


class _VlmComDigestInesperado(VlmFalsoComChaves):
    """Cliente cujo `describe()` entrega `corpo_sha256` de um TIPO que `describe()` real nunca produz (string 64 hex), nos dois backends: prova que o
    caminho de publicacao do digest nao delega nada ao redator generico. As credenciais configuradas sao a chave sintetica e a numerica."""

    def __init__(self, valor_do_digest, roteiro):
        super().__init__([_CHAVE_R5, str(_CHAVE_NUMERICA_R5)], roteiro)
        self._valor = valor_do_digest

    def describe(self):
        return [{"nome": n, "api_base": "http://x/v1", "model": "m", "chaves": 1, "model_corpo": "m", "extra_body_chaves": [],
                 "corpo_sha256": self._valor()} for n in ("primary", "fallback_0")]


@pytest.mark.parametrize("caso", sorted(CASOS_DIGEST_INESPERADO))
def test_digest_de_tipo_inesperado_sai_chave_no_topico_no_log_e_nos_dois_pools_do_manifest(caso):
    vlm = _VlmComDigestInesperado(CASOS_DIGEST_INESPERADO[caso], [chamada("complete_task", summary="ok", success=True)])
    node = _no(vlm, ToolsFalsas())
    linhas = _logs(node)
    node._run_task("procure pessoas")
    started = node.eventos[0]
    assert started["event"] == "started"
    m = _manifest(node.eventos)
    for onde, pool in (("topico started.vlm_pool", started["vlm_pool"]), ("topico started.amostragem.vlm_pool", started["amostragem"]["vlm_pool"]),
                       ("manifest config.vlm_pool", m["config"]["vlm_pool"]),
                       ("manifest config.amostragem.vlm_pool", m["config"]["amostragem"]["vlm_pool"])):
        assert [b["corpo_sha256"] for b in pool] == ["[chave]", "[chave]"], (caso, onde)
    publicado, log, manifest = json.dumps(node.eventos), chr(10).join(linhas), json.dumps(m)
    for onde, texto in (("topico", publicado), ("log", log), ("manifest", manifest)):
        assert _CHAVE_R5 not in texto and str(_CHAVE_NUMERICA_R5) not in texto, (caso, onde)
    assert "perception_mode\": \"chave" not in publicado        # o objeto inteiro nao foi copiado para o topico


def test_digest_de_tipo_inesperado_inserido_direto_em_started_tambem_sai_chave_inclusive_o_valido_dentro_de_objeto():
    """Sem `describe()`: o evento `started` com o campo em cada forma inesperada. Um digest VALIDO dentro de objeto ou lista tambem sai `[chave]`:
    so uma STRING aprovada pela guarda do digest passa."""
    node = _no(VlmFalsoComChaves([_CHAVE_R5, str(_CHAVE_NUMERICA_R5)], []), ToolsFalsas())
    valido = "0123456789abcdef" * 4
    casos = [{"x": valido}, [valido], (valido,), {"corpo_sha256": valido}, 0, 0.0, "", None]
    for entrada in casos + [f() for f in CASOS_DIGEST_INESPERADO.values()]:
        node.eventos.clear()
        node._publish_status({"event": "started", "vlm_pool": [{"nome": "primary", "corpo_sha256": entrada}],
                              "amostragem": {"vlm_pool": [{"nome": "primary", "corpo_sha256": entrada}]}})
        inicio = node.eventos[0]
        assert inicio["vlm_pool"][0]["corpo_sha256"] == inicio["amostragem"]["vlm_pool"][0]["corpo_sha256"] == "[chave]", repr(entrada)
        assert _CHAVE_R5 not in json.dumps(node.eventos) and str(_CHAVE_NUMERICA_R5) not in json.dumps(node.eventos), repr(entrada)


def test_api_base_model_model_corpo_e_extra_body_chaves_seguem_redigidos_e_o_digest_so_passa_em_ready_e_started():
    """Nao regride a rodada 2: nada alem do digest ganhou excecao, e `finished`/`mission_stats`/`tool_result` redigem o digest."""
    digest = "0123456789abcdef" * 4
    seg = "segredo-longo-0123456789abcdefghijklmnop"
    node = _no(VlmFalsoComChaves(["qx7-sem-relacao-001"], []), ToolsFalsas())
    pool = [{"nome": "primary", "api_base": seg, "model": seg, "chaves": 1, "model_corpo": seg, "extra_body_chaves": [seg], "corpo_sha256": digest}]
    for evento in ("ready", "started"):
        node.eventos.clear()
        node._publish_status({"event": evento, "vlm_pool": pool, "amostragem": {"vlm_pool": pool}})
        for p in (node.eventos[0]["vlm_pool"], node.eventos[0]["amostragem"]["vlm_pool"]):
            assert p[0]["corpo_sha256"] == digest, evento
            assert (p[0]["api_base"], p[0]["model"], p[0]["model_corpo"], p[0]["extra_body_chaves"]) == ("[chave]", "[chave]", "[chave]", ["[chave]"]), evento
    node.eventos.clear()
    node._publish_status({"event": "finished", "vlm_pool": pool, "corpo_sha256": digest})
    node._publish_status({"event": "mission_stats", "vlm_pool": pool, "corpo_sha256": digest})
    node._publish_status({"event": "tool_result", "tool": "hover", "result": json.dumps({"vlm_pool": pool, "corpo_sha256": digest})})
    fim, stats, res = node.eventos
    assert fim["vlm_pool"][0]["corpo_sha256"] == fim["corpo_sha256"] == stats["vlm_pool"][0]["corpo_sha256"] == stats["corpo_sha256"] == "[chave]"
    r = json.loads(res["result"])
    assert r["vlm_pool"][0]["corpo_sha256"] == r["corpo_sha256"] == "[chave]"


def test_remover_a_excecao_do_digest_faz_o_manifest_perder_o_corpo_sha256(monkeypatch):
    """Controle do teste de ponta a ponta: sem `CAMINHOS_DIGEST_LOCAL` o digest sai `[chave]` (o teste da rodada 2 detecta a remocao)."""
    from v2_vlm_drone import v2_vlm_agent_node as modulo
    monkeypatch.setattr(modulo, "CAMINHOS_DIGEST_LOCAL", frozenset())
    vlm = _VlmRealComPool(["chave-primaria-do-teste-001"], [chamada("complete_task", summary="ok", success=True)])
    node = _no(vlm, ToolsFalsas())
    node._run_task("procure pessoas")
    m = _manifest(node.eventos)
    assert {b["corpo_sha256"] for b in m["config"]["vlm_pool"]} == {"[chave]"}



# ------------------------------------------------ #122 (rodada 6): SUBCLASSE de `str` no campo do digest sai `[chave]` ate o manifest
class _VlmComDigestSubclasseDeStr(_VlmComCredencialContidaNoDigest):
    """Cliente REAL cuja credencial do primario (32 caracteres) esta CONTIDA no `corpo_sha256` que o proprio `describe()` calcula, e cujo
    `describe()` devolve esse digest embrulhado numa subclasse de `str` (a do primario e, se `so_primario` for falso, a do fallback tambem). O
    `describe()` real devolve `str` comum: o teste prova que o caminho de publicacao do digest nao confia no que a subclasse diz de si mesma."""

    def __init__(self, classe, roteiro, so_primario=False):
        super().__init__(32, roteiro)
        self._classe, self._so_primario = classe, so_primario

    def describe(self):
        return [{**b, "corpo_sha256": self._classe(b["corpo_sha256"]) if (b["nome"] == "primary" or not self._so_primario) else b["corpo_sha256"]}
                for b in super().describe()]


def _quatro_destinos(node):
    """Roda a missao e devolve os quatro destinos do pool: topico (`started.vlm_pool` e `started.amostragem.vlm_pool`) e os dois pools do manifest
    (`config.vlm_pool` e `config.amostragem.vlm_pool`), mais o texto publicado, o do log e o do manifest inteiro."""
    linhas = _logs(node)
    node._run_task("procure pessoas")
    started = node.eventos[0]
    assert started["event"] == "started"
    m = _manifest(node.eventos)
    destinos = {"topico started.vlm_pool": started["vlm_pool"], "topico started.amostragem.vlm_pool": started["amostragem"]["vlm_pool"],
                "manifest config.vlm_pool": m["config"]["vlm_pool"], "manifest config.amostragem.vlm_pool": m["config"]["amostragem"]["vlm_pool"]}
    return {onde: {b["nome"]: b["corpo_sha256"] for b in pool} for onde, pool in destinos.items()}, \
        {"topico": json.dumps(node.eventos), "log": chr(10).join(linhas), "manifest": json.dumps(m)}


@pytest.mark.parametrize("forma", sorted(FORMAS_SUBCLASSE_STR))
def test_subclasse_de_str_no_digest_sai_chave_no_topico_no_log_e_nos_dois_pools_do_manifest(forma):
    vlm = _VlmComDigestSubclasseDeStr(FORMAS_SUBCLASSE_STR[forma], [chamada("complete_task", summary="ok", success=True)])
    descritos = {b["nome"]: str.__str__(b["corpo_sha256"]) for b in vlm.describe()}
    assert all(type(b["corpo_sha256"]) is not str for b in vlm.describe())                   # a subclasse chega de fato ao redator
    assert vlm.chave in descritos["primary"] and vlm.chave not in descritos["fallback_0"]      # a contencao e REAL, nao injetada
    pools, textos = _quatro_destinos(_no(vlm, ToolsFalsas()))
    for onde, pool in pools.items():
        assert pool == {"primary": "[chave]", "fallback_0": "[chave]"}, (forma, onde)         # qualquer subclasse sai `[chave]`, ate a do fallback
    for onde, texto in textos.items():
        assert vlm.chave not in texto and all(d not in texto for d in descritos.values()), (forma, onde)


@pytest.mark.parametrize("forma", sorted(FORMAS_SUBCLASSE_STR))
def test_so_o_digest_em_subclasse_sai_chave_e_o_digest_str_comum_do_outro_pool_segue_intacto(forma):
    """A guarda e por VALOR: o primario (subclasse, com a credencial contida) sai `[chave]` nos quatro destinos; o fallback, `str` nativa legitima que
    nao contem a credencial, chega intacto ao topico, ao log e aos dois pools do manifest."""
    vlm = _VlmComDigestSubclasseDeStr(FORMAS_SUBCLASSE_STR[forma], [chamada("complete_task", summary="ok", success=True)], so_primario=True)
    descritos = {b["nome"]: str.__str__(b["corpo_sha256"]) for b in vlm.describe()}
    assert type(vlm.describe()[1]["corpo_sha256"]) is str
    pools, textos = _quatro_destinos(_no(vlm, ToolsFalsas()))
    for onde, pool in pools.items():
        assert pool == {"primary": "[chave]", "fallback_0": descritos["fallback_0"]}, (forma, onde)
    for onde, texto in textos.items():
        assert descritos["primary"] not in texto and vlm.chave not in texto, (forma, onde)
        assert descritos["fallback_0"] in texto, (forma, onde)


def test_subclasse_de_str_inserida_direto_em_started_tambem_sai_chave_inclusive_a_que_nao_e_credencial():
    """Sem `describe()`: o evento `started` com o digest em cada subclasse, com o redator real e uma credencial CONTIDA no digest."""
    digest = "0123456789abcdef" * 4
    node = _no(VlmFalsoComChaves([digest[9:41]], []), ToolsFalsas())
    for forma, classe in sorted(FORMAS_SUBCLASSE_STR.items()):
        node.eventos.clear()
        node._publish_status({"event": "started", "vlm_pool": [{"nome": "primary", "corpo_sha256": classe(digest)}],
                              "amostragem": {"vlm_pool": [{"nome": "primary", "corpo_sha256": classe(digest)}]}})
        inicio = node.eventos[0]
        assert inicio["vlm_pool"][0]["corpo_sha256"] == inicio["amostragem"]["vlm_pool"][0]["corpo_sha256"] == "[chave]", forma
        assert digest not in json.dumps(node.eventos) and digest[9:41] not in json.dumps(node.eventos), forma
    node.eventos.clear()                                          # controle: a `str` nativa com a mesma credencial tambem sai `[chave]`
    node._publish_status({"event": "started", "vlm_pool": [{"nome": "primary", "corpo_sha256": digest}]})
    assert node.eventos[0]["vlm_pool"][0]["corpo_sha256"] == "[chave]"


# --------------------------- #122 (rodada 7): a CHAVE configurada (primario ou fallback) em subclasse de `str`; a comparacao e de conteudo nativo
class _VlmComChaveSubclasseDeStr(_VlmRealComPool):
    """Cliente REAL (`describe()` e redator) cujo `corpo_sha256` do backend `onde` e calculado normalmente, e cuja credencial manual desse backend
    (a `api_key` do primario ou a `api_keys` do `VlmBackend` do fallback) e uma subclasse de `str` com `__contains__`/`__eq__`/`__str__` que mentem.
    `relacionada=True`: a chave CONTEM o digest nativo do backend (o caso que o Codex reproduziu); `False`: chave sem relacao com nenhum digest."""

    def __init__(self, classe, onde, roteiro, relacionada=True):
        from dataclasses import replace
        from v2_vlm_drone.vlm_client import VlmClient
        digest = {b["nome"]: b["corpo_sha256"] for b in _VlmRealComPool(["fixture-primary-unrelated"], []).describe()}[onde]
        texto = "fixture-" + digest + "-suffix" if relacionada else "fixture-sem-relacao-nenhuma-0001"
        chave = classe(texto)
        assert type(chave) is not str and (not relacionada or digest in texto)
        super().__init__(["fixture-primary-unrelated"], roteiro)
        config = self._real.config
        if onde == "primary":
            config = replace(config, api_key=chave)
        else:
            config = replace(config, fallbacks=(replace(config.fallbacks[0], api_keys=(chave,)),))
        self._real = VlmClient(config)
        assert {b["nome"]: b["corpo_sha256"] for b in self._real.describe()}[onde] == digest and type(digest) is str   # o digest nao depende da chave
        self.onde, self.digest, self.texto_chave = onde, digest, texto


@pytest.mark.parametrize("onde", ["primary", "fallback_0"])
@pytest.mark.parametrize("forma", sorted(FORMAS_CHAVE_SUBCLASSE))
def test_chave_subclasse_de_str_que_contem_o_digest_sai_chave_nos_quatro_destinos_e_o_outro_digest_segue_intacto(forma, onde):
    vlm = _VlmComChaveSubclasseDeStr(FORMAS_CHAVE_SUBCLASSE[forma], onde, [chamada("complete_task", summary="ok", success=True)])
    descritos = {b["nome"]: b["corpo_sha256"] for b in vlm.describe()}
    outro = "fallback_0" if onde == "primary" else "primary"
    pools, textos = _quatro_destinos(_no(vlm, ToolsFalsas()))
    for destino, pool in pools.items():
        assert pool == {onde: "[chave]", outro: descritos[outro]}, (forma, onde, destino)       # o digest legitimo do outro backend chega intacto
    for destino, texto in textos.items():
        assert descritos[onde] not in texto and vlm.texto_chave not in texto, (forma, onde, destino)
        assert descritos[outro] in texto, (forma, onde, destino)
    print(forma, onde, pools["topico started.vlm_pool"])


@pytest.mark.parametrize("onde", ["primary", "fallback_0"])
@pytest.mark.parametrize("forma", sorted(FORMAS_CHAVE_SUBCLASSE))
def test_chave_subclasse_de_str_sem_relacao_com_o_digest_nao_redige_nenhum_digest_legitimo(forma, onde):
    """Controle contra redacao a toa: uma chave em subclasse que diz `in`/`==` sempre verdadeiro nao tem relacao de CONTEUDO com o digest."""
    vlm = _VlmComChaveSubclasseDeStr(FORMAS_CHAVE_SUBCLASSE[forma], onde, [chamada("complete_task", summary="ok", success=True)], relacionada=False)
    descritos = {b["nome"]: b["corpo_sha256"] for b in vlm.describe()}
    pools, textos = _quatro_destinos(_no(vlm, ToolsFalsas()))
    for destino, pool in pools.items():
        assert pool == descritos, (forma, onde, destino)
    for destino, texto in textos.items():
        assert all(d in texto for d in descritos.values()) and vlm.texto_chave not in texto, (forma, onde, destino)
