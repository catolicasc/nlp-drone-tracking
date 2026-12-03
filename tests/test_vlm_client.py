"""VlmClient: telemetria por TENTATIVA (issue #33, C11) contra um servidor HTTP local fake.

Puro (stdlib): nao precisa de ROS nem de rede externa.
"""

from __future__ import annotations

import json
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2_ws" / "src" / "v2_vlm_drone"))

from v2_vlm_drone.vlm_client import VlmClient, VlmClientError, VlmConfig  # noqa: E402

OK_BODY = {"choices": [{"message": {"role": "assistant", "content": "ok"}}]}


class FakeServer:
    """Responde conforme um roteiro (lista de (status, corpo|None, atraso_s)); registra cabecalhos recebidos."""

    def __init__(self, roteiro):
        self.roteiro = list(roteiro)
        self.requisicoes: list[dict] = []
        outer = self

        class H(BaseHTTPRequestHandler):
            def do_POST(self):  # noqa: N802
                n = int(self.headers.get("Content-Length", 0))
                corpo = json.loads(self.rfile.read(n) or b"{}")
                outer.requisicoes.append({"auth": self.headers.get("Authorization"), "body": corpo})
                status, resp, atraso = outer.roteiro.pop(0) if outer.roteiro else (200, OK_BODY, 0)
                time.sleep(atraso)
                self.send_response(status)
                self.send_header("Content-Type", "application/json")
                self.end_headers()
                if isinstance(resp, (dict, list)):
                    resp = json.dumps(resp)
                self.wfile.write((resp or "").encode())

            def log_message(self, *a):  # silencioso
                pass

        self.srv = ThreadingHTTPServer(("127.0.0.1", 0), H)
        self.url = f"http://127.0.0.1:{self.srv.server_address[1]}/v1"
        threading.Thread(target=self.srv.serve_forever, daemon=True).start()

    def close(self):
        self.srv.shutdown()
        self.srv.server_close()


@pytest.fixture()
def fake():
    servers = []

    def make(roteiro):
        s = FakeServer(roteiro)
        servers.append(s)
        return s

    yield make
    for s in servers:
        s.close()


def cliente(url, timeout=5.0):
    return VlmClient(VlmConfig(api_base=url, api_key="chave-de-teste", model="m", timeout_sec=timeout))


MSG = [{"role": "user", "content": "oi"}]


def test_tentativas_com_http_400_e_depois_sucesso_contam_duas(fake):
    """C11: a 1a tentativa (HTTP 400, sem suporte a tools) e a 2a (JSON ok) sao duas chamadas, duas latencias."""
    s = fake([(400, {"error": "does not support tools"}, 0.0), (200, OK_BODY, 0.0)])
    c = cliente(s.url)
    with pytest.raises(VlmClientError, match="HTTP 400"):
        c.chat(MSG, tools=[{"type": "function"}])
    c.chat(MSG)
    assert c.calls == 2 and len(c.latencies_ms) == 2
    assert [a["outcome"] for a in c.attempts] == ["http_400", "ok"]
    st = c.stats()
    assert st["vlm_calls"] == 2 and st["vlm_errors"] == {"http_400": 1}


def test_tipo_de_chamada_planejamento_x_visao(fake):
    s = fake([])
    c = cliente(s.url)
    c.chat(MSG)
    c.chat(MSG, kind="visao")
    c.chat(MSG, kind="visao")
    st = c.stats()
    assert (st["vlm_calls_planning"], st["vlm_calls_vision"]) == (1, 2)
    assert len(st["vlm_latencies_vision_ms"]) == 2 and len(st["vlm_latencies_ms"]) == 3
    c.reset_stats()
    assert c.stats()["vlm_calls"] == 0 and c.attempts == []


@pytest.mark.parametrize("roteiro,desfecho", [
    ([(200, "isto nao e json", 0.0)], "resposta_nao_json"),
    ([(200, {"sem": "choices"}, 0.0)], "resposta_invalida"),
    ([(200, {"choices": []}, 0.0)], "resposta_invalida"),
    ([(500, {"error": "boom"}, 0.0)], "http_500"),
    ([(429, {"error": "quota"}, 0.0)], "http_429"),
])
def test_falhas_entram_na_telemetria_com_desfecho(fake, roteiro, desfecho):
    c = cliente(fake(roteiro).url)
    with pytest.raises(VlmClientError):
        c.chat(MSG)
    assert c.calls == 1 and c.attempts[0]["outcome"] == desfecho


def test_timeout_conta_como_tentativa(fake):
    c = cliente(fake([(200, OK_BODY, 1.5)]).url, timeout=0.3)
    with pytest.raises(VlmClientError):
        c.chat(MSG)
    assert c.calls == 1 and c.attempts[0]["outcome"] == "timeout" and c.attempts[0]["ms"] >= 250


def test_conexao_recusada_conta_como_url_error():
    c = cliente("http://127.0.0.1:9/v1", timeout=1.0)  # porta 9 (discard): ninguem escutando
    with pytest.raises(VlmClientError):
        c.chat(MSG)
    assert c.calls == 1 and c.attempts[0]["outcome"] == "url_error"
