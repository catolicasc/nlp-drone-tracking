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

from v2_vlm_drone.status_events import ERRO_TIPO_INFRA_VLM  # noqa: E402
from v2_vlm_drone.vlm_client import (  # noqa: E402
    DESFECHO_TIMEOUT, DESFECHO_URL_ERROR, PrazoMissaoExcedido, VlmRequisicaoError, VlmBackend, VlmClient, VlmClientError, VlmConfig, VlmIndisponivelError,
    DESFECHO_COTA, eh_desfecho_indisponivel, eh_desfecho_infra, redigir_segredos, corpo_fixo, hash_corpo_fixo, digest_local_valido, validar_extra_body,
)

OK_BODY = {"choices": [{"message": {"role": "assistant", "content": "ok"}}]}


class FakeServer:
    """Responde conforme um roteiro (lista de (status, corpo|None, atraso_s)); registra cabecalhos recebidos."""

    def __init__(self, roteiro=(), regra=None):
        self.roteiro = list(roteiro)
        self.regra = regra  # (token, corpo) -> (status, resp, atraso[, cabecalhos]); vence o roteiro
        self.requisicoes: list[dict] = []
        outer = self

        class H(BaseHTTPRequestHandler):
            def do_POST(self):  # noqa: N802
                n = int(self.headers.get("Content-Length", 0))
                corpo = json.loads(self.rfile.read(n) or b"{}")
                auth = self.headers.get("Authorization") or ""
                outer.requisicoes.append({"auth": auth, "body": corpo})
                if outer.regra:
                    r = outer.regra(auth.removeprefix("Bearer "), corpo)
                else:
                    r = outer.roteiro.pop(0) if outer.roteiro else (200, OK_BODY, 0)
                status, resp, atraso, *resto = r
                time.sleep(atraso)
                self.send_response(status)
                for k, v in (resto[0] if resto else {}).items():
                    self.send_header(k, v)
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

    def make(roteiro=(), regra=None):
        s = FakeServer(roteiro, regra)
        servers.append(s)
        return s

    yield make
    for s in servers:
        s.close()


def cliente(url, timeout=5.0):
    """Sem retentativa de infra (issue #62): estes testes medem UMA tentativa; o backoff tem testes proprios."""
    return VlmClient(VlmConfig(api_base=url, api_key="chave-de-teste", model="m", timeout_sec=timeout, infra_retentativas=0))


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


# ---------------------------------------------------------------- pool de chaves e fallback (issue #38)

class Relogio:
    """Relogio e sleep falsos: a quarentena e o backoff ficam deterministicos e sem espera real."""

    def __init__(self):
        self.t = 1000.0
        self.dormiu: list[float] = []

    def agora(self):
        return self.t

    def dorme(self, s):
        self.dormiu.append(s)
        self.t += s


def pool(url, chaves, *, fallbacks=(), rel=None, quarentena=300.0, eventos=None, model="gemini-x"):
    rel = rel or Relogio()
    cfg = VlmConfig(
        api_base=url, api_key=chaves[0], model=model, timeout_sec=5.0, api_keys_extra=tuple(chaves[1:]),
        fallbacks=tuple(fallbacks), quarantine_s=quarentena, backoff_s=0.5, backoff_max_s=2.0,
    )
    c = VlmClient(cfg, sleep=rel.dorme, clock=rel.agora, on_event=(eventos.append if eventos is not None else None))
    return c, rel


def esgotada(chaves_ruins, status=429):
    """Servidor onde as chaves em `chaves_ruins` recebem `status`; as demais, 200."""
    return lambda tok, corpo: (status, {"error": {"message": f"quota exceeded for {tok}"}}, 0) if tok in chaves_ruins else (200, OK_BODY, 0)


@pytest.mark.parametrize("status", [429, 401])
def test_pool_429_ou_401_rotaciona_para_a_proxima_chave_com_backoff(fake, status):
    srv = fake(regra=esgotada({"KEY-A"}, status))
    c, rel = pool(srv.url, ["KEY-A", "KEY-B", "KEY-C"])
    c.chat(MSG)
    assert [r["auth"] for r in srv.requisicoes] == ["Bearer KEY-A", "Bearer KEY-B"]
    assert [(a["key"], a["outcome"]) for a in c.attempts] == [(0, f"http_{status}"), (1, "ok")]
    assert rel.dormiu == [0.5]  # backoff curto entre a chave rejeitada e a proxima
    st = c.stats()
    assert st["vlm_trocas_chave"] == 1 and st["vlm_trocas_backend"] == 0 and st["vlm_backend_trocado"] is False
    assert st["vlm_backend_usado"] == "primary" and st["vlm_chaves_usadas"] == [1]
    assert st["vlm_erros_por_chave"] == {"primary:0": {f"http_{status}": 1}} and st["vlm_calls"] == 2


def test_pool_chave_rejeitada_fica_em_quarentena_e_volta_depois_de_n_minutos(fake):
    srv = fake(regra=esgotada({"KEY-A"}))
    eventos: list = []
    c, rel = pool(srv.url, ["KEY-A", "KEY-B"], quarentena=300.0, eventos=eventos)
    c.chat(MSG)
    assert c.chaves_em_quarentena() == {"primary:0": 299.5}  # 300 s menos o backoff de 0,5 s ja dormido
    srv.requisicoes.clear()
    c.chat(MSG)
    c.chat(MSG)
    assert [r["auth"] for r in srv.requisicoes] == ["Bearer KEY-B", "Bearer KEY-B"]  # nem tenta a chave esgotada
    # passados 300 s a chave A fica elegivel; como a B continua boa e e a "sticky", a A so volta quando a B falhar
    rel.t += 301
    assert c.chaves_em_quarentena() == {}
    srv.regra = esgotada({"KEY-B"})
    srv.requisicoes.clear()
    c.chat(MSG)
    assert [r["auth"] for r in srv.requisicoes] == ["Bearer KEY-B", "Bearer KEY-A"]
    assert [e["tipo"] for e in eventos] == ["chave_trocada", "chave_trocada"]
    assert eventos[0] == {"tipo": "chave_trocada", "backend": "primary", "de": 0, "para": 1, "http": 429}


def test_pool_retry_after_maior_que_a_quarentena_prevalece(fake):
    srv = fake(regra=lambda tok, b: (429, {"error": "x"}, 0, {"Retry-After": "900"}) if tok == "KEY-A" else (200, OK_BODY, 0))
    c, _ = pool(srv.url, ["KEY-A", "KEY-B"], quarentena=60.0)
    c.chat(MSG)
    assert c.chaves_em_quarentena() == {"primary:0": 899.5}


def test_pool_todas_429_vai_para_o_fallback_e_registra_a_troca(fake):
    primario = fake(regra=esgotada({"KEY-A", "KEY-B"}))
    reserva = fake(regra=lambda tok, b: (200, {"choices": [{"message": {"role": "assistant", "content": "da reserva"}}]}, 0))
    fb = VlmBackend(nome="fallback_0", api_base=reserva.url, api_keys=("OPENAI-KEY",), model="gpt-4o-mini", timeout_sec=5.0)
    eventos: list = []
    c, rel = pool(primario.url, ["KEY-A", "KEY-B"], fallbacks=[fb], eventos=eventos)
    r = c.chat(MSG, kind="visao")
    assert VlmClient.assistant_message(r)["content"] == "da reserva"
    # o fallback recebeu o MODELO do fallback e a chave do fallback (nao as do pool)
    assert reserva.requisicoes[0]["auth"] == "Bearer OPENAI-KEY" and reserva.requisicoes[0]["body"]["model"] == "gpt-4o-mini"
    assert [q["body"]["model"] for q in primario.requisicoes] == ["gemini-x", "gemini-x"]
    st = c.stats()
    assert st["vlm_backend_trocado"] is True and st["vlm_backend_usado"] == "fallback_0"
    assert st["vlm_modelos_usados"] == ["gpt-4o-mini"] and st["vlm_trocas_backend"] == 1 and st["vlm_trocas_chave"] == 1
    assert st["vlm_calls"] == 3 and st["vlm_calls_vision"] == 3
    assert [a["outcome"] for a in c.attempts] == ["http_429", "http_429", "ok"]
    tipos = [e["tipo"] for e in eventos]
    assert tipos == ["chave_trocada", "backend_trocado"]  # nunca silencioso
    assert eventos[1]["para"] == "fallback_0" and eventos[1]["modelo"] == "gpt-4o-mini"
    # as chamadas seguintes vao direto ao fallback (chaves do pool em quarentena) sem novo 429
    primario.requisicoes.clear()
    c.chat(MSG)
    assert primario.requisicoes == [] and len(reserva.requisicoes) == 2 and [e["tipo"] for e in eventos] == tipos
    # quarentena vencida e primario voltou: o retorno tambem e anunciado
    primario.regra = lambda tok, b: (200, OK_BODY, 0)
    rel.t += 301
    c.chat(MSG)
    assert c.attempts[-1]["backend"] == "primary" and eventos[-1]["tipo"] == "backend_trocado" and eventos[-1]["para"] == "primary"


def test_pool_e_fallback_esgotados_falham_com_erro_claro_sem_vazar_chaves(fake):
    primario = fake(regra=esgotada({"KEY-A", "KEY-B"}, 429))
    reserva = fake(regra=esgotada({"OPENAI-KEY"}, 401))
    fb = VlmBackend(nome="fallback_0", api_base=reserva.url, api_keys=("OPENAI-KEY",), model="gpt-4o-mini", timeout_sec=5.0)
    c, _ = pool(primario.url, ["KEY-A", "KEY-B"], fallbacks=[fb])
    with pytest.raises(VlmClientError) as exc:
        c.chat(MSG)
    msg = str(exc.value)
    assert "HTTP 401" in msg and "pool esgotado apos 3 tentativa(s)" in msg
    # o provedor ecoou a chave no corpo do erro: nada disso pode sair em mensagem, stats, repr ou eventos
    for segredo in ("KEY-A", "KEY-B", "OPENAI-KEY"):
        assert segredo not in msg
        assert segredo not in json.dumps(c.stats()) and segredo not in repr(c.config) and segredo not in repr(c._backends)
        assert segredo not in json.dumps(c.eventos_pool)
    # com tudo em quarentena e sem tentativas possiveis, o erro diz isso
    with pytest.raises(VlmClientError, match="todas as chaves.*quarentena"):
        c.chat(MSG)


def test_pool_so_rotaciona_em_429_e_401_outros_erros_sobem_sem_trocar_de_chave(fake):
    for status in (400, 403, 404):  # 5xx e infra: retenta e rotaciona (issue #62, testes abaixo)
        srv = fake(regra=lambda tok, b, s=status: (s, {"error": "x"}, 0))
        c, rel = pool(srv.url, ["KEY-A", "KEY-B"])
        with pytest.raises(VlmClientError, match=f"HTTP {status}"):
            c.chat(MSG)
        assert len(srv.requisicoes) == 1 and rel.dormiu == [] and c.chaves_em_quarentena() == {}


def test_backoff_cresce_e_tem_teto(fake):
    srv = fake(regra=esgotada({"K1", "K2", "K3", "K4"}))
    c, rel = pool(srv.url, ["K1", "K2", "K3", "K4", "K5"])
    c.chat(MSG)
    assert rel.dormiu == [0.5, 1.0, 2.0, 2.0]  # 0,5 -> 1 -> 2 -> teto de 2 s


def test_quarentena_persiste_entre_missoes_mas_a_telemetria_zera(fake):
    srv = fake(regra=esgotada({"KEY-A"}))
    c, _ = pool(srv.url, ["KEY-A", "KEY-B"])
    c.chat(MSG)
    c.reset_stats()  # nova missao
    assert c.calls == 0 and c.stats()["vlm_trocas_chave"] == 0 and c.eventos_pool == []
    assert c.chaves_em_quarentena() == {"primary:0": 299.5}


# ---------------------------------------------------------------- configuracao por ambiente
ENV_LIMPO = ("LVLM_API_KEY", "LVLM_API_KEYS_EXTRA", "LVLM_API_BASE", "LVLM_MODEL", "LVLM_FALLBACKS", "OPENAI_API_KEY",
             "OPENAI_API_BASE", "OPENAI_MODEL", "LVLM_KEY_QUARANTINE_S", "LVLM_KEY_BACKOFF_S", "LVLM_EXTRA_BODY",
             "LVLM_MAX_TOKENS", "LVLM_TIMEOUT_S", "MINHA_CHAVE_RESERVA", "LVLM_INFRA_RETRIES", "LVLM_INFRA_BACKOFF_S")


@pytest.fixture()
def env(monkeypatch):
    for k in ENV_LIMPO:
        monkeypatch.delenv(k, raising=False)
    return monkeypatch


def test_from_env_monta_o_pool_com_extras_sem_vazios_nem_duplicatas(env):
    env.setenv("LVLM_API_KEY", "k1")
    env.setenv("LVLM_API_KEYS_EXTRA", " k2, ,k3,k1 ,k2")
    env.setenv("LVLM_API_BASE", "https://gen.example/v1/")
    env.setenv("LVLM_MODEL", "gemini-2.5-flash")
    env.setenv("LVLM_KEY_QUARANTINE_S", "120")
    c = VlmClient.from_env()
    assert c._backends[0].api_keys == ("k1", "k2", "k3") and c.config.quarantine_s == 120.0
    d = c.describe()
    assert d == [{"nome": "primary", "api_base": "https://gen.example/v1", "model": "gemini-2.5-flash", "chaves": 3,
                  "model_corpo": "gemini-2.5-flash", "extra_body_chaves": [], "corpo_sha256": d[0]["corpo_sha256"]}]  # metadados do corpo e hash da parte fixa (#122)
    assert c.model == "gemini-2.5-flash" and len(c._backends) == 1  # sem fallback configurado


def test_from_env_fallback_openai_so_quando_o_principal_e_outro(env):
    env.setenv("LVLM_API_KEY", "local")
    env.setenv("LVLM_API_BASE", "http://127.0.0.1:8000/v1")
    env.setenv("OPENAI_API_KEY", "sk-reserva")
    env.setenv("OPENAI_MODEL", "gpt-4.1-mini")
    c = VlmClient.from_env()
    assert [b.nome for b in c._backends] == ["primary", "fallback_0"]
    fb = c._backends[1]
    assert (fb.api_base, fb.model, fb.api_keys) == ("https://api.openai.com/v1", "gpt-4.1-mini", ("sk-reserva",))
    assert fb.extra_body is None  # o extra_body do vLLM local nao vaza para o fallback
    # legado: sem LVLM_API_KEY, OPENAI_API_KEY e o principal e nao ha fallback duplicado
    env.delenv("LVLM_API_KEY")
    c2 = VlmClient.from_env()
    assert len(c2._backends) == 1 and c2._backends[0].api_keys == ("sk-reserva",)


def test_from_env_lista_json_de_fallbacks_com_api_key_env(env):
    env.setenv("LVLM_API_KEY", "k1")
    env.setenv("MINHA_CHAVE_RESERVA", "r1,r2")
    env.setenv("LVLM_FALLBACKS", json.dumps([
        {"api_base": "https://b.example/v1", "model": "modelo-b", "api_key_env": "MINHA_CHAVE_RESERVA", "max_tokens": 500},
        {"model": "modelo-c", "api_key": "c1"},
    ]))
    c = VlmClient.from_env()
    assert [b.nome for b in c._backends] == ["primary", "fallback_0", "fallback_1"]
    assert c._backends[1].api_keys == ("r1", "r2") and c._backends[1].max_tokens == 500
    assert c._backends[2].api_base == "https://api.openai.com/v1" and c._backends[2].model == "modelo-c"
    assert "r1" not in repr(c._backends[1]) and "c1" not in repr(c._backends[2])


@pytest.mark.parametrize("valor,trecho", [
    ("nao e json", "LVLM_FALLBACKS não é JSON"),
    ('{"a": 1}', "lista JSON"),
    ('["x"]', "não é um objeto"),
    ('[{"model": "m"}]', "sem chave"),
    ('[{"model": "m", "api_key_env": "VAZIA_XYZ"}]', "sem chave"),
])
def test_from_env_fallbacks_invalidos_falham_cedo(env, valor, trecho):
    env.setenv("LVLM_API_KEY", "k1")
    env.setenv("LVLM_FALLBACKS", valor)
    with pytest.raises(VlmClientError, match=trecho):
        VlmClient.from_env()


def test_from_env_sem_nenhuma_chave_falha(env):
    with pytest.raises(VlmClientError, match="LVLM_API_KEY ou OPENAI_API_KEY"):
        VlmClient.from_env()


# ---------------------------------------------------------------- 5xx/timeout: retentativa, rotacao, infra_vlm (issue #62)

def pool_infra(url, chaves, *, fallbacks=(), retentativas=3, eventos=None, timeout=5.0):
    rel = Relogio()
    cfg = VlmConfig(
        api_base=url, api_key=chaves[0], model="gemini-x", timeout_sec=timeout, api_keys_extra=tuple(chaves[1:]),
        fallbacks=tuple(fallbacks), backoff_s=0.5, backoff_max_s=2.0,
        infra_retentativas=retentativas, infra_backoff_s=2.0, infra_backoff_max_s=30.0,
    )
    return VlmClient(cfg, sleep=rel.dorme, clock=rel.agora, on_event=(eventos.append if eventos is not None else None)), rel


def indisponivel(tok_ruins, status=503):
    return lambda tok, corpo: (status, {"error": {"status": "UNAVAILABLE"}}, 0) if tok in tok_ruins else (200, OK_BODY, 0)


def test_503_e_retentado_na_mesma_chave_com_backoff_2_4_8_e_depois_responde(fake):
    srv = fake([(503, {"error": "high demand"}, 0), (503, {"error": "high demand"}, 0), (200, OK_BODY, 0)])
    eventos: list = []
    c, rel = pool_infra(srv.url, ["KEY-A", "KEY-B"], eventos=eventos)
    c.chat(MSG)
    assert [r["auth"] for r in srv.requisicoes] == ["Bearer KEY-A"] * 3  # nao trocou de chave
    assert rel.dormiu == [2.0, 4.0]
    assert [(a["key"], a["outcome"]) for a in c.attempts] == [(0, "http_503"), (0, "http_503"), (0, "ok")]
    st = c.stats()
    assert st["vlm_errors"] == {"http_503": 2} and st["vlm_trocas_chave"] == 0 and st["vlm_calls"] == 3
    assert [e["tipo"] for e in eventos] == ["retentativa", "retentativa"] and eventos[0]["espera_s"] == 2.0


def test_backoff_de_infra_chega_a_8s_com_tres_retentativas(fake):
    srv = fake(regra=indisponivel({"KEY-A"}))
    c, rel = pool_infra(srv.url, ["KEY-A"])
    with pytest.raises(VlmIndisponivelError):
        c.chat(MSG)
    assert rel.dormiu == [2.0, 4.0, 8.0] and len(srv.requisicoes) == 4  # 1 tentativa + 3 retentativas


def test_503_persistente_rotaciona_a_chave_sem_quarentena(fake):
    srv = fake(regra=indisponivel({"KEY-A"}))
    eventos: list = []
    c, rel = pool_infra(srv.url, ["KEY-A", "KEY-B"], eventos=eventos)
    c.chat(MSG)
    assert [r["auth"] for r in srv.requisicoes] == ["Bearer KEY-A"] * 4 + ["Bearer KEY-B"]
    assert c.chaves_em_quarentena() == {}  # 5xx nao diz nada sobre a chave
    st = c.stats()
    assert st["vlm_trocas_chave"] == 1 and st["vlm_erros_por_chave"] == {"primary:0": {"http_503": 4}}
    assert st["vlm_chaves_usadas"] == [1]
    assert [e["tipo"] for e in eventos].count("retentativa") == 3 and eventos[-1]["tipo"] == "chave_trocada"
    assert eventos[-1]["motivo"] == "http_503"


def test_503_em_todas_as_chaves_vai_para_o_backend_de_fallback_e_registra(fake):
    prim, fb = fake(regra=indisponivel({"KEY-A"})), fake([])
    fallback = VlmBackend(nome="fallback_0", api_base=fb.url, api_keys=("FB-1",), model="gpt-x", timeout_sec=5.0)
    eventos: list = []
    c, _ = pool_infra(prim.url, ["KEY-A"], fallbacks=[fallback], eventos=eventos)
    c.chat(MSG)
    st = c.stats()
    assert st["vlm_backend_trocado"] is True and st["vlm_trocas_backend"] == 1 and st["vlm_backend_usado"] == "fallback_0"
    assert st["vlm_errors"] == {"http_503": 4}
    assert any(e["tipo"] == "backend_trocado" for e in eventos)


def test_tudo_indisponivel_sobe_vlm_indisponivel_com_o_tipo_e_sem_vazar_chave(fake):
    prim = fake(regra=indisponivel({"KEY-A", "KEY-B"}, 503))
    c, _ = pool_infra(prim.url, ["KEY-A", "KEY-B"], retentativas=1)
    with pytest.raises(VlmIndisponivelError) as ei:
        c.chat(MSG)
    assert ei.value.tipo == "http_503" and isinstance(ei.value, VlmClientError)
    assert "KEY-A" not in str(ei.value) and "KEY-B" not in str(ei.value)
    assert [a["outcome"] for a in c.attempts] == ["http_503"] * 4  # (1 + 1 retentativa) x 2 chaves
    assert c.stats()["vlm_errors"] == {"http_503": 4}


def test_timeout_de_rede_tambem_e_retentado_e_vira_indisponivel(fake):
    c, rel = pool_infra(fake([(200, OK_BODY, 1.0)] * 3).url, ["KEY-A"], retentativas=1, timeout=0.2)
    with pytest.raises(VlmIndisponivelError) as ei:
        c.chat(MSG)
    assert ei.value.tipo == "timeout" and [a["outcome"] for a in c.attempts] == ["timeout", "timeout"]
    assert rel.dormiu == [2.0]


def test_conexao_recusada_e_infra_url_error():
    c, _ = pool_infra("http://127.0.0.1:9/v1", ["KEY-A"], retentativas=1, timeout=1.0)
    with pytest.raises(VlmIndisponivelError) as ei:
        c.chat(MSG)
    assert ei.value.tipo == "url_error"


def test_http_400_nao_e_infra_nem_e_retentado(fake):
    srv = fake([(400, {"error": "does not support tools"}, 0)])
    c, rel = pool_infra(srv.url, ["KEY-A", "KEY-B"])
    with pytest.raises(VlmClientError, match="HTTP 400") as ei:
        c.chat(MSG)
    assert not isinstance(ei.value, VlmIndisponivelError) and rel.dormiu == [] and len(srv.requisicoes) == 1


def test_429_com_outra_chave_respondendo_nao_e_infra_e_so_rotaciona(fake):
    srv = fake(regra=esgotada({"KEY-A"}, 429))
    c, _ = pool_infra(srv.url, ["KEY-A", "KEY-B"])
    assert c.chat(MSG) == OK_BODY                       # a rotacao resolveu: nada a classificar
    assert [a["outcome"] for a in c.attempts] == ["http_429", "ok"]


def test_esgotar_o_pool_por_429_e_vlm_indisponivel_http_429_e_nao_erro_comum(fake):
    """#123: o pool (2 chaves) todo em 429 antes era `VlmClientError` puro e o agente o gravava como `event=error` sem `erro_tipo`."""
    srv = fake(regra=esgotada({"KEY-A", "KEY-B"}, 429))
    c, _ = pool_infra(srv.url, ["KEY-A", "KEY-B"])
    with pytest.raises(VlmIndisponivelError) as ei:
        c.chat(MSG)
    assert ei.value.tipo == DESFECHO_COTA == "http_429" and len(srv.requisicoes) == 2
    assert "VLM HTTP 429" in str(ei.value) and "pool esgotado apos 2 tentativa(s)" in str(ei.value)   # texto da regra legada do manifest
    assert isinstance(ei.value, VlmClientError)         # quem capturava VlmClientError continua capturando


def test_primario_e_fallback_em_429_como_na_c02_vira_indisponivel_http_429(fake):
    """Forma exata da c02 (run_016_4): 1 chave no primario + 1 no fallback, ambos 429 -> 2 tentativas, quarentena nos dois."""
    primario = fake(regra=esgotada({"KEY-A"}, 429))
    reserva = fake(regra=esgotada({"OPENAI-KEY"}, 429))
    fb = VlmBackend(nome="fallback_0", api_base=reserva.url, api_keys=("OPENAI-KEY",), model="gpt-5-mini", timeout_sec=5.0)
    c, _ = pool_infra(primario.url, ["KEY-A"], fallbacks=[fb])
    with pytest.raises(VlmIndisponivelError, match=r"pool esgotado apos 2 tentativa\(s\); quarentena: \['fallback_0:0', 'primary:0'\]") as ei:
        c.chat(MSG)
    assert ei.value.tipo == "http_429" and c.stats()["vlm_errors"] == {"http_429": 2}


def test_fallback_glm_zai_429_do_primario_e_resposta_com_imagem_e_campos_extras(fake):
    """Emenda 1 (#124): o fallback do caminho `OPENAI_*` aponta para a Z.ai (GLM de visao, API OpenAI-compativel). Double com a FORMA da Z.ai:
    erro `{"error": {"code", "message"}}` e resposta com `reasoning_content`, `usage` detalhado e `finish_reason`. Nada disso exige mudanca no cliente."""
    primario = fake(regra=esgotada({"KEY-A"}, 429))
    zai_ok = {"id": "x", "model": "glm-4.6v", "choices": [{"index": 0, "finish_reason": "stop", "message": {
        "role": "assistant", "content": "vermelha e verde", "reasoning_content": "..."}}],
        "usage": {"prompt_tokens": 80, "completion_tokens": 20, "total_tokens": 100, "completion_tokens_details": {"reasoning_tokens": 5}}}
    reserva = fake(regra=lambda tok, b: (200, zai_ok, 0))
    fb = VlmBackend(nome="fallback_0", api_base=reserva.url, api_keys=("ZAI-KEY",), model="glm-4.6v", timeout_sec=5.0)
    c, _ = pool(primario.url, ["KEY-A"], fallbacks=[fb])
    imagem = [{"role": "user", "content": [{"type": "text", "text": "cores?"},
                                           {"type": "image_url", "image_url": {"url": "data:image/png;base64,AAAA"}}]}]
    r = c.chat(imagem, kind="visao")
    assert VlmClient.assistant_message(r)["content"] == "vermelha e verde"
    req = reserva.requisicoes[0]
    assert req["auth"] == "Bearer ZAI-KEY" and req["body"]["model"] == "glm-4.6v"
    assert req["body"]["messages"][0]["content"][1] == {"type": "image_url", "image_url": {"url": "data:image/png;base64,AAAA"}}   # imagem base64 intacta
    assert c.stats()["vlm_modelos_usados"] == ["glm-4.6v"] and c.stats()["vlm_backend_trocado"] is True
    assert [b["model"] for b in c.describe()] == ["gemini-x", "glm-4.6v"]


def test_zai_429_por_saldo_sem_retry_after_e_esgotamento_do_pool_como_na_c02(fake):
    """Z.ai 429 (codigos 1113 saldo / 1302 e 1305 taxa) tem corpo `{"error": {...}}` sem `Retry-After`: mesma rotacao/quarentena do 429 da OpenAI."""
    corpo = {"error": {"code": "1113", "message": "Insufficient balance or no resource package."}}
    primario = fake(regra=lambda tok, b: (429, corpo, 0))
    reserva = fake(regra=lambda tok, b: (429, corpo, 0))
    fb = VlmBackend(nome="fallback_0", api_base=reserva.url, api_keys=("ZAI-KEY",), model="glm-4.6v", timeout_sec=5.0)
    c, _ = pool_infra(primario.url, ["KEY-A"], fallbacks=[fb])
    with pytest.raises(VlmIndisponivelError) as ei:
        c.chat(MSG)
    assert ei.value.tipo == "http_429" and c.stats()["vlm_errors"] == {"http_429": 2}
    assert "Insufficient" not in str(ei.value)                 # so nomes de campo, nunca o texto do provedor


def test_quarentena_total_por_429_de_missao_anterior_tambem_e_indisponivel(fake):
    srv = fake(regra=esgotada({"KEY-A", "KEY-B"}, 429))
    c, _ = pool_infra(srv.url, ["KEY-A", "KEY-B"])
    with pytest.raises(VlmIndisponivelError):
        c.chat(MSG)
    c.reset_stats()                                     # nova missao: a quarentena persiste, sem nenhuma tentativa
    n = len(srv.requisicoes)
    with pytest.raises(VlmIndisponivelError, match="todas as chaves.*quarentena") as ei:
        c.chat(MSG)
    assert ei.value.tipo == "http_429" and len(srv.requisicoes) == n and c.attempts == []


def test_pool_esgotado_so_por_401_continua_erro_comum_de_configuracao(fake):
    srv = fake(regra=esgotada({"KEY-A", "KEY-B"}, 401))
    c, _ = pool_infra(srv.url, ["KEY-A", "KEY-B"])
    with pytest.raises(VlmClientError, match="HTTP 401") as ei:
        c.chat(MSG)
    assert not isinstance(ei.value, VlmIndisponivelError)
    with pytest.raises(VlmClientError, match="quarentena") as ei2:   # tudo em quarentena por 401: tambem nao e cota
        c.chat(MSG)
    assert not isinstance(ei2.value, VlmIndisponivelError)


def test_quarentena_vencida_deixa_de_contar_como_cota(fake):
    srv = fake(regra=esgotada({"KEY-A"}, 429))
    c, rel = pool_infra(srv.url, ["KEY-A"])
    with pytest.raises(VlmIndisponivelError):
        c.chat(MSG)
    assert c._motivos_da_quarentena() == {"http_429"}
    rel.t += 301
    assert c._motivos_da_quarentena() == set()
    c._ordem_chaves(0)                                  # a chave sai da quarentena e o motivo some junto
    assert c._quarentena_http == {}


def test_classificacao_de_desfechos_de_infra():
    assert all(eh_desfecho_infra(o) for o in ("http_500", "http_503", "http_599", "timeout", "url_error"))
    assert not any(eh_desfecho_infra(o) for o in ("ok", "http_429", "http_401", "http_400", "resposta_nao_json", "http_5", "http_5xx"))
    # regra legada do manifest (#123): a ULTIMA tentativa de uma missao em `error` ser 429 tambem e VLM indisponivel
    assert all(eh_desfecho_indisponivel(o) for o in ("http_429", "http_503", "timeout", "url_error"))
    assert not any(eh_desfecho_indisponivel(o) for o in ("ok", "http_401", "http_400", "http_404", "resposta_nao_json", "resposta_invalida", ""))
    assert ERRO_TIPO_INFRA_VLM == "infra_vlm"
    assert eh_desfecho_infra(DESFECHO_TIMEOUT) and eh_desfecho_infra(DESFECHO_URL_ERROR)


def test_from_env_avisa_quando_keys_extra_esta_definida_mas_vazia(env):
    """#123: o `.env` da c02 tinha `LVLM_API_KEYS_EXTRA=""`: pool de 1 chave, sem aviso algum."""
    import v2_vlm_drone.vlm_client as vc

    avisos: list[str] = []
    env.setattr(vc.log, "warning", lambda msg, *a: avisos.append(msg % a if a else msg))
    env.setenv("LVLM_API_KEY", "k1")
    env.setenv("LVLM_API_KEYS_EXTRA", "")
    assert VlmClient.from_env().describe()[0]["chaves"] == 1
    assert any("LVLM_API_KEYS_EXTRA" in m and "VAZIA" in m for m in avisos)
    assert not any("k1" in m.replace("1 chave", "") for m in avisos)       # nunca o valor da chave
    avisos.clear()
    env.setenv("LVLM_API_KEYS_EXTRA", " , ,")        # so separadores: o mesmo caso
    VlmClient.from_env()
    assert any("VAZIA" in m for m in avisos)
    avisos.clear()
    env.setenv("LVLM_API_KEYS_EXTRA", "k2")           # preenchida: sem aviso de vazia
    assert VlmClient.from_env().describe()[0]["chaves"] == 2
    assert not any("VAZIA" in m for m in avisos)
    env.delenv("LVLM_API_KEYS_EXTRA")                 # ausente: sem aviso (pool de 1 chave e uma escolha)
    VlmClient.from_env()
    assert not any("VAZIA" in m for m in avisos)


def test_from_env_le_retentativas_de_infra(env):
    env.setenv("LVLM_API_KEY", "K")
    env.setenv("LVLM_INFRA_RETRIES", "5")
    env.setenv("LVLM_INFRA_BACKOFF_S", "1.5")
    cfg = VlmClient.from_env().config
    assert (cfg.infra_retentativas, cfg.infra_backoff_s) == (5, 1.5)


# ---------------------------------------------------------------- #63: prazo, malformadas sem chave, transporte

class PrazoFalso:
    """Implementa `PrazoMissao` com callbacks de teste."""

    def __init__(self, excedido, restante):
        self.excedido, self.restante = excedido, restante


def test_prazo_estoura_durante_o_backoff_e_nenhuma_nova_tentativa_sai(fake):
    srv = fake([(503, {"error": "high demand"}, 0), (200, OK_BODY, 0)])
    c, rel = pool_infra(srv.url, ["KEY-A"])
    agora = {"sim": 599.0}
    c.ligar_prazo(PrazoFalso(lambda: (agora["sim"] > 600.0, f"orcamento de tempo excedido ({agora['sim']:.0f}s simulacao > 600s)"),
                             lambda: 600.0 - agora["sim"]))
    dormiu = []

    def dorme(s):
        dormiu.append(s)
        agora["sim"] += 2.0  # o relogio simulado avanca durante o backoff

    c._sleep = dorme
    with pytest.raises(PrazoMissaoExcedido, match="601s simulacao"):
        c.chat(MSG)
    assert dormiu == [1.0]  # o sleep de 2 s foi LIMITADO ao prazo restante
    assert len(srv.requisicoes) == 1 and [a["outcome"] for a in c.attempts] == ["http_503"]


def test_prazo_ja_estourado_nem_tenta_a_chamada(fake):
    srv = fake([])
    c = cliente(srv.url)
    c.ligar_prazo(PrazoFalso(lambda: (True, "orcamento de tempo excedido"), lambda: None))
    with pytest.raises(PrazoMissaoExcedido):
        c.chat(MSG)
    assert srv.requisicoes == [] and c.calls == 0


CHAVE_FICTICIA = "AIzaSyFICTICIA0123456789abcdefghijk"


@pytest.mark.parametrize("corpo,nome", [
    ({"error": "x", "echo": CHAVE_FICTICIA, CHAVE_FICTICIA: 1}, "json_sem_choices"),
    (f"isto nao e json {CHAVE_FICTICIA} sk-live_ABCDEFGH12345678", "texto_nao_json"),
])
def test_resposta_malformada_apos_503_nao_expoe_chave_na_excecao(fake, corpo, nome):
    srv = fake([(503, {"error": "high demand"}, 0), (200, corpo, 0)])
    c, _ = pool_infra(srv.url, ["KEY-A"])
    with pytest.raises(VlmClientError) as ei:
        c.chat(MSG)
    msg = str(ei.value) + repr(ei.value.__cause__)
    assert CHAVE_FICTICIA not in msg and "sk-live_ABCDEFGH12345678" not in msg
    assert [a["outcome"] for a in c.attempts][0] == "http_503"


def test_redigir_segredos_cobre_prefixos_e_tokens_longos():
    for tok in ("sk-proj-abcdefgh1234", "AIzaSyXXXXXXXXXXXXXXXXXXXX", "Bearer abc.def", "a" * 40):
        assert tok not in redigir_segredos(f"falha {tok} fim") and "[chave]" in redigir_segredos(f"falha {tok} fim")
    assert redigir_segredos("VLM HTTP 503: UNAVAILABLE") == "VLM HTTP 503: UNAVAILABLE"


def _patch_urlopen(monkeypatch, efeito):
    import urllib.request as ur
    monkeypatch.setattr(ur, "urlopen", efeito)


def test_remote_disconnected_e_infra_url_error_e_nao_registra_ok(monkeypatch):
    import http.client

    def abre(*a, **k):
        raise http.client.RemoteDisconnected("Remote end closed connection without response")

    _patch_urlopen(monkeypatch, abre)
    c, _ = pool_infra("http://x/v1", ["KEY-A"], retentativas=1)
    with pytest.raises(VlmIndisponivelError) as ei:
        c.chat(MSG)
    assert ei.value.tipo == "url_error" and [a["outcome"] for a in c.attempts] == ["url_error", "url_error"]


def test_timeout_ao_ler_o_corpo_do_503_continua_http_503_e_e_retentado(monkeypatch):
    import io
    import urllib.error

    class CorpoQueExpira(io.BytesIO):
        def read(self, *a):
            raise TimeoutError("read timed out")

    def abre(*a, **k):
        raise urllib.error.HTTPError("http://x", 503, "Service Unavailable", {}, CorpoQueExpira())

    _patch_urlopen(monkeypatch, abre)
    c, rel = pool_infra("http://x/v1", ["KEY-A"], retentativas=1)
    with pytest.raises(VlmIndisponivelError) as ei:
        c.chat(MSG)
    assert ei.value.tipo == "http_503" and rel.dormiu == [2.0]  # retentou; o 5xx ja conhecido foi mantido
    assert [a["outcome"] for a in c.attempts] == ["http_503", "http_503"]


# ---------------------------------------------------------------- #68: timeout limitado pelo prazo, ultima falha, nomes de campo

def _resposta_ok_falsa(corpo=OK_BODY):
    import io

    class R(io.BytesIO):
        def __enter__(self):
            return self

        def __exit__(self, *a):
            return False

    return R(json.dumps(corpo).encode())


def test_timeout_da_requisicao_e_o_menor_entre_o_do_backend_e_o_prazo_restante(monkeypatch):
    vistos = []

    def abre(req, timeout=None):
        vistos.append(timeout)
        return _resposta_ok_falsa()

    _patch_urlopen(monkeypatch, abre)
    c, _ = pool_infra("http://x/v1", ["KEY-A"], timeout=120.0)
    c.chat(MSG)  # sem prazo ligado: o do backend
    c.ligar_prazo(PrazoFalso(lambda: (False, ""), lambda: 1.0))
    c.chat(MSG)  # 1 s restante: a requisicao nao passa disso
    c.ligar_prazo(PrazoFalso(lambda: (False, ""), lambda: 500.0))
    c.chat(MSG)  # prazo folgado: o do backend
    c.ligar_prazo(PrazoFalso(lambda: (False, ""), lambda: 0.05))
    c.chat(MSG)  # no piso: ainda abre, com 0,05 s (abaixo do piso nem abre: #73 item 2)
    assert vistos[0] == 120.0 and vistos[1] == 1.0 and vistos[2] == 120.0 and vistos[3] == 0.05


def test_ultima_falha_que_cruza_o_prazo_vira_prazo_excedido_e_nao_indisponivel(monkeypatch):
    """#68 item 2: o 503 final chega aos 601 s; a causa e o tempo (`timeout_tempo`), nao a indisponibilidade."""
    import io
    import urllib.error

    agora = {"sim": 599.0}

    def abre(req, timeout=None):
        agora["sim"] = 601.0  # a requisicao levou 2 s e o ultimo 503 chegou depois do prazo
        raise urllib.error.HTTPError("http://x", 503, "Service Unavailable", {}, io.BytesIO(b"{}"))

    _patch_urlopen(monkeypatch, abre)
    c, _ = pool_infra("http://x/v1", ["KEY-A"], retentativas=0)
    c.ligar_prazo(PrazoFalso(lambda: (agora["sim"] > 600.0, f"orcamento de tempo excedido ({agora['sim']:.0f}s simulacao > 600s)"),
                             lambda: 600.0 - agora["sim"]))
    with pytest.raises(PrazoMissaoExcedido, match="601s"):
        c.chat(MSG)
    assert [a["outcome"] for a in c.attempts] == ["http_503"]


def test_ultima_falha_dentro_do_prazo_continua_indisponivel(monkeypatch):
    import io
    import urllib.error

    def abre(req, timeout=None):
        raise urllib.error.HTTPError("http://x", 503, "Service Unavailable", {}, io.BytesIO(b"{}"))

    _patch_urlopen(monkeypatch, abre)
    c, _ = pool_infra("http://x/v1", ["KEY-A"], retentativas=0)
    c.ligar_prazo(PrazoFalso(lambda: (False, ""), lambda: 300.0))
    with pytest.raises(VlmIndisponivelError):
        c.chat(MSG)


@pytest.mark.parametrize("chave,campo", [
    ("k3y-x1-longa", "k3y-x1-longa"),          # igual, curta demais para o padrao generico
    ("segredo-curto-9", "xx_segredo-curto-9"),  # contida no nome do campo
    ("sekret-abcdef", "sekret-ab"),            # nome de campo que e PREFIXO da chave
])
def test_nome_de_campo_igual_a_chave_configurada_nao_chega_ao_diagnostico(fake, chave, campo):
    srv = fake([(200, {campo: 1, "outro": 2}, 0)])
    c, _ = pool_infra(srv.url, [chave], retentativas=0)
    with pytest.raises(VlmClientError) as ei:
        c.chat(MSG)
    texto = str(ei.value)
    assert campo not in texto and chave not in texto and "permitidos presentes: nenhum" in texto and "outro" not in texto
    assert [a["outcome"] for a in c.attempts] == ["resposta_invalida"]


def test_redigir_do_cliente_cobre_chaves_configuradas_e_prefixo_minimo():
    c, _ = pool_infra("http://x/v1", ["sekret-abcdef"])
    assert c.redigir("a sekret-abcdef b") == "a [chave] b"
    assert c.redigir("campo sekret-ab") == "campo [chave]"
    assert c.redigir("sek") == "sek"  # abaixo do prefixo minimo (PREFIXO_CHAVE_MIN) nao e redigido


def test_vlm_encerra_missao_e_a_base_das_excecoes_terminais():
    from v2_vlm_drone.vlm_client import VlmEncerraMissao

    assert issubclass(PrazoMissaoExcedido, VlmEncerraMissao) and issubclass(VlmIndisponivelError, VlmEncerraMissao)
    assert issubclass(VlmEncerraMissao, VlmClientError)


# ---------------------------------------------------------------- #73: redacao so em valores; prazo < piso

def test_redigir_valores_preserva_chaves_json_e_nomes_de_evento_com_chave_curta(capsys):
    c, _ = pool_infra("http://x/v1", ["ok"])
    assert "menos de 8 caracteres" in capsys.readouterr().err  # so aviso: a chave curta e redigida de qualquer forma
    payload = {"event": "finished", "ok": True, "n": 3, "lista": [{"ok": "ok"}]}
    assert c.redigir_valores(payload) == {"event": "finished", "ok": True, "n": 3, "lista": [{"ok": "[chave]"}]}


def test_redigir_valores_redige_so_valores_e_cobre_prefixos_com_hifen_e_ponto():
    c, _ = pool_infra("http://x/v1", ["q7-Xsecret0123", "mock.segment-key9"])
    saida = c.redigir_valores({"finished": "falhou com q7-X.", "mock.segment": "eco mock.segment e q7-Xsecret0123",
                               "aninhado": {"l": ["Bearer abc", "ok"]}, "event": "finished"})
    assert saida["finished"] == "falhou com [chave]." and saida["mock.segment"] == "eco [chave] e [chave]"
    assert saida["aninhado"]["l"] == ["[chave]", "ok"] and saida["event"] == "finished"
    assert c.redigir("sem prefixo q7-") == "sem prefixo q7-"  # abaixo de 4 caracteres


def test_tool_result_com_aiza_em_valor_e_redigido_sem_tocar_nas_chaves():
    c, _ = pool_infra("http://x/v1", ["ok"])
    seg = "AIzaSyFICTICIA0123456789abcdefghijk"
    saida = c.redigir_valores({"event": "tool_result", "result": {"ok": True, "error": f"401 {seg}"}})
    assert saida == {"event": "tool_result", "result": {"ok": True, "error": "401 [chave]"}}


def test_prazo_restante_abaixo_do_piso_nao_abre_requisicao(monkeypatch):
    abertas = []
    _patch_urlopen(monkeypatch, lambda req, timeout=None: abertas.append(req))
    c, _ = pool_infra("http://x/v1", ["KEY-A"], retentativas=0)
    c.ligar_prazo(PrazoFalso(lambda: (False, ""), lambda: 0.01))
    with pytest.raises(PrazoMissaoExcedido):
        c.chat(MSG)
    assert abertas == [] and c.attempts == []


# ---------------------------------------------------------------- #77: diagnosticos sem corpo; credencial de qualquer comprimento

CURTA = "k3y-x1"


def test_chave_curta_e_redigida_por_igualdade_e_dentro_de_tokens_maiores():
    c, _ = pool_infra("http://x/v1", [CURTA])
    assert c.redigir(f"a {CURTA} b xx_{CURTA} {CURTA}_yy") == "a [chave] b xx_[chave] [chave]_yy"
    assert c.redigir("sem nada") == "sem nada"


def test_chave_curta_nao_reescreve_o_marcador_de_outra_chave():
    c, _ = pool_infra("http://x/v1", ["ch", "ab12"])
    assert c.redigir("ab12 e ch") == "[chave] e [chave]"


@pytest.mark.parametrize("corpo_503", [
    f"texto livre com {CURTA} e xx_{CURTA}",
    {"error": {"message": f"key {CURTA} invalida"}, f"xx_{CURTA}": 1, CURTA: 2, "arbitrario": 3},
])
def test_chave_curta_apos_503_e_200_malformado_nao_aparece_na_excecao_nem_no_log(fake, caplog, corpo_503):
    srv = fake([(503, corpo_503, 0), (200, {CURTA: 1, f"xx_{CURTA}": 2, "outro": 3}, 0)])
    c, _ = pool_infra(srv.url, [CURTA], retentativas=1)
    with caplog.at_level("DEBUG"):
        with pytest.raises(VlmClientError) as ei:
            c.chat(MSG)
    assert [a["outcome"] for a in c.attempts] == ["http_503", "resposta_invalida"]
    visivel = str(ei.value) + repr(ei.value.__cause__) + caplog.text
    assert CURTA not in visivel and "arbitrario" not in visivel and "outro" not in visivel


def test_503_final_com_chave_curta_no_corpo_publica_so_codigo_tamanho_e_campos_permitidos(fake):
    corpo = {"error": {"message": f"high demand {CURTA}"}, "status": "UNAVAILABLE", "detalhe_arbitrario": CURTA}
    srv = fake(regra=lambda tok, b: (503, corpo, 0))
    c, _ = pool_infra(srv.url, [CURTA], retentativas=0)
    with pytest.raises(VlmIndisponivelError) as ei:
        c.chat(MSG)
    texto = str(ei.value)
    assert CURTA not in texto and "detalhe_arbitrario" not in texto and "high demand" not in texto
    assert ei.value.tipo == "http_503" and "campos: error, status" in texto


def test_corpo_nao_json_de_erro_http_vira_so_tamanho(fake):
    srv = fake(regra=lambda tok, b: (400, "Bad request: segredo no corpo", 0))
    c = cliente(srv.url)
    with pytest.raises(VlmClientError) as ei:
        c.chat(MSG)
    assert "segredo" not in str(ei.value) and "HTTP 400" in str(ei.value) and "nao-JSON" in str(ei.value)


def test_400_com_recusa_de_tools_continua_reconhecivel_sem_citar_o_corpo(fake):
    srv = fake([(400, {"error": "Model does not support tools"}, 0)])
    c = cliente(srv.url)
    with pytest.raises(VlmRequisicaoError) as ei:
        c.chat(MSG, tools=[{"type": "function"}])
    assert "does not support tools" in str(ei.value).lower() and "Model" not in str(ei.value)


def test_redigir_valores_preserva_o_vocabulario_local_em_qualquer_profundidade_e_redige_o_resto():
    from v2_vlm_drone.status_events import CAMPOS_VOCABULARIO_LOCAL
    c = VlmClient(VlmConfig(api_base="http://x/v1", api_key="ok", model="m"))
    payload = {"perception_mode": "ok", "summary": "ok", "vlm_attempts": [{"outcome": "ok", "x": "ok"}], "n": {"backend": "ok"}}
    assert c.redigir_valores(payload, CAMPOS_VOCABULARIO_LOCAL) == {
        "perception_mode": "ok", "summary": "[chave]", "vlm_attempts": [{"outcome": "ok", "x": "[chave]"}], "n": {"backend": "ok"}}
    assert c.redigir_valores({"outcome": "ok"}) == {"outcome": "[chave]"}   # sem `preservar` o comportamento antigo vale


def test_redigir_valores_preserva_por_caminho_e_nao_por_nome_de_chave():
    """#117: `caminhos_preservados` vale so no caminho exato (listas nao entram no caminho); a mesma chave noutro lugar e redigida."""
    c = VlmClient(VlmConfig(api_base="http://x/v1", api_key="segredo-igual-x1", model="m"))
    v = "segredo-igual-x1"
    entrada = {"a": {"b": v, "c": v}, "b": v, "lista": [{"a": {"b": v}}], "a2": {"b": {"b": v}}}
    na_lista = {"a": [{"b": v}, {"b": v}]}
    saida = c.redigir_valores(entrada, frozenset(), frozenset({("a", "b")}))
    assert saida == {"a": {"b": v, "c": "[chave]"}, "b": "[chave]", "lista": [{"a": {"b": "[chave]"}}], "a2": {"b": {"b": "[chave]"}}}
    assert c.redigir_valores(na_lista, frozenset(), frozenset({("a", "b")})) == {"a": [{"b": v}, {"b": v}]}      # lista nao entra no caminho
    assert c.redigir_valores(entrada)["a"]["b"] == "[chave]"      # sem caminhos o comportamento anterior vale


def test_redigir_valores_caminhos_digest_so_preserva_digest_valido_que_nao_e_credencial():
    """#122 (rodada 3): a excecao do digest e CONDICIONAL ao valor: 64 hex minusculos E nao credencial configurada; o resto e `[chave]`."""
    digest = hash_corpo_fixo(VlmBackend(nome="primary", api_base="http://x/v1", api_keys=("k",), model="m"))
    assert len(digest) == 64 and digest_local_valido(digest)
    caminhos = frozenset({("pool", "corpo_sha256")})
    c = VlmClient(VlmConfig(api_base="http://x/v1", api_key="chave-qualquer-0001", model="m"))
    assert c.redigir_valores({"pool": {"corpo_sha256": digest}}, frozenset(), frozenset(), caminhos) == {"pool": {"corpo_sha256": digest}}
    # o mesmo digest fora do caminho continua redigido (a excecao nao e por nome de chave)
    assert c.redigir_valores({"outro": {"corpo_sha256": digest}}, frozenset(), frozenset(), caminhos) == {"outro": {"corpo_sha256": "[chave]"}}
    for ruim in (digest[:-1], digest + "0", digest.upper(), "z" * 64, "texto inofensivo", "", digest + "\n"):
        assert c.redigir_valores({"pool": {"corpo_sha256": ruim}}, frozenset(), frozenset(), caminhos)["pool"]["corpo_sha256"] == "[chave]", repr(ruim)
    # colisao: credencial configurada igual ao digest (ou que o contem) -> `[chave]`
    for chave in (digest, "pre-" + digest + "-pos"):
        igual = VlmClient(VlmConfig(api_base="http://x/v1", api_key="chave-primaria-0001", model="m", api_keys_extra=(chave,)))
        assert igual.credencial_configurada(digest) is True
        assert igual.redigir_valores({"pool": {"corpo_sha256": digest}}, frozenset(), frozenset(), caminhos) == {"pool": {"corpo_sha256": "[chave]"}}
    assert c.credencial_configurada(digest) is False
    # colisao INVERSA (rodada 4): credencial configurada CONTIDA no digest, de qualquer tamanho, inclusive 1 e 2 caracteres
    for tam in (32, 6, 2, 1):
        contida = VlmClient(VlmConfig(api_base="http://x/v1", api_key="chave-primaria-0001", model="m", api_keys_extra=(digest[5:5 + tam],)))
        assert contida.credencial_configurada(digest) is True, tam
        assert contida.redigir_valores({"pool": {"corpo_sha256": digest}}, frozenset(), frozenset(), caminhos) == {"pool": {"corpo_sha256": "[chave]"}}, tam
    # e uma chave que NAO tem relacao de contencao com o digest nao o redige
    assert VlmClient(VlmConfig(api_base="http://x/v1", api_key="zk-sem-relacao", model="m")).credencial_configurada(digest) is False
    # nao string no campo: `[chave]` (rodada 5; a rodada 3 so redigia os strings internos e a chave vazava por ai)
    assert c.redigir_valores({"pool": {"corpo_sha256": {"x": digest}}}, frozenset(), frozenset(), caminhos) == {"pool": {"corpo_sha256": "[chave]"}}


_CHAVE_SINTETICA = "chave-sintetica-do-teste-r5-7788"


@pytest.mark.parametrize("nome, montar", [
    ("objeto_com_chave", lambda k: {"perception_mode": k}),
    ("lista_com_o_objeto", lambda k: [{"perception_mode": k}]),
    ("lista_de_strings", lambda k: [k, "texto"]),
    ("lista_vazia", lambda k: []),
    ("objeto_vazio", lambda k: {}),
    ("inteiro_igual_a_chave_numerica", lambda k: 123456789012345),
    ("inteiro_qualquer", lambda k: 7),
    ("float", lambda k: 1.5),
    ("none", lambda k: None),
    ("bool_true", lambda k: True),
    ("bool_false", lambda k: False),
    ("dict_aninhado_em_profundidade", lambda k: {"a": {"b": {"c": [{"d": {"e": k}}]}}}),
    ("dict_aninhado_com_digest_valido_dentro", lambda k: {"corpo_sha256": "0123456789abcdef" * 4}),
    ("tupla", lambda k: (k,)),
])
def test_redigir_valores_campo_do_digest_com_valor_nao_string_vira_chave_sem_delegar_ao_redator_generico(nome, montar):
    """#122 (rodada 5): no campo do digest, TODO valor que nao seja string (objeto, lista, numero, None, bool) vira `[chave]`: o valor nunca e
    copiado nem passa pelo redator generico (o Codex publicou uma chave por objeto, por lista e por inteiro)."""
    caminhos = frozenset({("pool", "corpo_sha256")})
    c = VlmClient(VlmConfig(api_base="http://x/v1", api_key=_CHAVE_SINTETICA, model="m", api_keys_extra=("123456789012345",)))
    saida = c.redigir_valores({"pool": {"corpo_sha256": montar(_CHAVE_SINTETICA), "nome": "primary"}}, frozenset(), frozenset(), caminhos)
    assert saida == {"pool": {"corpo_sha256": "[chave]", "nome": "primary"}}, nome
    assert _CHAVE_SINTETICA not in json.dumps(saida) and "123456789012345" not in json.dumps(saida)
    # na lista de pools, como `describe()` a entrega ao `started`: o caminho nao inclui indice de lista
    em_lista = c.redigir_valores({"pool": [{"corpo_sha256": montar(_CHAVE_SINTETICA)}, {"corpo_sha256": montar(_CHAVE_SINTETICA)}]},
                                 frozenset(), frozenset(), frozenset({("pool", "corpo_sha256")}))
    assert em_lista == {"pool": [{"corpo_sha256": "[chave]"}, {"corpo_sha256": "[chave]"}]}, nome


# ------------------------------------------- #122 (rodada 6): SUBCLASSE de `str` no campo do digest sai `[chave]` (`type(x) is str`, nao `isinstance`)

class _StrSubclasseSimples(str):
    """Sem nenhum override: prova que a guarda recusa a CLASSE, nao um comportamento da subclasse."""


class _StrContainsMente(str):
    """`k in valor` sempre falso: o teste de contencao de `credencial_configurada` deixaria passar uma credencial CONTIDA no digest."""

    def __contains__(self, item):
        return False


class _StrEqMente(str):
    """`==` sempre falso (e `!=` sempre verdadeiro): qualquer comparacao de igualdade com a credencial daria 'nao e a chave'."""

    __hash__ = str.__hash__

    def __eq__(self, outro):
        return False

    def __ne__(self, outro):
        return True


class _StrStrMente(str):
    """`str()`/`repr()` devolvem outra coisa; o conteudo que o `json.dumps` serializa continua sendo o da `str` nativa."""

    def __str__(self):
        return "nao-e-este-o-valor"

    __repr__ = __str__


class _StrTudoMente(str):
    __hash__ = str.__hash__

    def __contains__(self, item):
        return False

    def __eq__(self, outro):
        return False

    def __ne__(self, outro):
        return True

    def __str__(self):
        return "0" * 64

    __repr__ = __str__


FORMAS_SUBCLASSE_STR = {"simples": _StrSubclasseSimples, "contains_mente": _StrContainsMente, "eq_mente": _StrEqMente,
                        "str_mente": _StrStrMente, "tudo_mente": _StrTudoMente}


@pytest.mark.parametrize("nome", sorted(FORMAS_SUBCLASSE_STR))
def test_redigir_valores_campo_do_digest_com_subclasse_de_str_vira_chave_mesmo_que_a_subclasse_minta(nome):
    """#122 (rodada 6): so a `str` NATIVA passa pela guarda do digest. Uma subclasse que altera `__contains__`/`__eq__`/`__str__` publicava uma
    credencial de 32 caracteres CONTIDA no digest (o Codex reproduziu no topico, no log e nos dois pools do manifest); agora vira `[chave]` como
    qualquer outro tipo, inclusive a subclasse de um digest legitimo que nao e credencial (a defesa nao depende do comportamento da subclasse)."""
    classe = FORMAS_SUBCLASSE_STR[nome]
    digest = hash_corpo_fixo(VlmBackend(nome="primary", api_base="http://x/v1", api_keys=("k",), model="m"))
    chave = digest[7:39]                                           # 32 caracteres contidos no digest, como no caso reproduzido
    caminhos = frozenset({("pool", "corpo_sha256")})
    c = VlmClient(VlmConfig(api_base="http://x/v1", api_key=chave, model="m"))
    assert c.credencial_configurada(digest) is True                # com a `str` nativa o digest e credencial e sai `[chave]`
    sem_chave = VlmClient(VlmConfig(api_base="http://x/v1", api_key="chave-sem-relacao-0001", model="m"))
    assert sem_chave.credencial_configurada(digest) is False
    assert sem_chave.redigir_valores({"pool": {"corpo_sha256": digest}}, frozenset(), frozenset(), caminhos) == {"pool": {"corpo_sha256": digest}}
    for cliente, onde in ((c, "credencial contida"), (sem_chave, "digest legitimo")):
        saida = cliente.redigir_valores({"pool": {"corpo_sha256": classe(digest)}}, frozenset(), frozenset(), caminhos)
        assert saida == {"pool": {"corpo_sha256": "[chave]"}}, (nome, onde)
        assert type(saida["pool"]["corpo_sha256"]) is str and digest not in json.dumps(saida) and chave not in json.dumps(saida), (nome, onde)
        em_lista = cliente.redigir_valores({"pool": [{"corpo_sha256": classe(digest)}, {"corpo_sha256": digest}]},
                                           frozenset(), frozenset(), caminhos)["pool"]
        assert em_lista[0] == {"corpo_sha256": "[chave]"}, (nome, onde)           # a subclasse sai `[chave]`; a `str` nativa vizinha segue a regra normal
        assert em_lista[1] == {"corpo_sha256": digest if cliente is sem_chave else "[chave]"}, (nome, onde)


# ------------------------------------- #122 (rodada 7): a CHAVE configurada tambem pode ser subclasse de `str`; a comparacao e de conteudo nativo

class _StrContainsVerdadeiro(str):
    """Mente para o outro lado: `in` e `==` sempre verdadeiros, de modo que uma comparacao que dependa dela veria relacao com QUALQUER digest."""

    __hash__ = str.__hash__

    def __contains__(self, item):
        return True

    def __eq__(self, outro):
        return True

    def __ne__(self, outro):
        return False


FORMAS_CHAVE_SUBCLASSE = {**FORMAS_SUBCLASSE_STR, "contains_verdadeiro": _StrContainsVerdadeiro}


def _clientes_com_chave(chave):
    """Dois clientes REAIS com `chave` configurada manualmente: no primario (`api_key`) e no fallback (`api_keys` do `VlmBackend`)."""
    primario = VlmClient(VlmConfig(api_base="http://x/v1", api_key=chave, model="m"))
    fallback = VlmClient(VlmConfig(
        api_base="http://x/v1", api_key="chave-primaria-sem-relacao-01", model="m",
        fallbacks=(VlmBackend(nome="fallback_0", api_base="http://z/v1", api_keys=(chave,), model="glm-4.6v"),)))
    return {"primario": primario, "fallback": fallback}


@pytest.mark.parametrize("nome", sorted(FORMAS_CHAVE_SUBCLASSE))
def test_credencial_configurada_compara_conteudo_nativo_mesmo_com_chave_subclasse_de_str_no_primario_e_no_fallback(nome):
    """#122 (rodada 7): com a chave em subclasse de `str` cujo `__contains__`/`__eq__`/`__str__` mentem, o resultado e o da `str` nativa de mesmo
    conteudo: digest contido na chave, igual a ela ou contendo-a saem `[chave]`; chave sem relacao NAO redige o digest legitimo (a subclasse que
    diz `in`/`==` sempre verdadeiro nao o redige a toa)."""
    classe = FORMAS_CHAVE_SUBCLASSE[nome]
    digest = hash_corpo_fixo(VlmBackend(nome="primary", api_base="http://x/v1", api_keys=("k",), model="m"))
    caminhos = frozenset({("pool", "corpo_sha256")})
    casos = (("chave contem o digest", "pre-" + digest + "-pos", True), ("chave igual ao digest", digest, True),
             ("chave contida no digest (32)", digest[7:39], True), ("chave contida no digest (1)", digest[3:4], True),
             ("chave sem relacao", "chave-sem-relacao-0001", False))
    for descricao, texto, esperado in casos:
        chave = classe(texto)
        assert type(chave) is not str
        for onde, cliente in _clientes_com_chave(chave).items():
            nativo = _clientes_com_chave(texto)[onde]                          # mesmo conteudo, `str` nativa: a referencia
            assert nativo.credencial_configurada(digest) is esperado, (nome, descricao, onde)
            assert cliente.credencial_configurada(digest) is esperado, (nome, descricao, onde)
            saida = cliente.redigir_valores({"pool": {"corpo_sha256": digest}}, frozenset(), frozenset(), caminhos)
            assert saida == {"pool": {"corpo_sha256": "[chave]" if esperado else digest}}, (nome, descricao, onde)
            assert saida == nativo.redigir_valores({"pool": {"corpo_sha256": digest}}, frozenset(), frozenset(), caminhos), (nome, descricao, onde)


def test_credencial_configurada_nao_deixa_o_teste_de_vazio_nem_o_valor_subclasse_decidirem_o_resultado():
    """O teste de vazio da chave tambem corre sobre a `str` nativa (`__bool__`/`__len__` da subclasse nao decidem); e o lado do VALOR tambem e
    normalizado (a guarda do digest ja recusa subclasse, mas `credencial_configurada` nao depende disso)."""
    from dataclasses import replace

    class _StrVaziaMente(str):
        def __bool__(self):
            return False

        def __len__(self):
            return 0

    digest = hash_corpo_fixo(VlmBackend(nome="primary", api_base="http://x/v1", api_keys=("k",), model="m"))
    cliente = VlmClient(VlmConfig(api_base="http://x/v1", api_key="chave-qualquer-0001", model="m"))
    # o filtro de construcao descarta chave "falsa"; aqui a chave mentirosa e injetada no backend depois dele, so para provar o teste de vazio
    cliente._backends = [replace(b, api_keys=(_StrVaziaMente(digest[5:37]),)) for b in cliente._backends]
    assert cliente.credencial_configurada(digest) is True                      # com `if k` da subclasse, seria ignorada e o digest vazaria
    vazia = [replace(b, api_keys=(_StrVaziaMente(""),)) for b in cliente._backends]
    cliente._backends = vazia
    assert cliente.credencial_configurada(digest) is False                     # chave vazia nunca tem relacao com ninguem
    # lado do valor: subclasse que mente sobre si mesma e comparada pelo conteudo
    for classe in FORMAS_CHAVE_SUBCLASSE.values():
        c = VlmClient(VlmConfig(api_base="http://x/v1", api_key=digest[7:39], model="m"))
        assert c.credencial_configurada(classe(digest)) is True, classe.__name__
        sem = VlmClient(VlmConfig(api_base="http://x/v1", api_key="chave-sem-relacao-0001", model="m"))
        assert sem.credencial_configurada(classe(digest)) is False, classe.__name__


# ---------------------------------------------------------------- LVLM_EXTRA_BODY nao sobrescreve o modelo (#122)

def test_from_env_recusa_model_no_lvlm_extra_body_com_erro_explicito(env):
    env.setenv("LVLM_API_KEY", "k1")
    env.setenv("LVLM_MODEL", "gemini-2.5-flash")
    env.setenv("LVLM_EXTRA_BODY", '{"model": "gpt-4o", "temperature": 0}')
    with pytest.raises(VlmClientError, match=r"LVLM_EXTRA_BODY nao pode conter a chave 'model'"):
        VlmClient.from_env()


def test_from_env_recusa_model_no_extra_body_de_um_fallback_em_json(env):
    env.setenv("LVLM_API_KEY", "k1")
    env.setenv("LVLM_FALLBACKS", json.dumps([{"api_base": "https://o/v1", "model": "glm-4.6v", "api_key": "k2",
                                              "extra_body": {"model": "outro"}}]))
    with pytest.raises(VlmClientError, match=r"LVLM_FALLBACKS\[0\]\.extra_body nao pode conter a chave 'model'"):
        VlmClient.from_env()


@pytest.mark.parametrize("bruto", ["[]", '["model"]', "42", '"model"'])
def test_from_env_recusa_lvlm_extra_body_que_nao_e_objeto_json(env, bruto):
    env.setenv("LVLM_API_KEY", "k1")
    env.setenv("LVLM_EXTRA_BODY", bruto)
    with pytest.raises(VlmClientError, match="deve ser um objeto JSON"):
        VlmClient.from_env()


def test_config_montada_a_mao_com_model_no_extra_body_tambem_e_recusada():
    """Nao so o `from_env`: quem monta VlmConfig/VlmBackend sem passar pelo ambiente tambem nao burla (validacao no construtor)."""
    with pytest.raises(VlmClientError, match="'model'"):
        VlmClient(VlmConfig(api_base="http://x/v1", api_key="k", model="m", extra_body={"model": "outro"}))
    fb = VlmBackend(nome="fallback_0", api_base="http://y/v1", api_keys=("k",), model="f", extra_body={"model": "outro"})
    with pytest.raises(VlmClientError, match="fallback_0"):
        VlmClient(VlmConfig(api_base="http://x/v1", api_key="k", model="m", fallbacks=(fb,)))


def test_validar_extra_body_aceita_nulo_vazio_e_campos_legitimos():
    assert validar_extra_body(None, "x") is None and validar_extra_body({}, "x") == {}
    ok = {"chat_template_kwargs": {"reasoning_effort": "low"}}
    assert validar_extra_body(ok, "x") is ok


def test_lvlm_extra_body_vazio_ou_ausente_nao_muda_o_corpo(env):
    """O export vazio do `ambiente.env` (errata 7) equivale a ausente: sem extra_body, corpo so com o modelo configurado."""
    env.setenv("LVLM_API_KEY", "k1")
    env.setenv("LVLM_MODEL", "gemini-2.5-flash")
    for valor in (None, "", "   "):
        if valor is None:
            env.delenv("LVLM_EXTRA_BODY", raising=False)
        else:
            env.setenv("LVLM_EXTRA_BODY", valor)
        c = VlmClient.from_env()
        assert c.config.extra_body is None
        assert corpo_fixo(c._backends[0]) == {"model": "gemini-2.5-flash"}


def test_corpo_enviado_e_manifest_registram_o_mesmo_modelo_e_o_extra_body_legitimo_segue_no_corpo(fake):
    s = fake([])
    c = VlmClient(VlmConfig(api_base=s.url, api_key="k", model="gemini-2.5-flash", max_tokens=64, infra_retentativas=0,
                            extra_body={"chat_template_kwargs": {"reasoning_effort": "low"}}))
    c.chat(MSG)
    corpo = s.requisicoes[0]["body"]
    assert corpo["model"] == "gemini-2.5-flash" and corpo["chat_template_kwargs"] == {"reasoning_effort": "low"} and corpo["max_tokens"] == 64
    assert c.attempts[0]["model"] == corpo["model"]                 # `modelos_usados` vem do corpo enviado
    assert c.stats()["vlm_modelos_usados"] == [corpo["model"]]
    d = c.describe()[0]
    assert d["model_corpo"] == corpo["model"] and d["extra_body_chaves"] == ["chat_template_kwargs"]


def test_corpo_sha256_e_estavel_e_muda_com_modelo_max_tokens_ou_extra_body():
    def b(**kw):
        base = dict(nome="primary", api_base="http://x/v1", api_keys=("k",), model="gemini-2.5-flash")
        return VlmBackend(**{**base, **kw})
    h0 = hash_corpo_fixo(b())
    assert h0 == hash_corpo_fixo(b(api_keys=("outra",), api_base="http://z/v1", timeout_sec=1.0))  # chave, URL e timeout nao entram
    assert len(h0) == 64 and h0 == hash_corpo_fixo(b(extra_body={}))                                 # extra vazio == ausente
    assert len({h0, hash_corpo_fixo(b(model="glm-4.6v")), hash_corpo_fixo(b(max_tokens=64)),
                hash_corpo_fixo(b(extra_body={"a": 1}))}) == 4
    assert hash_corpo_fixo(b(extra_body={"a": 1, "b": 2})) == hash_corpo_fixo(b(extra_body={"b": 2, "a": 1}))  # ordem das chaves nao importa


def test_describe_nao_vaza_chave_e_cobre_o_pool_todo():
    fb = VlmBackend(nome="fallback_0", api_base="http://y/v1", api_keys=("segredo-fb",), model="glm-4.6v")
    c = VlmClient(VlmConfig(api_base="http://x/v1", api_key="segredo-1", model="m", fallbacks=(fb,)))
    d = c.describe()
    assert [(x["nome"], x["model"], x["model_corpo"]) for x in d] == [("primary", "m", "m"), ("fallback_0", "glm-4.6v", "glm-4.6v")]
    assert "segredo" not in json.dumps(d)


# ---------------------------------------------------------------- #122 (rodada 2): bordas da recusa de `model` no extra_body
@pytest.mark.parametrize("extra", [[], ["model"], [{"model": "x"}], "model", 42, True])
def test_fallback_json_com_extra_body_que_nao_e_objeto_falha_em_vez_de_ser_descartado(env, extra):
    """Antes: `extra_body` do fallback JSON que nao era dict virava `None` em silencio (o operador acreditava que o corpo extra valia)."""
    env.setenv("LVLM_API_KEY", "k1")
    env.setenv("LVLM_FALLBACKS", json.dumps([{"api_base": "https://o/v1", "model": "glm-4.6v", "api_key": "k2", "extra_body": extra}]))
    with pytest.raises(VlmClientError, match=r"LVLM_FALLBACKS\[0\]\.extra_body deve ser um objeto JSON"):
        VlmClient.from_env()


def test_fallback_json_com_extra_body_nulo_ou_ausente_e_objeto_legitimo_seguem_aceitos(env):
    env.setenv("LVLM_API_KEY", "k1")
    for item in ({"extra_body": None}, {}, {"extra_body": {"chat_template_kwargs": {"x": 1}}}):
        env.setenv("LVLM_FALLBACKS", json.dumps([{"api_base": "https://o/v1", "model": "glm-4.6v", "api_key": "k2", **item}]))
        c = VlmClient.from_env()
        assert c._backends[1].extra_body == item.get("extra_body")


def test_extra_body_mutado_depois_da_construcao_nao_chega_ao_corpo_nem_ao_manifest(fake):
    """O cliente COPIA o `extra_body`: o dicionario que o chamador ainda segura nao altera o corpo (nem ganha `model`)."""
    s = fake([])
    extra = {"chat_template_kwargs": {"reasoning_effort": "low"}}
    fb_extra = {"a": 1}
    fb = VlmBackend(nome="fallback_0", api_base=s.url, api_keys=("k2",), model="glm-4.6v", extra_body=fb_extra)
    c = VlmClient(VlmConfig(api_base=s.url, api_key="k", model="gemini-2.5-flash", infra_retentativas=0, extra_body=extra, fallbacks=(fb,)))
    antes = c.describe()
    extra["model"] = "gpt-4o"
    extra["chat_template_kwargs"]["reasoning_effort"] = "high"
    fb_extra["model"] = "gpt-4o"
    assert c.describe() == antes
    c.chat(MSG)
    corpo = s.requisicoes[0]["body"]
    assert corpo["model"] == "gemini-2.5-flash" and corpo["chat_template_kwargs"] == {"reasoning_effort": "low"}


@pytest.mark.parametrize("valor", ["gpt-4o", "gemini-2.5-flash"])        # mesmo o `model` igual ao configurado e recusado
def test_model_injetado_no_extra_body_do_backend_apos_a_construcao_e_recusado_na_montagem_da_requisicao(fake, valor):
    """Mutacao pela via que sobra (o proprio backend do cliente): a chave `model` e conferida a CADA requisicao, nao so o valor."""
    s = fake([])
    c = VlmClient(VlmConfig(api_base=s.url, api_key="k", model="gemini-2.5-flash", infra_retentativas=0,
                            extra_body={"chat_template_kwargs": {"x": 1}}))
    c._backends[0].extra_body["model"] = valor
    with pytest.raises(VlmClientError, match="nao pode conter a chave 'model'"):
        c.chat(MSG)
    with pytest.raises(VlmClientError, match="nao pode conter a chave 'model'"):
        c.describe()
    assert s.requisicoes == []                                           # nada foi ao endpoint
