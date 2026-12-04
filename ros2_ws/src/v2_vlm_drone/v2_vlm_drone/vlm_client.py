"""OpenAI-compatible VLM client for Oracle Vision V2.

Pool de chaves (issue #38): chaves gratuitas esgotam a cota no meio de uma campanha.

* `LVLM_API_KEY` + `LVLM_API_KEYS_EXTRA` (separadas por virgula) formam um pool do MESMO
  provedor/modelo. Em HTTP 429 (cota/rate limit) ou 401 a chamada e refeita com a proxima chave,
  com backoff curto; a chave rejeitada fica em quarentena por `LVLM_KEY_QUARANTINE_S` (padrao 300 s).
* Backends de fallback (`LVLM_FALLBACKS` em JSON ou `OPENAI_API_BASE`/`OPENAI_API_KEY`/`OPENAI_MODEL`)
  so entram quando TODAS as chaves do pool falharam — e nunca em silencio: evento `vlm_failover`,
  log de aviso e, em `stats()`, `vlm_backend_trocado=true` + backend/modelo usados + trocas.
* Falha de INFRAESTRUTURA (issue #62): HTTP 5xx (503 "high demand"), timeout e erro de conexao nao
  dizem nada sobre a chave. Primeiro retentativa com backoff exponencial na MESMA chave
  (`infra_retentativas`, 2/4/8 s); persistindo, rotacao de chave e de backend como em 429 (sem
  quarentena: o servico pode voltar). Esgotado tudo, `VlmIndisponivelError` (com `tipo`, ex. `http_503`)
  sobe ate o agente, que encerra a missao como `erro_tipo=infra_vlm`. O backoff e a espera contam no
  orcamento da missao (base /clock). Cada tentativa fica em `vlm_attempts`; retentativas e trocas viram
  eventos `vlm_failover` (`retentativa`, `chave_trocada`, `backend_trocado`).
* COTA ESGOTADA (issue #123): o pool inteiro (todas as chaves e o fallback) respondendo HTTP 429, ou todas as chaves
  em quarentena por 429, tambem e o VLM INDISPONIVEL (`VlmIndisponivelError`, `tipo=http_429`), nao falha da condicao:
  a missao encerra com `erro_tipo=infra_vlm` (safe_abort + run invalida a re-executar). So 401 (chave invalida) sem
  nenhum 429 continua erro comum (configuracao).
* Telemetria por tentativa carrega o INDICE da chave, nunca o valor. Valores de chave nao aparecem
  em `repr`, estatisticas, eventos nem mensagens de erro.
"""

from __future__ import annotations

import copy
import hashlib
import http.client
import json
import logging
import os
import re
import socket
import time
import urllib.error
import urllib.request
from dataclasses import dataclass, field, replace
from typing import Any, Callable, Protocol

log = logging.getLogger(__name__)

PRIMARY = "primary"
CAMPO_MODELO = "model"  # chave do corpo da requisicao que o `extra_body` nao pode sobrescrever (#122)
# Codigos HTTP que indicam chave/cota (rotacionam); os demais erros sobem sem trocar de chave.
HTTP_ROTACIONA = (429, 401)
# Desfechos de INFRAESTRUTURA (issue #62): 5xx do provedor, timeout de rede e erro de conexao.
# Vocabulario de `vlm_attempts[].outcome`; o do evento `error` de /v2/status mora em `status_events.py`.
DESFECHO_TIMEOUT = "timeout"
DESFECHO_URL_ERROR = "url_error"
DESFECHOS_INFRA_FIXOS = (DESFECHO_TIMEOUT, DESFECHO_URL_ERROR)
# Cota esgotada (#123): 429 NAO e infra enquanto outra chave/backend responde (o pool rotaciona); so o esgotamento vira
# `VlmIndisponivelError`. Como DESFECHO de uma tentativa, `http_429` so e "VLM indisponivel" se foi a ULTIMA da missao.
DESFECHO_COTA = "http_429"
# Demais desfechos de `vlm_attempts[].outcome` (documentados em docs/gravacao_runs.md): `ok` so depois de validar a
# resposta; `http_<codigo>` (4xx/5xx) e dinamico.
DESFECHO_OK = "ok"
DESFECHO_ERRO_INESPERADO = "erro_inesperado"  # valor inicial: excecao fora das tratadas (ex. Ctrl-C, bug) antes de um desfecho
DESFECHO_RESPOSTA_NAO_JSON = "resposta_nao_json"
DESFECHO_RESPOSTA_INVALIDA = "resposta_invalida"
# Prefixo minimo de uma chave para a redacao por PREFIXO (um nome de campo que seja o comeco de uma chave configurada).
PREFIXO_CHAVE_MIN = 4
# Chave configurada com menos caracteres que isto continua redigida (igualdade e dentro de tokens maiores), mas pode
# reescrever palavras comuns dos valores de texto; o cliente avisa no boot (#73 item 3, #77). Aviso, nao protecao.
CHAVE_MIN_REDACAO = 8
# Unicos nomes de campo do corpo de um erro/resposta malformada que o diagnostico pode citar (#77): nada de nomes
# arbitrarios nem de trechos do corpo do provedor.
CAMPOS_DIAGNOSTICO = ("choices", "error", "message", "code", "status")
_TOKEN = re.compile(r"[A-Za-z0-9_\-]+(?:\.[A-Za-z0-9_\-]+)*")
# Piso do timeout de uma requisicao quando o prazo restante e quase zero (urlopen nao aceita 0).
TIMEOUT_MIN_S = 0.05


# Token com aparencia de chave de API (#63 item 3): prefixos conhecidos e qualquer sequencia longa sem separador.
_PADRAO_SEGREDO = re.compile(
    r"(?:Bearer\s+\S+|\b(?:sk|gsk|hf|xai|pk)[-_][A-Za-z0-9_\-]{8,}|\bAIza[0-9A-Za-z_\-]{10,}|\b[A-Za-z0-9_\-]{32,})"
)
SEGREDO_REDIGIDO = "[chave]"


def redigir_segredos(texto: str) -> str:
    """Troca por `[chave]` qualquer token com aparencia de chave (nao depende de conhecer a chave configurada)."""
    return _PADRAO_SEGREDO.sub(SEGREDO_REDIGIDO, str(texto))


def eh_desfecho_infra(outcome: str) -> bool:
    """`http_5xx`, `timeout` ou `url_error` (o desfecho gravado em `vlm_attempts[].outcome`)."""
    o = str(outcome)
    return o in DESFECHOS_INFRA_FIXOS or (o.startswith("http_5") and o[5:].isdigit() and len(o) == 8)


def eh_desfecho_indisponivel(outcome: str) -> bool:
    """Desfecho que, sendo o da ULTIMA tentativa de uma missao que terminou em `error`, diz que o VLM nao a atendeu:
    infra (`eh_desfecho_infra`) ou cota esgotada (`http_429`, #123). Regra legada do manifest (runs sem `erro_tipo`)."""
    return eh_desfecho_infra(outcome) or str(outcome) == DESFECHO_COTA


class VlmClientError(RuntimeError):
    pass


class VlmRequisicaoError(VlmClientError):
    """HTTP 4xx que nao e de chave/cota (400, 403, 404...): o PEDIDO foi recusado. Unico erro que pode indicar
    incompatibilidade de protocolo (ex. modelo sem tools nativas); 5xx nunca chega aqui (#63 item 4)."""

    def __init__(self, mensagem: str, status: int) -> None:
        super().__init__(mensagem)
        self.status = status


class VlmEncerraMissao(VlmClientError):
    """Base das falhas do cliente que ENCERRAM a missao (prazo estourado, VLM indisponivel). Quem captura
    `VlmClientError`/`Exception` em volta de uma chamada ao VLM deve fazer `except VlmEncerraMissao: raise` antes,
    para elas nunca virarem "a tool falhou" e o drone seguir voando (#68, guardiao 5)."""


class PrazoMissao(Protocol):
    """Prazo da missao visto pelo cliente: `excedido() -> (estourou, motivo)` e `restante() -> segundos | None`."""

    def excedido(self) -> tuple[bool, str]: ...

    def restante(self) -> float | None: ...


class PrazoMissaoExcedido(VlmEncerraMissao):
    """O orcamento de tempo da missao estourou antes/durante uma tentativa ou backoff (#63 item 2).

    `motivo` e o texto da guarda do prazo (base simulacao ou parede)."""

    def __init__(self, motivo: str) -> None:
        super().__init__(f"prazo da missao excedido: {motivo}")
        self.motivo = motivo


class VlmIndisponivelError(VlmEncerraMissao):
    """Provedor fora do ar (5xx/timeout/conexao) ou sem cota (429 em todo o pool) mesmo apos retentativas e rotacao de chave/backend.

    `tipo` e o desfecho da ultima tentativa (`http_503`, `timeout`, `url_error`) ou `http_429` quando o pool inteiro
    esgotou a cota (#123).
    """

    def __init__(self, mensagem: str, tipo: str) -> None:
        super().__init__(mensagem)
        self.tipo = tipo


class _FalhaInfra(Exception):
    """5xx/timeout/conexao numa tentativa. Interno: `chat` retenta e, esgotado, converte em VlmIndisponivelError."""

    def __init__(self, tipo: str, detail: str) -> None:
        super().__init__(f"{tipo}: {detail}")
        self.tipo = tipo
        self.detail = detail


class _ChaveRejeitada(Exception):
    """429/401: a chave (nao o pedido) foi recusada. Interno ao pool."""

    def __init__(self, status: int, detail: str, retry_after: float | None) -> None:
        super().__init__(f"VLM HTTP {status}: {detail}")
        self.status = status
        self.detail = detail
        self.retry_after = retry_after


def _chat_url(api_base: str) -> str:
    return api_base if api_base.endswith("/chat/completions") else f"{api_base}/chat/completions"


@dataclass(frozen=True)
class VlmBackend:
    """Um provedor/modelo com seu pool de chaves (as chaves nunca aparecem no repr)."""

    nome: str
    api_base: str
    api_keys: tuple[str, ...] = field(repr=False)
    model: str
    timeout_sec: float = 120.0
    max_tokens: int | None = None
    extra_body: dict[str, Any] | None = None


@dataclass(frozen=True)
class VlmConfig:
    api_base: str
    api_key: str = field(repr=False)
    model: str = ""
    timeout_sec: float = 120.0
    max_tokens: int | None = None
    extra_body: dict[str, Any] | None = None
    api_keys_extra: tuple[str, ...] = field(default=(), repr=False)
    fallbacks: tuple[VlmBackend, ...] = ()
    quarantine_s: float = 300.0
    backoff_s: float = 0.5
    backoff_max_s: float = 5.0
    infra_retentativas: int = 3  # 5xx/timeout: tentativas EXTRAS na mesma chave (backoff 2/4/8 s)
    infra_backoff_s: float = 2.0
    infra_backoff_max_s: float = 30.0


def _split_keys(valor: str | None) -> list[str]:
    """`k1, k2,,k1` -> [k1, k2] (sem vazios nem duplicatas, ordem preservada)."""
    out: list[str] = []
    for k in (valor or "").split(","):
        k = k.strip()
        if k and k not in out:
            out.append(k)
    return out


def validar_extra_body(extra: Any, origem: str) -> dict[str, Any] | None:
    """`extra_body` (JSON mesclado em cada requisicao) NUNCA pode trazer `model` (#122).

    O modelo enviado ao endpoint e `backend.model` (o que o manifest e o protocolo registram). Um `model` no `extra_body`
    sobrescreveria o do corpo e o manifest continuaria afirmando o modelo configurado: recusa explicita, nao descarte em
    silencio. `None`/vazio = sem extra_body; qualquer coisa que nao seja objeto JSON tambem e recusada.
    """
    if extra is None:
        return None
    if not isinstance(extra, dict):
        raise VlmClientError(f"{origem} deve ser um objeto JSON (veio {type(extra).__name__})")
    if CAMPO_MODELO in extra:
        raise VlmClientError(
            f"{origem} nao pode conter a chave {CAMPO_MODELO!r}: sobrescreveria o modelo enviado ao endpoint sem que o manifest "
            f"o registrasse (o modelo vem de LVLM_MODEL/OPENAI_MODEL/LVLM_FALLBACKS[].model)")
    return extra


def corpo_fixo(backend: VlmBackend) -> dict[str, Any]:
    """Parte do corpo da requisicao que NAO depende da chamada (sem `messages`, `tools` e `temperature`): `model`, `max_tokens`
    e o `extra_body`. E o que `describe()` fotografa para o manifest (metadados do corpo e hash da parte fixa), na MESMA montagem de `_corpo`."""
    body: dict[str, Any] = {CAMPO_MODELO: backend.model}
    if backend.max_tokens:
        body["max_tokens"] = backend.max_tokens
    if backend.extra_body:
        body.update(backend.extra_body)
    return body


_DIGEST_LOCAL = re.compile(r"[0-9a-f]{64}", re.ASCII)


def digest_local_valido(valor: str) -> bool:
    """Formato do digest que `hash_corpo_fixo` produz: EXATAMENTE 64 caracteres hexadecimais minusculos (sha256)."""
    return _DIGEST_LOCAL.fullmatch(valor) is not None


def hash_corpo_fixo(backend: VlmBackend) -> str:
    """sha256 do JSON canonico (chaves ordenadas, sem espacos) de `corpo_fixo`: muda se modelo, max_tokens ou extra_body mudarem."""
    canonico = json.dumps(corpo_fixo(backend), sort_keys=True, separators=(",", ":"), ensure_ascii=False)
    return hashlib.sha256(canonico.encode("utf-8")).hexdigest()


class VlmClient:
    def __init__(
        self,
        config: VlmConfig,
        *,
        sleep: Callable[[float], None] = time.sleep,
        clock: Callable[[], float] = time.monotonic,
        on_event: Callable[[dict[str, Any]], None] | None = None,
    ) -> None:
        self.config = config
        self._sleep = sleep
        self._clock = clock
        self.on_event = on_event  # o agente publica os eventos do pool em /v2/status
        # Prazo da missao (#63 item 2, #71), ligado pelo agente via `ligar_prazo`. Sem ele (baseline, testes)
        # o cliente nao conhece prazo.
        self._prazo: PrazoMissao | None = None
        chaves = [config.api_key, *config.api_keys_extra]
        primario = VlmBackend(
            nome=PRIMARY, api_base=config.api_base,
            api_keys=tuple(dict.fromkeys(k for k in chaves if k)),
            model=config.model, timeout_sec=config.timeout_sec, max_tokens=config.max_tokens,
            extra_body=config.extra_body,
        )
        # #122: vale tambem para quem monta VlmConfig/VlmBackend sem passar por from_env. O `extra_body` e COPIADO: um dicionario mutado por quem
        # o entregou depois da construcao nao altera o corpo (nem o que `describe()` registra); `_corpo` ainda confere a chave `model` a cada requisicao
        self._backends: list[VlmBackend] = [
            replace(b, extra_body=copy.deepcopy(validar_extra_body(b.extra_body, f"extra_body do backend {b.nome!r}")))
            for b in (primario, *config.fallbacks)
        ]
        self._sticky: dict[int, int] = {}  # backend -> indice da chave que funcionou por ultimo
        self._quarentena: dict[tuple[int, int], float] = {}  # (backend, chave) -> libera em (clock)
        self._quarentena_http: dict[tuple[int, int], int] = {}  # (backend, chave) -> HTTP que a pos em quarentena (#123)
        self._ultimo_backend = 0  # backend que atendeu a ultima chamada (para anunciar trocas)
        curtas = sum(1 for b in self._backends for k in b.api_keys if k and len(k) < CHAVE_MIN_REDACAO)
        if curtas:
            log.warning("VLM: %d chave(s) com menos de %d caracteres: redigidas em todo texto de status/log, o que pode "
                        "alterar palavras comuns; prefira chaves longas", curtas, CHAVE_MIN_REDACAO)
        self.reset_stats()

    # ------------------------------------------------------------ telemetria
    def reset_stats(self) -> None:
        """Zera a telemetria da missao. A quarentena das chaves NAO zera (vale entre missoes)."""
        self.calls = 0  # tentativas HTTP, todos os tipos
        self.latencies_ms: list[float] = []
        self.attempts: list[dict[str, Any]] = []  # {"kind","outcome","ms","backend","key","model"}
        self.eventos_pool: list[dict[str, Any]] = []

    def _registrar(self, kind: str, outcome: str, ms: float, backend: VlmBackend, key: int, model: str) -> None:
        """`model` e o do CORPO da requisicao enviada (#122), nao o configurado: `modelos_usados` do manifest reflete o que foi ao endpoint."""
        self.calls += 1
        self.latencies_ms.append(ms)
        self.attempts.append(
            {"kind": kind, "outcome": outcome, "ms": ms, "backend": backend.nome, "key": key, "model": model}
        )

    def _emitir(self, tipo: str, **campos: Any) -> None:
        ev = {"tipo": tipo, **campos}
        self.eventos_pool.append(ev)
        log.warning("VLM pool: %s", ev)
        if self.on_event is not None:
            try:
                self.on_event(ev)
            except Exception:  # noqa: BLE001 - publicar nao pode derrubar a chamada
                log.exception("on_event do pool falhou")

    def redigir(self, texto: str) -> str:
        """Tira valores de chave de um TEXTO que vire log/erro/status (provedores as ecoam em 401).

        Aplicar so a valores string, nunca a nomes de campo JSON nem de evento (#73).
        1. as chaves configuradas (QUALQUER comprimento), por igualdade/contido em tokens maiores;
        2. por PREFIXO: um token (>= `PREFIXO_CHAVE_MIN` caracteres, com `-`/`.` internos) que seja o comeco
           de uma chave configurada;
        3. qualquer token com aparencia de chave (`redigir_segredos`)."""
        texto = str(texto)
        chaves = sorted({k for b in self._backends for k in b.api_keys if k}, key=len, reverse=True)
        if chaves:  # uma passada so: uma chave curta nao reescreve o `[chave]` de outra
            texto = re.sub("|".join(re.escape(k) for k in chaves), SEGREDO_REDIGIDO, texto)

        def _por_prefixo(m: re.Match[str]) -> str:
            t = m.group(0)
            return SEGREDO_REDIGIDO if len(t) >= PREFIXO_CHAVE_MIN and any(k.startswith(t) for k in chaves) else t

        return redigir_segredos(_TOKEN.sub(_por_prefixo, texto))

    def credencial_configurada(self, valor: str) -> bool:
        """`valor` tem relacao de contencao com uma chave de API configurada em algum backend do pool, em QUALQUER dos dois sentidos:
        igual, contido na chave (`valor in k`) OU contendo a chave inteira (`k in valor`), de qualquer comprimento, inclusive chave curta.
        Sem heuristica de aparencia: e o que impede um digest local de ser, na verdade, uma credencial (#122, rodadas 3 e 4). Na duvida
        entre redigir a toa e vazar, redige: um `[chave]` a mais custa uma linha de evidencia; um vazamento custa a chave.

        A comparacao e entre CONTEUDOS TEXTUAIS NATIVOS, nos dois lados (#122, rodada 7): `valor` e cada chave passam por `str.__str__`, o metodo da
        classe nativa, que devolve uma `str` comum com o mesmo conteudo mesmo quando o argumento e subclasse de `str` (`str(k)` ou `f"{k}"` chamariam
        o `__str__` da subclasse). Depois disso o teste de vazio e o `in` correm sobre `str` nativa: um `__contains__`/`__eq__`/`__str__`/`__bool__`
        redefinido na chave (ou no valor) nao decide mais o resultado."""
        nativo = str.__str__
        v = nativo(valor)
        for b in self._backends:
            for k in b.api_keys:
                kn = nativo(k)
                if kn and (kn in v or v in kn):
                    return True
        return False

    def redigir_valores(self, valor: Any, preservar: frozenset[str] = frozenset(),
                        caminhos_preservados: frozenset[tuple[str, ...]] = frozenset(),
                        caminhos_digest: frozenset[tuple[str, ...]] = frozenset()) -> Any:
        """Copia de `valor` (dict/list aninhados) com `redigir` so nos VALORES string; chaves (e portanto
        `event` e nomes de campo) ficam intactas, e o valor string de um campo em `preservar` (vocabulario fechado
        local, `CAMPOS_VOCABULARIO_LOCAL`) tambem, em qualquer profundidade (#78). `caminhos_preservados` preserva so o
        valor string no CAMINHO exato (tupla de chaves a partir de `valor`; listas nao entram no caminho), nunca pelo
        nome da chave: `CAMINHOS_DETECTOR_LOCAL` (#117). `caminhos_digest` (#122, rodada 3) e a excecao ESTREITA do digest local:
        no caminho exato o valor so sai intacto se for um digest valido (`digest_local_valido`: 64 hexadecimais) E nao for uma
        credencial configurada; qualquer outra coisa nesse campo (string fora do formato, credencial igual, contida no digest ou que o contenha)
        vira `[chave]`, e TODO valor que nao seja string (objeto, lista, numero, None, bool) tambem, sem passar pelo redator generico
        (rodada 5); `string` aqui e a `str` NATIVA (`type(x) is str`): subclasse de `str` tambem vira `[chave]` (rodada 6)."""

        def _digest(x: Any) -> Any:
            # Sem delegar ao redator generico (#122, rodada 5): so uma STRING aprovada pela guarda do digest passa; objeto, lista, numero,
            # None, bool e string fora do formato ou credencial viram `[chave]`, nunca o valor (nem os strings internos) redigido.
            # `type(x) is str`, nao `isinstance` (rodada 6): `isinstance` aceita SUBCLASSE de `str`, e uma que altere `__contains__`/`__eq__`/
            # `__str__` muda o resultado de `credencial_configurada` e publicaria a credencial; so a `str` nativa (o que `describe()` devolve)
            # passa, qualquer subclasse vira `[chave]` como qualquer outro tipo, sem depender do comportamento dela.
            if type(x) is str and digest_local_valido(x) and not self.credencial_configurada(x):
                return x
            return SEGREDO_REDIGIDO

        def _copia(v: Any, atual: tuple[str, ...]) -> Any:
            if isinstance(v, str):
                return self.redigir(v)
            if isinstance(v, dict):
                return {
                    k: (_digest(x) if (*atual, k) in caminhos_digest else
                        x if isinstance(x, str) and (k in preservar or (*atual, k) in caminhos_preservados) else _copia(x, (*atual, str(k))))
                    for k, x in v.items()
                }
            if isinstance(v, (list, tuple)):
                return [_copia(x, atual) for x in v]
            return v

        return _copia(valor, ())

    def ligar_prazo(self, prazo: PrazoMissao | None) -> None:
        """Liga (ou, com None, desliga) o prazo da missao que limita backoff e timeout das requisicoes."""
        self._prazo = prazo

    def _checar_prazo(self) -> None:
        """Levanta `PrazoMissaoExcedido` se a guarda do prazo (quando ligada) diz que estourou."""
        if self._prazo is None:
            return
        estourou, motivo = self._prazo.excedido()
        if estourou:
            raise PrazoMissaoExcedido(motivo)

    def _dormir(self, segundos: float) -> None:
        """Backoff limitado pelo prazo restante da missao; confere o prazo de novo ao acordar."""
        self._checar_prazo()
        restante = self._prazo.restante() if self._prazo is not None else None
        if restante is not None:
            segundos = min(segundos, max(restante, 0.0))
        self._sleep(segundos)
        self._checar_prazo()

    def describe(self) -> list[dict[str, Any]]:
        """Pool configurado, sem chaves: o que o `started` registra para auditoria.

        #122: alem do modelo CONFIGURADO (`model`), registra o do CORPO que a requisicao leva (`model_corpo`, de `_corpo`), as
        chaves do `extra_body` (`extra_body_chaves`, nunca valores) e o `corpo_sha256` de `corpo_fixo`: a conformidade com o
        protocolo se verifica pelo artefato, nao pela configuracao.
        """
        return [
            {"nome": b.nome, "api_base": b.api_base, "model": b.model, "chaves": len(b.api_keys),
             "model_corpo": self._corpo(b, [], None, 0.0)[CAMPO_MODELO],
             "extra_body_chaves": sorted(b.extra_body or {}), "corpo_sha256": hash_corpo_fixo(b)}
            for b in self._backends
        ]

    def stats(self) -> dict[str, Any]:
        """Campos de `mission_stats`: planejamento x visao, erros por desfecho e uso do pool."""
        por_tipo: dict[str, list[float]] = {"planejamento": [], "visao": []}
        erros: dict[str, int] = {}
        erros_chave: dict[str, dict[str, int]] = {}
        for a in self.attempts:
            por_tipo.setdefault(a["kind"], []).append(a["ms"])
            if a["outcome"] != DESFECHO_OK:
                erros[a["outcome"]] = erros.get(a["outcome"], 0) + 1
                por = erros_chave.setdefault(f"{a['backend']}:{a['key']}", {})
                por[a["outcome"]] = por.get(a["outcome"], 0) + 1
        ok = [a for a in self.attempts if a["outcome"] == DESFECHO_OK]
        backends_usados = list(dict.fromkeys(a["backend"] for a in ok))
        modelos_usados = list(dict.fromkeys(a["model"] for a in ok))
        trocas_chave = trocas_backend = 0
        anterior: dict[str, Any] | None = None
        for a in self.attempts:
            if anterior is not None and a["backend"] != anterior["backend"]:
                trocas_backend += 1
            elif anterior is not None and a["key"] != anterior["key"]:
                trocas_chave += 1
            anterior = a
        return {
            "vlm_calls": int(self.calls),
            "vlm_latencies_ms": list(self.latencies_ms),
            "vlm_calls_planning": len(por_tipo["planejamento"]),
            "vlm_calls_vision": len(por_tipo["visao"]),
            "vlm_latencies_planning_ms": por_tipo["planejamento"],
            "vlm_latencies_vision_ms": por_tipo["visao"],
            "vlm_errors": erros,
            "vlm_attempts": [dict(a) for a in self.attempts],
            # pool de chaves / backend (issue #38): indices, nunca valores
            "vlm_backend_usado": backends_usados[-1] if backends_usados else None,
            "vlm_backends_usados": backends_usados,
            "vlm_modelos_usados": modelos_usados,
            "vlm_trocas_chave": trocas_chave,
            "vlm_trocas_backend": trocas_backend,
            "vlm_backend_trocado": any(b != PRIMARY for b in backends_usados),
            "vlm_chaves_usadas": sorted({a["key"] for a in ok}),
            "vlm_erros_por_chave": erros_chave,
            "vlm_eventos_pool": [dict(e) for e in self.eventos_pool],
        }

    # ------------------------------------------------------------ configuracao
    @classmethod
    def from_env(cls) -> VlmClient:
        legado = (os.environ.get("OPENAI_API_KEY") or "").strip()
        principal = (os.environ.get("LVLM_API_KEY") or "").strip()
        extras_env = os.environ.get("LVLM_API_KEYS_EXTRA")
        chaves = _split_keys(principal or legado) + _split_keys(extras_env)
        chaves = list(dict.fromkeys(chaves))
        if extras_env is not None and not _split_keys(extras_env):  # #123: `.env` com `LVLM_API_KEYS_EXTRA=""` deixa o pool com 1 chave
            log.warning("VLM: LVLM_API_KEYS_EXTRA esta definida mas VAZIA (nenhuma chave extra): o pool do primario tem so %d chave(s); "
                        "uma cota esgotada nao tem para onde rotacionar", len(chaves))
        if not chaves:
            raise VlmClientError("LVLM_API_KEY ou OPENAI_API_KEY não configurado.")

        api_base = (os.environ.get("LVLM_API_BASE") or "https://api.openai.com/v1").strip()
        model = (os.environ.get("LVLM_MODEL") or "gpt-4o-mini").strip()
        timeout = float(os.environ.get("LVLM_TIMEOUT_S") or 120.0)
        # LVLM_MAX_TOKENS: limite de saída (modelos com raciocínio gastam tokens
        # antes da resposta). LVLM_EXTRA_BODY: JSON mesclado no corpo da requisição,
        # ex. vLLM+Inkling: {"chat_template_kwargs": {"reasoning_effort": "low"}}
        max_tokens_env = (os.environ.get("LVLM_MAX_TOKENS") or "").strip()
        max_tokens = int(max_tokens_env) if max_tokens_env else None
        extra_env = (os.environ.get("LVLM_EXTRA_BODY") or "").strip()
        try:
            extra_body = json.loads(extra_env) if extra_env else None
        except json.JSONDecodeError as exc:
            raise VlmClientError(f"LVLM_EXTRA_BODY não é JSON válido: {exc}") from exc
        extra_body = validar_extra_body(extra_body, "LVLM_EXTRA_BODY")  # #122: recusa `model`

        fallbacks = cls._fallbacks_do_env(
            primario_base=api_base.rstrip("/"), primario_chaves=chaves, tem_lvlm_key=bool(principal), timeout=timeout,
        )
        return cls(
            VlmConfig(
                api_base=api_base.rstrip("/"), api_key=chaves[0], model=model,
                timeout_sec=timeout, max_tokens=max_tokens, extra_body=extra_body,
                api_keys_extra=tuple(chaves[1:]), fallbacks=tuple(fallbacks),
                quarantine_s=float(os.environ.get("LVLM_KEY_QUARANTINE_S") or 300.0),
                backoff_s=float(os.environ.get("LVLM_KEY_BACKOFF_S") or 0.5),
                infra_retentativas=int(os.environ.get("LVLM_INFRA_RETRIES") or 3),
                infra_backoff_s=float(os.environ.get("LVLM_INFRA_BACKOFF_S") or 2.0),
            )
        )

    @staticmethod
    def _fallbacks_do_env(
        *, primario_base: str, primario_chaves: list[str], tem_lvlm_key: bool, timeout: float
    ) -> list[VlmBackend]:
        out: list[VlmBackend] = []
        bruto = (os.environ.get("LVLM_FALLBACKS") or "").strip()
        if bruto:
            try:
                itens = json.loads(bruto)
            except json.JSONDecodeError as exc:
                raise VlmClientError(f"LVLM_FALLBACKS não é JSON válido: {exc}") from exc
            if not isinstance(itens, list):
                raise VlmClientError("LVLM_FALLBACKS deve ser uma lista JSON de objetos")
            for i, item in enumerate(itens):
                if not isinstance(item, dict):
                    raise VlmClientError(f"LVLM_FALLBACKS[{i}] não é um objeto")
                if item.get("api_key_env"):  # prefira apontar para uma variavel a gravar a chave no JSON
                    chaves = _split_keys(os.environ.get(str(item["api_key_env"])))
                else:
                    chaves = _split_keys(str(item.get("api_key", "")))
                if not chaves:
                    raise VlmClientError(f"LVLM_FALLBACKS[{i}] sem chave (api_key ou api_key_env com valor)")
                out.append(VlmBackend(
                    nome=f"fallback_{len(out)}",
                    api_base=str(item.get("api_base") or "https://api.openai.com/v1").rstrip("/"),
                    api_keys=tuple(chaves), model=str(item.get("model") or "gpt-4o-mini"),
                    timeout_sec=float(item.get("timeout_s") or timeout),
                    max_tokens=int(item["max_tokens"]) if item.get("max_tokens") else None,
                    # valor BRUTO: uma lista/texto/numero era descartado em silencio; agora `validar_extra_body` falha explicitamente
                    extra_body=validar_extra_body(item.get("extra_body"), f"LVLM_FALLBACKS[{i}].extra_body"),
                ))
        # OPENAI_*: so e um fallback quando o principal e outro (LVLM_API_KEY definida); senao seria ele mesmo
        openai_keys = _split_keys(os.environ.get("OPENAI_API_KEY"))
        if tem_lvlm_key and openai_keys:
            base = (os.environ.get("OPENAI_API_BASE") or "https://api.openai.com/v1").strip().rstrip("/")
            if not (base == primario_base and openai_keys == primario_chaves):
                out.append(VlmBackend(
                    nome=f"fallback_{len(out)}", api_base=base, api_keys=tuple(openai_keys),
                    model=(os.environ.get("OPENAI_MODEL") or "gpt-4o-mini").strip(), timeout_sec=timeout,
                ))
        return out

    @property
    def model(self) -> str:
        return self.config.model

    @property
    def api_base(self) -> str:
        return self.config.api_base

    @property
    def chat_completions_url(self) -> str:
        return _chat_url(self.config.api_base)

    # ------------------------------------------------------------ pool
    def _ordem_chaves(self, b_idx: int) -> list[int]:
        """Chaves do backend fora de quarentena, comecando pela ultima que funcionou."""
        agora = self._clock()
        n = len(self._backends[b_idx].api_keys)
        inicio = self._sticky.get(b_idx, 0) % max(n, 1)
        ordem: list[int] = []
        for k in [(inicio + d) % n for d in range(n)]:
            ate = self._quarentena.get((b_idx, k))
            if ate is not None and ate > agora:
                continue
            self._quarentena.pop((b_idx, k), None)
            self._quarentena_http.pop((b_idx, k), None)
            ordem.append(k)
        return ordem

    def _quarentena_s(self, retry_after: float | None) -> float:
        base = max(float(self.config.quarantine_s), 0.0)
        return max(base, retry_after) if retry_after else base

    def _motivos_da_quarentena(self) -> set[str]:
        """`http_<codigo>` que mantem chaves em quarentena agora (so os codigos; nunca chaves)."""
        agora = self._clock()
        return {f"http_{self._quarentena_http[par]}" for par, ate in self._quarentena.items()
                if ate > agora and par in self._quarentena_http}

    def chaves_em_quarentena(self) -> dict[str, float]:
        """`backend:indice` -> segundos restantes (so indices)."""
        agora = self._clock()
        return {
            f"{self._backends[b].nome}:{k}": round(ate - agora, 1)
            for (b, k), ate in sorted(self._quarentena.items()) if ate > agora
        }

    def _corpo(
        self, backend: VlmBackend, messages: list[dict[str, Any]], tools: list[dict[str, Any]] | None, temperature: float
    ) -> dict[str, Any]:
        body: dict[str, Any] = {CAMPO_MODELO: backend.model, "messages": messages, "temperature": temperature}
        if tools:
            body["tools"] = tools
            body["tool_choice"] = "auto"
        if backend.max_tokens:
            body["max_tokens"] = backend.max_tokens
        if backend.extra_body:
            # defesa em profundidade (#122): validado e copiado na construcao, e conferido DE NOVO na montagem de cada requisicao (a chave, nao so
            # o valor: um `model` igual ao configurado tambem e recusado, porque o manifest nao o registraria como parte do `extra_body`)
            validar_extra_body(backend.extra_body, f"extra_body do backend {backend.nome!r}")
            body.update(backend.extra_body)
        if body[CAMPO_MODELO] != backend.model:
            raise VlmClientError(f"corpo da requisicao com model={body[CAMPO_MODELO]!r} diferente do backend {backend.nome!r} ({backend.model!r})")
        return body

    def chat(
        self,
        messages: list[dict[str, Any]],
        *,
        tools: list[dict[str, Any]] | None = None,
        temperature: float = 0.2,
        kind: str = "planejamento",
    ) -> dict[str, Any]:
        """Uma chamada logica: rotaciona chaves (429/401) e, esgotado o pool, usa o fallback declarado.

        `kind`: `planejamento` (laco do agente) ou `visao` (tools que olham a imagem). Cada tentativa
        HTTP entra na telemetria.
        """
        self._checar_prazo()
        ultimo: _ChaveRejeitada | _FalhaInfra | None = None
        sem_cota = False  # algum 429 nesta chamada (#123)
        tentativas = 0
        em_quarentena_total = True
        for b_idx, backend in enumerate(self._backends):
            ordem = self._ordem_chaves(b_idx)
            if not ordem:
                continue
            em_quarentena_total = False
            body = self._corpo(backend, messages, tools, temperature)
            for pos, k in enumerate(ordem):
                if pos > 0:
                    self._dormir(min(self.config.backoff_s * (2 ** (pos - 1)), self.config.backoff_max_s))
                tentativas += 1
                try:
                    data = self._tentativa_com_retentativa(backend, k, body, kind)
                except _ChaveRejeitada as rej:
                    ultimo = rej
                    sem_cota = sem_cota or rej.status == 429
                    self._quarentena[(b_idx, k)] = self._clock() + self._quarentena_s(rej.retry_after)
                    self._quarentena_http[(b_idx, k)] = rej.status
                    if pos + 1 < len(ordem):
                        self._emitir("chave_trocada", backend=backend.nome, de=k, para=ordem[pos + 1], http=rej.status)
                    continue
                except _FalhaInfra as falha:  # retentativas esgotadas nesta chave: rotaciona, SEM quarentena
                    ultimo = falha
                    if pos + 1 < len(ordem):
                        self._emitir("chave_trocada", backend=backend.nome, de=k, para=ordem[pos + 1], motivo=falha.tipo)
                    continue
                self._sticky[b_idx] = k
                if b_idx != self._ultimo_backend:  # nunca silencioso: troca de backend/modelo vira evento
                    self._emitir(
                        "backend_trocado", de=self._backends[self._ultimo_backend].nome, para=backend.nome,
                        modelo=backend.model,
                        motivo="chaves do backend anterior falharam (429/401/5xx/timeout) ou em quarentena"
                        if b_idx > self._ultimo_backend else "backend principal voltou a responder",
                    )
                    self._ultimo_backend = b_idx
                return data
        if em_quarentena_total:
            esp = self.chaves_em_quarentena()
            mensagem = (f"VLM: todas as chaves dos {len(self._backends)} backend(s) estao em quarentena "
                        f"({len(esp)} chave(s); a primeira libera em {min(esp.values(), default=0):.0f}s)")
            if DESFECHO_COTA in self._motivos_da_quarentena():  # quarentena de uma missao anterior por cota: continua sem VLM (#123)
                raise VlmIndisponivelError(mensagem, DESFECHO_COTA)
            raise VlmClientError(mensagem)
        assert ultimo is not None
        if isinstance(ultimo, _FalhaInfra):
            # a ULTIMA falha (retentativas esgotadas) pode ter cruzado o prazo: a causa e o tempo, nao o provedor (#68)
            self._checar_prazo()
            raise VlmIndisponivelError(
                f"VLM indisponivel ({ultimo.tipo}): {self.redigir(ultimo.detail)} "
                f"(retentativas e rotacao esgotadas apos {tentativas} chave(s)/backend(s) tentado(s))",
                ultimo.tipo,
            )
        mensagem = (f"VLM HTTP {ultimo.status}: {self.redigir(ultimo.detail)} "
                    f"(pool esgotado apos {tentativas} tentativa(s); quarentena: {sorted(self.chaves_em_quarentena())})")
        if sem_cota:  # cota esgotada em todo o pool: o VLM esta indisponivel, nao e erro da condicao (#123)
            raise VlmIndisponivelError(mensagem, DESFECHO_COTA)
        raise VlmClientError(mensagem)

    def _tentativa_com_retentativa(self, backend: VlmBackend, key: int, body: dict[str, Any], kind: str) -> dict[str, Any]:
        """Uma tentativa na chave `key`; em 5xx/timeout/conexao retenta com backoff exponencial na MESMA chave."""
        extras = max(int(self.config.infra_retentativas), 0)
        for n in range(extras + 1):
            self._checar_prazo()
            try:
                return self._tentativa(backend, key, body, kind)
            except _FalhaInfra as falha:
                if n >= extras:
                    raise
                espera = min(self.config.infra_backoff_s * (2 ** n), self.config.infra_backoff_max_s)
                self._emitir("retentativa", backend=backend.nome, key=key, motivo=falha.tipo,
                             tentativa=n + 1, de=extras, espera_s=espera)
                self._dormir(espera)
        raise AssertionError("inalcancavel")  # pragma: no cover

    def _timeout_da_requisicao(self, backend: VlmBackend) -> float:
        """`min(timeout do backend, prazo restante da missao)`: a requisicao nunca ultrapassa o orcamento (#68)."""
        restante = self._prazo.restante() if self._prazo is not None else None
        if restante is None:
            return backend.timeout_sec
        if restante < TIMEOUT_MIN_S:  # sem orcamento nem para o piso: nao abre requisicao (#73 item 2)
            raise PrazoMissaoExcedido(f"prazo restante ({float(restante):.3f}s) menor que o piso de {TIMEOUT_MIN_S}s")
        return min(backend.timeout_sec, float(restante))

    def _tentativa(self, backend: VlmBackend, key: int, body: dict[str, Any], kind: str) -> dict[str, Any]:
        """Uma tentativa HTTP com a chave `key` do backend."""
        timeout = self._timeout_da_requisicao(backend)  # antes de abrir qualquer coisa: pode levantar PrazoMissaoExcedido
        req = urllib.request.Request(
            _chat_url(backend.api_base),
            data=json.dumps(body).encode("utf-8"),
            headers={
                "Content-Type": "application/json",
                "Authorization": f"Bearer {backend.api_keys[key]}",
            },
            method="POST",
        )
        t0 = time.monotonic()
        outcome = DESFECHO_ERRO_INESPERADO  # `ok` so depois de validar a resposta (#63 item 5)
        try:
            with urllib.request.urlopen(req, timeout=timeout) as resp:
                raw = resp.read().decode("utf-8")
            try:
                data = json.loads(raw)
            except json.JSONDecodeError as exc:
                outcome = DESFECHO_RESPOSTA_NAO_JSON
                # sem corpo bruto: a mensagem vai a /v2/status e ao log (#63 item 3)
                raise VlmClientError(f"VLM respondeu algo que nao e JSON ({len(raw)} bytes; corpo omitido)") from exc
            try:
                self.assistant_message(data)
            except VlmClientError as exc:
                outcome = DESFECHO_RESPOSTA_INVALIDA
                # a forma da resposta vai a /v2/status: nomes de campo podem conter a chave configurada (#68)
                raise VlmClientError(self.redigir(str(exc))) from exc
            outcome = DESFECHO_OK
            return data
        except urllib.error.HTTPError as exc:
            outcome = f"http_{exc.code}"
            corpo_erro = self._ler_corpo_erro(exc)
            detail = self.redigir(self._diagnostico_http(corpo_erro))
            if exc.code in HTTP_ROTACIONA:
                retry = None
                try:
                    retry = float(exc.headers.get("Retry-After")) if exc.headers.get("Retry-After") else None
                except (TypeError, ValueError):
                    retry = None
                raise _ChaveRejeitada(exc.code, detail[:300], retry) from exc
            if eh_desfecho_infra(outcome):
                raise _FalhaInfra(outcome, f"VLM HTTP {exc.code}: {detail[:300]}") from exc
            raise VlmRequisicaoError(f"VLM HTTP {exc.code}: {detail}{self._marca_sem_tools(exc.code, corpo_erro)}",
                                     exc.code) from exc
        except urllib.error.URLError as exc:
            outcome = DESFECHO_TIMEOUT if isinstance(exc.reason, (socket.timeout, TimeoutError)) else DESFECHO_URL_ERROR
            raise _FalhaInfra(outcome, f"VLM request failed: {type(exc.reason).__name__}") from exc
        except (socket.timeout, TimeoutError) as exc:
            outcome = DESFECHO_TIMEOUT
            raise _FalhaInfra(outcome, "VLM request timeout") from exc
        except (OSError, http.client.HTTPException) as exc:  # RemoteDisconnected, reset, SSL, IncompleteRead...
            outcome = DESFECHO_URL_ERROR
            raise _FalhaInfra(outcome, f"VLM connection failed: {type(exc).__name__}") from exc
        finally:
            self._registrar(kind, outcome, round((time.monotonic() - t0) * 1000.0, 1), backend, key, str(body.get(CAMPO_MODELO)))

    @staticmethod
    def _ler_corpo_erro(exc: urllib.error.HTTPError) -> str:
        """Corpo do erro HTTP; falha de leitura (timeout/desconexao) nao muda o status ja conhecido."""
        try:
            return exc.read().decode("utf-8", errors="replace")
        except (OSError, http.client.HTTPException) as leitura:  # socket.timeout/TimeoutError sao OSError
            return f"(corpo ilegivel: {type(leitura).__name__})"

    @staticmethod
    def _diagnostico_http(corpo: str) -> str:
        """Diagnostico de um corpo de erro HTTP SEM o corpo: tamanho e, so de um objeto JSON, os nomes de campo do
        conjunto `CAMPOS_DIAGNOSTICO` (#77). Vai a /v2/status e ao log; o provedor pode ecoar a chave em qualquer trecho."""
        try:
            dados = json.loads(corpo)
        except ValueError:
            return f"corpo nao-JSON ({len(corpo)} caracteres; corpo omitido)"
        if not isinstance(dados, dict):
            return f"corpo {type(dados).__name__} ({len(corpo)} caracteres; corpo omitido)"
        campos = ", ".join(c for c in CAMPOS_DIAGNOSTICO if c in dados)
        return f"corpo JSON ({len(corpo)} caracteres; campos: {campos or 'nenhum'}; corpo omitido)"

    @staticmethod
    def _marca_sem_tools(status: int, corpo: str) -> str:
        """Marca fixa (nunca o texto do provedor) quando um 4xx recusa tools nativas: o agente troca de protocolo por ela."""
        texto = corpo.lower()
        recusou = "does not support tools" in texto or "tools are not supported" in texto
        return " [does not support tools]" if 400 <= status < 500 and recusou else ""

    @staticmethod
    def assistant_message(response: dict[str, Any]) -> dict[str, Any]:
        try:
            message = response["choices"][0]["message"]
        except (KeyError, IndexError, TypeError) as exc:
            raise VlmClientError(f"Resposta VLM inválida: {VlmClient._resumo_resposta(response)}") from exc
        if not isinstance(message, dict):
            raise VlmClientError(f"Resposta VLM inválida: {VlmClient._resumo_resposta(response)}")
        return message

    @staticmethod
    def _resumo_resposta(response: Any) -> str:
        """Forma da resposta malformada SEM o corpo (so tipo e nomes de campo, saneados): vai a /v2/status."""
        if isinstance(response, dict):
            campos = ", ".join(c for c in CAMPOS_DIAGNOSTICO if c in response)
            return f"objeto sem choices[0].message ({len(response)} campo(s); permitidos presentes: {campos or 'nenhum'})"
        return f"{type(response).__name__} em vez de objeto com choices[0].message"
