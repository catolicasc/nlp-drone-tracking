"""OpenAI-compatible VLM client for Oracle Vision V2."""

from __future__ import annotations

import json
import os
import socket
import time
import urllib.error
import urllib.request
from dataclasses import dataclass
from typing import Any


class VlmClientError(RuntimeError):
    pass


@dataclass(frozen=True)
class VlmConfig:
    api_base: str
    api_key: str
    model: str
    timeout_sec: float = 120.0
    max_tokens: int | None = None
    extra_body: dict[str, Any] | None = None


class VlmClient:
    def __init__(self, config: VlmConfig) -> None:
        # Telemetria para o gravador de execucoes (v2_run_recorder). Conta TENTATIVAS HTTP
        # (sucesso, erro HTTP, timeout, resposta invalida), nao so as respostas decodificadas:
        # uma condicao com muitas falhas nao pode parecer mais economica (C11 do parecer).
        self.config = config
        self.reset_stats()

    # ------------------------------------------------------------ telemetria
    def reset_stats(self) -> None:
        self.calls = 0  # tentativas HTTP, todos os tipos
        self.latencies_ms: list[float] = []
        self.attempts: list[dict[str, Any]] = []  # {"kind", "outcome", "ms"}

    def _registrar(self, kind: str, outcome: str, ms: float) -> None:
        self.calls += 1
        self.latencies_ms.append(ms)
        self.attempts.append({"kind": kind, "outcome": outcome, "ms": ms})

    def stats(self) -> dict[str, Any]:
        """Campos de `mission_stats` (planejamento do agente x visao das tools; erros por desfecho)."""
        por_tipo = {"planejamento": [], "visao": []}  # type: dict[str, list[float]]
        erros: dict[str, int] = {}
        for a in self.attempts:
            por_tipo.setdefault(a["kind"], []).append(a["ms"])
            if a["outcome"] != "ok":
                erros[a["outcome"]] = erros.get(a["outcome"], 0) + 1
        return {
            "vlm_calls": int(self.calls),
            "vlm_latencies_ms": list(self.latencies_ms),
            "vlm_calls_planning": len(por_tipo["planejamento"]),
            "vlm_calls_vision": len(por_tipo["visao"]),
            "vlm_latencies_planning_ms": por_tipo["planejamento"],
            "vlm_latencies_vision_ms": por_tipo["visao"],
            "vlm_errors": erros,
            "vlm_attempts": [dict(a) for a in self.attempts],
        }

    @classmethod
    def from_env(cls) -> VlmClient:
        api_key = (
            os.environ.get("LVLM_API_KEY")
            or os.environ.get("OPENAI_API_KEY")
            or ""
        ).strip()
        if not api_key:
            raise VlmClientError(
                "LVLM_API_KEY ou OPENAI_API_KEY não configurado."
            )

        api_base = (
            os.environ.get("LVLM_API_BASE")
            or "https://api.openai.com/v1"
        ).strip()
        model = (
            os.environ.get("LVLM_MODEL")
            or "gpt-4o-mini"
        ).strip()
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
        return cls(
            VlmConfig(
                api_base=api_base.rstrip("/"), api_key=api_key, model=model,
                timeout_sec=timeout, max_tokens=max_tokens, extra_body=extra_body,
            )
        )

    @property
    def model(self) -> str:
        return self.config.model

    @property
    def api_base(self) -> str:
        return self.config.api_base

    @property
    def chat_completions_url(self) -> str:
        if self.config.api_base.endswith("/chat/completions"):
            return self.config.api_base
        return f"{self.config.api_base}/chat/completions"

    def chat(
        self,
        messages: list[dict[str, Any]],
        *,
        tools: list[dict[str, Any]] | None = None,
        temperature: float = 0.2,
        kind: str = "planejamento",
    ) -> dict[str, Any]:
        """Uma tentativa HTTP. `kind`: `planejamento` (laco do agente) ou `visao` (tools que olham a imagem)."""
        body: dict[str, Any] = {
            "model": self.config.model,
            "messages": messages,
            "temperature": temperature,
        }
        if tools:
            body["tools"] = tools
            body["tool_choice"] = "auto"
        if self.config.max_tokens:
            body["max_tokens"] = self.config.max_tokens
        if self.config.extra_body:
            body.update(self.config.extra_body)

        req = urllib.request.Request(
            self.chat_completions_url,
            data=json.dumps(body).encode("utf-8"),
            headers={
                "Content-Type": "application/json",
                "Authorization": f"Bearer {self.config.api_key}",
            },
            method="POST",
        )
        t0 = time.monotonic()
        outcome = "ok"
        try:
            with urllib.request.urlopen(req, timeout=self.config.timeout_sec) as resp:
                raw = resp.read().decode("utf-8")
            try:
                data = json.loads(raw)
            except json.JSONDecodeError as exc:
                outcome = "resposta_nao_json"
                raise VlmClientError(f"VLM respondeu algo que nao e JSON: {raw[:200]!r}") from exc
            try:
                self.assistant_message(data)
            except VlmClientError:
                outcome = "resposta_invalida"
                raise
            return data
        except urllib.error.HTTPError as exc:
            outcome = f"http_{exc.code}"
            detail = exc.read().decode("utf-8", errors="replace")
            raise VlmClientError(f"VLM HTTP {exc.code}: {detail}") from exc
        except urllib.error.URLError as exc:
            outcome = "timeout" if isinstance(exc.reason, (socket.timeout, TimeoutError)) else "url_error"
            raise VlmClientError(f"VLM request failed: {exc}") from exc
        except (socket.timeout, TimeoutError) as exc:
            outcome = "timeout"
            raise VlmClientError(f"VLM request timeout: {exc}") from exc
        finally:
            self._registrar(kind, outcome, round((time.monotonic() - t0) * 1000.0, 1))

    @staticmethod
    def assistant_message(response: dict[str, Any]) -> dict[str, Any]:
        try:
            message = response["choices"][0]["message"]
        except (KeyError, IndexError, TypeError) as exc:
            raise VlmClientError(f"Resposta VLM inválida: {response}") from exc
        if not isinstance(message, dict):
            raise VlmClientError(f"Resposta VLM inválida: {response}")
        return message
