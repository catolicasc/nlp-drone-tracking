"""OpenAI-compatible VLM client for Oracle Vision V2."""

from __future__ import annotations

import json
import time
import os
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
        # Telemetria para o gravador de execucoes (v2_run_recorder): numero de
        # chamadas e latencia de parede (ms) de cada chat completion.
        self.calls = 0
        self.latencies_ms: list[float] = []
        self.config = config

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
    ) -> dict[str, Any]:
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
        try:
            with urllib.request.urlopen(req, timeout=self.config.timeout_sec) as resp:
                data = json.loads(resp.read().decode("utf-8"))
            self.calls += 1
            self.latencies_ms.append(round((time.monotonic() - t0) * 1000.0, 1))
            return data
        except urllib.error.HTTPError as exc:
            detail = exc.read().decode("utf-8", errors="replace")
            raise VlmClientError(f"VLM HTTP {exc.code}: {detail}") from exc
        except urllib.error.URLError as exc:
            raise VlmClientError(f"VLM request failed: {exc}") from exc

    @staticmethod
    def assistant_message(response: dict[str, Any]) -> dict[str, Any]:
        try:
            return response["choices"][0]["message"]
        except (KeyError, IndexError) as exc:
            raise VlmClientError(f"Resposta VLM inválida: {response}") from exc
