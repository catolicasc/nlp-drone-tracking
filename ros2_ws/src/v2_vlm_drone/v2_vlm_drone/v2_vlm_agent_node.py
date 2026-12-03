"""Main ROS 2 node for the Oracle Vision V2 VLM-only agent."""

from __future__ import annotations

import json
import os
import threading
import uuid
from typing import Any

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String

from .memory import V2Memory
from .ros_tools import V2RosTools
from .tool_defs import json_tool_protocol_prompt, system_prompt, tool_schemas
from .vlm_client import ERRO_TIPO_INFRA_VLM, VlmClient, VlmClientError, VlmIndisponivelError


class V2VlmAgentNode(Node):
    def __init__(self) -> None:
        super().__init__("v2_vlm_agent")

        self.declare_parameter("task_topic", "/v2/task")
        self.declare_parameter("status_topic", "/v2/status")
        self.declare_parameter("max_steps", 25)
        self.declare_parameter("min_alt_m", 0.5)
        self.declare_parameter("max_alt_m", 10.0)
        self.declare_parameter("max_radius_m", 15.0)
        self.declare_parameter("setpoint_rate_hz", 20.0)
        self.declare_parameter("pre_setpoints_sec", 5.0)
        self.declare_parameter("search_timeout_sec", 180.0)
        self.declare_parameter("min_battery_pct", 15.0)
        # Orcamento de tempo da missao (protocolo c01: 600 s de SIMULACAO, base /clock; sem /clock vale
        # a parede) e teto de parede de seguranca para o caso de /clock congelado. `search_timeout_sec`
        # (acima) usa a mesma base. O no roda com use_sim_time:=false e le /clock EXPLICITAMENTE: com
        # use_sim_time:=true os timers/sleeps do rclpy (setpoints a 20 Hz, esperas) parariam junto com o
        # clock do Isaac e o teto de parede nunca dispararia (docs/gravacao_runs.md, "Relogio de simulacao").
        self.declare_parameter("mission_deadline_s", 600.0)
        self.declare_parameter("mission_wall_cap_s", 3600.0)
        # Modo de percepcao das tools (protocolo c01): hybrid | yolo_only | vlm_only.
        self.declare_parameter("perception_mode", os.environ.get("PERCEPTION_MODE", "hybrid"))

        try:
            self._vlm = VlmClient.from_env()
        except VlmClientError as exc:
            self.get_logger().error(str(exc))
            raise

        self._memory = V2Memory()
        # trocas de chave e de backend/modelo do pool viram eventos em /v2/status (nunca silenciosas)
        self._vlm.on_event = lambda ev: self._publish_status({"event": "vlm_failover", **ev})
        self._status_pub = self.create_publisher(
            String,
            self.get_parameter("status_topic").get_parameter_value().string_value,
            10,
        )
        self._tools = V2RosTools(
            self,
            self._memory,
            self._vlm,
            min_alt_m=self.get_parameter("min_alt_m").value,
            max_alt_m=self.get_parameter("max_alt_m").value,
            max_radius_m=self.get_parameter("max_radius_m").value,
            rate_hz=self.get_parameter("setpoint_rate_hz").value,
            pre_setpoints_sec=self.get_parameter("pre_setpoints_sec").value,
            search_timeout_sec=self.get_parameter("search_timeout_sec").value,
            min_battery_pct=self.get_parameter("min_battery_pct").value,
            perception_mode=str(self.get_parameter("perception_mode").value),
        )

        self._lock = threading.Lock()
        self._mission_id: str | None = None  # correlaciona os eventos de uma missao no recorder
        self._busy = False
        self._thread: threading.Thread | None = None
        self._native_tools_supported = True
        self.create_subscription(
            String,
            self.get_parameter("task_topic").get_parameter_value().string_value,
            self._on_task,
            10,
        )
        self._publish_status({"event": "ready", "model": self._vlm.model, "api_base": self._vlm.api_base, "perception_mode": self._tools.perception_mode})
        self.get_logger().info("V2 VLM agent aguardando tarefas em /v2/task")

    def _publish_status(self, payload: dict[str, Any]) -> None:
        if self._mission_id and "mission_id" not in payload and payload.get("event") != "ready":
            payload = {**payload, "mission_id": self._mission_id}
        msg = String()
        msg.data = json.dumps(payload, ensure_ascii=False)
        self._status_pub.publish(msg)
        self.get_logger().info(msg.data)

    @staticmethod
    def _is_emergency_land(text: str) -> bool:
        low = text.lower()
        return any(word in low for word in ("land", "pouse", "pousar", "pare", "stop", "emergência", "emergencia"))

    def _on_task(self, msg: String) -> None:
        task = msg.data.strip()
        if not task:
            return

        with self._lock:
            if self._busy:
                if self._is_emergency_land(task):
                    self._publish_status({"event": "interrupt_land", "task": task})
                    # força: emergência pousa mesmo sem alvo confirmado
                    self._tools.land({"force": True})
                    return
                self._publish_status({"event": "rejected_busy", "task": task})
                return
            self._busy = True

        self._thread = threading.Thread(target=self._run_task, args=(task,), daemon=True)
        self._thread.start()

    def _run_task(self, task: str) -> None:
        self._mission_id = uuid.uuid4().hex[:12]
        self._tools.reset_task()
        self._memory.reset_for_task(task)
        self._publish_status(
            {
                "event": "started",
                "task": task,
                "model": self._vlm.model,
                "vlm_pool": self._vlm.describe(),
                "max_steps": int(self.get_parameter("max_steps").value),
                "limits": {
                    "min_alt_m": float(self.get_parameter("min_alt_m").value),
                    "max_alt_m": float(self.get_parameter("max_alt_m").value),
                    "max_radius_m": float(self.get_parameter("max_radius_m").value),
                },
                "yolo_model": os.environ.get("YOLO_MODEL", "yolov8n.pt"),
                "yolo_conf": self._tools.yolo_conf,
                "yolo_confirm_vlm": self._tools.yolo_confirm_vlm,
                "mission_deadline_s": float(self.get_parameter("mission_deadline_s").value),
                "search_timeout_sec": float(self.get_parameter("search_timeout_sec").value),
                "perception_mode": self._tools.perception_mode,
            }
        )
        self._vlm.reset_stats()
        self._tools.setpoints_clamped = 0
        self._tools.start_mission(
            float(self.get_parameter("mission_deadline_s").value),
            float(self.get_parameter("mission_wall_cap_s").value),
        )

        messages: list[dict[str, Any]] = [
            {"role": "system", "content": system_prompt(self._tools.perception_mode)},
            {
                "role": "user",
                "content": (
                    f"Tarefa do operador: {task}\n\n"
                    f"Memória atual:\n{self._memory.summary()}\n\n"
                    "Planeje e execute usando somente as tools disponíveis."
                ),
            },
        ]

        try:
            max_steps = int(self.get_parameter("max_steps").value)
            for step in range(1, max_steps + 1):
                estourou, motivo = self._tools.deadline_exceeded()
                if estourou:
                    self._publish_status({"event": "timeout_tempo", "motivo": motivo})
                    self._finish({"event": "finished", "success": False, "timeout": "tempo",
                                  "summary": f"Missão encerrada por orçamento de tempo: {motivo}"})
                    return
                self._publish_status({"event": "vlm_step", "step": step, "max_steps": max_steps})
                response = self._chat_for_next_tool(messages)
                assistant = self._vlm.assistant_message(response)
                messages.append(assistant)

                tool_calls = self._extract_tool_calls(assistant)
                if not tool_calls:
                    content = assistant.get("content") or ""
                    self._publish_status(
                        {
                            "event": "no_tool_call",
                            "content": content,
                            "hint": "O VLM deve finalizar usando complete_task.",
                        }
                    )
                    break

                for call in tool_calls:
                    function = call.get("function") or {}
                    name = str(function.get("name", ""))
                    raw_args = function.get("arguments") or "{}"
                    try:
                        args = json.loads(raw_args) if isinstance(raw_args, str) else dict(raw_args)
                    except json.JSONDecodeError as exc:
                        result = json.dumps({"ok": False, "error": f"JSON inválido: {exc}"}, ensure_ascii=False)
                    else:
                        result = self._tools.execute(name, args)
                    self._publish_status({"event": "tool_result", "tool": name, "result": result})
                    if self._native_tools_supported:
                        messages.append(
                            {
                                "role": "tool",
                                "tool_call_id": call.get("id", name),
                                "name": name,
                                "content": result,
                            }
                        )
                    else:
                        messages.append(
                            {
                                "role": "user",
                                "content": f"Resultado da tool {name}: {result}\nEscolha a próxima tool em JSON.",
                            }
                        )
                    if self._tools.task_done:
                        self._finish({"event": "finished", **(self._tools.task_result or {})})
                        return

            if not self._tools.task_done:
                self._finish(
                    {
                        "event": "finished",
                        "success": False,
                        "summary": "Missão terminou sem complete_task do VLM.",
                    }
                )
        except VlmIndisponivelError as exc:
            self._finish_infra_vlm(exc)
        except Exception as exc:  # noqa: BLE001
            self._finish({"event": "error", "success": False, "error": str(exc)})
        finally:
            with self._lock:
                self._busy = False

    def _finish_infra_vlm(self, exc: VlmIndisponivelError) -> None:
        """VLM fora do ar apos retentativas e rotacao (#62): tenta pousar com seguranca e encerra com `erro_tipo`.

        O manifest invalida a run (`infra: vlm indisponivel`) em vez de contar fracasso da condicao.
        """
        self.get_logger().error(f"VLM indisponivel ({exc.tipo}): {exc}")
        try:
            abort = self._tools.execute("safe_abort", {"reason": f"VLM indisponivel ({exc.tipo})"})
        except Exception as abort_exc:  # noqa: BLE001 - o encerramento da missao nao pode depender do aborto
            self.get_logger().warning(f"safe_abort apos falha do VLM falhou: {abort_exc}")
            abort = json.dumps({"ok": False, "error": str(abort_exc)}, ensure_ascii=False)
        self._publish_status({"event": "tool_result", "tool": "safe_abort", "result": abort})
        self._finish({"event": "error", "success": False, "error": str(exc),
                      "erro_tipo": ERRO_TIPO_INFRA_VLM, "vlm_tipo": exc.tipo})

    def _finish(self, payload: dict[str, Any]) -> None:
        """Publica as estatisticas da missao (consumidas pelo v2_run_recorder) e o evento final."""
        elapsed, base = self._tools.mission_elapsed()
        self._publish_status(
            {
                "event": "mission_stats",
                **self._vlm.stats(),
                "setpoints_clamped": int(getattr(self._tools, "setpoints_clamped", 0)),
                "mission_elapsed_s": round(elapsed, 2),
                "mission_elapsed_base": base,
            }
        )
        self._publish_status(payload)

    @staticmethod
    def _tools_not_supported(exc: VlmClientError) -> bool:
        text = str(exc).lower()
        return "does not support tools" in text or "tools are not supported" in text

    def _chat_for_next_tool(self, messages: list[dict[str, Any]]) -> dict[str, Any]:
        if self._native_tools_supported:
            try:
                return self._vlm.chat(messages, tools=tool_schemas(self._tools.perception_mode))
            except VlmClientError as exc:
                if not self._tools_not_supported(exc):
                    raise
                self._native_tools_supported = False
                self._publish_status(
                    {
                        "event": "tool_mode",
                        "mode": "json",
                        "reason": "modelo local não suporta OpenAI tools nativas",
                    }
                )
        json_messages = messages + [{"role": "system", "content": json_tool_protocol_prompt(self._tools.perception_mode)}]
        return self._vlm.chat(json_messages)

    @staticmethod
    def _json_from_content(content: str) -> dict[str, Any] | None:
        text = content.strip()
        if text.startswith("```"):
            text = text.strip("`")
            if text.lower().startswith("json"):
                text = text[4:].strip()
        start = text.find("{")
        end = text.rfind("}")
        if start >= 0 and end > start:
            text = text[start : end + 1]
        try:
            parsed = json.loads(text)
        except json.JSONDecodeError:
            return None
        return parsed if isinstance(parsed, dict) else None

    def _extract_tool_calls(self, assistant: dict[str, Any]) -> list[dict[str, Any]]:
        native_calls = assistant.get("tool_calls") or []
        if native_calls:
            return native_calls

        parsed = self._json_from_content(str(assistant.get("content") or ""))
        if not parsed:
            return []
        raw_calls = parsed.get("tool_calls")
        if raw_calls is None and "tool" in parsed:
            raw_calls = [parsed]
        if not isinstance(raw_calls, list):
            return []

        calls: list[dict[str, Any]] = []
        for idx, raw in enumerate(raw_calls):
            if not isinstance(raw, dict):
                continue
            name = str(raw.get("tool") or raw.get("name") or "")
            args = raw.get("arguments") or raw.get("args") or {}
            if not name:
                continue
            calls.append(
                {
                    "id": f"json_tool_{idx}",
                    "function": {
                        "name": name,
                        "arguments": json.dumps(args if isinstance(args, dict) else {}, ensure_ascii=False),
                    },
                }
            )
        return calls


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = V2VlmAgentNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
