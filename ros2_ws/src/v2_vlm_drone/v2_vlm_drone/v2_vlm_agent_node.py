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

from .confirmacao_instancia import regra_confirmacao
from .postura_caixa import CAMERA_PITCH_DOWN_DEG_PADRAO
from .frame_pose import CAMERA_INFO_DT_MAX_S_PADRAO, POSE_DT_MAX_S_PADRAO
from .memory import V2Memory
from .ros_tools import V2RosTools
from .tool_defs import SCAN_STEP_DEG_PADRAO, SETTLE_SEC_PADRAO, json_tool_protocol_prompt, system_prompt, tool_schemas
from .status_events import (
    CAMINHOS_DETECTOR_LOCAL, CAMINHOS_DIGEST_LOCAL, CAMPOS_IDENTIFICACAO, CAMPOS_VOCABULARIO_LOCAL, ERRO_TIPO_INFRA_VLM, EVENTOS_COM_DETECTOR, TOOL_DESCONHECIDA,
    json_sem_campos_so_gravador,
)
from .vlm_client import PrazoMissaoExcedido, VlmClient, VlmClientError, VlmEncerraMissao, VlmIndisponivelError, VlmRequisicaoError

# vocabulario de tools conhecido (independe do perception_mode: `inspect_camera` e conhecida, so bloqueada em yolo_only)
_NOMES_TOOLS = frozenset(t["function"]["name"] for t in tool_schemas("hybrid"))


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
        # Tolerancias (s) de associacao do quadro: pose e CameraInfo so valem para a re-projecao se forem da MESMA base
        # temporal da imagem com atraso <= estas (#102; padroes e justificativa em `frame_pose.py`). Registradas em
        # `started.amostragem`.
        self.declare_parameter("pose_dt_max_s", POSE_DT_MAX_S_PADRAO)
        self.declare_parameter("camera_info_dt_max_s", CAMERA_INFO_DT_MAX_S_PADRAO)
        # inclinacao da camera (sim.yaml `sensors.camera.pitch_down_deg`; `v2_agent.sh` passa o valor efetivo): a geometria
        # da postura dos bracos sem VLM a exige (#111)
        self.declare_parameter("camera_pitch_down_deg", CAMERA_PITCH_DOWN_DEG_PADRAO)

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
            pose_dt_max_s=float(self.get_parameter("pose_dt_max_s").value),
            camera_info_dt_max_s=float(self.get_parameter("camera_info_dt_max_s").value),
            camera_pitch_down_deg=float(self.get_parameter("camera_pitch_down_deg").value),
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
        self._publish_status({"event": "ready", "model": self._vlm.model, "api_base": self._vlm.api_base, "perception_mode": self._tools.perception_mode,
                              "detector": self._tools.descricao_detector()})
        self.get_logger().info("V2 VLM agent aguardando tarefas em /v2/task")

    def _publish_status(self, payload: dict[str, Any]) -> None:
        if self._mission_id and "mission_id" not in payload and payload.get("event") != "ready":
            payload = {**payload, "mission_id": self._mission_id}
        msg = String()
        # ponto unico de saida (topico + log): nenhum texto com chave sai daqui, qualquer que seja a origem (#68)
        msg.data = json.dumps(self._sem_segredos(payload), ensure_ascii=False)
        self._status_pub.publish(msg)
        self.get_logger().info(msg.data)

    def _sem_segredos(self, payload: dict[str, Any]) -> dict[str, Any]:
        """Copia do evento com a redacao so em VALORES string: nomes de campo e `CAMPOS_IDENTIFICACAO` (event, tool,
        mission_id, step...) intactos; `tool_result.result` e lido como estrutura antes de serializar de novo (#77)."""
        saida: dict[str, Any] = {}
        # o bloco `detector` (sha256, commit, nome longo...) e o `corpo_sha256` do pool do VLM so sao preservados em `ready`/`started`,
        # por caminho (#117, #122)
        local = payload.get("event") in EVENTOS_COM_DETECTOR
        caminhos = CAMINHOS_DETECTOR_LOCAL if local else frozenset()
        digests = CAMINHOS_DIGEST_LOCAL if local else frozenset()      # so um digest valido e que nao seja credencial (#122, rodada 3)
        for campo, valor in payload.items():
            if campo in CAMPOS_IDENTIFICACAO:
                saida[campo] = valor
            elif campo == "result" and payload.get("event") == "tool_result" and isinstance(valor, str):
                saida[campo] = self._redigir_resultado_json(valor)
            else:
                saida[campo] = self._vlm.redigir_valores({campo: valor}, CAMPOS_VOCABULARIO_LOCAL, caminhos, digests)[campo]
        return saida

    def _redigir_resultado_json(self, texto: str) -> str:
        """`tool_result.result` e JSON ja serializado pela tool: redige so os valores string da estrutura (nomes de
        campo como `error`/`ok` ficam) e serializa; se nao for JSON valido, redige como texto."""
        try:
            estrutura = json.loads(texto)
        except ValueError:
            return self._vlm.redigir(texto)
        return json.dumps(self._vlm.redigir_valores(estrutura, CAMPOS_VOCABULARIO_LOCAL), ensure_ascii=False)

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

    def _amostragem(self) -> dict[str, Any]:
        """Parametros efetivos de amostragem da missao (`manifest.config.amostragem`, #89). A frequencia da
        camera vem do `sim.yaml` pelo recorder; aqui ficam os que so o agente conhece."""
        return {
            "settle_sec_padrao": SETTLE_SEC_PADRAO,
            "step_deg_padrao": SCAN_STEP_DEG_PADRAO,
            "search_timeout_sec": float(self.get_parameter("search_timeout_sec").value),
            "max_steps": int(self.get_parameter("max_steps").value),
            "image_max_age_s": self._tools.image_max_age_s,
            "setpoint_rate_hz": float(self.get_parameter("setpoint_rate_hz").value),
            "yolo_model": self._tools.yolo_model,
            "yolo_conf": self._tools.yolo_conf,
            "vlm_model": self._vlm.model,
            "vlm_pool": self._vlm.describe(),
            **regra_confirmacao(),  # regra de postura/IoU da confirmacao por instancia (#92)
            **self._tools.amostragem_associacao(),  # tolerancias de associacao quadro x pose/CameraInfo (#102)
        }

    def _run_task(self, task: str) -> None:
        self._mission_id = uuid.uuid4().hex[:12]
        self._tools.mission_id = self._mission_id  # vai no JSON da evidencia (#92)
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
                "yolo_model": self._tools.yolo_model,
                "yolo_conf": self._tools.yolo_conf,
                "detector": self._tools.descricao_detector(),   # `config.detector` (#114); None em vlm_only
                "yolo_confirm_vlm": self._tools.yolo_confirm_vlm,
                "mission_deadline_s": float(self.get_parameter("mission_deadline_s").value),
                "search_timeout_sec": float(self.get_parameter("search_timeout_sec").value),
                "perception_mode": self._tools.perception_mode,
                "amostragem": self._amostragem(),
            }
        )
        self._vlm.reset_stats()
        self._tools.setpoints_clamped = 0
        self._tools.start_mission(
            float(self.get_parameter("mission_deadline_s").value),
            float(self.get_parameter("mission_wall_cap_s").value),
        )
        # o cliente confere o prazo antes/depois de cada backoff e tentativa (#63 item 2)
        self._vlm.ligar_prazo(self._tools.prazo_missao)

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
            self._laco_da_missao(messages)
        except PrazoMissaoExcedido as exc:  # estourou dentro do cliente (backoff/tentativa): nenhuma tool roda
            self._encerrar_por_prazo(exc.motivo)
        except VlmIndisponivelError as exc:
            self._finish_infra_vlm(exc)
        except Exception as exc:  # noqa: BLE001
            self._finish({"event": "error", "success": False, "error": str(exc)})
        finally:
            self._vlm.ligar_prazo(None)
            with self._lock:
                self._busy = False

    def _laco_da_missao(self, messages: list[dict[str, Any]]) -> None:
        """Passos VLM -> tools ate `complete_task`/`safe_abort`, orcamento de tempo ou `max_steps`."""
        max_steps = int(self.get_parameter("max_steps").value)
        for step in range(1, max_steps + 1):
            if self._encerrar_se_prazo_estourou():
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
            if self._despachar_tools(tool_calls, messages):
                return

        if not self._tools.task_done:
            self._finish(
                {
                    "event": "finished",
                    "success": False,
                    "summary": "Missão terminou sem complete_task do VLM.",
                }
            )

    def _encerrar_se_prazo_estourou(self) -> bool:
        """Confere o orcamento da missao; se estourou, ENCERRA com `timeout_tempo` (+ `finished`) e devolve True."""
        estourou, motivo = self._tools.deadline_exceeded()
        if estourou:
            self._encerrar_por_prazo(motivo)
        return estourou

    def _encerrar_por_prazo(self, motivo: str) -> None:
        """`timeout_tempo` com a base do relogio usada; os desfechos VLM ja observados seguem em `mission_stats`."""
        _, base = self._tools.mission_elapsed()
        self._publish_status({"event": "timeout_tempo", "motivo": motivo, "base": base})
        self._finish({"event": "finished", "success": False, "timeout": "tempo",
                      "summary": f"Missão encerrada por orçamento de tempo: {motivo}"})

    def _despachar_tools(self, tool_calls: list[dict[str, Any]], messages: list[dict[str, Any]]) -> bool:
        """Executa as tools do passo; devolve True se a missao terminou (fim da tarefa ou prazo)."""
        for call in tool_calls:
            if self._encerrar_se_prazo_estourou():  # o prazo pode ter estourado durante o chat/backoff: nao despacha
                return True
            function = call.get("function") or {}
            name = str(function.get("name", ""))
            raw_args = function.get("arguments") or "{}"
            try:
                args = json.loads(raw_args) if isinstance(raw_args, str) else dict(raw_args)
            except json.JSONDecodeError as exc:
                result = json.dumps({"ok": False, "error": f"JSON inválido: {exc}"}, ensure_ascii=False)
                self._publicar_tool_result(name, result)
            else:
                result = self._executar_tool(name, args)
            if self._native_tools_supported:
                messages.append({"role": "tool", "tool_call_id": call.get("id", name), "name": name,
                                 "content": self._para_o_modelo(result)})
            else:
                messages.append(
                    {"role": "user",
                     "content": f"Resultado da tool {name}: {self._para_o_modelo(result)}\nEscolha a próxima tool em JSON."}
                )
            if self._tools.task_done:
                self._finish({"event": "finished", **(self._tools.task_result or {})})
                return True
        return False

    @staticmethod
    def _para_o_modelo(result: str) -> str:
        """Unico caminho do resultado de uma tool ao historico do VLM (ramos nativo e JSON): copia sem os campos so-gravador
        (`status_events.CAMPOS_SO_GRAVADOR`, #101). `/v2/status` recebe o resultado COMPLETO; o guard R8 de
        `tests/test_arquitetura.py` exige que todo `messages.append` que use `result` passe por aqui."""
        return json_sem_campos_so_gravador(result)

    def _publicar_tool_result(self, name: str, result: str) -> None:
        self._publish_status({"event": "tool_result", "tool": self._nome_publicavel(name), "result": result})

    def _nome_publicavel(self, name: str) -> str:
        """Nome de tool devolvido pelo VLM so sai em /v2/status e no log se pertence ao vocabulario de `tool_defs`;
        senao vira `TOOL_DESCONHECIDA` e o original fica so na memoria local, redigido (#78). `tool` e campo de
        identificacao (nao passa pelo redator), entao esta validacao e a unica guarda."""
        if name in _NOMES_TOOLS:
            return name
        self._memory.add_action(f"{self._vlm.redigir(name)}() -> tool desconhecida (rejeitada)")
        return TOOL_DESCONHECIDA

    def _executar_tool(self, name: str, args: dict[str, Any]) -> str:
        """Executa a tool e publica o `tool_result` (caminho unico do laco e do encerramento por infra)."""
        result = self._tools.execute(name, args)
        self._publicar_tool_result(name, result)
        return result

    def _finish_infra_vlm(self, exc: VlmIndisponivelError) -> None:
        """VLM fora do ar apos retentativas e rotacao (#62): tenta pousar com seguranca e encerra com `erro_tipo`.

        O manifest invalida a run (`infra: vlm indisponivel`) em vez de contar fracasso da condicao.
        """
        self.get_logger().error(f"VLM indisponivel ({exc.tipo}): {self._vlm.redigir(str(exc))}")
        try:
            self._executar_tool("safe_abort", {"reason": f"VLM indisponivel ({exc.tipo})"})
        except Exception as abort_exc:  # noqa: BLE001 - o encerramento da missao nao pode depender do aborto
            self.get_logger().warning(f"safe_abort apos falha do VLM falhou: {self._vlm.redigir(str(abort_exc))}")
            self._publicar_tool_result("safe_abort", json.dumps({"ok": False, "error": str(abort_exc)}, ensure_ascii=False))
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
        """Incompatibilidade de protocolo: SO erro de requisicao 4xx (nunca 5xx/infra, #63 item 4)."""
        if not isinstance(exc, VlmRequisicaoError) or not 400 <= exc.status < 500:
            return False
        text = str(exc).lower()
        return "does not support tools" in text or "tools are not supported" in text

    def _chat_for_next_tool(self, messages: list[dict[str, Any]]) -> dict[str, Any]:
        if self._native_tools_supported:
            try:
                return self._vlm.chat(messages, tools=tool_schemas(self._tools.perception_mode))
            except VlmEncerraMissao:
                raise  # infra e prazo encerram a missao; o texto do 5xx nunca aciona a troca de protocolo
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
