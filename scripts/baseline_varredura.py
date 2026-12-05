#!/usr/bin/env python3
"""Baseline nao-agente: varredura fixa com YOLO (condicao `varredura_fixa`, protocolo c01).

Decola, percorre uma grade fixa de yaws em alturas fixas (padrao 8 x 45 graus em
3 alturas), roda o YOLO em cada ponto e REGISTRA CADA CONFIRMACAO, pousa e termina.
Desde a Emenda 2 do protocolo c02 (#130) a varredura NAO encerra na primeira deteccao:
percorre a grade inteira (ou ate o teto de 600 s de simulacao), como os bracos com agente,
que continuam apos uma confirmacao falsa. `--stop-on-found` restaura a regra pre-emenda
(parar na primeira confirmacao; foi a regra das 12 runs `varredura_fixa` pre-emenda).
Sem VLM e sem decisao em laco: mostra o valor do agente no laco, nao so da percepcao.

Reusa as MESMAS tools do agente (V2RosTools em perception_mode=yolo_only):
mesmos limites de voo (clamp), mesma recusa sem autopiloto, mesmo YOLO e os
mesmos eventos em /v2/status, entao o v2_run_recorder grava o manifest.json
sem nenhuma adaptacao (condicao vem do parametro do recorder: varredura_fixa).

Uso (ver scripts/v2_baseline.sh):
    python3 scripts/baseline_varredura.py --alturas 3 6 9 --yaw-step 45 --settle 1.0 \
        --task "take off, search for people in the area and notify me when you find one"
"""

from __future__ import annotations

import argparse
import json
import sys
import threading
import time
import uuid
from pathlib import Path
from typing import Any

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String

from v2_vlm_drone.baseline import descricao_grade, grade_varredura, regra_parada, resumo_varredura
from v2_vlm_drone.confirmacao_instancia import politica_postura_sem_vlm, regra_confirmacao
from v2_vlm_drone.postura_caixa import CAMERA_PITCH_DOWN_DEG_PADRAO
from v2_vlm_drone.memory import V2Memory
from v2_vlm_drone.ros_tools import V2RosTools
from v2_vlm_drone.vlm_client import VlmClientError

ESPERA_ASSINANTE_S_PADRAO = 15.0  # --espera-assinante-s: fonte unica do default (argparse e espera)


class SemVlm:
    """Substituto do VlmClient: o baseline nunca pode chamar o VLM."""

    model = "none"
    api_base = ""
    calls = 0
    latencies_ms: list[float] = []

    def chat(self, *_: Any, **__: Any) -> dict[str, Any]:
        raise VlmClientError("baseline varredura_fixa nao usa VLM")

    def reset_stats(self) -> None:
        pass

    def stats(self) -> dict[str, Any]:
        """Zero REAL de chamadas (o baseline nunca chama VLM), no mesmo formato do VlmClient."""
        return {
            "vlm_calls": 0, "vlm_latencies_ms": [], "vlm_calls_planning": 0, "vlm_calls_vision": 0,
            "vlm_latencies_planning_ms": [], "vlm_latencies_vision_ms": [], "vlm_errors": {}, "vlm_attempts": [],
            "vlm_backend_usado": None, "vlm_backends_usados": [], "vlm_modelos_usados": [], "vlm_trocas_chave": 0,
            "vlm_trocas_backend": 0, "vlm_backend_trocado": False, "vlm_chaves_usadas": [], "vlm_erros_por_chave": {},
            "vlm_eventos_pool": [],
        }

    @staticmethod
    def assistant_message(response: dict[str, Any]) -> dict[str, Any]:
        return {}


class BaselineVarredura(Node):
    _sem_assinante: bool = False  # True se a espera pelo assinante de /v2/status estourou (vai no `started`)

    def __init__(self, a: argparse.Namespace) -> None:
        super().__init__("v2_baseline_varredura")
        self._a = a
        self._mission_id: str | None = None
        self._status_pub = self.create_publisher(String, "/v2/status", 10)
        self._memory = V2Memory()
        self._tools = V2RosTools(
            self,
            self._memory,
            SemVlm(),  # type: ignore[arg-type]
            min_alt_m=a.min_alt,
            max_alt_m=a.max_alt,
            max_radius_m=a.max_radius,
            rate_hz=20.0,
            pre_setpoints_sec=5.0,
            # so o orcamento da missao (+ teto de parede) limita a varredura; o corte de parede de 600 s
            # encerraria cedo uma sim mais lenta que o tempo real (C10)
            search_timeout_sec=a.timeout or a.wall_cap_s,
            min_battery_pct=15.0,
            perception_mode="yolo_only",
            camera_pitch_down_deg=a.camera_pitch_down_deg,   # geometria da postura (#111); a MESMA `por_yolo` do agente
        )
        self._grade = grade_varredura(a.alturas, a.yaw_step, min_alt_m=a.min_alt, max_alt_m=a.max_alt)
        self._sem_assinante = False
        self._anunciar_ready()

    def _esperar_assinante_status(self, dormir=time.sleep) -> bool:
        """Espera o match DDS com o assinante de /v2/status (recorder) antes de publicar. Mensagens
        publicadas antes do match se perdem (QoS volatil) e a run sai orfa (issue #53). Devolve True se
        casou; no timeout (--espera-assinante-s) avisa no log e segue (o `started` leva o campo)."""
        limite = float(self._a.espera_assinante_s)
        t0 = time.monotonic()
        while self._status_pub.get_subscription_count() < 1:
            if time.monotonic() - t0 >= limite:
                self.get_logger().warn(
                    f"sem assinante em /v2/status apos {limite:.1f} s; seguindo (a run pode sair orfa)")
                return False
            dormir(0.1)
        return True

    def _anunciar_ready(self) -> None:
        self._sem_assinante = not self._esperar_assinante_status()
        self._publish({"event": "ready", "model": "none", "api_base": "", "perception_mode": "yolo_only", "baseline": "varredura_fixa",
                        "detector": self._tools.descricao_detector()})

    # ------------------------------------------------------------------ util
    def _publish(self, payload: dict[str, Any]) -> None:
        if self._mission_id and "mission_id" not in payload:
            payload = {**payload, "mission_id": self._mission_id}  # correlaciona os eventos da missao no recorder
        msg = String()
        msg.data = json.dumps(payload, ensure_ascii=False)
        self._status_pub.publish(msg)
        self.get_logger().info(msg.data[:400])

    def _tool(self, name: str, args: dict[str, Any]) -> dict[str, Any]:
        raw = self._tools.execute(name, args)
        self._publish({"event": "tool_result", "tool": name, "result": raw})
        try:
            parsed = json.loads(raw)
            return parsed if isinstance(parsed, dict) else {"ok": False, "error": raw[:200]}
        except json.JSONDecodeError:
            return {"ok": False, "error": raw[:200]}

    def _finish(self, payload: dict[str, Any]) -> None:
        elapsed, base = self._tools.mission_elapsed()
        self._publish({"event": "mission_stats", **SemVlm().stats(),
                       "setpoints_clamped": int(self._tools.setpoints_clamped),
                       "mission_elapsed_s": round(elapsed, 2), "mission_elapsed_base": base})
        self._publish(payload)

    def _abortar(self, motivo: str, categoria: str, pontos: int | None = None, confirmacoes: int | None = None) -> int:
        """Encerra com seguranca. `tempo` = orcamento esgotado (pouso e `timeout_tempo`); o resto tenta
        RTL/LAND via safe_abort e, se for perda de infraestrutura, grava o motivo em `infra`. `pontos` e `confirmacoes` = pontos da grade com o
        detector rodado e confirmacoes aceitas ate o corte (vao no `finished`; Emenda 2: o corte por tempo e o desfecho esperado se a grade nao couber)."""
        extra_grade = {**({"grade_pontos": len(self._grade), "grade_pontos_percorridos": pontos} if pontos is not None else {}),
                       **({"grade_confirmacoes": confirmacoes} if confirmacoes is not None else {})}
        # #130, rodada 5: aborto ANTES DO PRIMEIRO PONTO da grade (`pontos == 0`) e a missao que nao rodou, seja qual for a categoria (decolagem, bateria,
        # `abort`, prazo): e INFRA. Sem a marca o gravador a deixava `valida=true` com `pontos_percorridos=0`, o `campanha.sh --retomar` pulava a seed e o
        # agregador bloqueava a exportacao (uma varredura valida percorre ao menos um ponto). Com `infra` a run sai `valida=false` e a seed e re-executada.
        sem_ponto = f"nenhum ponto da grade percorrido antes do corte: {motivo}"[:300] if pontos == 0 else ""
        if categoria == "tempo":
            land = self._tool("land", {"force": True})
            payload = {"event": "finished", "success": False, "timeout": "tempo", "land_ok": bool(land.get("ok")),
                       "summary": f"varredura encerrada por orcamento de tempo: {motivo}"[:300], **extra_grade}
            if sem_ponto:
                payload["infra"] = sem_ponto
            if not land.get("ok"):
                # LAND recusado no timeout: nao e so `land_ok=false` numa run valida. Tenta o aborto de seguranca
                # (RTL/LAND) e marca a run INVALIDA com o motivo (C8).
                erro = str(land.get("error") or land.get("response") or land)[:160]
                ab = self._tool("safe_abort", {"reason": f"pouso recusado no timeout de tempo: {erro}"})
                payload.update({"aborted": True, "abort_reason": f"pouso recusado no timeout de tempo: {erro}",
                                "terminal_tool": "safe_abort", "abort_aceito": bool(ab.get("ok")),
                                "infra": f"pouso recusado no timeout de tempo: {erro}"})
            self._finish(payload)
            return 4
        ab = self._tool("safe_abort", {"reason": motivo})
        payload: dict[str, Any] = {
            "event": "finished", "success": False, "aborted": True, "abort_reason": motivo,
            "terminal_tool": "safe_abort", "abort_aceito": bool(ab.get("ok")),
            "summary": f"varredura abortada: {motivo}"[:300], **extra_grade,
        }
        if categoria == "infra":
            payload["infra"] = motivo  # perda de infraestrutura: run invalida com motivo explicito
        elif sem_ponto:
            payload["infra"] = sem_ponto  # bateria/`abort` antes do ponto 1: nao ha varredura a pontuar
        self._finish(payload)
        return 2

    # ------------------------------------------------------------------ missao
    def run(self) -> int:
        a = self._a
        self._mission_id = uuid.uuid4().hex[:12]
        self._tools.mission_id = self._mission_id  # vai no JSON da evidencia (#92)
        self._memory.reset_for_task(a.task)
        self._publish({
            "event": "started", "task": a.task, "model": "none",
            "max_steps": len(self._grade),
            "limits": {"min_alt_m": a.min_alt, "max_alt_m": a.max_alt, "max_radius_m": a.max_radius},
            "yolo_model": self._tools.yolo_model,
            "yolo_conf": self._tools.yolo_conf, "yolo_confirm_vlm": False,
            "detector": self._tools.descricao_detector(),   # `config.detector` (#114): o MESMO dict do agente (fonte unica)
            "mission_deadline_s": a.deadline_s,
            "perception_mode": "yolo_only", "baseline": "varredura_fixa",
            # a MESMA funcao de postura do agente (`confirmacao_instancia.por_yolo` -> `postura_caixa.classificar_postura`,
            # via detect_person_in_frame) e a mesma politica `politica_postura_sem_vlm` (#111)
            # `baseline_regra_parada` (Emenda 2, #130): o manifest guarda a regra que a run obedeceu (`config.amostragem`)
            # `baseline_grade` (Emenda 2, #130, rodada 4): a grade EFETIVA (alturas, passo de yaw, total de pontos); o `finished` leva
            # `grade_pontos_percorridos` e o gravador junta os dois em `config.amostragem.baseline_grade`
            "amostragem": {**regra_confirmacao(), **self._tools.amostragem_associacao(),
                           "baseline_regra_parada": regra_parada(a.stop_on_found),
                           "baseline_grade": descricao_grade(self._grade, a.yaw_step)},
            "grade": {"alturas_m": sorted({p.altura_m for p in self._grade}), "yaw_step_deg": a.yaw_step, "pontos": len(self._grade),
                      "regra_parada": regra_parada(a.stop_on_found)},
            **({"sem_assinante_status": True} if self._sem_assinante else {}),
        })
        # orcamento de tempo comum com o agente (600 s simulados, base /clock; senao parede), contado
        # a partir do `started` (nao da espera por MAVROS)
        self._tools.start_mission(a.deadline_s, a.wall_cap_s)
        t0 = time.monotonic()
        # espera MAVROS/imagem como o agente faria via get_drone_status
        while time.monotonic() - t0 < a.wait_ready:
            st = json.loads(self._tools.get_drone_status())
            if st.get("connected"):
                break
            time.sleep(0.5)
        self._publish({"event": "vlm_step", "step": 1, "max_steps": len(self._grade)})
        tk = self._tool("takeoff", {"z": self._grade[0].altura_m})
        if not tk.get("ok"):
            # mesmo caminho dos demais abortos de infraestrutura (goto_position, set_yaw, percepcao, land): `safe_abort` + `infra` => `valida=false` (#130, r5)
            return self._abortar(f"decolagem falhou: {tk.get('error', tk)}"[:200], "infra", pontos=0, confirmacoes=0)
        if a.hover_apos_decolar > 0:
            self._tool("hover", {"duration_sec": a.hover_apos_decolar})

        encontrados: list[dict[str, Any]] = []   # TODA confirmacao, em ordem (Emenda 2: a varredura nao para na primeira)
        percorridos = 0                          # pontos da grade com o detector rodado (medida de quantos cabem no orcamento)
        altura_atual = self._grade[0].altura_m
        falhas_percepcao = 0

        def voo_ok() -> tuple[bool, str, str]:
            return self._tools._safety_status(t0)

        for p in self._grade:
            self._publish({"event": "vlm_step", "step": p.indice, "max_steps": len(self._grade)})
            ok, motivo, cat = voo_ok()
            if not ok:
                return self._abortar(motivo, cat, pontos=percorridos, confirmacoes=len(encontrados))
            if abs(p.altura_m - altura_atual) > 1e-6:
                x, y, _, _ = self._tools._current_pose()
                mv = self._tool("goto_position", {"x": x, "y": y, "z": p.altura_m, "hold_sec": a.hold_altura})
                if not mv.get("ok"):
                    return self._abortar(f"goto_position recusado/falhou: {mv.get('error', mv)}"[:200], "infra", pontos=percorridos, confirmacoes=len(encontrados))
                altura_atual = p.altura_m
                # a condicao de voo pode ter se perdido DURANTE o goto/hold: rever a guarda antes de comandar o yaw
                ok, motivo, cat = voo_ok()
                if not ok:
                    return self._abortar(motivo, cat, pontos=percorridos, confirmacoes=len(encontrados))
            sy = self._tool("set_yaw", {"yaw_deg": p.yaw_deg})
            if not sy.get("ok"):
                return self._abortar(f"set_yaw recusado/falhou: {sy.get('error', sy)}"[:200], "infra", pontos=percorridos, confirmacoes=len(encontrados))
            self._tools._wait(a.settle)  # em tempo SIMULADO quando ha /clock (adendo do #45)
            ok, motivo, cat = voo_ok()  # a condicao de voo pode ter mudado durante as esperas
            if not ok:
                return self._abortar(motivo, cat, pontos=percorridos, confirmacoes=len(encontrados))
            det = self._tool("detect_person_in_frame", {})
            ok, motivo, cat = voo_ok()  # ... e durante a inferencia: frame de voo perdido nao vale
            if not ok:
                return self._abortar(motivo, cat, pontos=percorridos, confirmacoes=len(encontrados))
            if not det.get("ok"):
                falhas_percepcao += 1
                if falhas_percepcao >= a.max_falhas_percepcao:
                    return self._abortar(f"percepcao indisponivel ({falhas_percepcao} falhas seguidas): {det.get('error')}"[:200], "infra",
                                         pontos=percorridos, confirmacoes=len(encontrados))
                continue
            falhas_percepcao = 0
            percorridos += 1
            if det.get("found"):
                encontrados.append({"passo": p.indice, "altura_m": p.altura_m, "yaw_deg": p.yaw_deg, "yolo": det.get("yolo"),
                                    "confirmacao": det.get("confirmacao")})
                self._memory.confirm_target()  # target_found marcado: o pouso abaixo e o NORMAL
                if a.stop_on_found:            # so a regra pre-emenda (--stop-on-found); o padrao da Emenda 2 segue a grade
                    break

        # pouso normal apos confirmacao (target_found ja marcado); sem nenhuma (grade esgotada) so com force
        land = self._tool("land", {} if encontrados else {"force": True})
        if not land.get("ok"):
            return self._abortar(f"pouso recusado: {land.get('error') or land.get('response') or land}"[:200], "infra", pontos=percorridos, confirmacoes=len(encontrados))
        # O PRAZO PODE VENCER DURANTE O POUSO (o `land` espera o modo e mais 1 s): a missao terminou por TEMPO. Sem esta guarda o no publicava
        # `complete_task` e o manifest saia `termino=complete_task` com `criterio_tempo=fora_do_orcamento` (o gravador ja nega o SUCESSO, mas o termino
        # contradizia o `timeout_tempo` da Emenda 2, item (iii)). `deadline_exceeded` e o relogio da missao, nao `_safety_status`: depois do pouso o
        # drone desarmado e "infra" e a guarda nunca chegaria a ver o prazo.
        estourou, motivo_prazo = self._tools.deadline_exceeded()
        if estourou:
            self._finish({"event": "finished", "success": False, "timeout": "tempo", "land_ok": True,
                          "summary": f"varredura encerrada por orcamento de tempo durante o pouso: {motivo_prazo}"[:300],
                          "grade_pontos": len(self._grade), "grade_pontos_percorridos": percorridos, "grade_confirmacoes": len(encontrados)})
            return 4
        resumo = resumo_varredura(politica=politica_postura_sem_vlm(), regra=regra_parada(a.stop_on_found), pontos_total=len(self._grade),
                                  pontos_percorridos=percorridos, confirmacoes=encontrados)
        # `success` e a crenca do baseline (houve confirmacao); quem decide o sucesso e o gravador (IoU >= 0,5 contra a vitima)
        res = self._tool("complete_task", {"success": bool(encontrados), "summary": resumo})
        self._finish({"event": "finished", **{k: res.get(k) for k in ("success", "summary", "terminal_tool")},
                      "grade_pontos": len(self._grade), "grade_pontos_percorridos": percorridos,
                      "grade_confirmacoes": len(encontrados)})
        return 0


def criar_parser() -> argparse.ArgumentParser:
    """Parser da CLI (fora do `main` para um teste conferir os padroes sem subir o rclpy)."""
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--task", default="take off, search for people in the area and notify me when you find one")
    ap.add_argument("--alturas", type=float, nargs="+", default=[3.0, 6.0, 9.0], help="alturas da grade (m)")
    ap.add_argument("--yaw-step", type=float, default=45.0, help="passo de yaw (graus); 45 = 8 pontos por altura")
    ap.add_argument("--settle", type=float, default=1.0, help="espera apos cada yaw antes do YOLO (s)")
    ap.add_argument("--hold-altura", type=float, default=4.0, help="espera apos mudar de altura (s)")
    ap.add_argument("--hover-apos-decolar", type=float, default=6.0)
    ap.add_argument("--min-alt", type=float, default=0.5)
    ap.add_argument("--max-alt", type=float, default=10.0)
    ap.add_argument("--max-radius", type=float, default=15.0)
    ap.add_argument("--camera-pitch-down-deg", type=float, default=CAMERA_PITCH_DOWN_DEG_PADRAO,
                    help="inclinacao da camera (sim.yaml sensors.camera.pitch_down_deg; v2_baseline.sh passa o efetivo)")
    ap.add_argument("--timeout", type=float, default=None, help="corte de parede da varredura (s); padrao: --wall-cap-s")
    ap.add_argument("--max-falhas-percepcao", type=int, default=3, help="falhas seguidas do detector (ex.: imagem velha) antes de abortar")
    ap.add_argument("--wait-ready", type=float, default=30.0, help="espera MAVROS conectar (s)")
    ap.add_argument("--espera-assinante-s", type=float, default=ESPERA_ASSINANTE_S_PADRAO,
                    help="espera o assinante de /v2/status (recorder) casar antes de publicar ready/started (s)")
    ap.add_argument("--deadline-s", type=float, default=600.0, help="orcamento da missao (s, base /clock se houver; protocolo c01: 600)")
    ap.add_argument("--wall-cap-s", type=float, default=3600.0, help="teto de parede de seguranca (clock congelado)")
    # Emenda 2 do protocolo c02 (#130): o PADRAO e percorrer a grade inteira. `--stop-on-found` so existe para reproduzir a regra
    # pre-emenda; `--no-stop-on-found` segue aceito (e o padrao) para nao quebrar chamadas antigas.
    ap.add_argument("--stop-on-found", dest="stop_on_found", action="store_true",
                    help="regra PRE-EMENDA: encerra a varredura na 1a confirmacao (padrao da Emenda 2: percorre a grade inteira)")
    ap.add_argument("--no-stop-on-found", dest="stop_on_found", action="store_false", help="(padrao) percorre a grade inteira")
    ap.set_defaults(stop_on_found=False)
    return ap


def main() -> int:
    args, ros_args = criar_parser().parse_known_args()

    rclpy.init(args=ros_args)
    node = BaselineVarredura(args)
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    rc = {"v": 0}

    def _mission() -> None:
        try:
            rc["v"] = node.run()
        except Exception as exc:  # noqa: BLE001
            node._finish({"event": "error", "success": False, "error": str(exc)})
            rc["v"] = 3
        finally:
            time.sleep(1.0)  # deixa o recorder receber o ultimo evento
            executor.shutdown(timeout_sec=1.0)

    th = threading.Thread(target=_mission, daemon=True)
    th.start()
    try:
        executor.spin()
    except Exception as exc:  # noqa: BLE001 - shutdown pelo thread da missao encerra o spin
        node.get_logger().debug(f"executor.spin encerrado: {exc}")
    finally:
        th.join(timeout=5.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return rc["v"]


if __name__ == "__main__":
    sys.exit(main())
