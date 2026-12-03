#!/usr/bin/env python3
"""Baseline nao-agente: varredura fixa com YOLO (condicao `varredura_fixa`, protocolo c01).

Decola, percorre uma grade fixa de yaws em alturas fixas (padrao 8 x 45 graus em
3 alturas), roda o YOLO em cada ponto, para na primeira deteccao (ou esgota a
grade), pousa e termina. Sem VLM e sem decisao em laco: mostra o valor do agente
no laco, nao so da percepcao.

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
import os
import sys
import threading
import time
from pathlib import Path
from typing import Any

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String

from v2_vlm_drone.baseline import grade_varredura
from v2_vlm_drone.memory import V2Memory
from v2_vlm_drone.ros_tools import V2RosTools
from v2_vlm_drone.vlm_client import VlmClientError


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
        }

    @staticmethod
    def assistant_message(response: dict[str, Any]) -> dict[str, Any]:
        return {}


class BaselineVarredura(Node):
    def __init__(self, a: argparse.Namespace) -> None:
        super().__init__("v2_baseline_varredura")
        self._a = a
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
            search_timeout_sec=a.timeout,
            min_battery_pct=15.0,
            perception_mode="yolo_only",
        )
        self._grade = grade_varredura(a.alturas, a.yaw_step, min_alt_m=a.min_alt, max_alt_m=a.max_alt)
        self._publish({"event": "ready", "model": "none", "api_base": "", "perception_mode": "yolo_only", "baseline": "varredura_fixa"})

    # ------------------------------------------------------------------ util
    def _publish(self, payload: dict[str, Any]) -> None:
        msg = String()
        msg.data = json.dumps(payload, ensure_ascii=False)
        self._status_pub.publish(msg)
        self.get_logger().info(msg.data[:400])

    def _tool(self, name: str, args: dict[str, Any]) -> dict[str, Any]:
        raw = self._tools.execute(name, args)
        self._publish({"event": "tool_result", "tool": name, "result": raw})
        try:
            return json.loads(raw)
        except json.JSONDecodeError:
            return {"ok": False, "error": raw[:200]}

    def _finish(self, payload: dict[str, Any]) -> None:
        elapsed, base = self._tools.mission_elapsed()
        self._publish({"event": "mission_stats", **SemVlm().stats(),
                       "setpoints_clamped": int(self._tools.setpoints_clamped),
                       "mission_elapsed_s": round(elapsed, 2), "mission_elapsed_base": base})
        self._publish(payload)

    # ------------------------------------------------------------------ missao
    def run(self) -> int:
        a = self._a
        self._memory.reset_for_task(a.task)
        self._publish({
            "event": "started", "task": a.task, "model": "none",
            "max_steps": len(self._grade),
            "limits": {"min_alt_m": a.min_alt, "max_alt_m": a.max_alt, "max_radius_m": a.max_radius},
            "yolo_model": os.environ.get("YOLO_MODEL", "yolov8n.pt"),
            "yolo_conf": self._tools.yolo_conf, "yolo_confirm_vlm": False,
            "mission_deadline_s": a.deadline_s,
            "perception_mode": "yolo_only", "baseline": "varredura_fixa",
            "grade": {"alturas_m": sorted({p.altura_m for p in self._grade}), "yaw_step_deg": a.yaw_step, "pontos": len(self._grade)},
        })
        # orcamento de tempo comum com o agente (600 s simulados, base /clock; senao parede)
        self._tools.start_mission(a.deadline_s, a.wall_cap_s)
        # espera MAVROS/imagem como o agente faria via get_drone_status
        t0 = time.monotonic()
        while time.monotonic() - t0 < a.wait_ready:
            st = json.loads(self._tools.get_drone_status())
            if st.get("connected"):
                break
            time.sleep(0.5)
        self._publish({"event": "vlm_step", "step": 1, "max_steps": len(self._grade)})
        tk = self._tool("takeoff", {"z": self._grade[0].altura_m})
        if not tk.get("ok"):
            self._finish({"event": "finished", "success": False, "summary": f"decolagem falhou: {tk.get('error', tk)}"[:300]})
            return 1
        if a.hover_apos_decolar > 0:
            self._tool("hover", {"duration_sec": a.hover_apos_decolar})

        encontrado: dict[str, Any] | None = None
        altura_atual = self._grade[0].altura_m
        for p in self._grade:
            self._publish({"event": "vlm_step", "step": p.indice, "max_steps": len(self._grade)})
            ok, motivo = self._tools._safety_check(t0)
            if not ok:
                self._tool("safe_abort", {"reason": motivo})
                self._finish({"event": "finished", "success": False, "aborted": True, "abort_reason": motivo,
                              "summary": f"varredura abortada: {motivo}"})
                return 2
            if abs(p.altura_m - altura_atual) > 1e-6:
                x, y, _, _ = self._tools._current_pose()
                self._tool("goto_position", {"x": x, "y": y, "z": p.altura_m, "hold_sec": a.hold_altura})
                altura_atual = p.altura_m
            self._tool("set_yaw", {"yaw_deg": p.yaw_deg})
            time.sleep(a.settle)
            det = self._tool("detect_person_in_frame", {})
            if det.get("ok") and det.get("found"):
                encontrado = {"passo": p.indice, "altura_m": p.altura_m, "yaw_deg": p.yaw_deg, "yolo": det.get("yolo")}
                self._memory.confirm_target()
                if a.stop_on_found:
                    break

        self._tool("land", {"force": True})
        if encontrado:
            res = self._tool("complete_task", {"success": True, "summary": f"varredura_fixa: pessoa detectada pelo YOLO no passo {encontrado['passo']} (z={encontrado['altura_m']} m, yaw={encontrado['yaw_deg']} graus)"})
        else:
            res = self._tool("complete_task", {"success": False, "summary": f"varredura_fixa: grade de {len(self._grade)} pontos sem deteccao"})
        self._finish({"event": "finished", **{k: res.get(k) for k in ("success", "summary")}})
        return 0


def main() -> int:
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
    ap.add_argument("--timeout", type=float, default=600.0, help="tempo maximo da varredura (s)")
    ap.add_argument("--wait-ready", type=float, default=30.0, help="espera MAVROS conectar (s)")
    ap.add_argument("--deadline-s", type=float, default=600.0, help="orcamento da missao (s, base /clock se houver; protocolo c01: 600)")
    ap.add_argument("--wall-cap-s", type=float, default=3600.0, help="teto de parede de seguranca (clock congelado)")
    ap.add_argument("--no-stop-on-found", dest="stop_on_found", action="store_false")
    args, ros_args = ap.parse_known_args()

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
    except Exception:  # noqa: BLE001 - shutdown pelo thread da missao
        pass
    finally:
        th.join(timeout=5.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return rc["v"]


if __name__ == "__main__":
    sys.exit(main())
