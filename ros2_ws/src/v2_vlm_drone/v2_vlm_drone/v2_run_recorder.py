"""No ROS 2 observador que grava uma execucao em runs/<campanha>/run_NNN_<seed>/.

Nao altera o agente: assina /v2/status (eventos do v2_vlm_agent),
/mavros/local_position/pose (pose.csv), /drone/range_down (range_down.csv) e
/clock (tempo de simulacao, se existir). Ao receber `finished`/`error` monta o
manifest.json (schema em .zcode/skills/experimentos/references/manifest-schema.md)
com `run_manifest.build_manifest` e encerra o run. Um run por missao: a
proxima tarefa em /v2/task abre um novo diretorio.

Uso (ver scripts/v2_recorder.sh):
    ros2 run v2_vlm_drone v2_run_recorder --ros-args \
        -p campanha:=c00_piloto -p seed:=7 -p condicao:=hibrido
"""

from __future__ import annotations

import csv
import json
import os
import time
from pathlib import Path
from typing import Any

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Range
from std_msgs.msg import String

from .run_manifest import build_manifest, commit_curto, proximo_run, sha256_arquivo

try:  # /clock e opcional (so quando o PX4/MAVROS publica tempo de simulacao)
    from rosgraph_msgs.msg import Clock
except ImportError:  # pragma: no cover
    Clock = None


def _project_root() -> Path:
    env = os.environ.get("V2_PROJECT_ROOT")
    if env:
        return Path(env).resolve()
    # <root>/ros2_ws/src/v2_vlm_drone/v2_vlm_drone/v2_run_recorder.py (fonte) ou
    # install/... (colcon): nos dois casos o cwd dos scripts e a raiz do projeto.
    return Path.cwd().resolve()


def _ler_config_sim(root: Path) -> dict[str, Any]:
    """Campos do config/sim.yaml que entram em manifest.config (sem exigir PyYAML)."""
    p = root / "config" / "sim.yaml"
    out: dict[str, Any] = {"sim_yaml_sha256": sha256_arquivo(p)}
    try:
        import yaml  # type: ignore

        cfg = yaml.safe_load(p.read_text(encoding="utf-8")) or {}
        world = cfg.get("world") or {}
        people = cfg.get("people") or {}
        out["terrain"] = str(world.get("terrain", ""))
        out["people_count"] = int(people.get("count", 0) or 0)
        out["people_animated"] = bool(people.get("animated", False))
        out["victims_count"] = int((people.get("victims") or {}).get("count", 0) or 0)
        out["victims_seed"] = int((people.get("victims") or {}).get("seed", 0) or 0)
    except Exception as exc:  # noqa: BLE001
        out["aviso"] = f"sim.yaml nao lido: {exc}"
    return out


class RunRecorder(Node):
    def __init__(self) -> None:
        super().__init__("v2_run_recorder")
        self.declare_parameter("campanha", "c00_piloto")
        self.declare_parameter("seed", 0)
        self.declare_parameter("condicao", "hibrido")
        self.declare_parameter("runs_dir", "")
        self.declare_parameter("ground_truth", "")
        self.declare_parameter("fp_raio_m", 15.0)
        self.declare_parameter("status_topic", "/v2/status")
        self.declare_parameter("pose_topic", "/mavros/local_position/pose")
        self.declare_parameter("range_topic", "/drone/range_down")
        self.declare_parameter("pose_hz", 5.0)

        self._root = _project_root()
        self._campanha = str(self.get_parameter("campanha").value)
        self._seed = int(self.get_parameter("seed").value)
        self._condicao = str(self.get_parameter("condicao").value)
        runs_dir = str(self.get_parameter("runs_dir").value) or str(self._root / "runs")
        self._campanha_dir = Path(runs_dir) / self._campanha
        self._fp_raio = float(self.get_parameter("fp_raio_m").value)
        self._pose_period = 1.0 / max(float(self.get_parameter("pose_hz").value), 0.1)

        self._ground_truth = self._carregar_ground_truth(str(self.get_parameter("ground_truth").value))
        self._config = _ler_config_sim(self._root)
        self._config["vlm_model"] = os.environ.get("LVLM_MODEL", "")
        self._config["yolo_model"] = os.environ.get("YOLO_MODEL", "yolov8n.pt")
        self._commit = commit_curto(self._root)

        # estado do run corrente
        self._run_dir: Path | None = None
        self._eventos: list[dict[str, Any]] = []
        self._pose_rows: list[dict[str, float]] = []
        self._range_rows: list[dict[str, float]] = []
        self._t0_wall = 0.0
        self._t0_sim: float | None = None
        self._sim_now: float | None = None
        self._last_pose_t = 0.0
        self._status_log = None
        self._pose_csv = None
        self._range_csv = None

        self.create_subscription(String, str(self.get_parameter("status_topic").value), self._on_status, 50)
        self.create_subscription(PoseStamped, str(self.get_parameter("pose_topic").value), self._on_pose, qos_profile_sensor_data)
        self.create_subscription(Range, str(self.get_parameter("range_topic").value), self._on_range, qos_profile_sensor_data)
        if Clock is not None:
            self.create_subscription(Clock, "/clock", self._on_clock, 10)

        self._campanha_dir.mkdir(parents=True, exist_ok=True)
        self.get_logger().info(
            f"Gravador pronto | campanha={self._campanha} seed={self._seed} condicao={self._condicao} "
            f"| dir={self._campanha_dir} | ground_truth={'ok' if self._ground_truth else 'ausente'} | commit={self._commit or '?'}"
        )

    # ------------------------------------------------------------ ground truth
    def _carregar_ground_truth(self, path: str) -> dict[str, Any] | None:
        candidatos = [Path(path)] if path else []
        candidatos += [
            self._campanha_dir / f"ground_truth_{self._seed}.json",
            self._root / "runs" / "ground_truth" / f"ground_truth_{self._seed}.json",
        ]
        for p in candidatos:
            if p.is_file():
                try:
                    gt = json.loads(p.read_text(encoding="utf-8"))
                    self.get_logger().info(f"ground truth: {p}")
                    return gt
                except json.JSONDecodeError as exc:
                    self.get_logger().warn(f"ground truth invalido em {p}: {exc}")
        self.get_logger().warn(
            f"ground_truth_{self._seed}.json nao encontrado: FP/erro_pos_m ficam sem ground truth "
            "(o app Isaac grava em runs/ground_truth/ ao subir o cenario)."
        )
        return None

    # ------------------------------------------------------------ callbacks
    def _on_clock(self, msg: Any) -> None:
        self._sim_now = msg.clock.sec + msg.clock.nanosec * 1e-9

    def _on_pose(self, msg: PoseStamped) -> None:
        if self._run_dir is None:
            return
        t = time.time()
        if t - self._last_pose_t < self._pose_period:
            return
        self._last_pose_t = t
        row = {
            "t_s": round(t - self._t0_wall, 3),
            "t_sim_s": round(self._sim_now - self._t0_sim, 3) if (self._sim_now is not None and self._t0_sim is not None) else None,
            "x": round(float(msg.pose.position.x), 3),
            "y": round(float(msg.pose.position.y), 3),
            "z": round(float(msg.pose.position.z), 3),
        }
        self._pose_rows.append(row)
        if self._pose_csv:
            self._pose_csv.writerow([row["t_s"], row["t_sim_s"], row["x"], row["y"], row["z"]])

    def _on_range(self, msg: Range) -> None:
        if self._run_dir is None:
            return
        t = time.time()
        row = {"t_s": round(t - self._t0_wall, 3), "range": float(msg.range)}
        self._range_rows.append(row)
        if self._range_csv:
            self._range_csv.writerow([row["t_s"], round(row["range"], 3)])

    def _on_status(self, msg: String) -> None:
        try:
            ev = json.loads(msg.data)
        except json.JSONDecodeError:
            self.get_logger().warn(f"JSON invalido em /v2/status: {msg.data[:120]!r}")
            return
        if not isinstance(ev, dict):
            return
        ev["_t"] = time.time()
        kind = ev.get("event")
        if kind == "started":
            self._abrir_run(ev)
        if self._run_dir is None:
            return
        self._eventos.append(ev)
        if self._status_log:
            self._status_log.write(json.dumps(ev, ensure_ascii=False) + "\n")
            self._status_log.flush()
        if kind in ("finished", "error"):
            self._fechar_run(ev)

    # ------------------------------------------------------------ ciclo do run
    def _abrir_run(self, ev: dict[str, Any]) -> None:
        if self._run_dir is not None:
            self.get_logger().warn("novo `started` com run aberto: fechando o anterior como erro")
            self._fechar_run({"event": "error", "error": "started recebido antes de finished", "_t": time.time()})
        run = proximo_run(self._campanha_dir, self._seed)
        self._run_dir = self._campanha_dir / run
        self._run_dir.mkdir(parents=True, exist_ok=False)
        self._eventos = []
        self._pose_rows = []
        self._range_rows = []
        self._t0_wall = float(ev.get("_t", time.time()))
        self._t0_sim = self._sim_now
        self._status_log = (self._run_dir / "status.log").open("w", encoding="utf-8")
        self._pose_f = (self._run_dir / "pose.csv").open("w", encoding="utf-8", newline="")
        self._pose_csv = csv.writer(self._pose_f)
        self._pose_csv.writerow(["t_s", "t_sim_s", "x", "y", "z"])
        self._range_f = (self._run_dir / "range_down.csv").open("w", encoding="utf-8", newline="")
        self._range_csv = csv.writer(self._range_f)
        self._range_csv.writerow(["t_s", "range_m"])
        self.get_logger().info(f"run aberto: {self._run_dir}")

    def _fechar_run(self, ev: dict[str, Any]) -> None:
        assert self._run_dir is not None
        t1 = float(ev.get("_t", time.time()))
        for f in (self._status_log, getattr(self, "_pose_f", None), getattr(self, "_range_f", None)):
            if f:
                f.close()
        self._status_log = self._pose_csv = self._range_csv = None
        manifest = build_manifest(
            campanha=self._campanha,
            run=self._run_dir.name,
            seed=self._seed,
            condicao=self._condicao,
            eventos=self._eventos,
            pose_rows=self._pose_rows,
            range_rows=self._range_rows,
            ground_truth=self._ground_truth,
            config=dict(self._config),
            commit_tracking=self._commit,
            t0_wall=self._t0_wall,
            t1_wall=t1,
            t0_sim=self._t0_sim,
            t1_sim=self._sim_now,
            fp_raio_m=self._fp_raio,
        )
        (self._run_dir / "manifest.json").write_text(
            json.dumps(manifest, ensure_ascii=False, indent=2), encoding="utf-8"
        )
        r = manifest["resultado"]
        self.get_logger().info(
            f"run fechado: {self._run_dir.name} | sucesso={r['sucesso']} termino={r['termino']} "
            f"passos={r['passos']} ttd={r['t_primeira_deteccao_s']} fp={manifest['deteccao']['falsos_positivos']}"
        )
        self._run_dir = None

    def shutdown(self) -> None:
        if self._run_dir is not None:
            self.get_logger().warn("encerrando com run aberto: gravando manifest parcial (valida=false)")
            self._fechar_run({"event": "error", "error": "recorder encerrado antes de finished", "_t": time.time()})
            m = self._campanha_dir
            # marca o ultimo manifest como invalido
            try:
                ult = sorted(p for p in m.iterdir() if p.is_dir() and p.name.startswith("run_"))[-1] / "manifest.json"
                j = json.loads(ult.read_text(encoding="utf-8"))
                j["valida"] = False
                j["motivo_invalida"] = "recorder encerrado antes de finished"
                ult.write_text(json.dumps(j, ensure_ascii=False, indent=2), encoding="utf-8")
            except Exception:  # noqa: BLE001
                pass


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = RunRecorder()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
