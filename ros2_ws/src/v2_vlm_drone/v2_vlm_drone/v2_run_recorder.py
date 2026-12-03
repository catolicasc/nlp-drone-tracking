"""No ROS 2 observador que grava uma execucao em runs/<campanha>/run_NNN_<seed>/.

Nao altera o agente: assina /v2/status (eventos do v2_vlm_agent),
/mavros/local_position/pose (pose.csv), /drone/range_down (range_down.csv),
/people/poses (pedestres.csv), /drone/camera/instances (GT por instancia, casado com os quadros analisados pelo
agente, `gt_frames.jsonl`; #104) e /clock (tempo de simulacao, se existir). Ao receber `finished`/`error` monta o
manifest.json (schema em .zcode/skills/experimentos/references/manifest-schema.md)
com `run_manifest.build_manifest` e encerra o run. Um run por missao: a
proxima tarefa em /v2/task abre um novo diretorio.

Uso (ver scripts/v2_recorder.sh):
    ros2 run v2_vlm_drone v2_run_recorder --ros-args \
        -p campanha:=c00_piloto -p seed:=7 -p condicao:=hibrido
"""

from __future__ import annotations

import json
import os
import time
from pathlib import Path
from typing import Any

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Range
from std_msgs.msg import String
from vision_msgs.msg import Detection2DArray

from . import cena_dinamica
from . import ground_truth as gt_mod
from .projecao_alvo import contexto_do_repositorio
from .pareamento_gt import ESPERA_S_PADRAO
from .run_manifest import commit_curto, sha256_arquivo
from .run_recorder_core import RunRecorderCore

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

        # sim.yaml EFETIVO (perfil `scenario.profile` aplicado, #93): o mesmo que o Isaac le (config_loader)
        cfg = gt_mod.aplicar_perfil(yaml.safe_load(p.read_text(encoding="utf-8")) or {})
        world = cfg.get("world") or {}
        people = cfg.get("people") or {}
        out["terrain"] = str(world.get("terrain", "") or "")
        # parametros de amostragem do lado do simulador (`manifest.config.amostragem`, #89)
        camera = (cfg.get("sensors") or {}).get("camera") or {}
        out["amostragem"] = {"camera_hz": camera.get("frequency"), "render_hz": world.get("render_hz")}
        out["ground_truth_dir"] = str(world.get("ground_truth_dir", "") or "")
        out["people_count"] = int(people.get("count", 0) or 0)
        out["people_animated"] = bool(people.get("animated", False))
        out["victims_count"] = int((people.get("victims") or {}).get("count", 0) or 0)
        out["victims_seed"] = int((people.get("victims") or {}).get("seed", 0) or 0)
        # cena (issue #49): bloco people + heightmap do terreno; o GT so serve se o hash bater
        out["perfil_cenario"] = (cfg.get("scenario") or {}).get("profile")
        out["raio_voo_m"] = gt_mod.raio_voo_m(cfg)
        out["cena_hash"] = gt_mod.cena_hash(people, gt_mod.carregar_heightmap(root, out["terrain"]), gt_mod.perfil_cena(cfg))
        # topico do GT por instancia da configuracao EFETIVA: a mesma regra do escritor (anotador no Isaac), #104
        out["topico_instancias"] = cena_dinamica.topico_instancias(cfg)
    except Exception as exc:  # noqa: BLE001
        out["aviso"] = f"sim.yaml nao lido: {exc}"
    return out


class RunRecorder(Node):
    """Casca ROS do gravador: toda a logica de ciclo de vida esta em `RunRecorderCore`."""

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
        self.declare_parameter("poses_topic", cena_dinamica.TOPICO_POSES)
        # "" = o topico do sim.yaml efetivo (`cena_dinamica.topico_instancias`, a regra do escritor); so se sobrepoe de proposito
        self.declare_parameter("instances_topic", "")
        # espera (s de tempo de SIMULACAO, no carimbo do proprio fluxo de GT) pelas instancias de um quadro ja analisado
        self.declare_parameter("espera_gt_s", ESPERA_S_PADRAO)
        self.declare_parameter("pose_hz", 5.0)
        # Protocolo c01: orcamento de 600 s de simulacao e YOLO conf >= 0,5. Em pilotos (c00) use
        # `-p yolo_conf_min:=0.0` para nao invalidar runs com YOLO_CONF menor.
        self.declare_parameter("orcamento_s", 600.0)
        self.declare_parameter("yolo_conf_min", 0.5)

        self._root = _project_root()
        campanha = str(self.get_parameter("campanha").value)
        self._seed = int(self.get_parameter("seed").value)
        runs_dir = str(self.get_parameter("runs_dir").value) or str(self._root / "runs")
        campanha_dir = Path(runs_dir) / campanha
        self._gt_explicito = str(self.get_parameter("ground_truth").value)

        config = _ler_config_sim(self._root)
        config["vlm_model"] = os.environ.get("LVLM_MODEL", "")
        config["yolo_model"] = os.environ.get("YOLO_MODEL", "yolov8n.pt")
        self._sim_cfg = config
        self._campanha_dir = campanha_dir

        # camera (sim.yaml) + heightmap do `world.terrain`, por caminho relativo a raiz do projeto (WSL: repo em /mnt/c)
        projecao = contexto_do_repositorio(self._root, config.get("terrain"))
        if not projecao.disponivel:
            self.get_logger().warn(f"projecao do pe da caixa indisponivel ({projecao.motivo}): confirmacoes sem GT por "
                                   "frame ficarao nao_verificaveis no manifest")
        # o nome PEDIDO (parametro > sim.yaml > padrao); o que o manifest registra (`config.topico_instancias`, #107, #110) e o
        # nome RESOLVIDO pelo ROS da subscricao (namespace do no, `-r __ns:=`, remap `-r /a:=/b`), conferido abaixo
        sobreposto = str(self.get_parameter("instances_topic").value)
        topico_pedido = cena_dinamica.topico_assinado(sobreposto, config.get("topico_instancias"))
        if config.get("aviso") and not sobreposto:
            self.get_logger().warn(f"{config['aviso']}: o topico do GT por instancia cai no padrao {topico_pedido}")
        self._core = RunRecorderCore(
            campanha_dir=campanha_dir,
            campanha=campanha,
            seed=self._seed,
            condicao=str(self.get_parameter("condicao").value),
            config=config,
            commit=commit_curto(self._root),
            carregar_gt=self._carregar_ground_truth,
            fp_raio_m=float(self.get_parameter("fp_raio_m").value),
            pose_period_s=1.0 / max(float(self.get_parameter("pose_hz").value), 0.1),
            orcamento_s=float(self.get_parameter("orcamento_s").value),
            yolo_conf_min=(float(self.get_parameter("yolo_conf_min").value) or None),
            log=self.get_logger().info,
            projecao=projecao,
            espera_gt_s=float(self.get_parameter("espera_gt_s").value),
            topico_instancias=topico_pedido,
        )

        # RELIABLE com fila longa (a mesma assinatura que o agente tinha): GT perdido no transporte viraria quadro `expirado`
        sub_gt = self.create_subscription(Detection2DArray, topico_pedido, self._on_instancias,
                                          QoSProfile(depth=200, reliability=ReliabilityPolicy.RELIABLE))
        topico_gt = sub_gt.topic_name              # RESOLVIDO: o que o ROS de fato assinou (e o que o agregador valida, '/...')
        self._core.topico_instancias = topico_gt
        if topico_gt != topico_pedido:
            self.get_logger().info(f"topico do GT por instancia pedido {topico_pedido!r} e resolvido pelo ROS para {topico_gt!r}")
        self.create_subscription(String, str(self.get_parameter("status_topic").value), self._on_status, 50)
        self.create_subscription(PoseStamped, str(self.get_parameter("pose_topic").value), self._on_pose, qos_profile_sensor_data)
        self.create_subscription(Range, str(self.get_parameter("range_topic").value), self._on_range, qos_profile_sensor_data)
        self.create_subscription(String, str(self.get_parameter("poses_topic").value), self._on_poses, 10)
        if Clock is not None:
            self.create_subscription(Clock, "/clock", self._on_clock, 10)

        gt, path, problema = self._carregar_ground_truth()
        self.get_logger().info(
            f"Gravador pronto | campanha={campanha} seed={self._seed} condicao={self._core.condicao} "
            f"| dir={campanha_dir} | commit={self._core.commit or '?'} | GT por instancia em {topico_gt} "
            f"(espera {float(self.get_parameter('espera_gt_s').value):g} s)"
        )
        if problema:
            self.get_logger().warn(
                f"ground truth ainda indisponivel ({problema}); sera relido e validado em cada `started`."
            )
        else:
            self.get_logger().info(f"ground truth valido agora: {path}")

    # ------------------------------------------------------------ ground truth
    def _candidatos_ground_truth(self) -> list[Path]:
        """Caminho explicito, depois o configurado (env/sim.yaml/padrao) e a copia na pasta da campanha."""
        terrain = self._sim_cfg.get("terrain")
        configurado = gt_mod.caminho_gt_ativo(self._sim_cfg.get("ground_truth_dir"), self._root, terrain, self._seed)
        candidatos = [Path(self._gt_explicito)] if self._gt_explicito else []
        candidatos += [configurado, self._campanha_dir / gt_mod.nome_arquivo(terrain, self._seed)]
        vistos: list[Path] = []
        for c in candidatos:
            if c not in vistos:
                vistos.append(c)
        return vistos

    def _caminho_sessao(self) -> Path:
        """Marcador canonico da sessao ativa; a regra vive em `ground_truth.caminho_sessao_ativa` (#60)."""
        return gt_mod.caminho_sessao_ativa(self._sim_cfg.get("ground_truth_dir"), self._root)

    def _carregar_ground_truth(self) -> tuple[dict[str, Any] | None, Path | None, str]:
        terrain = self._sim_cfg.get("terrain")
        if terrain is None:  # PyYAML ausente/sim.yaml ilegivel: nao da para conferir o cenario
            return None, None, f"terreno nao verificavel ({self._sim_cfg.get('aviso', 'sim.yaml ilegivel')})"
        return gt_mod.carregar(
            self._candidatos_ground_truth(), seed=self._seed, terrain=terrain, sessao_path=self._caminho_sessao(),
            cena_hash=self._sim_cfg.get("cena_hash"),
        )

    # ------------------------------------------------------------ callbacks
    def _on_clock(self, msg: Any) -> None:
        self._core.on_clock(msg.clock.sec + msg.clock.nanosec * 1e-9, time.monotonic())

    def _on_pose(self, msg: PoseStamped) -> None:
        p = msg.pose.position
        self._core.on_pose(p.x, p.y, p.z, time.time())

    def _on_range(self, msg: Range) -> None:
        self._core.on_range(float(msg.range), time.time())

    def _on_poses(self, msg: String) -> None:
        try:
            t_sim, pedestres = cena_dinamica.ler_poses(msg.data)
        except cena_dinamica.FormatoCenaErro as exc:
            self.get_logger().warn(str(exc))
            return
        self._core.on_pedestres(t_sim, pedestres, time.time())

    def _on_instancias(self, msg: Detection2DArray) -> None:
        chave = cena_dinamica.chave_quadro(msg.header.stamp.sec, msg.header.stamp.nanosec)
        self._core.on_instancias(chave, cena_dinamica.instancias_da_mensagem(msg.detections))

    def _on_status(self, msg: String) -> None:
        try:
            ev = json.loads(msg.data)
        except json.JSONDecodeError:
            self.get_logger().warn(f"JSON invalido em /v2/status: {msg.data[:120]!r}")
            return
        self._core.on_status(ev, time.time(), time.monotonic())

    def shutdown(self) -> None:
        self._core.shutdown()


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = RunRecorder()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Interrompido pelo usuario (Ctrl+C); finalizando.")
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
