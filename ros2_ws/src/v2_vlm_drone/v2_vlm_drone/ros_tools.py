"""ROS/MAVROS tools for Oracle Vision V2."""

from __future__ import annotations

import json
import math
import os
import time
from pathlib import Path
from typing import Any, Callable

from geometry_msgs.msg import PoseStamped, Quaternion
from mavros_msgs.msg import State, StatusText
from mavros_msgs.srv import CommandBool, SetMode
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import BatteryState, CameraInfo, Image

try:  # /clock so existe quando o Isaac/PX4 publica tempo de simulacao
    from rosgraph_msgs.msg import Clock
except ImportError:  # pragma: no cover
    Clock = None

from . import cena_dinamica
from .confirmacao_instancia import (
    Confirmacao,
    confirmacao_vazia,
    candidato_sem_veredito_vlm,
    politica_confirmacao,
    por_falha_vlm,
    por_vlm_caixa,
    por_vlm_hibrido,
    por_yolo,
    prompt_hibrido,
    prompt_vlm_only,
)
from .evidence import intrinsecos_de_camera_info, pose_6dof_do_frame, save_search_evidence
from .frame_pose import (
    ASSOCIACAO_INDISPONIVEL,
    ASSOCIACAO_ORIGEM,
    ASSOCIACAO_RECEPCAO,
    BASE_DESCONHECIDA,
    BASE_SIM,
    CAMERA_INFO_DT_MAX_S_PADRAO,
    NS_POR_S,
    POSE_DT_MAX_S_PADRAO,
    AssociacaoQuadro,
    FrameRegistro,
    PoseBuffer,
    associar_camera_info_ao_quadro,
    associar_pose_ao_quadro,
    base_do_carimbo_ns,
)
from .image_utils import png_data_url_com_caixas, png_data_url_from_image
from .memory import V2Memory
from .postura_caixa import MontagemCamera
from .relogio_missao import RelogioMissao
from .status_events import ASSOCIACAO_QUADRO_CAMPO, INSTANCIAS_CHAVE_NS_CAMPO, json_sem_campos_so_gravador
from .tool_defs import (
    ABORT_CAMPO_ACEITO_SERVICO,
    ABORT_CAMPO_LAND_ACEITO,
    ABORT_CAMPO_RTL_ACEITO,
    BOX_ORIGEM_VLM,
    BOX_ORIGEM_YOLO,
    CONFIRMACAO_CAMPO,
    MOTIVO_SEM_DETECCAO,
    MOTIVO_RESPOSTA_INVALIDA,
    MOTIVO_SEM_PERCEPCAO,
    SCAN_STEP_DEG_PADRAO,
    SETTLE_SEC_PADRAO,
    ERRO_IMAGEM_DESATUALIZADA,
    ERRO_IMAGEM_INVALIDA,
    ERRO_SEM_IMAGEM,
    VISUAL_VLM_TOOLS,
)
from .detector_info import IMGSZ_PADRAO
from .vlm_client import VlmClient, VlmEncerraMissao
from .waits import esperar
from .yolo_detector import (
    YOLO_MODELO_PADRAO, DetectorIndisponivel, ImagemInvalida, YoloPersonDetector, classificar_falha_detector, descricao_detector,
    imgsz_do_ambiente, tiling_do_ambiente,
)


def yaw_to_quaternion(yaw: float) -> Quaternion:
    q = Quaternion()
    q.w = math.cos(yaw * 0.5)
    q.x = 0.0
    q.y = 0.0
    q.z = math.sin(yaw * 0.5)
    return q


def yaw_from_quaternion(q: Quaternion) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def _carimbo_ns(stamp: Any) -> int | None:
    """`header.stamp` (builtin_interfaces/Time) em ns INTEIROS (`cena_dinamica.chave_quadro`); zerado (nao preenchido) =
    None. Nunca em segundos float: a associacao quadro x pose x CameraInfo compara ns (#109, achado 8)."""
    sec, nano = int(getattr(stamp, "sec", 0) or 0), int(getattr(stamp, "nanosec", 0) or 0)
    return cena_dinamica.chave_quadro(sec, nano) if (sec or nano) else None


def clamp(value: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, value))


# Limiar de confianca do YOLO fixado pelo protocolo c01 (conf >= 0,5); default da tool e
# registrado em `started`/`manifest.config.yolo_conf` e conferido pelo scorer.
YOLO_CONF_C01 = 0.5
DETECTION_TOOLS = ("detect_person_in_frame", "scan_for_people", "search_for_target")

# Vocabulario do aborto de seguranca (#63 item 1; documentado em docs/gravacao_runs.md)
MODO_RTL = "AUTO.RTL"
MODO_LAND = "AUTO.LAND"
ABORT_ACAO_RTL = MODO_RTL
ABORT_ACAO_LAND = "AUTO.LAND (fallback)"
ABORT_ACAO_NENHUMA = "nenhuma: RTL e LAND nao confirmados"



class _PrazoDaMissao:
    """Adaptador de `V2RosTools` para o protocolo `PrazoMissao` do cliente VLM (mesma base de `deadline_*`)."""

    def __init__(self, tools: "V2RosTools") -> None:
        self._tools = tools

    def excedido(self) -> tuple[bool, str]:
        return self._tools.deadline_exceeded()

    def restante(self) -> float | None:
        return self._tools.deadline_remaining()


class V2RosTools:
    # Defaults de classe: estado de tempo/frame que doubles de teste (via __new__) nao inicializam.
    _sim_now: float | None = None
    _sim_recv_wall: float = 0.0
    _pose_recv_wall: float = 0.0
    _frame_reg: FrameRegistro | None = None   # ultimo frame recebido (registro unico, #55 C5)
    _relogio_missao: RelogioMissao | None = None  # criado sob demanda (doubles via __new__ nao rodam __init__)
    # (t0 monotonico, t0 de simulacao ou None) da busca em curso; ver `_mark_search`
    _search_mark: tuple[float, float | None] | None = None
    _have_pose = False
    # historico de poses medidas por instante de recepcao: a pose de um frame e a mais proxima NAO posterior a ele (C5)
    _pose_hist: PoseBuffer | None = None
    _frame_pose_max_age_s: float = 1.0        # so a pose casada pela RECEPCAO (informativa, nao geometrica)
    # tolerancia (s) de atraso quadro x pose / quadro x CameraInfo na MESMA base temporal (#102)
    _pose_dt_max_s: float = POSE_DT_MAX_S_PADRAO
    _camera_info_dt_max_s: float = CAMERA_INFO_DT_MAX_S_PADRAO
    # montagem da camera (inclinacao do sim.yaml) que a geometria da postura exige (#111); None = so a razao da caixa
    _montagem_camera: MontagemCamera | None = None
    _analyzed_camera_info: dict[str, Any] | None = None   # intrinsecos do quadro ANALISADO (so se associados a ele)
    mission_id: str | None = None             # id da missao em curso (o agente/baseline o define; vai na evidencia, #92)
    _camera_info: dict[str, Any] | None = None  # intrinsecos EFETIVOS (ultimo /drone/camera/camera_info), #92
    _yolo_conf: float = YOLO_CONF_C01
    _yolo_model: str = YOLO_MODELO_PADRAO
    _yolo_imgsz: int = IMGSZ_PADRAO  # YOLO_IMGSZ (#113); 640 = o da c01
    _yolo_tiling: dict[str, Any] | None = None   # YOLO_TILING (#113); None = quadro inteiro
    _detector_descricao: dict[str, Any] | None = None   # cache de `descricao_detector()` (#114)
    # frescor maximo (s, relogio monotonico) de estado/pose do MAVROS e da imagem; so vale quando houve recepcao
    _state_recv_mono: float = 0.0
    _state_max_age_s: float = 5.0
    _pose_max_age_s: float = 2.0
    _image_max_age_s: float = 3.0
    _confirm_timeout_s: float = 3.0

    def __init__(
        self,
        node: Node,
        memory: V2Memory,
        vlm: VlmClient,
        *,
        min_alt_m: float,
        max_alt_m: float,
        max_radius_m: float,
        rate_hz: float,
        pre_setpoints_sec: float,
        search_timeout_sec: float = 180.0,
        min_battery_pct: float = 15.0,
        perception_mode: str = "hybrid",
        state_max_age_s: float = 5.0,
        pose_max_age_s: float = 2.0,
        image_max_age_s: float = 3.0,
        pose_dt_max_s: float = POSE_DT_MAX_S_PADRAO,
        camera_info_dt_max_s: float = CAMERA_INFO_DT_MAX_S_PADRAO,
        camera_pitch_down_deg: float | None = None,
    ) -> None:
        self._node = node
        self._perception_mode = self.normalize_perception_mode(perception_mode)
        self._memory = memory
        self._vlm = vlm
        self._min_alt_m = float(min_alt_m)
        self._max_alt_m = float(max_alt_m)
        self._max_radius_m = float(max_radius_m)
        self._rate_hz = max(float(rate_hz), 1.0)
        self._pre_setpoints_sec = max(float(pre_setpoints_sec), 1.0)
        self._search_timeout_sec = max(float(search_timeout_sec), 10.0)
        self._min_battery_pct = float(min_battery_pct)
        self._state_max_age_s = float(state_max_age_s)
        self._pose_max_age_s = float(pose_max_age_s)
        self._image_max_age_s = float(image_max_age_s)
        self._pose_dt_max_s = float(pose_dt_max_s)
        self._camera_info_dt_max_s = float(camera_info_dt_max_s)
        self._montagem_camera = None if camera_pitch_down_deg is None else MontagemCamera(float(camera_pitch_down_deg))

        self._state = State()
        self._have_state = False
        self._pose = PoseStamped()
        self._have_pose = False
        self._pose_hist = PoseBuffer()
        self._last_statustext = ""
        self._statustext_history: list[str] = []
        self._last_battery_pct: float | None = None

        self._cmd_x = 0.0
        self._cmd_y = 0.0
        self._cmd_z = self._min_alt_m
        self._cmd_yaw = 0.0
        self._stream_setpoints = False
        self._task_done = False
        self._task_result: dict[str, Any] | None = None
        self._abort_requested = False
        self._abort_reason: str = ""
        self._yolo: YoloPersonDetector | None = None
        # Contador de setpoints trazidos para dentro dos limites (telemetria do gravador).
        self.setpoints_clamped = 0
        self._yolo_model = os.environ.get("YOLO_MODEL", YOLO_MODELO_PADRAO)
        self._yolo_conf = float(os.environ.get("YOLO_CONF", str(YOLO_CONF_C01)))
        self._yolo_imgsz = imgsz_do_ambiente()
        self._yolo_tiling = tiling_do_ambiente()
        self._yolo_confirm_vlm = os.environ.get("YOLO_CONFIRM_VLM", "true").lower() in ("1", "true", "yes")
        self._yolo_save_evidence = os.environ.get("YOLO_SAVE_EVIDENCE", "true").lower() in ("1", "true", "yes")
        self._evidence_dir = Path(os.environ.get("YOLO_EVIDENCE_DIR", "./runs/search_evidence")).resolve()

        self._setpoint_pub = node.create_publisher(PoseStamped, "/mavros/setpoint_position/local", 10)
        self._timer = node.create_timer(1.0 / self._rate_hz, self._publish_setpoint)
        self._set_mode_client = node.create_client(SetMode, "/mavros/set_mode")
        self._arm_client = node.create_client(CommandBool, "/mavros/cmd/arming")

        qos_best_effort = QoSProfile(depth=10)
        qos_best_effort.reliability = ReliabilityPolicy.BEST_EFFORT
        qos_best_effort.durability = DurabilityPolicy.VOLATILE

        node.create_subscription(State, "/mavros/state", self._on_state, 10)
        node.create_subscription(PoseStamped, "/mavros/local_position/pose", self._on_pose, qos_best_effort)
        node.create_subscription(StatusText, "/mavros/statustext/recv", self._on_statustext, qos_best_effort)
        node.create_subscription(Image, "/drone/camera/image_raw", self._on_image, 10)
        node.create_subscription(CameraInfo, "/drone/camera/camera_info", self._on_camera_info, 10)
        node.create_subscription(BatteryState, "/mavros/battery", self._on_battery, 10)
        if Clock is not None:
            node.create_subscription(Clock, "/clock", self._on_clock, 10)

        self._handlers = self._build_handlers()

    def _build_handlers(self) -> dict[str, Callable[[dict[str, Any]], str]]:
        return {
            "get_drone_status": lambda _: self.get_drone_status(),
            "inspect_camera": self.inspect_camera,
            "detect_person_in_frame": self.detect_person_in_frame,
            "scan_for_people": self.scan_for_people,
            "search_for_target": self.search_for_target,
            "takeoff": self.takeoff,
            "goto_position": self.goto_position,
            "goto_relative": self.goto_relative,
            "set_yaw": self.set_yaw,
            "rotate_yaw": self.rotate_yaw,
            "hover": self.hover,
            "land": self.land,
            "safe_abort": self.safe_abort,
            "complete_task": self.complete_task,
        }

    @property
    def task_done(self) -> bool:
        return self._task_done

    @property
    def task_result(self) -> dict[str, Any] | None:
        return self._task_result

    def reset_task(self) -> None:
        self._task_done = False
        self._task_result = None
        self._abort_requested = False
        self._abort_reason = ""

    # ---- relogio da missao (orcamento de 600 s SIMULADOS, protocolo c01) -----

    @property
    def _relogio(self) -> RelogioMissao:
        if self._relogio_missao is None:
            self._relogio_missao = RelogioMissao()
        return self._relogio_missao

    def start_mission(self, deadline_s: float | None = None, wall_cap_s: float = 3600.0) -> None:
        """Marca o inicio da missao: intervalos de parede em tempo monotonico; sim via /clock."""
        self._relogio.iniciar(time.monotonic(), self._sim_now, deadline_s, wall_cap_s)

    def _sim_clock_live(self) -> bool:
        return self._sim_now is not None and (time.monotonic() - self._sim_recv_wall) < 5.0

    def _leitura_relogio(self) -> tuple[float, float | None, bool]:
        return time.monotonic(), self._sim_now, self._sim_clock_live()

    @property
    def prazo_missao(self) -> _PrazoDaMissao:
        """Prazo da missao para `VlmClient.ligar_prazo`."""
        return _PrazoDaMissao(self)

    def mission_elapsed(self) -> tuple[float, str]:
        """(segundos desde start_mission, base). Base `simulacao` se /clock esta vivo, senao `parede`."""
        return self._relogio.decorrido(*self._leitura_relogio())

    def deadline_exceeded(self) -> tuple[bool, str]:
        """(estourou, motivo): orcamento na base do relogio da missao OU teto de parede (clock congelado)."""
        return self._relogio.excedido(*self._leitura_relogio())

    def deadline_remaining(self) -> float | None:
        """Segundos que restam: o MENOR entre o orcamento (base do relogio da missao) e o teto de parede; None antes
        de `start_mission`."""
        return self._relogio.restante(*self._leitura_relogio())

    def _mark_search(self) -> float:
        """Inicio de uma busca/varredura: devolve o t0 monotonico (o que `_safety_status` recebe) e guarda
        o t0 de simulacao para que `search_timeout_sec` conte na MESMA base do orcamento da missao."""
        t0 = time.monotonic()
        self._search_mark = (t0, float(self._sim_now) if self._sim_clock_live() else None)
        return t0

    def _search_elapsed(self, search_started_monotonic: float) -> tuple[float, str]:
        """(segundos desde o inicio da busca, base): simulacao se havia /clock no inicio E ainda esta
        vivo; senao parede. Um /clock que para volta a contar parede (nunca congela o timeout); um /clock
        publicando valor congelado e pego pelo teto de parede da missao (`deadline_exceeded`)."""
        mark = self._search_mark
        if mark is not None and mark[0] == search_started_monotonic and mark[1] is not None and self._sim_clock_live():
            return float(self._sim_now) - mark[1], "simulacao"
        return time.monotonic() - search_started_monotonic, "parede"

    @property
    def target_found(self) -> bool:
        return bool(self._memory.target_found)

    def execute(self, name: str, args: dict[str, Any]) -> str:
        handler = self._handlers.get(name)
        if handler is None:
            return json.dumps({"ok": False, "error": f"tool desconhecida: {name}"}, ensure_ascii=False)
        if self._perception_mode == "yolo_only" and name in VISUAL_VLM_TOOLS:
            # isolamento do YOLO (c01): nenhuma tool pode levar a imagem a um VLM neste modo
            result = json.dumps(
                {"ok": False, "blocked": True, "perception_mode": self._perception_mode,
                 "error": f"{name} indisponivel em perception_mode=yolo_only (percepcao visual so por YOLO)"},
                ensure_ascii=False,
            )
            self._memory.add_action(f"{name}({args}) -> BLOQUEADA em yolo_only")
            return result
        try:
            result = handler(args)
            # a memoria vira prompt do VLM: o resultado entra sem os campos so-gravador (#101); `result` segue completo
            self._memory.add_action(f"{name}({args}) -> {json_sem_campos_so_gravador(result)[:220]}")
            return result
        except VlmEncerraMissao:
            raise  # VLM fora do ar / prazo estourado nao viram "tool falhou": o agente encerra a missao (#62, #63, #68)
        except Exception as exc:  # noqa: BLE001
            texto_erro = self._vlm.redigir(str(exc))  # o erro vira tool_result e vai de volta ao VLM: sem chave (#68)
            erro: dict[str, Any] = {"ok": False, "error": texto_erro}
            if name in DETECTION_TOOLS:  # excecao tambem segue o contrato estavel das tools de deteccao
                erro = self._contrato(**erro)
            result = json.dumps(erro, ensure_ascii=False)
            self._memory.add_action(f"{name} FAILED: {texto_erro}")
            return result

    def _on_state(self, msg: State) -> None:
        self._state = msg
        self._have_state = True
        self._state_recv_mono = time.monotonic()

    def _on_clock(self, msg: Any) -> None:
        self._sim_now = msg.clock.sec + msg.clock.nanosec * 1e-9
        self._sim_recv_wall = time.monotonic()

    def _on_pose(self, msg: PoseStamped) -> None:
        self._pose = msg
        self._have_pose = True
        self._pose_recv_wall = time.monotonic()
        yaw = yaw_from_quaternion(msg.pose.orientation)
        if self._pose_hist is not None:
            q = msg.pose.orientation
            self._pose_hist.add(self._pose_recv_wall, msg.pose.position.x, msg.pose.position.y, msg.pose.position.z, yaw,
                                (q.x, q.y, q.z, q.w), t_origem_ns=_carimbo_ns(msg.header.stamp))
        self._memory.set_home(
            x=float(msg.pose.position.x),
            y=float(msg.pose.position.y),
            z=float(msg.pose.position.z),
            yaw=float(yaw),
        )

    def _on_statustext(self, msg: StatusText) -> None:
        self._last_statustext = str(msg.text)
        entry = f"severity={int(msg.severity)} text={self._last_statustext}"
        if not self._statustext_history or self._statustext_history[-1] != entry:
            self._statustext_history.append(entry)
            self._statustext_history = self._statustext_history[-12:]

    @property
    def _last_image(self) -> Image | None:
        """Imagem do ultimo frame; derivada de `_frame_reg` (unico estado do frame, #61)."""
        reg = self._frame_reg
        return reg.image if reg is not None else None

    def _on_camera_info(self, msg: CameraInfo) -> None:
        self._camera_info = {**intrinsecos_de_camera_info(msg), "t_recepcao_wall_s": time.time()}

    @staticmethod
    def _chave_do_frame(image: Image) -> dict[str, Any]:
        """GT por quadro (#93, #104): o agente SO carimba o quadro analisado (`instancias_chave_ns` = `header.stamp` do
        `image_raw` em ns, `cena_dinamica.chave_quadro`). Quem assina `/drone/camera/instances` e junta as `instancias` do
        mesmo carimbo, com espera limitada, e o gravador (`pareamento_gt`); o agente nao as le, entao a ordem de chegada
        pela ponte nao muda o criterio e o GT nem passa por aqui (so-gravador, R8)."""
        return {INSTANCIAS_CHAVE_NS_CAMPO: cena_dinamica.chave_quadro(image.header.stamp.sec, image.header.stamp.nanosec)}

    def _on_image(self, msg: Image) -> None:
        t_mono = time.monotonic()
        # UM registro imutavel com imagem e carimbos de recepcao; a percepcao le a referencia uma vez (#55 C5)
        origem_ns = _carimbo_ns(msg.header.stamp)
        self._frame_reg = FrameRegistro(
            image=msg, t_mono=t_mono, t_wall=time.time(),
            t_sim=float(self._sim_now) if self._sim_clock_live() else None,
            t_origem_ns=origem_ns, base_origem=base_do_carimbo_ns(origem_ns), frame_id=str(msg.header.frame_id),
        )

    def _on_battery(self, msg: BatteryState) -> None:
        if msg.percentage >= 0.0:
            self._last_battery_pct = float(msg.percentage) * 100.0
        elif msg.voltage > 0.0:
            self._last_battery_pct = None

    def _publish_setpoint(self) -> None:
        if not self._stream_setpoints:
            return
        sp = PoseStamped()
        sp.header.stamp = self._node.get_clock().now().to_msg()
        sp.header.frame_id = "map"
        sp.pose.position.x = float(self._cmd_x)
        sp.pose.position.y = float(self._cmd_y)
        sp.pose.position.z = float(self._cmd_z)
        sp.pose.orientation = yaw_to_quaternion(self._cmd_yaw)
        self._setpoint_pub.publish(sp)

    def _wait(self, sec: float) -> None:
        """Espera de voo (acomodacao, hold, hover...): segundos SIMULADOS quando `/clock` esta vivo (a taxa sim/parede < 1
        faria `sleep` de parede valer menos tempo fisico), com teto de parede; parede sem `/clock` (adendo do #45).
        Timeouts de servico MAVROS (`_call_service`) seguem em parede: sao latencia de RPC."""
        esperar(sec, sim_now=lambda: self._sim_now, sim_vivo=self._sim_clock_live,
                sleep=time.sleep, mono=time.monotonic)

    def _call_service(self, client: Any, req: Any, timeout_sec: float = 10.0) -> tuple[bool, str]:
        if not client.wait_for_service(timeout_sec=1.0):
            return False, "serviço indisponível"
        future = client.call_async(req)
        start = time.monotonic()
        while not future.done():
            if time.monotonic() - start > timeout_sec:
                future.cancel()
                return False, "timeout"
            time.sleep(0.05)
        result = future.result()
        return result is not None, str(result)

    def _set_mode(self, mode: str) -> tuple[bool, str]:
        req = SetMode.Request()
        req.base_mode = 0
        req.custom_mode = mode
        ok, text = self._call_service(self._set_mode_client, req)
        sent = "mode_sent=True" in text or "mode_sent: true" in text.lower()
        return bool(ok and sent), text

    def _set_mode_confirmado(self, mode: str) -> dict[str, Any]:
        """Pede o modo e, separadamente, espera o PX4 CONFIRMAR em /mavros/state (aceito != confirmado).

        Excecao do servico (rclpy/MAVROS) NAO sobe: vira `aceito=false` com `erro_servico`, para que o aborto
        de seguranca ainda tente o proximo modo (#63 item 1)."""
        erro_servico = None
        try:
            aceito, resposta = self._set_mode(mode)
        except Exception as exc:  # noqa: BLE001 - falha do servico e dado do aborto, registrada em erro_servico
            aceito, resposta = False, f"{type(exc).__name__}: {exc}"
            erro_servico = resposta
        confirmado = False
        if aceito:
            limite = time.monotonic() + max(self._confirm_timeout_s, 0.0)
            while True:
                if self._have_state and str(self._state.mode) == mode:
                    confirmado = True
                    break
                if time.monotonic() >= limite:
                    break
                time.sleep(0.1)
        return {"aceito": bool(aceito), "confirmado_px4": confirmado, "resposta": resposta, "erro_servico": erro_servico}

    def _arm(self) -> tuple[bool, str]:
        req = CommandBool.Request()
        req.value = True
        ok, text = self._call_service(self._arm_client, req)
        accepted = "success=True" in text or "success: true" in text.lower()
        return bool(ok and accepted), text

    def _connected(self) -> bool:
        return bool(self._have_state and self._state.connected)

    def _current_pose(self) -> tuple[float, float, float, float]:
        if not self._have_pose:
            return self._cmd_x, self._cmd_y, self._cmd_z, self._cmd_yaw
        return (
            float(self._pose.pose.position.x),
            float(self._pose.pose.position.y),
            float(self._pose.pose.position.z),
            yaw_from_quaternion(self._pose.pose.orientation),
        )

    def _home_xy(self) -> tuple[float, float]:
        if self._memory.home:
            return self._memory.home["x"], self._memory.home["y"]
        x, y, _, _ = self._current_pose()
        return x, y

    def _safe_xyz(self, x: float, y: float, z: float) -> tuple[float, float, float]:
        hx, hy = self._home_xy()
        dx = x - hx
        dy = y - hy
        dist = math.hypot(dx, dy)
        clamped = False
        if dist > self._max_radius_m:
            scale = self._max_radius_m / max(dist, 1e-9)
            x = hx + dx * scale
            y = hy + dy * scale
            clamped = True
        zc = clamp(z, self._min_alt_m, self._max_alt_m)
        if clamped or zc != z:
            self.setpoints_clamped += 1
        return x, y, zc

    def _diagnostics(self) -> dict[str, Any]:
        return {
            "state": self._state_snapshot(),
            "last_statustext": self._last_statustext or None,
            "statustext_history": self._statustext_history[-8:],
            "limits": {
                "min_alt_m": self._min_alt_m,
                "max_alt_m": self._max_alt_m,
                "max_radius_m": self._max_radius_m,
            },
        }

    def _state_snapshot(self) -> dict[str, Any]:
        pose = None
        if self._have_pose:
            x, y, z, yaw = self._current_pose()
            pose = {"x": round(x, 3), "y": round(y, 3), "z": round(z, 3), "yaw": round(yaw, 3)}
        return {
            "have_state": bool(self._have_state),
            "connected": bool(self._state.connected) if self._have_state else False,
            "armed": bool(self._state.armed) if self._have_state else False,
            "mode": str(self._state.mode) if self._have_state else "",
            "pose": pose,
            "battery_pct": round(self._last_battery_pct, 1) if self._last_battery_pct is not None else None,
            "target_found": bool(self._memory.target_found),
            "target_description": self._memory.target_description or None,
            "perception_mode": self._perception_mode,
            "yolo_conf": self._yolo_conf,
            "setpoint": {
                "x": round(self._cmd_x, 3),
                "y": round(self._cmd_y, 3),
                "z": round(self._cmd_z, 3),
                "yaw": round(self._cmd_yaw, 3),
            },
            "streaming_setpoints": bool(self._stream_setpoints),
        }

    def get_drone_status(self) -> str:
        return json.dumps({"ok": True, **self._state_snapshot(), "limits": self._diagnostics()["limits"]}, ensure_ascii=False)

    def _get_yolo(self) -> YoloPersonDetector:
        if self._yolo is None:
            self._yolo = YoloPersonDetector(self._yolo_model, conf=self._yolo_conf, imgsz=self._yolo_imgsz, tiling=self._yolo_tiling)
        return self._yolo

    def _pose_snapshot(self) -> dict[str, Any] | None:
        """Pose MEDIDA (/mavros/local_position/pose) mais recente, ou None. Nunca o setpoint comandado.
        x/y/z SEM arredondar: o criterio de 15 m do protocolo compara em precisao integral (15,0004 m != 15)."""
        if not self._have_pose:
            return None
        x, y, z, yaw = self._current_pose()
        if not all(math.isfinite(v) for v in (x, y, z)):
            return None
        return {
            "x": float(x), "y": float(y), "z": float(z),
            "yaw_deg": round(math.degrees(yaw), 1),
            "idade_s": round(max(time.monotonic() - self._pose_recv_wall, 0.0), 2) if self._pose_recv_wall else None,
        }

    def _pose_do_frame(self, t_frame: float | None, origem: tuple[int | None, str] | None = None
                       ) -> tuple[dict[str, Any] | None, str]:
        """Pose MEDIDA associada ao FRAME (pose, motivo_sem_pose); detalhes em `_pose_e_associacao`."""
        pose, motivo, _ = self._pose_e_associacao(t_frame, origem)
        return pose, motivo

    def _pose_e_associacao(self, t_frame: float | None, origem: tuple[int | None, str] | None = None
                           ) -> tuple[dict[str, Any] | None, str, AssociacaoQuadro]:
        """(pose, motivo_sem_pose, associacao). Com carimbos de origem na MESMA base (e atraso <= tolerancia) a pose e a
        do instante do quadro (`associacao=origem`, `associar_pose_ao_quadro`): so ela e geometrica (6-DoF, projecao).
        Sem base comum (imagem em tempo simulado, MAVROS em parede) a pose cai na MAIS PROXIMA NAO POSTERIOR a recepcao
        da imagem: serve de medida informativa (`associacao=recepcao`), mas a `associacao` devolvida e `indisponivel`
        e nada geometrico a usa (#102). Mesma base com atraso > tolerancia = sem pose (nunca cai na recepcao). Sem
        carimbo do frame ou sem historico NAO ha fallback para a pose mais recente (#55 C5). `origem` = (carimbo de
        origem do quadro em ns INTEIROS, base temporal): a comparacao com a pose e em ns (#109)."""
        t_origem_ns, base = origem if origem is not None else (None, BASE_DESCONHECIDA)
        tol = self._pose_dt_max_s
        if not t_frame:
            return None, "frame sem carimbo de recepcao", AssociacaoQuadro(
                ASSOCIACAO_INDISPONIVEL, base, None, tol, "frame sem carimbo de recepcao")
        if self._pose_hist is None or not len(self._pose_hist):
            return None, "sem historico de pose", AssociacaoQuadro(
                ASSOCIACAO_INDISPONIVEL, base, None, tol, "sem historico de pose")
        amostra, assoc = associar_pose_ao_quadro(self._pose_hist, t_origem_ns, base, tol)
        if amostra is None and base != BASE_DESCONHECIDA and self._pose_hist.ha_base(base):
            return None, assoc.motivo, assoc   # mesma base e sem pose confiavel: nunca cai na ordem de recepcao (#96)
        por_origem = amostra is not None
        if not por_origem:   # sem base comum: recepcao, declarada, so informativa
            amostra, motivo = self._pose_hist.no_frame(t_frame, self._frame_pose_max_age_s)
            if amostra is None:
                return None, motivo, assoc
        if not all(math.isfinite(v) for v in (amostra.x, amostra.y, amostra.z)):    # type: ignore[union-attr]
            return None, "pose nao finita", AssociacaoQuadro(ASSOCIACAO_INDISPONIVEL, base, None, tol, "pose nao finita")
        atraso = ((t_origem_ns - amostra.t_origem_ns) / NS_POR_S) if por_origem else (t_frame - amostra.t)   # type: ignore[operator,union-attr]
        pose = {
            "x": amostra.x, "y": amostra.y, "z": amostra.z,                     # type: ignore[union-attr]
            "yaw_deg": round(math.degrees(amostra.yaw), 1),                      # type: ignore[union-attr]
            "idade_s": round(max(atraso, 0.0), 3),   # atraso da pose em relacao ao frame (na base usada)
            "associacao": ASSOCIACAO_ORIGEM if por_origem else ASSOCIACAO_RECEPCAO,
            "t_origem_s": amostra.t_origem, "base_origem": amostra.base_origem,  # type: ignore[union-attr]
            "t_recepcao_mono_s": amostra.t,          # latencia: recepcao da pose x recepcao da imagem
        }
        if amostra.quat is not None:                 # type: ignore[union-attr]
            pose["quat_xyzw"] = list(amostra.quat)  # orientacao 6-DoF (ENU) do mesmo instante, para a evidencia (#92)
        return pose, "", assoc

    def _pose_metadata(self, pose: dict[str, Any] | None, motivo: str = "") -> dict[str, Any]:
        """`pose` so quando medida; sem pose `pose=None` e `pose_medida=False` (setpoint != posicao)."""
        meta = {
            "pose": pose,
            "pose_medida": pose is not None,
            "setpoint_yaw_deg": round(math.degrees(self._cmd_yaw), 1),
        }
        if pose is None and motivo:
            meta["pose_motivo"] = motivo
        return meta

    def _capture_frame(self) -> dict[str, Any]:
        """Imagem + pose + relogios do MESMO frame: le o registro do callback UMA vez; a pose e escolhida para o
        monotonico registrado e os relogios (parede/sim) sao os da RECEPCAO, nunca os do instante da consulta (#55 C5)."""
        reg = self._frame_reg
        if reg is None:
            return {"image": None, "pose": None, "pose_motivo": "sem frame recebido", "t_wall": None,
                    "t_sim": None, "t_sim_fonte": "recepcao", "t_origem": None, "base_origem": BASE_DESCONHECIDA,
                    "image_age_s": None, "associacao_quadro": None, "camera_info": None}
        pose, pose_motivo, assoc_pose = self._pose_e_associacao(reg.t_mono, (reg.t_origem_ns, reg.base_origem))
        camera_info = self._camera_info
        assoc_ci = associar_camera_info_ao_quadro(
            camera_info, reg.frame_id, reg.t_origem_ns, reg.base_origem, self._camera_info_dt_max_s,
            self._frame_wh(reg.image))
        # `frame_t_sim`: o carimbo de ORIGEM do frame quando ele esta em tempo simulado; senao o /clock da recepcao
        # (declarado em `t_sim_fonte`), nunca o ultimo /clock de quando a tool consulta
        sim_origem = reg.t_origem if reg.base_origem == BASE_SIM else None
        return {
            "image": reg.image,
            "pose": pose,
            "pose_motivo": pose_motivo,
            "t_wall": reg.t_wall,
            "t_sim": sim_origem if sim_origem is not None else reg.t_sim,
            "t_sim_fonte": "origem" if sim_origem is not None else "recepcao",
            "t_origem": reg.t_origem, "base_origem": reg.base_origem,
            "image_age_s": time.monotonic() - reg.t_mono,  # bruto: o arredondamento e so da saida (#61)
            # como pose e CameraInfo foram casados com ESTE quadro (#102); a projecao exige as duas `origem`
            "associacao_quadro": {"pose": assoc_pose.to_dict(), "camera_info": assoc_ci.to_dict()},
            "camera_info": camera_info if assoc_ci.associada else None,
        }

    def _run_yolo_detection(self, image: Image | None = None) -> dict[str, Any]:
        image = image if image is not None else self._last_image
        if image is None:
            return {"ok": False, "error": "sem imagem em /drone/camera/image_raw", "erro_percepcao": ERRO_SEM_IMAGEM}
        try:
            detector = self._get_yolo()
        except DetectorIndisponivel as exc:
            # falha na INICIALIZACAO: a inferencia nao comecou -> nenhum detector executou (C12)
            return classificar_falha_detector(exc)
        try:
            return detector.detect(image)
        except ImagemInvalida as exc:
            return classificar_falha_detector(exc)
        except (RuntimeError, ValueError) as exc:
            # falha DEPOIS de iniciar a inferencia (predict): sem `erro_percepcao`, o backend continua `yolo`
            return {"ok": False, "error": str(exc)}

    @staticmethod
    def _frame_wh(image: Image | None) -> tuple[float, float] | None:
        """(largura, altura) do quadro em pixels, ou None se a imagem nao informa (nao inventa dimensao)."""
        w, h = float(getattr(image, "width", 0) or 0), float(getattr(image, "height", 0) or 0)
        return (w, h) if w > 0 and h > 0 else None

    def _vlm_confirmar(
        self, target_description: str, image: Image, deteccoes: list[dict[str, Any]] | None
    ) -> dict[str, Any]:
        """Confirmacao POR INSTANCIA pelo VLM (#92). Hibrido (`deteccoes` = caixas do YOLO): o VLM ve o quadro com as
        caixas numeradas e escolhe UMA ou se abstem. vlm_only (`deteccoes=None`): o VLM devolve a caixa normalizada.
        Retorna {ok, confirmacao: Confirmacao, raw_answer} ou a falha de entrada/transporte ({ok: False, ...})."""
        wh = self._frame_wh(image)
        if deteccoes is not None:
            caixas = [d.get("bbox_xyxy") or () for d in deteccoes]
            resultado = self._perguntar_vlm(prompt_hibrido(target_description, len(caixas)), image, caixas)
        else:
            resultado = self._perguntar_vlm(prompt_vlm_only(target_description), image)
        if not resultado.get("ok"):
            return resultado
        resposta = str(resultado.get("answer", ""))
        if deteccoes is not None:
            conf = por_vlm_hibrido(resposta, deteccoes, wh)
        elif wh is None:
            return {"ok": False, "error": "vlm_only exige a dimensao do quadro (width/height) para converter a caixa",
                    "erro_percepcao": ERRO_IMAGEM_INVALIDA}
        else:
            conf = por_vlm_caixa(resposta, wh)
        return {"ok": True, "confirmacao": conf, "raw_answer": resposta}

    # ---- passo de percepcao (perception_mode) -------------------------------

    PERCEPTION_MODES = ("hybrid", "yolo_only", "vlm_only")

    @classmethod
    def normalize_perception_mode(cls, mode: str | None) -> str:
        m = (mode or "hybrid").strip().lower().replace("-", "_")
        if m in ("hibrido", "híbrido", "hybrid"):
            return "hybrid"
        if m not in cls.PERCEPTION_MODES:
            raise ValueError(f"perception_mode invalido: {mode!r} (use hybrid | yolo_only | vlm_only)")
        return m

    @property
    def perception_mode(self) -> str:
        return self._perception_mode

    @property
    def yolo_conf(self) -> float:
        """Limiar efetivo do YOLO (registrado em `started` e conferido pelo scorer)."""
        return self._yolo_conf

    @property
    def yolo_model(self) -> str:
        """Pesos efetivos do YOLO (YOLO_MODEL): a unica leitura, usada em `started` e na amostragem do agente e do baseline."""
        return self._yolo_model

    def descricao_detector(self) -> dict[str, Any] | None:
        """`config.detector` (#114) desta missao: o detector que `detect_person_in_frame`/`scan_for_people`/`search_for_target`
        usam (pesos + sha256, imgsz, conf, NMS, dispositivo, versoes, treino). `None` em `vlm_only`: nenhum detector roda e
        descrever um seria afirmar o que nao foi usado. Calculado uma vez (o hash dos pesos nao e relido)."""
        if not politica_confirmacao(self._perception_mode, vlm_confirma=self._yolo_confirm_vlm).usa_yolo:
            return None
        if self._detector_descricao is None:
            self._detector_descricao = descricao_detector(self._yolo_model, self._yolo_conf, imgsz=self._yolo_imgsz, tiling=self._yolo_tiling)
        return self._detector_descricao

    @property
    def yolo_confirm_vlm(self) -> bool:
        return self._yolo_confirm_vlm

    def amostragem_associacao(self) -> dict[str, float | None]:
        """Tolerancias (s) de associacao quadro x pose e quadro x CameraInfo e a inclinacao da camera que a geometria da
        postura usa (#111; None = so a razao da caixa), para `started.amostragem` (#102): o agente e o baseline registram
        as MESMAS chaves, no manifest (`config.amostragem`)."""
        m = self._montagem_camera
        return {"pose_dt_max_s": self._pose_dt_max_s, "camera_info_dt_max_s": self._camera_info_dt_max_s,
                "camera_pitch_down_deg": None if m is None else m.pitch_down_deg}

    def _geometria_do_quadro(self, frame: dict[str, Any]) -> dict[str, Any]:
        """Argumentos geometricos de `por_yolo` para o quadro analisado (#111): `pose_6dof` e `intrinsecos` SO se associados
        a ele (`associacao_quadro`, #102; a evidencia usa a mesma regra) e a montagem da camera conhecida; senao `{}` (razao
        da caixa). Nunca a ultima pose nem o ultimo CameraInfo."""
        bloco = frame.get(ASSOCIACAO_QUADRO_CAMPO) or {}
        info_pose, info_ci = bloco.get("pose") or {}, bloco.get("camera_info") or {}
        pose6 = pose_6dof_do_frame(frame.get("pose")) if info_pose.get("associacao") == ASSOCIACAO_ORIGEM else None
        intr = info_ci.get("intrinsecos") if info_ci.get("associacao") == ASSOCIACAO_ORIGEM else None
        if pose6 is None or intr is None or self._montagem_camera is None:
            return {}
        return {"pose_6dof": pose6, "intrinsecos": intr, "montagem": self._montagem_camera}

    @property
    def image_max_age_s(self) -> float:
        """Idade maxima do frame aceito pelas tools de percepcao (registrada em `started.amostragem`, #89)."""
        return self._image_max_age_s

    def _perceive_person(self, target_description: str = "", *, confirm_vlm: bool | None = None) -> dict[str, Any]:
        """Um passo de percepcao no frame atual, conforme `perception_mode`.

        Semantica UNICA (#92): so `confirmacao.posture == lying` amarrada a UMA caixa confirma; `perception_mode`
        decide so a FONTE da caixa.
        hybrid    : caixas do YOLO; se houver candidato e confirm_vlm, o VLM recebe o quadro com as caixas
                    numeradas e escolhe UMA (ou se abstem); sem confirm_vlm, o YOLO so deixa candidato.
        yolo_only : so YOLO; caixa do YOLO e postura por `por_yolo` (politica `politica_postura_sem_vlm`; classificador de
                    caixa com a pose 6-DoF e os intrinsecos do quadro quando associados); o VLM nunca e chamado
                    (confirm_vlm ignorado).
        vlm_only  : YOLO desligado; o VLM devolve a caixa normalizada da instancia deitada (ou se abstem).

        Retorna sempre: ok, found, backend, confidence, description, vlm_confirmed, confirmacao;
        e `yolo`/`vlm` com os resultados brutos quando existirem. Em erro: ok=False.
        """
        mode = self._perception_mode
        frame = self._capture_frame()
        image = frame["image"]
        idade = frame["image_age_s"]
        if image is None:
            # entrada ausente: nenhum detector executou (C12) -> `backend=None`, nunca o previsto
            return self._contrato(
                ok=False, backend=None, erro_percepcao=ERRO_SEM_IMAGEM,
                error="sem imagem em /drone/camera/image_raw",
            )
        if image is not None and idade is not None and idade > self._image_max_age_s:
            # nunca reaproveitar o ultimo frame de uma camera que parou
            # NADA rodou: `backend=None` (= cadeia executada vazia), nunca o backend previsto (C12);
            # `erro_percepcao` diz por que a percepcao nao chegou a executar
            return self._contrato(
                ok=False, backend=None, erro_percepcao=ERRO_IMAGEM_DESATUALIZADA, image_age_s=round(idade, 2),
                error=f"imagem desatualizada ({idade:.1f}s > {self._image_max_age_s:.1f}s) em /drone/camera/image_raw",
            )
        self._analyzed_image = image  # a evidencia salva e a MESMA imagem que foi analisada
        self._analyzed_camera_info = frame.get("camera_info")   # e a CameraInfo associada a ELA, nao a ultima (#102)
        out = self._contrato(
            frame_t_wall=frame["t_wall"], frame_t_sim=frame["t_sim"], image_age_s=round(idade, 2),
            frame_t_sim_fonte=frame["t_sim_fonte"], frame_t_origem_s=frame["t_origem"],
            frame_base_origem=frame["base_origem"],
            **{ASSOCIACAO_QUADRO_CAMPO: frame.get("associacao_quadro")},
            **self._chave_do_frame(image),
            **self._pose_metadata(frame["pose"], frame.get("pose_motivo", "")),
        )

        politica = politica_confirmacao(
            mode, vlm_confirma=self._yolo_confirm_vlm if confirm_vlm is None else bool(confirm_vlm))
        if not politica.usa_yolo:   # vlm_only: o VLM aponta a caixa; falha do VLM = `politica.falha_vlm` (erro)
            out["backend"] = "vlm"
            r = self._vlm_confirmar(target_description, image, None)
            if not r.get("ok"):
                return self._falha_percepcao(r, "vlm", "falha do VLM", vlm=r)
            return self._aplicar_confirmacao(out, r["confirmacao"], vlm=self._vlm_bruto(r))

        out["backend"] = "yolo"
        yolo = self._run_yolo_detection(image)
        if not yolo.get("ok"):
            return self._falha_percepcao(yolo, "yolo", "falha do YOLO")
        out["yolo"] = yolo
        out["yolo_conf_limiar"] = self._yolo_conf
        deteccoes = [d for d in (yolo.get("detections") or []) if isinstance(d, dict)]
        if not yolo.get("found"):
            out["confirmacao"] = confirmacao_vazia(BOX_ORIGEM_YOLO, MOTIVO_SEM_DETECCAO, n_candidatos=0).to_dict()
            return out

        if politica.vlm_decide:
            out["backend"] = "yolo+vlm"
            r = self._vlm_confirmar(target_description, image, deteccoes)
            if not r.get("ok") and r.get("erro_percepcao"):
                # imagem invalida para o VLM: so o YOLO executou (C12) -> `backend=yolo`, sem confirmacao
                return self._falha_percepcao(r, "vlm", "falha do VLM", backend_se_entrada="yolo", yolo=yolo, vlm=r)
            if not r.get("ok"):  # VLM sem resposta utilizavel: efeito declarado em `por_falha_vlm` (abstencao no hybrid)
                conf = por_falha_vlm(politica, len(deteccoes))
                return self._aplicar_confirmacao(out, conf, vlm=r)
            return self._aplicar_confirmacao(out, r["confirmacao"], vlm=self._vlm_bruto(r))

        # sem VLM: yolo_only/varredura_fixa decidem por `por_yolo` (#111). No hybrid sem VLM (confirm_vlm=false)
        # o resultado da regra do YOLO e so CANDIDATO: `found=false`, a busca nao encerra (c02 exige o veredito do VLM, #96)
        conf = por_yolo(deteccoes, self._frame_wh(image), **self._geometria_do_quadro(frame))
        if mode == "hybrid":
            conf = candidato_sem_veredito_vlm(conf) if conf.found else conf
        out["candidato_sem_confirmacao"] = mode == "hybrid"
        return self._aplicar_confirmacao(
            out, conf, descricao_yolo=f"YOLO detectou {yolo.get('count', 0)} pessoa(s); confirmacao: {conf.motivo or 'deitada'}")

    @staticmethod
    def _vlm_bruto(r: dict[str, Any]) -> dict[str, Any]:
        """`vlm` do resultado (compativel com o formato da c01): ok, found, confidence, description, raw_answer."""
        c: Confirmacao = r["confirmacao"]
        return {"ok": True, "found": c.found, "confidence": c.confidence, "description": c.description,
                "raw_answer": r.get("raw_answer", "")}

    @staticmethod
    def _aplicar_confirmacao(
        out: dict[str, Any], conf: Confirmacao, *, vlm: dict[str, Any] | None = None,
        descricao_yolo: str = "",
    ) -> dict[str, Any]:
        """Grava a `confirmacao` (contrato unico) e deriva `found`/`vlm_confirmed`/`confidence`/`description` dela:
        so `posture=lying` com caixa confirma, em qualquer condicao."""
        via_vlm = vlm is not None
        out[CONFIRMACAO_CAMPO] = conf.to_dict()
        out["found"] = conf.found
        out["vlm_confirmed"] = bool(conf.found and via_vlm)
        if via_vlm:
            out["vlm"] = vlm
            out["confidence"] = conf.confidence
            out["description"] = conf.description
        else:
            out["confidence"] = ("high" if (conf.box_conf or 0.0) >= 0.7 else "medium") if conf.found else "unknown"
            out["description"] = descricao_yolo
        return out

    # Contrato estavel dos resultados de deteccao (issue #34, C12): positivo, negativo e erro trazem
    # sempre ok, found, vlm_confirmed, perception_mode (CONFIGURADO) e backend (EXECUTADO:
    # `yolo` | `yolo+vlm` | `vlm` | None se nada rodou).
    def _contrato(self, **campos: Any) -> dict[str, Any]:
        origem = politica_confirmacao(self._perception_mode).fonte_caixa
        base = {"ok": True, "found": False, "vlm_confirmed": False,
                "perception_mode": self._perception_mode, "backend": None,
                # `confirmacao` estruturada e parte do contrato estavel (#92): sem percepcao executada = nao confirmou
                CONFIRMACAO_CAMPO: confirmacao_vazia(origem, MOTIVO_SEM_PERCEPCAO).to_dict()}
        base.update(campos)
        return base

    def _confirmacao_agregada(self, observations: list[dict[str, Any]], escolhida: dict[str, Any] | None = None) -> dict[str, Any]:
        """`confirmacao` do resultado agregado de scan/busca: a da observacao positiva (`escolhida`), senao a da
        ultima observacao que a tem, senao a padrao do contrato (nada executou)."""
        for obs in ([escolhida] if escolhida else []) + list(reversed(observations)):
            if isinstance(obs, dict) and isinstance(obs.get(CONFIRMACAO_CAMPO), dict):
                return obs[CONFIRMACAO_CAMPO]
        return self._contrato()[CONFIRMACAO_CAMPO]

    def _falha_percepcao(
        self, falha: dict[str, Any], backend: str, fallback: str, *, backend_se_entrada: str | None = None, **extra: Any
    ) -> dict[str, Any]:
        """Falha da etapa `backend`. Se for de ENTRADA (`erro_percepcao`: imagem ausente/invalida, antes da inferencia),
        esse backend nao executou: o resultado traz `backend_se_entrada` (outro estagio que ja rodou, ex. `yolo` no
        hibrido) ou None (cadeia executada vazia) e a causa em `erro_percepcao` (#55 C12)."""
        erro = falha.get("erro_percepcao")
        if erro:
            extra["erro_percepcao"] = erro
            backend = backend_se_entrada
        return self._contrato(ok=False, error=falha.get("error", fallback), backend=backend, **extra)

    @staticmethod
    def _origem(backend: str | None) -> str:
        return {"yolo": "YOLO", "yolo+vlm": "YOLO+VLM", "vlm": "VLM"}.get(backend or "", "percepcao")

    def _maybe_save_evidence(self, metadata: dict[str, Any], *, label: str) -> dict[str, str] | None:
        image = getattr(self, "_analyzed_image", None) or self._last_image
        if not self._yolo_save_evidence or image is None:
            return None
        return save_search_evidence(
            image, metadata, base_dir=self._evidence_dir, label=label,
            mission_id=self.mission_id, intrinsecos=self._analyzed_camera_info or self._camera_info,
        )

    def _inspect_image(self, question: str, image: Image | None = None) -> dict[str, Any]:
        return self._perguntar_vlm(question, image if image is not None else self._last_image)

    def _perguntar_vlm(self, question: str, image: Image | None, caixas: list | None = None) -> dict[str, Any]:
        """Uma pergunta visual ao VLM sobre `image`; com `caixas` o quadro vai com elas desenhadas e numeradas (#92)."""
        if self._perception_mode == "yolo_only":  # defesa em profundidade, alem do dispatcher
            return {"ok": False, "error": "backend visual VLM desativado em perception_mode=yolo_only"}
        if image is None:
            return {"ok": False, "error": "sem imagem em /drone/camera/image_raw", "erro_percepcao": ERRO_SEM_IMAGEM}
        try:
            data_url = png_data_url_from_image(image) if caixas is None else png_data_url_com_caixas(image, caixas)
        except Exception as exc:  # noqa: BLE001
            return {
                "ok": False,
                "error": f"falha ao converter imagem ROS para PNG: {exc}",
                "erro_percepcao": ERRO_IMAGEM_INVALIDA,
                "image": {
                    "encoding": image.encoding,
                    "width": int(image.width),
                    "height": int(image.height),
                    "step": int(image.step),
                },
            }
        messages = [
            {
                "role": "user",
                "content": [
                    {"type": "text", "text": question},
                    {"type": "image_url", "image_url": {"url": data_url}},
                ],
            }
        ]
        response = self._vlm.chat(messages, temperature=0.1, kind="visao")
        answer = self._vlm.assistant_message(response).get("content", "") or ""
        self._memory.add_finding(f"camera: {answer[:300]}")
        return {"ok": True, "answer": answer}

    def inspect_camera(self, args: dict[str, Any]) -> str:
        question = str(args.get("question", "Descreva a cena atual da câmera do drone."))
        return json.dumps(self._inspect_image(question), ensure_ascii=False)

    def detect_person_in_frame(self, args: dict[str, Any]) -> str:
        confirm_vlm = args.get("confirm_vlm")
        perceived = self._perceive_person(
            self._memory.target_description or "",
            confirm_vlm=None if confirm_vlm is None else bool(confirm_vlm),
        )
        if not perceived.get("ok"):
            return json.dumps(perceived, ensure_ascii=False)

        payload: dict[str, Any] = dict(perceived)  # pose/relogios ja vem do instante do frame
        if payload["found"]:
            evidence = self._maybe_save_evidence({**payload, "event": "person_found"}, label="person_found")
            if evidence:
                payload["evidence"] = evidence
            self._memory.add_finding(
                f"Pessoa detectada ({self._origem(payload.get('backend'))}): {payload.get('description', '')[:200]}"
            )
        return json.dumps(payload, ensure_ascii=False)

    def scan_for_people(self, args: dict[str, Any]) -> str:
        if not (self._have_state and self._state.armed and self._state.mode == "OFFBOARD"):
            return json.dumps(
                self._contrato(
                    ok=False,
                    error="scan_for_people exige drone armado em OFFBOARD; use takeoff antes.",
                    diagnostics=self._diagnostics(),
                ),
                ensure_ascii=False,
            )

        sweeps = int(clamp(float(args.get("sweeps", 1)), 1.0, 3.0))
        step_deg = clamp(float(args.get("step_deg", SCAN_STEP_DEG_PADRAO)), 15.0, 120.0)
        settle_sec = clamp(float(args.get("settle_sec", SETTLE_SEC_PADRAO)), 0.2, 5.0)
        stop_on_found = bool(args.get("stop_on_found", True))
        confirm_vlm = args.get("confirm_vlm")
        confirm_vlm = None if confirm_vlm is None else bool(confirm_vlm)
        total_steps = max(1, int(round((360.0 / step_deg) * sweeps)))
        observations: list[dict[str, Any]] = []
        t0_scan = self._mark_search()

        def _interrompido(motivo: str) -> str:
            ult = observations[-1] if observations else {}
            return json.dumps(
                {
                    **self._contrato(backend=ult.get("backend"), confirmacao=self._confirmacao_agregada(observations)),
                    "abort_reason": motivo,
                    "first_match": None,
                    "observations": observations,
                    "steps_completed": len(observations),
                    "hint": "Condição de segurança atingida: chame safe_abort.",
                },
                ensure_ascii=False,
            )

        for idx in range(total_steps):
            if idx > 0:
                self._cmd_yaw += math.radians(step_deg)
                self._stream_setpoints = True
                self._wait(settle_sec)
            ok_voo, motivo, _ = self._safety_status(t0_scan)  # antes da inferencia (e apos a espera)
            if not ok_voo:
                return _interrompido(motivo)

            perceived = self._perceive_person(self._memory.target_description or "", confirm_vlm=confirm_vlm)
            ok_voo, motivo, _ = self._safety_status(t0_scan)  # ... e depois dela
            if not ok_voo:
                observations.append({"step": idx + 1, "descartada_por_seguranca": motivo, **self._contrato()})
                return _interrompido(motivo)
            if not perceived.get("ok"):
                observations.append({"step": idx + 1, **perceived})  # mesmo formato do positivo/negativo
                continue

            observation: dict[str, Any] = {
                "step": idx + 1,
                "yaw_deg": round(math.degrees(self._cmd_yaw), 1),
                **perceived,
            }

            observations.append(observation)
            if observation.get("found"):
                evidence = self._maybe_save_evidence(
                    {**observation, "event": "scan_person_found", "step": idx + 1},
                    label=f"step_{idx + 1:03d}_found",
                )
                if evidence:
                    observation["evidence"] = evidence
                self._memory.add_finding(
                    f"Pessoa encontrada ({self._origem(observation.get('backend'))}) no passo {idx + 1}, "
                    f"yaw={observation['yaw_deg']} deg: {observation.get('description', '')}"
                )
                if stop_on_found:
                    break

        found_items = [item for item in observations if item.get("found")]
        ref = found_items[0] if found_items else (observations[-1] if observations else {})
        return json.dumps(
            {
                **self._contrato(
                    found=bool(found_items),
                    vlm_confirmed=bool(found_items and found_items[0].get("vlm_confirmed") is True),
                    backend=ref.get("backend"),
                    confirmacao=self._confirmacao_agregada(observations, found_items[0] if found_items else None),
                ),
                "first_match": found_items[0] if found_items else None,
                "observations": observations,
                "steps_completed": len(observations),
            },
            ensure_ascii=False,
        )

    # ---- busca condicionada à confirmação do alvo ---------------------------

    def _safety_status(self, search_started_monotonic: float) -> tuple[bool, str, str]:
        """(ok, motivo, categoria). Categoria: `infra` (MAVROS/PX4/pose/estado), `tempo`, `bateria` ou `abort`.

        Estado e pose precisam ser RECENTES (um ultimo State armado/OFFBOARD nao vale para sempre) e o
        modo precisa continuar OFFBOARD; perda de infraestrutura tem motivo explicito.
        """
        agora = time.monotonic()
        if self._abort_requested:
            return False, self._abort_reason or "abort solicitado", "abort"
        if not self._connected():
            return False, "conexão MAVROS perdida", "infra"
        if self._state_recv_mono and agora - self._state_recv_mono > self._state_max_age_s:
            return False, (
                f"estado MAVROS desatualizado ({agora - self._state_recv_mono:.1f}s > {self._state_max_age_s:.0f}s)"
            ), "infra"
        if not self._state.armed:
            return False, "drone desarmado (falha PX4?)", "infra"
        if self._state.mode != "OFFBOARD":
            return False, f"modo PX4 fora de OFFBOARD ({self._state.mode or '?'})", "infra"
        if self._have_pose and self._pose_recv_wall and agora - self._pose_recv_wall > self._pose_max_age_s:
            return False, (
                f"pose MAVROS desatualizada ({agora - self._pose_recv_wall:.1f}s > {self._pose_max_age_s:.0f}s)"
            ), "infra"
        estourou, motivo_prazo = self.deadline_exceeded()
        if estourou:
            return False, f"timeout_tempo: {motivo_prazo}", "tempo"
        elapsed, base_busca = self._search_elapsed(search_started_monotonic)
        if elapsed > self._search_timeout_sec:
            return False, f"tempo máximo de busca excedido ({self._search_timeout_sec:.0f}s {base_busca})", "tempo"
        if (
            self._last_battery_pct is not None
            and self._last_battery_pct < self._min_battery_pct
        ):
            return (
                False,
                f"bateria crítica: {self._last_battery_pct:.0f}% < mínimo {self._min_battery_pct:.0f}%",
                "bateria",
            )
        return True, "", ""

    def _safety_check(self, search_started_monotonic: float) -> tuple[bool, str]:
        """Condições que interrompem o loop de busca. Retorna (ok, motivo)."""
        ok, motivo, _ = self._safety_status(search_started_monotonic)
        return ok, motivo

    def _busca_interrompida(
        self, description: str, reason: str, observations: list[dict[str, Any]], candidates_checked: int
    ) -> str:
        self._memory.add_finding(f"Busca interrompida por segurança: {reason}")
        ultimo = observations[-1] if observations else {}
        return json.dumps(
            {
                **self._contrato(backend=ultimo.get("backend"), confirmacao=self._confirmacao_agregada(observations)),
                "target": description,
                "abort_reason": reason,
                "steps_completed": len(observations),
                "candidates_checked": candidates_checked,
                "battery_pct": round(self._last_battery_pct, 1) if self._last_battery_pct is not None else None,
                "observations": observations,
                "hint": "Condição de segurança atingida: chame safe_abort.",
            },
            ensure_ascii=False,
        )

    def search_for_target(self, args: dict[str, Any]) -> str:
        """Busca em loop até o VLM confirmar o alvo da descrição.

        O agente extrai da tarefa as características do alvo (ex.: "mulher,
        cabelo loiro, camisa azul") e passa em target_description. A descrição
        é persistida em V2Memory; o loop varia o yaw, roda YOLO por frame e,
        diante de candidato, pede confirmação ao VLM contra a descrição.
        Sai por: alvo confirmado | timeout | bateria | perda de conexão | desarme.
        """
        erro = self._precondicao_busca(args)
        if erro is not None:
            return erro
        description = str(args.get("target_description", "")).strip()

        # Persiste o alvo na memória da missão (vira target_found=false explícito).
        self._memory.set_target(description)

        sweeps = int(clamp(float(args.get("sweeps", 3)), 1.0, 6.0))
        step_deg = clamp(float(args.get("step_deg", SCAN_STEP_DEG_PADRAO)), 15.0, 120.0)
        settle_sec = clamp(float(args.get("settle_sec", SETTLE_SEC_PADRAO)), 0.2, 5.0)
        confirm_vlm = args.get("confirm_vlm")
        confirm_vlm = None if confirm_vlm is None else bool(confirm_vlm)
        max_steps = max(1, int(round((360.0 / step_deg) * sweeps)))

        t0 = self._mark_search()
        observations: list[dict[str, Any]] = []
        candidates_checked = 0

        for idx in range(max_steps):
            safety_ok, reason = self._safety_check(t0)
            if not safety_ok:
                return self._busca_interrompida(description, reason, observations, candidates_checked)

            if idx > 0:
                self._cmd_yaw += math.radians(step_deg)
                self._stream_setpoints = True
                self._wait(settle_sec)
                # a condicao de voo pode ter mudado durante a espera: nao analisar frame de voo perdido
                safety_ok, reason = self._safety_check(t0)
                if not safety_ok:
                    return self._busca_interrompida(description, reason, observations, candidates_checked)

            perceived = self._perceive_person(description, confirm_vlm=confirm_vlm)
            safety_ok, reason = self._safety_check(t0)  # ... e durante a inferencia
            if not safety_ok:
                observations.append({"step": idx + 1, "descartada_por_seguranca": reason, **self._contrato()})
                return self._busca_interrompida(description, reason, observations, candidates_checked)
            if not perceived.get("ok"):
                observations.append({"step": idx + 1, **perceived})
                continue
            if (perceived.get("yolo") or {}).get("found") or (self._perception_mode == "vlm_only" and perceived.get("vlm")):
                candidates_checked += 1

            observation: dict[str, Any] = {
                "step": idx + 1,
                "yaw_deg": round(math.degrees(self._cmd_yaw), 1),
                **perceived,
            }

            observations.append(observation)

            if observation.get("found"):
                evidence = self._maybe_save_evidence(
                    {**observation, "event": "target_found", "target": description},
                    label=f"target_step_{idx + 1:03d}",
                )
                if evidence:
                    observation["evidence"] = evidence
                return self._alvo_confirmado(description, observation, idx, evidence, observations, candidates_checked)
            # candidato YOLO rejeitado pelo VLM: target_found continua false,
            # o loop prossegue para a próxima direção.

        # Varreduras esgotadas sem confirmação.
        return self._varredura_esgotada(description, sweeps, max_steps, observations, candidates_checked)

    def _precondicao_busca(self, args: dict[str, Any]) -> str | None:
        """JSON de erro se a busca nao pode comecar (drone fora de OFFBOARD armado ou sem descricao); senao None."""
        if not (self._have_state and self._state.armed and self._state.mode == "OFFBOARD"):
            return json.dumps(
                self._contrato(
                    ok=False,
                    error="search_for_target exige drone armado em OFFBOARD; use takeoff antes.",
                    diagnostics=self._diagnostics(),
                ),
                ensure_ascii=False,
            )
        if not str(args.get("target_description", "")).strip():
            return json.dumps(
                self._contrato(
                    ok=False,
                    error=(
                        "target_description é obrigatório: informe as características do alvo "
                        "extraídas da tarefa (ex.: 'mulher, cabelo loiro, camisa azul')."
                    ),
                ),
                ensure_ascii=False,
            )
        return None

    def _alvo_confirmado(
        self,
        description: str,
        observation: dict[str, Any],
        idx: int,
        evidence: Any,
        observations: list[dict[str, Any]],
        candidates_checked: int,
    ) -> str:
        """Registra o alvo confirmado na memoria da missao e monta a resposta de sucesso da busca."""
        self._memory.confirm_target()
        self._memory.add_finding(
            f"ALVO CONFIRMADO ({self._origem(observation.get('backend'))}) no passo {idx + 1} "
            f"(yaw={observation['yaw_deg']}°): {observation.get('description', '')}"
        )
        return json.dumps(
            {
                **self._contrato(
                    found=True,
                    vlm_confirmed=observation.get("vlm_confirmed") is True,
                    backend=observation.get("backend"),
                    confirmacao=self._confirmacao_agregada(observations, observation),
                ),
                "target": description,
                "step": idx + 1,
                "confidence": observation.get("confidence", "unknown"),
                "description": observation.get("description", ""),
                "evidence": evidence,
                "steps_completed": len(observations),
                "candidates_checked": candidates_checked,
                "observations": observations,
                "hint": "Alvo confirmado: agora pode chamar land().",
            },
            ensure_ascii=False,
        )

    def _varredura_esgotada(
        self,
        description: str,
        sweeps: int,
        max_steps: int,
        observations: list[dict[str, Any]],
        candidates_checked: int,
    ) -> str:
        """Resposta da busca que completou todas as varreduras sem confirmar o alvo."""
        return json.dumps(
            {
                **self._contrato(
                    backend=(observations[-1].get("backend") if observations else None),
                    confirmacao=self._confirmacao_agregada(observations),
                ),
                "target": description,
                "abort_reason": f"varredura completa ({sweeps} volta(s), {max_steps} passos) sem confirmação do alvo",
                "steps_completed": len(observations),
                "candidates_checked": candidates_checked,
                "battery_pct": round(self._last_battery_pct, 1)
                if self._last_battery_pct is not None
                else None,
                "observations": observations,
                "hint": (
                    "Alvo não confirmado. Opções: nova search_for_target com padrão diferente "
                    "(step_deg/settle), goto_relative para novo setor, ou safe_abort se a missão não puder continuar."
                ),
            },
            ensure_ascii=False,
        )

    def takeoff(self, args: dict[str, Any]) -> str:
        if not self._connected():
            return json.dumps({"ok": False, "error": "MAVROS não conectado", "diagnostics": self._diagnostics()}, ensure_ascii=False)
        z = clamp(float(args["z"]), self._min_alt_m, self._max_alt_m)
        x, y, _, yaw = self._current_pose()
        self._cmd_x, self._cmd_y, self._cmd_z = self._safe_xyz(x, y, z)
        self._cmd_yaw = yaw
        self._stream_setpoints = True
        self._wait(self._pre_setpoints_sec)

        mode_ok = False
        arm_ok = bool(self._have_state and self._state.armed)
        mode_text = ""
        arm_text = ""
        for _ in range(15):
            mode_ok, mode_text = self._set_mode("OFFBOARD")
            self._wait(0.35)
            if self._have_state and self._state.mode == "OFFBOARD":
                break
        for _ in range(15):
            arm_ok, arm_text = self._arm()
            self._wait(0.35)
            if self._have_state and self._state.armed:
                break
        ok = bool(self._have_state and self._state.armed and self._state.mode == "OFFBOARD")
        return json.dumps(
            {
                "ok": ok,
                "z": z,
                "mode_ok": mode_ok,
                "arm_ok": arm_ok,
                "mode_response": mode_text[-300:],
                "arm_response": arm_text[-300:],
                "diagnostics": self._diagnostics(),
            },
            ensure_ascii=False,
        )

    def goto_position(self, args: dict[str, Any]) -> str:
        if not (self._have_state and self._state.armed and self._state.mode == "OFFBOARD"):
            return json.dumps({"ok": False, "error": "drone não está armado em OFFBOARD"}, ensure_ascii=False)
        hold = float(args.get("hold_sec", 3.0))
        self._cmd_x, self._cmd_y, self._cmd_z = self._safe_xyz(float(args["x"]), float(args["y"]), float(args["z"]))
        self._stream_setpoints = True
        self._wait(hold)
        return json.dumps({"ok": True, "setpoint": self._state_snapshot()["setpoint"]}, ensure_ascii=False)

    def goto_relative(self, args: dict[str, Any]) -> str:
        x, y, z, _ = self._current_pose()
        return self.goto_position(
            {
                "x": x + float(args["dx"]),
                "y": y + float(args["dy"]),
                "z": z + float(args["dz"]),
                "hold_sec": float(args.get("hold_sec", 3.0)),
            }
        )

    def set_yaw(self, args: dict[str, Any]) -> str:
        self._cmd_yaw = math.radians(float(args["yaw_deg"]))
        self._stream_setpoints = True
        return json.dumps({"ok": True, "yaw_deg": float(args["yaw_deg"])}, ensure_ascii=False)

    def rotate_yaw(self, args: dict[str, Any]) -> str:
        self._cmd_yaw += math.radians(float(args["delta_deg"]))
        self._stream_setpoints = True
        return json.dumps({"ok": True, "yaw_deg": math.degrees(self._cmd_yaw)}, ensure_ascii=False)

    def hover(self, args: dict[str, Any]) -> str:
        self._stream_setpoints = True
        self._wait(float(args["duration_sec"]))
        return json.dumps({"ok": True, "duration_sec": float(args["duration_sec"])}, ensure_ascii=False)

    def land(self, args: dict[str, Any] | None = None) -> str:
        """Pouso normal: exige alvo confirmado. Emergência: force=true ou safe_abort."""
        args = args or {}
        force = bool(args.get("force", False))
        if not self._memory.target_found and not force:
            return json.dumps(
                {
                    "ok": False,
                    "error": (
                        "Pouso normal bloqueado: target_found=false. "
                        "Continue a busca com search_for_target, ou use safe_abort "
                        "em emergência (land com force=true também é aceito)."
                    ),
                    "target_found": False,
                    "diagnostics": self._diagnostics(),
                },
                ensure_ascii=False,
            )
        self._stream_setpoints = False
        r = self._set_mode_confirmado(MODO_LAND)
        self._wait(1.0)
        return json.dumps(
            {
                "ok": r["aceito"],  # comando aceito; `confirmado_px4` (modo visto em /mavros/state) e a parte
                "aceito_pelo_servico": r["aceito"],
                "confirmado_px4": r["confirmado_px4"],
                "response": r["resposta"][-300:],
                "diagnostics": self._diagnostics(),
            },
            ensure_ascii=False,
        )

    def safe_abort(self, args: dict[str, Any]) -> str:
        """Aborto por condição de segurança: para setpoints, tenta RTL e cai para LAND.

        `ok` so e verdadeiro se RTL ou LAND foi CONFIRMADO em `/mavros/state` (desde #63): aceito pelo servico nao
        basta. Sem nenhum modo confirmado (recusado, excecao do servico ou aceito sem confirmacao) `ok=false` e
        `abort_recusado=true` (nome historico: cobre os tres casos; a missao encerra, mas nao como pouso de seguranca).
        Quem distingue recusado de aceito-sem-confirmacao e o manifest, pelos campos `ABORT_CAMPOS_ACEITO`
        deste resultado (`resultado.termino`: `abort_recusado` x `abort_nao_confirmado`).
        """
        reason = str(args.get("reason", "condição de segurança acionada"))
        self._memory.add_action(f"SAFE_ABORT: {reason}")
        self._stream_setpoints = False
        rtl = self._set_mode_confirmado(MODO_RTL)
        # RTL recusado, com excecao do servico ou aceito SEM o PX4 confirmar o modo => LAND de emergencia
        land = None if rtl["confirmado_px4"] else self._set_mode_confirmado(MODO_LAND)
        ok = bool(rtl["confirmado_px4"] or (land and land["confirmado_px4"]))  # ok = modo OBSERVADO no PX4
        if rtl["confirmado_px4"]:
            acao, usado = ABORT_ACAO_RTL, rtl
        elif land is not None and land["aceito"]:
            acao, usado = ABORT_ACAO_LAND, land
        else:
            acao, usado = ABORT_ACAO_NENHUMA, rtl
        self._wait(1.0)
        self._task_done = True
        self._task_result = {
            "summary": f"Missão abortada com segurança: {reason}" if ok else f"Aborto NÃO confirmado (RTL e LAND): {reason}",
            "success": False,
            "aborted": True,
            "abort_reason": reason,
            "abort_recusado": not ok,
            "terminal_tool": "safe_abort",
        }
        return json.dumps(
            {
                "ok": ok,
                "action": acao,
                "reason": reason,
                ABORT_CAMPO_ACEITO_SERVICO: bool(usado["aceito"]),
                "confirmado_px4": bool(usado["confirmado_px4"]),
                ABORT_CAMPO_RTL_ACEITO: rtl["aceito"],
                "rtl_confirmado_px4": rtl["confirmado_px4"],
                "rtl_erro_servico": rtl["erro_servico"],
                ABORT_CAMPO_LAND_ACEITO: None if land is None else land["aceito"],
                "land_confirmado_px4": None if land is None else land["confirmado_px4"],
                "land_erro_servico": None if land is None else land["erro_servico"],
                "response": usado["resposta"][-300:],
                "diagnostics": self._diagnostics(),
                **self._task_result,
            },
            ensure_ascii=False,
        )

    def complete_task(self, args: dict[str, Any]) -> str:
        """Encerra a missao. Argumentos invalidos => ok=false e a missao NAO termina (o agente pode corrigir)."""
        summary = args.get("summary")
        success = args.get("success")
        if not isinstance(summary, str) or not isinstance(success, bool):
            return json.dumps(
                {
                    "ok": False,
                    "error": "complete_task exige summary (string) e success (boolean)",
                    "terminal_tool": "complete_task",
                },
                ensure_ascii=False,
            )
        self._task_result = {"summary": summary, "success": success, "terminal_tool": "complete_task"}
        self._task_done = True
        return json.dumps({"ok": True, **self._task_result}, ensure_ascii=False)
