"""
Spawn de multirotor via Pegasus + PX4. Toda a dependência de Pegasus fica aqui.

Dois modos (config/sim.yaml → px4.autolaunch):
  * autolaunch=True  — o app lança o PX4 SITL localmente (Linux; exige PX4_PATH).
  * autolaunch=False — o PX4 roda fora do processo (ex.: WSL2 enquanto o Isaac
    está no Windows) e conecta no Pegasus via MAVLink TCP; o Pegasus só escuta
    (connection_type=tcpin, connection_ip=0.0.0.0).
"""
from __future__ import annotations

import os
from dataclasses import dataclass, field

import pegasus.simulator.logic.backends.px4_mavlink_backend as _px4_mavlink_backend

from .px4_launch_tool import PX4LaunchTool as _FixedPX4LaunchTool

# PX4 recente exige build/px4_sitl_default/etc (não ROMFS cru). Só é usado
# quando px4_autolaunch=True.
_px4_mavlink_backend.PX4LaunchTool = _FixedPX4LaunchTool

from pegasus.simulator.logic.backends.px4_mavlink_backend import (
    PX4MavlinkBackend,
    PX4MavlinkBackendConfig,
)
from pegasus.simulator.logic.interface.pegasus_interface import PegasusInterface
from pegasus.simulator.logic.vehicles.multirotor import Multirotor, MultirotorConfig
from pegasus.simulator.params import ROBOTS

# Nomes de modelo do sim.yaml → chaves de pegasus.simulator.params.ROBOTS
_MODEL_TO_ROBOT = {k.lower(): k for k in ROBOTS}


def resolve_robot_key(model: str | None) -> str:
    """'iris' → 'Iris', 'pegasus' → 'Pegasus'; default Iris."""
    if not model:
        return "Iris"
    return _MODEL_TO_ROBOT.get(str(model).strip().lower(), str(model))


@dataclass
class PegasusQuadrotorSpec:
    """Parâmetros do Iris (ou outro USD em ROBOTS) com backend PX4 MAVLink."""

    stage_prefix: str = "/World/quadrotor"
    usd_file_key: str = "Iris"
    vehicle_id: int = 0
    init_pos: tuple[float, float, float] = (0.0, 0.0, 0.0)
    init_orientation_xyzw: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 1.0)
    connection_type: str = "tcpin"
    connection_ip: str = "localhost"
    connection_baseport: int = 4560
    enable_lockstep: bool = True
    num_rotors: int = 4
    px4_autolaunch: bool = True
    airframe: str | None = None
    """Se None, usa env PX4_AIRFRAME ou PegasusInterface().px4_default_airframe ou gazebo-classic_iris."""

    mavlink_extra: dict = field(default_factory=dict)
    """Campos extra passados ao PX4MavlinkBackendConfig (opcional, ex.: update_rate)."""

    @classmethod
    def from_config(cls, config: dict, drone_pos: tuple[float, float, float]) -> "PegasusQuadrotorSpec":
        """Monta o spec a partir das seções `px4` e `drones[0]` do sim.yaml."""
        px4_cfg = (config or {}).get("px4", {}) or {}
        drones_cfg = (config or {}).get("drones", []) or []
        model = drones_cfg[0].get("model") if drones_cfg else None

        extra = dict(px4_cfg.get("mavlink_extra", {}) or {})
        if "update_rate" in px4_cfg:
            extra["update_rate"] = float(px4_cfg["update_rate"])

        return cls(
            usd_file_key=resolve_robot_key(model),
            init_pos=drone_pos,
            connection_type=str(px4_cfg.get("connection_type", "tcpin")),
            connection_ip=str(px4_cfg.get("connection_ip", "localhost")),
            connection_baseport=int(px4_cfg.get("connection_baseport", 4560)),
            enable_lockstep=bool(px4_cfg.get("lockstep", True)),
            px4_autolaunch=bool(px4_cfg.get("autolaunch", True)),
            airframe=px4_cfg.get("airframe") or None,
            mavlink_extra=extra,
        )


def resolve_airframe(explicit: str | None) -> str:
    if explicit:
        return explicit
    pg = PegasusInterface()
    return os.environ.get("PX4_AIRFRAME") or pg.px4_default_airframe or "gazebo-classic_iris"


def spawn_pegasus_quadrotor(px4_path: str | None, spec: PegasusQuadrotorSpec | None = None) -> None:
    if spec is None:
        spec = PegasusQuadrotorSpec()

    pg = PegasusInterface()
    # Isaac Sim 6.0: aplica settings de simulação (physics dt 1/250 p/ PX4) via SimulationManager.
    pg.initialize_world()

    cfg_dict = {
        "vehicle_id": spec.vehicle_id,
        "connection_type": spec.connection_type,
        "connection_ip": spec.connection_ip,
        "connection_baseport": spec.connection_baseport,
        "enable_lockstep": spec.enable_lockstep,
        "num_rotors": spec.num_rotors,
        "px4_autolaunch": spec.px4_autolaunch,
        **spec.mavlink_extra,
    }

    if spec.px4_autolaunch:
        if not px4_path:
            raise ValueError("px4.autolaunch=true exige PX4_PATH (raiz do PX4-Autopilot com build SITL).")
        # set_px4_path persiste no configs.yaml do Pegasus — só faz sentido no autolaunch.
        pg.set_px4_path(px4_path)
        airframe = resolve_airframe(spec.airframe)
        cfg_dict["px4_dir"] = px4_path
        cfg_dict["px4_vehicle_model"] = airframe
        print(f"[px4] autolaunch local: {px4_path} (PX4_SIM_MODEL={airframe})")
    else:
        print(
            "[px4] autolaunch desativado: aguardando PX4 externo em "
            f"{spec.connection_type} {spec.connection_ip}:{spec.connection_baseport} "
            "(ex.: ./scripts/v2_start_px4.sh no WSL)"
        )

    mavlink_config = PX4MavlinkBackendConfig(cfg_dict)

    config_multirotor = MultirotorConfig()
    # DRONE_NO_BACKEND=1: diagnostico de desempenho (drone sem PX4/MAVLink; nao voa).
    import os as _os
    config_multirotor.backends = [] if _os.getenv("DRONE_NO_BACKEND") == "1" else [PX4MavlinkBackend(mavlink_config)]

    usd_file = ROBOTS[spec.usd_file_key]
    pos = spec.init_pos
    rot = spec.init_orientation_xyzw

    Multirotor(
        spec.stage_prefix,
        usd_file,
        spec.vehicle_id,
        [float(pos[0]), float(pos[1]), float(pos[2])],
        [float(rot[0]), float(rot[1]), float(rot[2]), float(rot[3])],
        config=config_multirotor,
    )
