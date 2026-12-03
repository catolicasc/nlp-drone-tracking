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
from pegasus.simulator.logic.sensors import Barometer, GPS, IMU, Magnetometer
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

    physics_hz: float = 250.0
    """Frequencia do PhysX (world.physics_hz); e tambem a do IMU enviado ao PX4."""

    sensor_rates_hz: dict = field(default_factory=dict)
    """Taxas dos sensores do Pegasus (px4.sensor_rates: mag, baro, gps). Vazio = padrao do Pegasus (250 Hz cada)."""

    physics_tuning: dict = field(default_factory=dict)
    """drones[0].physics: collision (original|simple), solver_position_iterations, solver_velocity_iterations,
    self_collisions (ver tune_drone_physics)."""

    @classmethod
    def from_config(cls, config: dict, drone_pos: tuple[float, float, float]) -> "PegasusQuadrotorSpec":
        """Monta o spec a partir das seções `px4` e `drones[0]` do sim.yaml."""
        px4_cfg = (config or {}).get("px4", {}) or {}
        drones_cfg = (config or {}).get("drones", []) or []
        model = drones_cfg[0].get("model") if drones_cfg else None

        physics_hz = float(((config or {}).get("world", {}) or {}).get("physics_hz", 0) or 250.0)
        extra = dict(px4_cfg.get("mavlink_extra", {}) or {})
        # update_rate do backend PX4 segue a fisica (world.physics_hz), salvo valor explicito em px4.update_rate
        extra["update_rate"] = float(px4_cfg["update_rate"]) if "update_rate" in px4_cfg else physics_hz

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
            physics_hz=physics_hz,
            sensor_rates_hz=dict(px4_cfg.get("sensor_rates", {}) or {}),
            physics_tuning=dict((drones_cfg[0].get("physics", {}) or {}) if drones_cfg else {}),
        )


def resolve_airframe(explicit: str | None) -> str:
    if explicit:
        return explicit
    pg = PegasusInterface()
    return os.environ.get("PX4_AIRFRAME") or pg.px4_default_airframe or "gazebo-classic_iris"


def _build_sensors(spec: PegasusQuadrotorSpec) -> list:
    """Sensores do Pegasus com taxas proprias (o padrao e 250 Hz para todos).

    O IMU segue a fisica (HIL_SENSOR a cada passo); mag/baro/GPS so recalculam e enviam dado novo na sua
    taxa (o backend marca `fields_updated` por sensor), o que poupa ~3 atualizacoes por passo de fisica.
    """
    rates = {k.lower(): float(v) for k, v in (spec.sensor_rates_hz or {}).items()}
    cfg = lambda name: ({"update_rate": rates[name]} if rates.get(name, 0) > 0 else {})  # noqa: E731
    return [
        Barometer(cfg("baro")),
        # 1 % acima da fisica: o dt do callback e float32 (1/250 -> 0,00400000019); com taxa == fisica o IMU
        # pularia passos quando o dt fosse um epsilon abaixo do periodo (ex.: 100 Hz).
        IMU({"update_rate": float(spec.physics_hz) * 1.01}),
        Magnetometer(cfg("mag")),
        GPS(cfg("gps")),
    ]


def tune_drone_physics(stage_prefix: str, tuning: dict | None) -> None:
    """Ajusta a fisica do drone no USD (custo do passo de fisica; issue #44).

    * ``collision: simple`` — corpo com ``convexHull`` (o Iris vem com ``convexDecomposition`` de 39 mil
      faces) e helices sem colisao. Pousar/decolar so precisa do corpo; no chao era ~metade do custo.
    * ``solver_position_iterations`` / ``solver_velocity_iterations`` — o padrao do schema para articulacao
      e 32/1 (4 bastam para um corpo com 4 juntas de helice).
    * ``self_collisions: false`` — sem colisao entre corpo e helices.
    Chaves ausentes = nao mexe (comportamento original do Iris).
    """
    tuning = tuning or {}
    if not tuning:
        return
    import omni.usd
    from pxr import PhysxSchema, UsdPhysics

    stage = omni.usd.get_context().get_stage()
    root = stage.GetPrimAtPath(stage_prefix)
    if not root or not root.IsValid():
        return
    done = []
    collision = str(tuning.get("collision", "original")).lower()
    for prim in [root] + list(_descendants(root)):
        path = str(prim.GetPath())
        if collision == "simple" and prim.HasAPI(UsdPhysics.CollisionAPI):
            if "/rotor" in path:
                UsdPhysics.CollisionAPI(prim).GetCollisionEnabledAttr().Set(False)
                done.append(f"{path}:sem colisao")
            else:
                UsdPhysics.MeshCollisionAPI.Apply(prim).CreateApproximationAttr().Set("convexHull")
                done.append(f"{path}:convexHull")
        if prim.HasAPI(UsdPhysics.ArticulationRootAPI):
            api = PhysxSchema.PhysxArticulationAPI.Apply(prim)
            if "solver_position_iterations" in tuning:
                api.CreateSolverPositionIterationCountAttr().Set(int(tuning["solver_position_iterations"]))
            if "solver_velocity_iterations" in tuning:
                api.CreateSolverVelocityIterationCountAttr().Set(int(tuning["solver_velocity_iterations"]))
            if "self_collisions" in tuning:
                api.CreateEnabledSelfCollisionsAttr().Set(bool(tuning["self_collisions"]))
            done.append(f"{path}:articulacao")
    print(f"[drone-fisica] {tuning} -> {done}")


def _descendants(prim):
    for child in prim.GetChildren():
        yield child
        yield from _descendants(child)


def spawn_pegasus_quadrotor(px4_path: str | None, spec: PegasusQuadrotorSpec | None = None) -> None:
    if spec is None:
        spec = PegasusQuadrotorSpec()

    pg = PegasusInterface()
    # Isaac Sim 6.0: aplica settings de simulação (physics dt, default 1/250 p/ PX4) via SimulationManager.
    pg.set_world_settings(physics_dt=1.0 / float(spec.physics_hz))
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
    config_multirotor.sensors = _build_sensors(spec)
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
    tune_drone_physics(spec.stage_prefix, spec.physics_tuning)
