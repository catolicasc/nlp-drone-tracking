#!/usr/bin/env python
"""
Oracle Vision — standalone Isaac Sim app (padrão Pegasus, Isaac Sim 6.0).

Bootstrap via SimulationApp; lógica de simulação na classe OracleVisionApp.

Isaac Sim 6.0: a classe World foi removida → SimulationManager/RenderingManager
com callbacks de simulação/render; o loop usa simulation_app.update().
"""

from __future__ import annotations

import math
import os
import random
import sys
import threading
import time
from pathlib import Path

_STANDALONE_DIR = Path(__file__).resolve().parent
if str(_STANDALONE_DIR) not in sys.path:
    sys.path.insert(0, str(_STANDALONE_DIR))

_pegasus_path = os.getenv("PEGASUS_PATH")
if _pegasus_path:
    _pegasus_paths = [
        Path(_pegasus_path),
        Path(_pegasus_path) / "extensions" / "pegasus.simulator",
    ]
    for _path in _pegasus_paths:
        if _path.exists() and str(_path) not in sys.path:
            sys.path.insert(0, str(_path))

import carb
from isaacsim import SimulationApp
from config_loader import load_config as _load_config

# O config precisa ser lido antes do SimulationApp para decidir se a extensão
# do IRA (pessoas animadas) entra no bootstrap via --enable.
try:
    _bootstrap_config, _bootstrap_root = _load_config()
    _PEOPLE_ANIMATED = bool((_bootstrap_config.get("people", {}) or {}).get("animated", False))
except Exception:
    _bootstrap_config = {}
    _bootstrap_root = Path.cwd()
    _PEOPLE_ANIMATED = False

# Proveniencia do ground truth (stdlib pura): o mesmo modulo e usado pelo v2_run_recorder,
# entao escritor e leitor resolvem cenario, seed efetiva e diretorio igual (issue #32).
_V2_PKG_DIR = Path(_bootstrap_root) / "ros2_ws" / "src" / "v2_vlm_drone"
if str(_V2_PKG_DIR) not in sys.path:
    sys.path.insert(0, str(_V2_PKG_DIR))
from v2_vlm_drone import cena_dinamica as cd  # noqa: E402  (contrato do GT dinamico: classes e topico, #104)
from v2_vlm_drone import ground_truth as _gt  # noqa: E402
from boot_markers import fatal as _fatal_boot, pronto as _boot_pronto  # noqa: E402  (contrato com o driver)

# Sessao corrente do ground truth (issue #47, achado 1 do Codex na #41): o identificador e publicado em
# `sessao_atual.json` (completo=false) AQUI, no primeiro instante do processo, ANTES do bootstrap do IRA
# e do `_setup_world`. O recorder so aceita GT completo DESSA sessao; marcador pendente ou falha de
# escrita = GT indisponivel (run invalida). `completo=true` so depois do snapshot final do GT.
_GT_SESSION = _gt.nova_sessao()
_GT_SESSION_T0 = time.time()


def _publicar_sessao(completo: bool) -> None:
    """Publica o marcador da sessao; a falha e FATAL (issue #54, item 1): nao ha GT "antigo aceitavel"."""
    world = (_bootstrap_config.get("world", {}) or {})
    path = _gt.caminho_sessao_ativa(world.get("ground_truth_dir"), _bootstrap_root)
    _gt.publicar_sessao_obrigatoria(path, _GT_SESSION, completo=completo, iniciado_em=_GT_SESSION_T0)
    print(f"[ground_truth] sessao {_GT_SESSION[:8]} publicada ({'completa' if completo else 'em andamento'}) -> {path}",
          flush=True)


try:
    _publicar_sessao(False)
except _gt.SessaoGtErro as _exc:
    _fatal_boot(f"[ground_truth] {_exc}")

# Erro de configuracao ANTES de subir o Isaac (issue #49): no cenario B `people.seed` e obrigatoria (sem ela o
# IRA sorteia a seed pelo relogio e a cena nao e reproduzivel numa campanha). A sessao fica `completo=false`.
_cfg_err = _gt.erro_de_configuracao(_bootstrap_config.get("people"), _bootstrap_config.get("world"))
if _cfg_err:
    _fatal_boot(f"[config] {_cfg_err}")

# Perfil do cenario (issue #93): toda zona de vitimas tem de caber no anel `scenario.victim_ring_m` (c02: 18-35 m da
# decolagem), senao o perfil promete uma distancia que o spawn nao cumpre; erro de configuracao, nao aviso.
import scenario_people as _sp_boot  # noqa: E402  (modulo puro; o `sp` do app so entra depois do SimulationApp)

_drone0 = ((_bootstrap_config.get("drones") or [{}])[0].get("position")) or (0.0, 0.0, 0.0)
_fora_do_anel = _sp_boot.zones_outside_ring(
    ((_bootstrap_config.get("people") or {}).get("victims") or {}).get("zones"),
    (_bootstrap_config.get("scenario") or {}).get("victim_ring_m"), (float(_drone0[0]), float(_drone0[1])))
if _fora_do_anel:
    _fatal_boot("[config] " + "; ".join(_fora_do_anel))

# Só é True se o setup do IRA de fato concluiu (ver _setup_ira_people); o
# _setup_people usa isso para decidir entre pessoas IRA e spawn estático.
_IRA_PEOPLE_LOADED = False

_extra_args = ["--enable", "isaacsim.ros2.bridge"]
if _PEOPLE_ANIMATED:
    # omni.behavior.scripting.core: dependência do runtime de behaviors do
    # metropolis pipeline (experience oficial actor_sdg habilita explicitamente).
    _extra_args += [
        "--enable", "isaacsim.replicator.agent.core",
        "--enable", "omni.behavior.scripting.core",
    ]

_HEADLESS = os.getenv("HEADLESS", "0").strip().lower() in {"1", "true", "yes"}
simulation_app = SimulationApp(
    {
        "headless": _HEADLESS,
        "extra_args": _extra_args,
    }
)

import omni.timeline
import omni.usd
from isaacsim.core.rendering_manager import RenderingManager, RenderingEvent
from isaacsim.core.simulation_manager import SimulationManager, SimulationEvent
import isaacsim.core.experimental.utils.stage as _stage_utils
from isaacsim.storage.native import get_assets_root_path
from pxr import Gf, Usd, UsdGeom, UsdLux, UsdPhysics

from config_loader import load_config, resolve_usd_path
from clock import setup_clock
from sim_timing import plan_frame_timing, resolve_physics_hz
from sensors import setup_sensors
from sensors_obstacle import setup_lidar, setup_range_down
from anotador_instancias import rotular_cena, setup_instancias
from pedestres_poses import setup_poses
from spawn import PegasusQuadrotorSpec, PersonSpawnSpec, spawn_pegasus_quadrotor, spawn_people
import scenario_people as sp


def _get_stage():
    """Stage USD atual (substitui omni.isaac.core.utils.stage.get_current_stage)."""
    return omni.usd.get_context().get_stage()


def _is_prim_path_valid(prim_path: str) -> bool:
    """True se o prim existe no stage (substitui omni.isaac.core.utils.prims.is_prim_path_valid)."""
    if not prim_path:
        return False
    prim = _get_stage().GetPrimAtPath(prim_path)
    return prim is not None and prim.IsValid()


def _add_reference_to_stage(usd_path: str, prim_path: str) -> None:
    """Referencia um USD no stage (substitui omni.isaac.core.utils.stage.add_reference_to_stage)."""
    _stage_utils.add_reference_to_stage(usd_path=usd_path, path=prim_path)


_TERRAINS_DIR = Path(__file__).resolve().parent / "assets" / "terrains"


def _terrain_paths(config: dict) -> tuple[Path, Path] | None:
    """(terreno.usd, ira_env.usda) para `world.terrain` do sim.yaml, ou None.

    Os terrenos vivem em assets/terrains/<nome>/ (gerados no Blender, ver
    docs/terrenos.md). O ira_env.usda e o stage raiz usado pelo pipeline IRA.
    """
    name = str((config.get("world", {}) or {}).get("terrain", "") or "").strip()
    if not name:
        return None
    d = _TERRAINS_DIR / name
    usd, env = d / f"{name}.usd", d / "ira_env.usda"
    if not usd.exists():
        print(f"[terreno] '{name}' nao encontrado em {d}; usando chao plano.")
        return None
    if not env.exists():
        print(f"[terreno] {env.name} ausente; rode assets/terrains/make_ira_env.py.")
    return usd, env


def _terrain_heightmap(config: dict) -> dict | None:
    """heightmap.json do terreno (gerado por scripts/blender/gen_cenario.py), ou None."""
    paths = _terrain_paths(config)
    if paths is None:
        return None
    return sp.load_heightmap(paths[0].parent / "heightmap.json")


def _read_prim(prim_path: str) -> sp.PrimReading:
    """Leitura do stage de um prim de pessoa depois do spawn (regra em `sp.read_prim`): geometria = malha ATIVA
    composta (nao basta SkelRoot), posicao no MUNDO."""
    return sp.read_prim(_get_stage(), prim_path)


def _read_world_position(prim_path: str):
    r = _read_prim(prim_path)
    return r.mundo if r.existe else None


# Plano dos pedestres IRA (preenchido em _setup_ira_people; vai para o ground truth e o diag).
_IRA_PLAN: sp.PedestrianPlan | None = None
# Registros `pedestrians_spawn` (pedido x efetivo, por instancia) lidos logo depois do setup do IRA.
_IRA_PED_RECORDS: list[dict] = []
# Pedestres IRA PEDIDOS x COMPOSTOS no stage depois do setup (issue #47, achado 4).
_IRA_CENSUS: sp.PedestrianCensus | None = None


def _add_default_ground_plane(size: float = 250.0) -> None:
    """Ground plane com colisão via USD puro (padrão do exemplo 0_template do Pegasus 6.0).

    Cubo fino com topo em z=0 (superfície do chão).
    """
    stage = _get_stage()
    ground = UsdGeom.Cube.Define(stage, "/World/DefaultGroundPlane")
    ground.GetSizeAttr().Set(size)
    xform = UsdGeom.Xformable(ground.GetPrim())
    thickness = size * 0.02
    xform.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, -0.5 * thickness))
    xform.AddScaleOp().Set(Gf.Vec3d(1.0, 1.0, 0.02))
    UsdPhysics.CollisionAPI.Apply(ground.GetPrim())


class PersonFoundListener:
    """Subscriber ROS 2 em thread separada (não bloqueia o loop de simulação)."""

    def __init__(self, topic_name: str = "/person_found"):
        self._topic_name = topic_name
        self._lock = threading.Lock()
        self._person_found = False
        self._started = False

    def start(self) -> None:
        if self._started:
            return
        self._started = True
        threading.Thread(target=self._spin, daemon=True).start()

    def get(self) -> bool:
        with self._lock:
            return bool(self._person_found)

    def _set(self, val: bool) -> None:
        with self._lock:
            self._person_found = bool(val)

    def _spin(self) -> None:
        try:
            import rclpy
            from rclpy.node import Node
            from std_msgs.msg import Bool

            if not rclpy.ok():  # contexto global ja iniciado por outro componente do app = reutilizar
                rclpy.init(args=None)

            class _Node(Node):
                def __init__(self, outer: PersonFoundListener):
                    super().__init__("isaac_person_found_listener")

                    def cb(msg: Bool) -> None:
                        outer._set(bool(msg.data))

                    self.create_subscription(Bool, outer._topic_name, cb, 10)

            rclpy.spin(_Node(self))
        except Exception as exc:  # noqa: BLE001
            print(f"Falha ao iniciar subscriber ROS2 ({self._topic_name}): {exc}")


class OracleVisionApp:
    """App standalone: stage + cena + drone Pegasus/PX4 + sensores + callbacks."""

    def __init__(self) -> None:
        self.config, self.project_root = load_config()
        self.timeline = omni.timeline.get_timeline_interface()
        self.stop_sim = False

        self._light = None
        self._range_down = None
        self._instancias = None   # AnotadorInstancias (#93) ou None
        self._poses = None        # PublicadorPoses (#93) ou None
        self._viewport_frames_left = 150  # re-enquadra o viewport apos o IRA/stage assentar
        self._person_found_listener: PersonFoundListener | None = None
        self._last_blink_t = time.monotonic()
        self._blink_on = False

        self._print_banner()

        self._setup_world()
        self._setup_people()
        self._setup_drone_and_sensors()
        self._register_callbacks()

        print("Cena pronta.")

    def _print_banner(self) -> None:
        print("=" * 60)
        print("Oracle Vision — Isaac Sim")
        print(f"Root do projeto: {self.project_root}")
        print(f"Config carregada: {self.config}")
        print("=" * 60)
        print(f"ISAAC_SIM_PATH={os.getenv('ISAAC_SIM_PATH')}")
        print(f"PEGASUS_PATH={os.getenv('PEGASUS_PATH')}")
        print(f"PX4_PATH={os.getenv('PX4_PATH')}")
        print(
            f"ROS_DISTRO={os.getenv('ROS_DISTRO')} RMW_IMPLEMENTATION={os.getenv('RMW_IMPLEMENTATION')} "
            f"ROS_DOMAIN_ID={os.getenv('ROS_DOMAIN_ID')} ROS_STATIC_PEERS={os.getenv('ROS_STATIC_PEERS')}"
        )

    def _setup_world(self) -> None:
        # No modo animado o IRA abre o assets/ira_ground.usda como stage raiz
        # (chão 40 m + luz): não recriar/sobrescrever o que já existe.
        if not _is_prim_path_valid("/World/DefaultGroundPlane"):
            _add_default_ground_plane()
        self._load_terrain()
        self._load_usd_scene()
        self._load_isaac_environment()
        if not _is_prim_path_valid("/World/Light/DomeLight"):
            self._setup_lighting()

    def _setup_lighting(self) -> None:
        # Sem nenhuma luz na stage o RTX renderiza tudo preto (câmera e viewport);
        # dome light branca no lugar da HDR do S3 para não depender de streaming.
        stage = _get_stage()
        light = UsdLux.DomeLight.Define(stage, "/World/Light/DomeLight")
        light.CreateIntensityAttr(5e3)
        light.CreateColorAttr(Gf.Vec3f(1.0, 1.0, 1.0))

    def _load_terrain(self) -> None:
        """Terreno (world.terrain) quando o IRA nao o carregou como stage raiz.

        Referencia assets/terrains/<nome>/<nome>.usd em /World/Terrain com
        colisao de malha estatica. O DefaultGroundPlane continua em z=0 abaixo
        do terreno (base do terreno em z=0.05) cobrindo a area alem dos 80 m.
        """
        paths = _terrain_paths(self.config)
        if paths is None or _is_prim_path_valid("/World/Terrain"):
            return
        usd, _ = paths
        _add_reference_to_stage(usd_path=str(usd), prim_path="/World/Terrain")
        stage = _get_stage()
        n = 0
        for prim in Usd.PrimRange(stage.GetPrimAtPath("/World/Terrain")):
            if prim.IsA(UsdGeom.Mesh):
                UsdPhysics.CollisionAPI.Apply(prim)
                UsdPhysics.MeshCollisionAPI.Apply(prim).CreateApproximationAttr().Set("none")
                n += 1
        print(f"[terreno] {usd.name} carregado em /World/Terrain ({n} malha(s) com colisao)")

    def _load_usd_scene(self) -> None:
        usd_cfg = self.config.get("world", {}).get("usd")
        if not usd_cfg:
            return

        usd_full_path = resolve_usd_path(self.project_root, usd_cfg)
        print(f"Tentando carregar USD: {usd_full_path}")

        if not os.path.exists(usd_full_path):
            print("USD não encontrado, seguindo só com o ground plane.")
            return

        prim_path = "/World/Environment"
        if not _is_prim_path_valid(prim_path):
            _add_reference_to_stage(usd_path=usd_full_path, prim_path=prim_path)
            print(f"USD carregado em {prim_path}")

    def _load_isaac_environment(self) -> None:
        world_asset_rel = self.config.get("world", {}).get("isaac_asset_rel_path")
        if not world_asset_rel:
            return

        assets_root = get_assets_root_path()
        if not assets_root:
            print("Não consegui localizar os assets do Isaac Sim.")
            return

        usd_path = f"{assets_root}/Isaac/{str(world_asset_rel).lstrip('/')}"
        prim_path = "/World/Environment"
        if not _is_prim_path_valid(prim_path):
            _add_reference_to_stage(usd_path=usd_path, prim_path=prim_path)
            print(f"Ambiente Isaac carregado em {prim_path}: {usd_path}")

    def _spawn_bounds_from_default_prim(self) -> tuple[tuple[float, float], float] | None:
        stage = _get_stage()
        default_prim = stage.GetDefaultPrim()
        if not default_prim or not default_prim.IsValid():
            return None

        try:
            bbox_cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_])
            bbox = bbox_cache.ComputeWorldBound(default_prim)
            r = bbox.GetRange()
            minp, maxp = r.GetMin(), r.GetMax()
            if not (minp and maxp):
                return None

            minx, miny = float(minp[0]), float(minp[1])
            maxx, maxy = float(maxp[0]), float(maxp[1])
            if not all(math.isfinite(v) for v in (minx, miny, maxx, maxy)):
                return None

            cx = 0.5 * (minx + maxx)
            cy = 0.5 * (miny + maxy)
            half = 0.5 * min(maxx - minx, maxy - miny)
            if half <= 0.1:
                return None
            return (cx, cy), float(half * 0.9)
        except Exception:
            return None

    def _heightmap(self) -> dict | None:
        if self._hm_cache is None:
            self._hm_cache = (_terrain_heightmap(self.config),)
        return self._hm_cache[0]

    def _setup_people(self) -> None:
        self._victims: list[sp.VictimSpec] = []          # PLANO de vitimas (todas as planejadas)
        self._victim_records: list[dict] = []            # so as COMPOSTAS (caminho real + posicao no mundo)
        self._static_people_positions: list[dict] = []   # idem para as pessoas estaticas do plano
        self._spawn_failures: list[str] = []             # prims pedidos que nao compuseram geometria
        self._hm_cache: tuple[dict | None] | None = None
        self._victims_requested = 0
        self._static_people_requested = 0
        self._gt_session = _GT_SESSION
        # Marcador `completo=false` no INICIO do boot: invalida qualquer snapshot de um boot
        # anterior com a mesma configuracao e deixa claro se este boot parou no meio.
        self._write_ground_truth(completo=False)
        ok = False
        try:
            self._setup_people_impl()
            ok = True
        finally:
            gravado = self._write_ground_truth(completo=ok)
            if ok and gravado:  # so agora a sessao fica `completo`: o recorder passa a aceitar este boot
                _publicar_sessao(True)  # falha = SessaoGtErro: o boot aborta (a sessao fica pendente)

    def _setup_people_impl(self) -> None:
        self._setup_victims()
        if _IRA_PEOPLE_LOADED:
            print("Pessoas animadas (IRA) já carregadas no setup do stage; spawn estático ignorado.")
            return

        people_cfg = self.config.get("people", {}) or {}
        n_people = int(people_cfg.get("count", 20))
        if n_people <= 0:
            return

        min_distance_m = float(people_cfg.get("min_distance_m", 10.0))
        people_z = float(people_cfg.get("z", 0.0))
        world_cfg = self.config.get("world", {}) or {}
        area_half = float(world_cfg.get("spawn_area_half_extent_m", 60.0))
        area_center = world_cfg.get("spawn_area_center_xy", [0.0, 0.0])
        try:
            area_center_xy = (float(area_center[0]), float(area_center[1]))
        except Exception:
            area_center_xy = (0.0, 0.0)

        if bool(world_cfg.get("spawn_area_from_default_prim", False)):
            auto_bounds = self._spawn_bounds_from_default_prim()
            if auto_bounds is not None:
                area_center_xy, area_half = auto_bounds
                print(
                    "[people] auto bounds from defaultPrim: "
                    f"center=({area_center_xy[0]:.2f},{area_center_xy[1]:.2f}) half={area_half:.2f}"
                )

        self._spawn_random_people(
            n_people=n_people,
            min_distance_m=min_distance_m,
            area_half_extent_m=area_half,
            area_center_xy=area_center_xy,
            z=people_z,
        )

    def _setup_victims(self) -> None:
        """Vitimas estaticas (people.victims) deitadas nas zonas da catastrofe.

        Independe do modo IRA: os pedestres andam na NavMesh (clareira, estrada,
        borda da mata); as vitimas ficam paradas na encosta, no leque de lama,
        na estrada... com z do heightmap.json e assets distintos dos pedestres.
        O plano (posicoes, assets, pose) e do modulo puro scenario_people.
        """
        people_cfg = self.config.get("people", {}) or {}
        hm = self._heightmap()
        if hm is None and (people_cfg.get("victims") or {}).get("count"):
            print("[victims] sem heightmap.json no terreno; z fixo em people.z")
        # Afasta as vitimas dos pedestres pelas posicoes EFETIVAS (pos-NavMesh, lidas do stage), nao pelas pedidas.
        avoid = sp.effective_pedestrian_points(_IRA_PED_RECORDS)
        self._victims_requested = int((people_cfg.get("victims") or {}).get("count", 0) or 0)
        avisos: list[str] = []
        victims = sp.plan_victims(people_cfg, hm, avoid=avoid, avisos=avisos)
        for a in avisos:
            print(f"[victims] AVISO: {a}")
        if not victims:
            return
        assets_root = get_assets_root_path()
        if not assets_root:
            print("[victims] assets do Isaac Sim indisponíveis; vítimas ignoradas.")
            return
        specs = [PersonSpawnSpec(prim_path=v.prim, asset_rel_path=v.asset_rel_path, position=v.position,
                                 rotate_xyz_deg=v.rotate_xyz_deg) for v in victims]
        n = spawn_people(assets_root, specs)
        # So conta vitima cuja referencia COMPOS geometria (UsdSkel.Root/Mesh): `IsValid()` do Xform nao basta
        # (camada sem defaultPrim deixa o Xform valido e vazio). Grava o caminho real e a posicao no mundo
        # lida do stage; os indices originais (`victim_i`) sobrevivem a um spawn parcial.
        self._victims = list(victims)
        self._victim_records, falhas = sp.composed_people(
            [(v.prim, v.position) for v in victims], {v.prim: _read_prim(v.prim) for v in victims}
        )
        self._spawn_failures.extend(f"vitima {f}" for f in falhas)
        if len(self._victim_records) != self._victims_requested or n != len(victims):
            print(f"[victims] AVISO: {len(self._victim_records)} vitimas compostas de {self._victims_requested} "
                  f"pedidas (spawn_people={n}): {'; '.join(falhas) or 'plano com menos pontos que o pedido'}")
        zs = ", ".join(f"{v.zone}({v.x:.0f},{v.y:.0f},{v.z:.1f}) {v.asset_name.removesuffix('.usd')}" for v in victims)
        print(f"[victims] {n}/{len(victims)} vítimas estáticas ({victims[0].pose}): {zs}")

    def _write_ground_truth(self, completo: bool = True) -> bool:
        """runs/ground_truth/ground_truth_<cenario>_<seed>.json: posicoes reais das pessoas.

        Lido pelo v2_run_recorder (criterio c01: confirmacao a <= 15 m de uma pessoa real).
        Proveniencia (cenario, seed efetiva, sessao, completude, diretorio, escrita atomica)
        vem de v2_vlm_drone.ground_truth, o MESMO modulo que o recorder usa para validar
        (issue #32). O scenario_people acrescenta, por vitima, classe/asset/pose/yaw/zona e os
        pontos de spawn dos pedestres IRA (`pedestrians_spawn`; eles andam, ver #36).
        Falha de escrita NAO e silenciosa para a campanha: o arquivo ausente/incompleto faz o
        recorder marcar a run como invalida. Retorna True se o arquivo foi gravado.
        """
        people_cfg = self.config.get("people", {}) or {}
        world_cfg = self.config.get("world", {}) or {}
        seed, _ = _gt.seed_efetiva(people_cfg)
        try:
            # posicao EFETIVA do drone (spawn_on_terrain), calculada no mesmo lugar do spawn (issue #48)
            drone = sp.drone_spawn((self.config.get("drones") or [{}])[0], self._heightmap())
            path = _gt.caminho_gt_ativo(world_cfg.get("ground_truth_dir"), self.project_root, world_cfg.get("terrain"), seed)
            payload = _gt.montar_payload(
                people_cfg=people_cfg,
                world_cfg=world_cfg,
                cena_hash=_gt.cena_hash(people_cfg, self._heightmap(), _gt.perfil_cena(self.config)),
                drone_spawn=list(drone.position),
                drone_configurado=list(drone.configured),
                session_id=self._gt_session,
                vitimas=self._victim_records,
                pessoas_estaticas=self._static_people_positions,
                falhas_spawn=self._spawn_failures,
                vitimas_pedidas=self._victims_requested,
                pessoas_pedidas=self._static_people_requested,
                ira_carregado=bool(_IRA_PEOPLE_LOADED),
                pedestres_pedidos=_IRA_CENSUS.pedidos if _IRA_CENSUS else None,
                pedestres_efetivos=_IRA_CENSUS.efetivos if _IRA_CENSUS else None,
                completo=completo,
            )
            sp.enrich_ground_truth(payload, self._victims, _IRA_PED_RECORDS, self.config.get("scenario"))
            _gt.escrever_atomico(path, payload)
            estado = "final" if completo else "inicio-do-boot"
            print(
                f"[ground_truth] ({estado}) {len(payload['victims'])} vitimas + "
                f"{len(payload['people_static'])} pessoas estaticas + {payload['people_animated_count']} animadas "
                f"({len(payload['pedestrians_spawn'])} registros) | drone_spawn={payload['drone_spawn']} | seed={payload['seed']} ({payload['seed_origem']}) "
                f"sessao={payload['session_id'][:8]} -> {path}"
            )
            for linha in payload["spawn"]["diagnostico"]:
                if completo or "boot em andamento" not in linha:
                    print(f"[ground_truth] AVISO: {linha}")
            return True
        except Exception as exc:  # noqa: BLE001 - nao derruba o simulador, mas a campanha NAO pode ignorar
            print(f"[ground_truth] ERRO: falha ao gravar o ground truth ({exc!r}); "
                  "as runs desta sessao ficarao invalidas (ground truth ausente).")
            return False

    def _spawn_random_people(
        self,
        n_people: int,
        min_distance_m: float,
        area_half_extent_m: float,
        area_center_xy: tuple[float, float],
        z: float,
    ) -> None:
        self._static_people_requested = int(n_people)
        assets_root = get_assets_root_path()
        if not assets_root:
            print("Não consegui localizar os assets do Isaac Sim.")
            return

        # Asset do personagem no Isaac 6.0 (em 5.1 era original_male_adult_police_04).
        asset_rel_path = "People/Characters/male_adult_police_04/male_adult_police_04.usd"
        min_d_requested = max(0.0, float(min_distance_m))
        half = max(1.0, float(area_half_extent_m))
        cx, cy = float(area_center_xy[0]), float(area_center_xy[1])
        z = float(z)

        print(
            "[people] spawn bounds: "
            f"x=[{(cx - half):.2f},{(cx + half):.2f}] "
            f"y=[{(cy - half):.2f},{(cy + half):.2f}] "
            f"min_distance={min_d_requested:.2f}m count={int(n_people)}"
        )

        # RNG LOCAL por seed (people.seed): reproduzivel e imune ao uso do RNG global por outro codigo do
        # processo (issue #49). Sem seed o GT sai `sem_seed` e o recorder recusa.
        people_seed = (self.config.get("people", {}) or {}).get("seed")
        rng = random.Random(int(people_seed)) if people_seed is not None else random.Random()
        positions, min_d = sp.plan_static_people(n_people, min_d_requested, half, (cx, cy), z, rng)

        specs = [
            PersonSpawnSpec(
                prim_path=f"/World/People/person_{i}",
                asset_rel_path=asset_rel_path,
                position=p,
            )
            for i, p in enumerate(positions, start=1)
        ]
        n = spawn_people(assets_root, specs)
        # Idem vitimas: so personagens com geometria composta contam, com caminho real e posicao no mundo.
        self._static_people_positions, falhas = sp.composed_people(
            [(s_.prim_path, s_.position) for s_ in specs], {s_.prim_path: _read_prim(s_.prim_path) for s_ in specs}
        )
        self._spawn_failures.extend(f"pessoa {f}" for f in falhas)
        if len(self._static_people_positions) != int(n_people) or n != int(n_people):
            print(f"[people] AVISO: {len(self._static_people_positions)} pessoas compostas de {n_people} pedidas "
                  f"(spawn_people={n}): {'; '.join(falhas)}")
        if min_d_requested > 0.0 and min_d < min_d_requested:
            print(f"{n} pessoas adicionadas. (min_distance relaxada: {min_d_requested:.2f} -> {min_d:.2f} m)")
        else:
            print(f"{n} pessoas adicionadas.")

    def _setup_drone_and_sensors(self) -> None:
        px4_cfg = self.config.get("px4", {}) or {}
        if not bool(px4_cfg.get("enabled", True)):
            print("px4.enabled=false; drone não foi criado.")
            return

        drones_cfg = self.config.get("drones", []) or []
        drone_pos = (0.0, 0.0, 0.0)
        if drones_cfg:
            # spawn_on_terrain: z = altura do terreno (heightmap) + folga, para o drone nao cair ~1 m no boot
            # do PX4 (nasce "em voo", entra em AUTO.LAND por failsafe e depois recusa armar em OFFBOARD).
            # `sp.drone_spawn` e o UNICO lugar que calcula a posicao: o ground truth grava a mesma (issue #48).
            ds = sp.drone_spawn(drones_cfg[0], self._heightmap())
            drone_pos = ds.position
            if ds.aviso:
                print(f"[drone] AVISO: {ds.aviso}")
            if ds.on_terrain:
                print(f"[drone] spawn sobre o terreno: z={drone_pos[2]:.2f} m (solo {ds.ground:.2f} + {ds.clearance:g})")

        spec = PegasusQuadrotorSpec.from_config(self.config, drone_pos)
        px4_path = os.getenv("PX4_PATH")
        if spec.px4_autolaunch and not px4_path:
            # Autolaunch exige o PX4 local. Sem PX4_PATH, cai para o modo externo
            # (PX4 iniciado à parte, ex.: ./scripts/v2_start_px4.sh).
            print("PX4_PATH não definido; px4.autolaunch ignorado — aguardando PX4 externo.")
            spec.px4_autolaunch = False

        spawn_pegasus_quadrotor(px4_path, spec)
        print(f"Drone adicionado com sucesso (modelo={spec.usd_file_key}).")
        self._apply_drone_visual(drones_cfg[0] if drones_cfg else {}, spec.stage_prefix)
        self.config["_project_root"] = str(self.project_root)  # p/ visual_usd relativo
        setup_sensors(self.config, "/World/quadrotor")
        self._setup_gt_dinamico()
        setup_clock(self.config)  # /clock = tempo de simulacao (issue #45)
        setup_lidar(self.config, "/World/quadrotor")
        self._range_down = setup_range_down(self.config, "/World/quadrotor")
        self._light = self._ensure_drone_light("/World/quadrotor")
        self._apply_timesteps()
        self._frame_viewport()
        self._person_found_listener = PersonFoundListener("/person_found")
        self._person_found_listener.start()

    def _setup_gt_dinamico(self) -> None:
        """GT dinamico do c02 (issue #93): semantica `class` por prim (vitima/pedestre/pessoa estatica), anotador de
        instancias da camera (`sensors.camera.instances`) e trajetoria dos pedestres (`ros2.people_poses`). Cada um
        e opt-in no sim.yaml; desligados, nada e criado e o custo e zero."""
        cam_prim = self.config.get("_camera_prim")
        raiz = (_IRA_CENSUS.root.rstrip("/") + "/") if _IRA_CENSUS else sp.IRA_CHARACTERS_ROOT + "/"
        if cam_prim:
            self._instancias = setup_instancias(self.config, cam_prim, raiz_pedestres=raiz)
        rigs = [(_IRA_CENSUS.caminhos[i], rig) for i, rig in sp.census_rigs(_IRA_CENSUS)] if _IRA_CENSUS else []
        self._poses = setup_poses(self.config, rigs, self.timeline)
        if self._instancias is not None:
            prims = {
                cd.CLASSE_VITIMA: [r["prim"] for r in self._victim_records],
                cd.CLASSE_PESSOA_ESTATICA: [r["prim"] for r in self._static_people_positions],
                # o IRA poe `class=character` no RIG (UsdSkel.Root) e a semantica do pixel vem do prim rotulado mais
                # proximo: o rotulo do protocolo vai no rig, nao na raiz da instancia (que ficaria sem pixels)
                cd.CLASSE_PEDESTRE: [rig for _i, rig in sp.census_rigs(_IRA_CENSUS)],
            }
            print(f"[instancias] semantica class aplicada: {rotular_cena(prims)}", flush=True)

    def _apply_timesteps(self) -> None:
        """world.render_hz / render_hz_gui: quanto tempo de simulacao cada quadro
        renderizado avanca; a fisica roda a world.physics_hz (250 Hz) em varios
        passos por quadro. O padrao do Isaac avanca so 1/60 s por quadro e o quadro
        custa ~20 ms (RTX, pedestres, ponte ROS): ~0,3x do tempo real. Avancando ~1/31 s
        por quadro (8 passos a 250 Hz) a taxa dobra (issue #44; ver sim_timing.py).
        Sem a chave, fica o padrao do Isaac."""
        world = self.config.get("world", {}) or {}
        key = "render_hz" if _HEADLESS else "render_hz_gui"
        timing = plan_frame_timing(float(world.get(key, 0) or 0), resolve_physics_hz(self.config))
        if timing is None:
            return
        try:
            RenderingManager.set_dt(timing.rendering_dt)
            # set_dt regrava o stage com start=-1/end=0 e a timeline passa a repetir um unico
            # quadro: tempo parado em 0, sem /clock nem camera (OnPlaybackTick nao dispara).
            # Restaura um intervalo longo.
            self.timeline.set_start_time(0.0)
            self.timeline.set_end_time(86400.0)
            self.timeline.set_current_time(0.0)
            print(f"[timesteps] {timing.substeps} passos de fisica a {timing.physics_hz:g} Hz por quadro "
                  f"-> quadro={1.0 / timing.frame_hz * 1000:.1f} ms de simulacao ({timing.frame_hz:.2f} Hz; {key})")
        except Exception as e:  # noqa: BLE001
            print(f"[timesteps] nao consegui ajustar rendering_dt ({e})")

    def _frame_viewport(self) -> None:
        """world.viewport {eye, target} (m): enquadra o viewport da GUI ao abrir
        (ex. close no drone para ver camera/LiDAR). Sem efeito headless."""
        vp = (self.config.get("world", {}) or {}).get("viewport") or {}
        if _HEADLESS or not vp or not vp.get("eye"):
            return
        try:
            from isaacsim.core.utils.viewports import set_camera_view

            eye = [float(v) for v in vp["eye"]]
            target = [float(v) for v in vp.get("target", [0.0, 0.0, 0.0])]
            set_camera_view(eye=eye, target=target)
            print(f"[viewport] eye={eye} target={target}")
        except Exception as e:  # noqa: BLE001
            print(f"[viewport] nao consegui enquadrar ({e})")

    def _apply_drone_visual(self, drone_cfg: dict, drone_prim_path: str) -> None:
        """drones[0].visual_usd: USD so-visual referenciado no corpo do Iris
        (assets/drones/<nome>/<nome>.usd); hide_stock_visual esconde as malhas
        do Iris (corpo e helices). A fisica/PX4 nao mudam."""
        rel = str(drone_cfg.get("visual_usd", "") or "").strip()
        if not rel:
            return
        from spawn import attach_visual, hide_meshes_under

        usd = Path(self.project_root) / rel
        body = f"{drone_prim_path}/body"
        if not _is_prim_path_valid(body):
            body = drone_prim_path
        if attach_visual(body, usd) and bool(drone_cfg.get("hide_stock_visual", True)):
            n = hide_meshes_under(drone_prim_path, skip_prefix=f"{body}/visual")
            print(f"[visual] {n} malha(s) do modelo {drone_cfg.get('model', 'iris')} ocultadas")

    def _ensure_drone_light(self, drone_prim_path: str):
        stage = _get_stage()
        light_path = f"{drone_prim_path}/person_light"
        light = UsdLux.SphereLight.Define(stage, light_path)
        light.CreateRadiusAttr(0.05)
        light.CreateIntensityAttr(0.0)
        light.CreateColorAttr((1.0, 0.2, 0.2))
        return light

    def _register_callbacks(self) -> None:
        self._cb_render = RenderingManager.register_callback(
            RenderingEvent.NEW_FRAME, callback=self._render_callback
        )
        self._cb_stop = SimulationManager.register_callback(
            self._on_sim_stopped, SimulationEvent.SIMULATION_STOPPED
        )

    def _render_callback(self, event) -> None:
        if self._range_down is not None:
            self._range_down.tick()
        if self._instancias is not None:
            self._instancias.tick()
        if self._poses is not None:
            self._poses.tick()
        if self._viewport_frames_left > 0:
            self._viewport_frames_left -= 1
            if self._viewport_frames_left == 0:
                self._frame_viewport()
        if self._light is None or self._person_found_listener is None:
            return

        found = self._person_found_listener.get()
        if found:
            now = time.monotonic()
            if now - self._last_blink_t >= 0.25:
                self._blink_on = not self._blink_on
                self._last_blink_t = now
            intensity = 2000.0 if self._blink_on else 0.0
        else:
            intensity = 0.0
            self._blink_on = False
            self._last_blink_t = time.monotonic()

        try:
            self._light.GetIntensityAttr().Set(float(intensity))
        except Exception as exc:  # noqa: BLE001 - luz de sinalizacao e cosmetica; nao derruba o loop
            print(f"[beacon] nao consegui ajustar a intensidade da luz: {exc}")

    def _on_sim_stopped(self, *args) -> None:
        self.stop_sim = True

    def _diag_people_motion(self) -> None:
        """Quantos pedestres IRA sairam do ponto de spawn (bug #39: todos na origem / parados).

        O runtime omni.anim.behavior.core move os personagens no Fabric, nao no USD:
        ler o xform USD devolve sempre a pose de spawn (falso "parado"). Por isso a
        posicao vem do agente de comportamento (get_world_translation), com queda
        para o USD apenas se o agente nao existir (= personagem sem comportamento).
        """
        try:
            from pxr import UsdGeom

            try:
                import omni.anim.behavior.core as _bh
                bh = _bh.acquire_interface()
            except Exception:  # noqa: BLE001
                bh = None
            if _IRA_CENSUS is None or not _IRA_CENSUS.rigs:
                print("[diag] nenhum pedestre composto no censo")
                return
            moved, total, at_origin, sem_agente = 0, 0, 0, 0
            leituras = []   # (caminho, nome, (x, y, z), velocidade, tarefa, fonte)
            stage = _get_stage()
            # Le EXATAMENTE os rigs registrados pelo censo (mesmo prim da posicao inicial); outros `UsdSkel.Root` da
            # instancia ou de outra raiz nao entram (issue #59, item 6).
            for _i, rig_path in sp.census_rigs(_IRA_CENSUS):
                prim = stage.GetPrimAtPath(rig_path)
                if not prim or not prim.IsValid():
                    continue
                total += 1
                agent = bh.get_agent(rig_path) if bh else None
                if agent:
                    x, y, z = agent.get_world_translation()
                    spd = agent.get_speed()
                    try:
                        task = agent.get_task_name(agent.get_action_task_id()) or "-"
                    except Exception:  # noqa: BLE001
                        task = "?"
                    fonte = "bh"
                else:
                    sem_agente += 1
                    m = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(0.0)
                    x, y, z = m.ExtractTranslation()
                    spd, task, fonte = float("nan"), "-", "usd"
                leituras.append((str(prim.GetPath()), prim.GetName(), (x, y, z), spd, task, fonte))
            # Cada instancia contra o SEU ponto inicial efetivo, por caminho (`pedestrians_<i>`), nunca pela ordem
            # da travessia: se o 1o rig faltar, os ordinais deslocam e o diag compararia com spawns de outros agentes.
            iniciais = {r["indice"]: (r["efetivo"]["x"], r["efetivo"]["y"], r["efetivo"]["z"])
                        for r in _IRA_PED_RECORDS if r.get("efetivo")}
            mov = {m_.prim: m_ for m_ in sp.pedestrian_motion([(p_, pos_) for p_, _n, pos_, *_r in leituras], iniciais,
                                                  _IRA_CENSUS.group)}
            rows = []
            for caminho, nome, (x, y, z), spd, task, fonte in leituras:
                m_ = mov.get(caminho)
                d = m_.deslocamento_m if (m_ and m_.deslocamento_m is not None) else float("nan")
                if math.hypot(x, y) < 0.5:
                    at_origin += 1
                rows.append(f"{nome}[{m_.indice if m_ else '?'}]:({x:.1f},{y:.1f},{z:.1f}) d={d:.1f} v={spd:.2f} {task} [{fonte}]")
            moved = sp.count_moved(mov.values())
            print(f"[diag] pedestres: total={total} moveram>1m={moved} na_origem={at_origin} sem_agente={sem_agente} | "
                  + "; ".join(rows), flush=True)
        except Exception as exc:  # noqa: BLE001
            print(f"[diag] falha ao medir pedestres: {exc}")

    def run(self) -> None:
        self.stop_sim = False
        self.timeline.play()

        # SIM_TIMEOUT_S: encerra sozinho após N segundos (testes headless/CI).
        timeout_s = 0.0
        try:
            timeout_s = float(os.getenv("SIM_TIMEOUT_S", "0") or 0)
        except ValueError:
            timeout_s = 0.0
        t0 = time.monotonic()

        print("Simulação em PLAY.", flush=True)
        diag_at = float(os.getenv("PEOPLE_DIAG_S", "25") or 0)
        # Duas amostras (t e 2t): a segunda mostra deslocamento mesmo se a primeira pegou idle.
        diag_pending = [diag_at, 2 * diag_at] if (diag_at > 0 and _IRA_PEOPLE_LOADED) else []
        # RATE_LOG_S (default 30): imprime a razao tempo de simulacao / tempo de parede
        # (issue #1: o PX4 em lockstep acompanha o sim; abaixo de ~0,5x o voo degrada).
        rate_every = float(os.getenv("RATE_LOG_S", "30") or 0)
        rate_next = rate_every
        rate_sim0 = self.timeline.get_current_time()
        rate_phys0 = SimulationManager.get_simulation_time()
        rate_steps0 = SimulationManager.get_num_physics_steps()
        n_frames = 0
        # PROFILE_S=N: perfila (cProfile) N s do loop a partir de 10 s de PLAY e imprime
        # as 30 funcoes de maior tempo acumulado (diagnostico de taxa sim/parede, issue #1).
        prof_s = float(os.getenv("PROFILE_S", "0") or 0)
        prof = None
        prof_done = prof_s <= 0
        while simulation_app.is_running() and not self.stop_sim:
            if not prof_done and prof is None and time.monotonic() - t0 > 10.0:
                import cProfile
                prof = cProfile.Profile()
                prof.enable()
                prof_t0 = time.monotonic()
            simulation_app.update()
            n_frames += 1
            if prof is not None and time.monotonic() - prof_t0 > prof_s:
                prof.disable()
                import io
                import pstats
                buf = io.StringIO()
                pstats.Stats(prof, stream=buf).sort_stats("cumulative").print_stats(30)
                for linha in buf.getvalue().splitlines():
                    print("[profile] " + linha, flush=True)
                prof, prof_done = None, True
            if rate_every > 0 and time.monotonic() - t0 > rate_next:
                wall = time.monotonic() - t0
                sim_t = self.timeline.get_current_time() - rate_sim0
                # sim = tempo da timeline; fis = tempo de FISICA (o que o PX4 em lockstep ve); razao_fis e a
                # taxa sim/parede que vale (issue #44). `quadros` = chamadas de simulation_app.update().
                phys_t = SimulationManager.get_simulation_time() - rate_phys0
                steps = SimulationManager.get_num_physics_steps() - rate_steps0
                print(f"[rate] sim={sim_t:.1f}s parede={wall:.1f}s razao={sim_t / wall if wall else 0:.2f}x"
                      f" quadros={n_frames} fis={phys_t:.1f}s passos={steps}"
                      f" razao_fis={phys_t / wall if wall else 0:.2f}x", flush=True)
                rate_next += rate_every
            if diag_pending and time.monotonic() - t0 > diag_pending[0]:
                diag_pending.pop(0)
                self._diag_people_motion()
            if timeout_s > 0 and time.monotonic() - t0 > timeout_s:
                print(f"SIM_TIMEOUT_S={timeout_s:g} atingido; encerrando.", flush=True)
                break

        carb.log_warn("Oracle Vision simulation app is closing.")
        SimulationManager.deregister_callback(self._cb_stop)
        RenderingManager.deregister_callback(self._cb_render)
        self.timeline.stop()
        simulation_app.close()


def _patch_ira_navmesh_bake() -> None:
    """Garante que o bake da NavMesh conclua antes do spawn dos personagens.

    O `ensure_navmesh_ready` do IRA considera a navmesh pronta assim que
    `get_navmesh()` devolve um objeto — que existe (vazio) antes do bake
    terminar — e os personagens nascem todos na origem. Esta versão assa
    bloqueante (`start_navmesh_baking_and_wait`) e só aceita malha não-vazia
    (`get_mesh_signature() != 0`).
    """
    import omni.anim.navigation.core as nav

    import isaacsim.replicator.agent.core.scene_assembly.environment_loader as _env_loader

    async def _ensure_navmesh_ready() -> bool:
        inav = nav.acquire_interface()
        if inav is None:
            carb.log_error("[ira] interface de navegação indisponível")
            return False
        navmesh = inav.get_navmesh()
        if navmesh is not None and navmesh.get_mesh_signature() != 0:
            return True
        try:
            if not inav.start_navmesh_baking_and_wait():
                carb.log_error("[ira] bake da NavMesh falhou (NavMeshVolume ausente?)")
                return False
        except Exception as exc:  # noqa: BLE001
            carb.log_error(f"[ira] erro no bake da NavMesh: {exc}")
            return False
        navmesh = inav.get_navmesh()
        ok = navmesh is not None and navmesh.get_mesh_signature() != 0
        if ok:
            print("[ira] NavMesh assada com sucesso")
        else:
            carb.log_error("[ira] bake da NavMesh concluiu com malha vazia")
        return ok

    _env_loader.ensure_navmesh_ready = _ensure_navmesh_ready


def _setup_ira_people(config: dict, project_root) -> bool:
    """Soba o pipeline IRA de pessoas animadas como dono do stage raiz.

    Idiom do exemplo oficial tools/actor_sdg/actor_sdg.py: o IRA abre o
    environment (nosso assets/ira_ground.usda) como camada raiz, assa o NavMesh
    e spawna os personagens com rotina wander. O drone Pegasus e a câmera são
    adicionados depois, em cima do stage aberto pelo IRA. A extensão precisa
    ter sido habilitada no bootstrap (ver extra_args do SimulationApp).
    """
    try:
        import yaml as _yaml

        import carb as _carb
        from isaacsim.replicator.agent.core import api as IRA
        from isaacsim.replicator.agent.core.configuration.models.root import RootConfig
    except Exception as e:  # noqa: BLE001
        print(f"[ira] extensão isaacsim.replicator.agent.core indisponível ({e}); uso pessoas estáticas")
        return False

    _patch_ira_navmesh_bake()

    settings = _carb.settings.get_settings()
    settings.set("/app/scripting/ignoreWarningDialog", True)
    settings.set("/app/omni.graph.scriptnode/enable_opt_in", False)
    settings.set("/rtx/raytracing/fractionalCutoutOpacity", True)  # personagens DH
    # Baker de NavMesh: GPU (default) trava em headless sem CUDA; CPU pode
    # produzir navmesh vazia em alguns cenários. Default: GPU no GUI, CPU no
    # headless. NAVMESH_USE_GPU=0 força CPU.
    _nav_gpu = os.getenv("NAVMESH_USE_GPU", "0" if _HEADLESS else "1").strip().lower() in {"1", "true", "yes"}
    settings.set("/persistent/exts/omni.anim.navigation.core/navMesh/useGpu", _nav_gpu)

    people_cfg = config.get("people", {}) or {}
    template_path = Path(project_root) / str(people_cfg.get("ira_config", "config/ira_people.yaml"))
    try:
        with open(template_path, encoding="utf-8") as f:
            data = _yaml.safe_load(f)
    except Exception as e:  # noqa: BLE001
        print(f"[ira] template {template_path} ilegível ({e}); uso pessoas estáticas")
        return False

    base_stage = Path(__file__).resolve().parent / "assets" / "ira_ground.usda"
    _terrain = _terrain_paths(config)
    if _terrain is not None and _terrain[1].exists():
        base_stage = _terrain[1]
        print(f"[terreno] IRA usa {base_stage.parent.name}/{base_stage.name} como stage raiz")

    # Plano dos pedestres (modulo puro): spawn explicito por zonas + seed. Sem
    # spawn_positions, quando a consulta aleatoria na NavMesh falha o IRA poe
    # TODOS os agentes na origem (randomizer.get_random_position -> None).
    global _IRA_PLAN
    plan = sp.plan_pedestrians(people_cfg, _terrain_heightmap(config))
    _IRA_PLAN = plan
    for a in plan.avisos:
        print(f"[ira] AVISO: {a}")
    sp.apply_pedestrian_plan(data, plan, str(base_stage))
    if plan.spawns:
        print(f"[ira] {len(plan.spawns)}/{plan.count} posicoes de spawn em {plan.zones_used} zona(s): "
              + ", ".join(f"{q.zone}({q.x:.0f},{q.y:.0f},{q.z:.1f})" for q in plan.spawns))
        if not plan.complete:
            print("[ira] AVISO: zonas pequenas demais para todas as pessoas; as restantes nascem em ponto aleatorio da NavMesh")
    else:
        print("[ira] AVISO: people.spawn_zones ausente; o IRA sorteia na NavMesh (risco: todos na origem)")
    # Assets reservados as vitimas (roupa branca/terno) saem do sorteio dos pedestres, por NOME EXATO
    # (`/<pasta>/<arquivo>.usd`; o IRA testa `agulha in url`); o loader le a chave /ext/... (o toml
    # publica /exts/...). Substring solta ("Medical") excluiria qualquer URL que a contenha (#47).
    for key in ("/exts/isaacsim.replicator.agent/character_asset_exclude",
                "/ext/isaacsim.replicator.agent/character_asset_exclude"):
        settings.set(key, list(plan.ira_exclude))
    print(f"[ira] assets excluidos dos pedestres (nome exato): {', '.join(plan.asset_exclude)}")
    _checar_colisao_de_exclusao(plan.asset_exclude)
    groups = data["isaacsim.replicator.agent"]["character"]["groups"]
    group_name = next(iter(groups))
    group = groups[group_name]

    IRA.set_config(RootConfig.model_validate(data))
    if IRA.get_config_file() is None:
        print("[ira] config inválida; uso pessoas estáticas")
        return False

    async def _run():
        await IRA.setup_simulation()
        # Ativa as rotinas dos personagens (wander/idle) — sem isso o setup
        # carrega os personagens parados (idiom do tools/actor_sdg oficial).
        await IRA.start_data_generation_async()

    from omni.kit.async_engine import run_coroutine

    task = run_coroutine(_run())
    while not task.done():
        simulation_app.update()
    if task.exception() is not None:
        print(f"[ira] setup_simulation falhou: {task.exception()!r}; uso pessoas estáticas")
        return False

    # O setup do IRA termina sem excecao mesmo com menos personagens que o pedido (grupo sem asset
    # sobrando, rig invalido: character_loader.py pula e segue). Conta por identidade `<grupo>_<i>` com
    # UsdSkel.Root sob o prim; o GT grava pedidos x efetivos e marca `spawn.incompleto`.
    stage = _get_stage()
    global _IRA_CENSUS, _IRA_PEOPLE_LOADED, _IRA_PED_RECORDS
    def _rig_do_personagem(caminho: str) -> str | None:
        return sp.rig_path_under(stage, caminho)

    _IRA_CENSUS = sp.census_pedestrians(
        int(group["num"]), _rig_do_personagem, group=group_name, root=sp.ira_character_root(data))
    # Posicao EFETIVA de cada instancia (depois do ajuste do IRA a NavMesh; o `set_prim_pos` do loader grava no
    # USD e o movimento so comeca no PLAY, no Fabric): por caminho `pedestrians_<i>`, com o ponto pedido ao lado.
    _IRA_PED_RECORDS = sp.pedestrian_spawn_records(plan.spawns, _IRA_CENSUS, _read_world_position)
    _desloc = [r["deslocamento_m"] for r in _IRA_PED_RECORDS if r.get("deslocamento_m") is not None]
    if _desloc:
        print(f"[ira] posicoes efetivas lidas do stage: {len(_desloc)} pedestres; deslocamento medio ao ajustar a NavMesh "
              f"{sum(_desloc) / len(_desloc):.2f} m (max {max(_desloc):.2f} m)")
    print(f"[ira] {_IRA_CENSUS.efetivos}/{_IRA_CENSUS.pedidos} pedestres animados (wander) compostos no stage")
    if _IRA_CENSUS.incompleto:
        print(f"[ira] AVISO: faltam os pedestres {_IRA_CENSUS.faltantes} (spawn incompleto no ground truth)")
    if _IRA_CENSUS.efetivos == 0:
        print("[ira] nenhum pedestre composto; uso pessoas estaticas (spawn degradado)")
        return False
    _IRA_PEOPLE_LOADED = True
    return True


def _checar_colisao_de_exclusao(nomes) -> None:
    """O filtro do IRA e por SUBSTRING (`agulha in url`): `/F_Medical_01.usd` tambem casaria `F_Medical_01.usda`.
    Lista os assets que o IRA realmente seleciona (primeiro .usd/.usda por subpasta, sem diretorios; base_loader.py
    ~208-302 do IRA 1.7.10, ver sp.ira_first_asset) e recusa a configuracao se a agulha pegar um asset que nao e o
    nome exato pedido (liste os dois nomes em `people.asset_exclude`). Sem listagem (offline) so avisa (issue #54)."""
    try:
        import omni.client

        raiz = f"{get_assets_root_path()}/Isaac/{sp.CHARACTERS_PREFIX.rstrip('/')}"

        def listar(url: str) -> list[tuple[str, bool]]:
            _r, itens = omni.client.list(url)
            return [(a.relative_path, bool(a.flags & omni.client.ItemFlags.CAN_HAVE_CHILDREN)) for a in itens or []]

        # Mesma selecao do IRA 1.7.10 (base_loader.py ~208-302): subpastas da raiz sem as ocultas (`_get_subdirectories`)
        # e o PRIMEIRO .usd/.usda de cada uma; ver sp.ira_selected_assets (pura, testada).
        urls = sp.ira_selected_assets(raiz, listar)
    except Exception as exc:  # noqa: BLE001
        print(f"[ira] AVISO: nao consegui listar os personagens para conferir colisao de asset_exclude ({exc!r})")
        return
    colisoes = sp.needle_collisions(urls, nomes)
    if colisoes:
        _fatal_boot("people.asset_exclude: o filtro do IRA (substring) excluiria tambem " + ", ".join(colisoes)
                    + "; liste esses nomes tambem em asset_exclude (ou remova-os do catalogo)")


def main() -> None:
    if _PEOPLE_ANIMATED:
        # Ordem obrigatória: IRA primeiro (abre o stage raiz); drone/câmera depois.
        _setup_ira_people(_bootstrap_config, _bootstrap_root)
    app = OracleVisionApp()
    _boot_pronto()  # ponto unico de "pronto" (boot_markers.py): cena montada, antes do PLAY
    app.run()


if __name__ == "__main__":
    main()
