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
from v2_vlm_drone import ground_truth as _gt  # noqa: E402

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
from sensors import setup_sensors
from sensors_obstacle import setup_lidar, setup_range_down
from spawn import PegasusQuadrotorSpec, PersonSpawnSpec, spawn_pegasus_quadrotor, spawn_people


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
    """heightmap.json do terreno (gerado por scripts/blender/gen_cenario.py)."""
    paths = _terrain_paths(config)
    if paths is None:
        return None
    fp = paths[0].parent / "heightmap.json"
    if not fp.exists():
        return None
    import json

    with open(fp, encoding="utf-8") as f:
        return json.load(f)


def _terrain_z(hm: dict | None, x: float, y: float, default: float = 0.0) -> float:
    """Altura do solo em (x, y) por interpolacao bilinear do heightmap."""
    if not hm:
        return default
    fx = (x - hm["x0"]) / hm["step"]
    fy = (y - hm["y0"]) / hm["step"]
    i, j = int(math.floor(fx)), int(math.floor(fy))
    if i < 0 or j < 0 or i + 1 >= hm["nx"] or j + 1 >= hm["ny"]:
        return default
    z = hm["z"]
    q = [z[j * hm["nx"] + i], z[j * hm["nx"] + i + 1], z[(j + 1) * hm["nx"] + i], z[(j + 1) * hm["nx"] + i + 1]]
    if any(v is None for v in q):
        return default
    tx, ty = fx - i, fy - j
    return (q[0] * (1 - tx) + q[1] * tx) * (1 - ty) + (q[2] * (1 - tx) + q[3] * tx) * ty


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

            try:
                rclpy.init(args=None)
            except Exception:
                pass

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

    def _setup_people(self) -> None:
        self._victim_positions: list[tuple[float, float, float]] = []
        self._static_people_positions: list[tuple[float, float, float]] = []
        self._victims_requested = 0
        self._static_people_requested = 0
        self._gt_session = _gt.nova_sessao()
        people_seed = (self.config.get("people", {}) or {}).get("seed")
        if people_seed is not None:
            random.seed(int(people_seed))  # pessoas estaticas reproduziveis por seed
        # Marcador `completo=false` no INICIO do boot: invalida qualquer snapshot de um boot
        # anterior com a mesma configuracao e deixa claro se este boot parou no meio.
        self._write_ground_truth(completo=False)
        ok = False
        try:
            self._setup_people_impl()
            ok = True
        finally:
            self._write_ground_truth(completo=ok)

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
        """Vitimas estaticas (people.victims) apoiadas no relevo.

        Independe do modo IRA: o grupo wander anda so na clareira (NavMesh),
        enquanto as vitimas ficam paradas nas zonas da catastrofe (leque de
        lama, estrada, casa...). z vem do heightmap.json do terreno (raycast
        feito no Blender sobre terreno + bloco + props); sem heightmap usa
        people.z.
        """
        people_cfg = self.config.get("people", {}) or {}
        vic = people_cfg.get("victims") or {}
        count = int(vic.get("count", 0) or 0)
        zones = [z for z in (vic.get("zones") or []) if z.get("x") and z.get("y")]
        if count <= 0 or not zones:
            return
        self._victims_requested = count  # pedidas: spawn que nao chega ao fim fica visivel no ground truth
        assets_root = get_assets_root_path()
        if not assets_root:
            print("[victims] assets do Isaac Sim indisponíveis; vítimas ignoradas.")
            return
        hm = _terrain_heightmap(self.config)
        if hm is None:
            print("[victims] sem heightmap.json no terreno; z fixo em people.z")
        rng = random.Random(int(vic.get("seed", 7)))
        min_d = float(vic.get("min_distance_m", 3.0))
        z_off = float(vic.get("z_offset_m", 0.0))
        default_z = float(people_cfg.get("z", 0.0))
        asset = str(vic.get("asset_rel_path") or "People/Characters/male_adult_police_04/male_adult_police_04.usd")
        positions: list[tuple[float, float, float]] = []
        attempts = 0
        while len(positions) < count and attempts < count * 500:
            attempts += 1
            zone = zones[len(positions) % len(zones)] if attempts <= count * 50 else rng.choice(zones)
            x = rng.uniform(float(zone["x"][0]), float(zone["x"][1]))
            y = rng.uniform(float(zone["y"][0]), float(zone["y"][1]))
            if any(math.hypot(x - px, y - py) < min_d for px, py, _ in positions):
                continue
            z = _terrain_z(hm, x, y, default_z)
            if hm is not None and not (float(vic.get("min_z_m", -1.0)) <= z <= float(vic.get("max_z_m", 6.0))):
                continue  # topo do bloco ou buraco sob ele: descarta
            positions.append((x, y, z + z_off))
        specs = [
            PersonSpawnSpec(prim_path=f"/World/Victims/victim_{i}", asset_rel_path=asset, position=p)
            for i, p in enumerate(positions, start=1)
        ]
        n = spawn_people(assets_root, specs)
        # Posicoes dos prims EFETIVAMENTE criados (referencia invalida nao entra no ground truth).
        self._victim_positions = [s.position for s in specs if _is_prim_path_valid(s.prim_path)]
        if len(self._victim_positions) != len(positions) or n != len(positions):
            print(f"[victims] AVISO: {len(self._victim_positions)} prims validos de {count} pedidas (spawn_people={n})")
        zs = ", ".join(f"({x:.0f},{y:.0f},{z:.1f})" for x, y, z in positions)
        print(f"[victims] {n} vítimas estáticas em {len(zones)} zona(s): {zs}")

    def _write_ground_truth(self, completo: bool = True) -> None:
        """runs/ground_truth/ground_truth_<cenario>_<seed>.json: posicoes reais das pessoas.

        Lido pelo v2_run_recorder para medir erro de posicao e falsos positivos
        (criterio do protocolo c01: confirmacao a <= 15 m de uma pessoa real).
        Cenario = world.terrain (ou `plano`); seed = people.victims.seed (deslizamento,
        default 7 como no RNG) ou people.seed (plano). Pessoas animadas (IRA) nao tem
        posicao fixa: so a contagem dos agentes carregados e registrada (issue #36).
        Diretorio: V2_GROUND_TRUTH_DIR > world.ground_truth_dir > <project_root>/runs/ground_truth
        (o recorder resolve igual, via v2_vlm_drone.ground_truth). Escrita atomica.
        Falha de escrita NAO e silenciosa para a campanha: o app imprime erro explicito e
        o arquivo ausente/incompleto faz o recorder marcar a run como invalida.
        """
        people_cfg = self.config.get("people", {}) or {}
        world_cfg = self.config.get("world", {}) or {}
        seed, _ = _gt.seed_efetiva(people_cfg)
        try:
            path = _gt.caminho_gt(
                os.environ.get("V2_GROUND_TRUTH_DIR"), world_cfg.get("ground_truth_dir"),
                self.project_root, world_cfg.get("terrain"), seed,
            )
            payload = _gt.montar_payload(
                people_cfg=people_cfg,
                world_cfg=world_cfg,
                drone_spawn=list((self.config.get("drones") or [{}])[0].get("position", [0.0, 0.0, 0.0])),
                session_id=self._gt_session,
                vitimas=self._victim_positions,
                pessoas_estaticas=self._static_people_positions,
                vitimas_pedidas=self._victims_requested,
                pessoas_pedidas=self._static_people_requested,
                ira_carregado=bool(_IRA_PEOPLE_LOADED),
                completo=completo,
            )
            _gt.escrever_atomico(path, payload)
            estado = "final" if completo else "inicio-do-boot"
            print(
                f"[ground_truth] ({estado}) {len(payload['victims'])} vitimas + "
                f"{len(payload['people_static'])} pessoas estaticas + {payload['people_animated_count']} animadas "
                f"| seed={payload['seed']} ({payload['seed_origem']}) sessao={payload['session_id'][:8]} -> {path}"
            )
            for linha in payload["spawn"]["diagnostico"]:
                if completo or "boot em andamento" not in linha:
                    print(f"[ground_truth] AVISO: {linha}")
        except Exception as exc:  # noqa: BLE001 - nao derruba o simulador, mas a campanha NAO pode ignorar
            print(f"[ground_truth] ERRO: falha ao gravar o ground truth ({exc!r}); "
                  "as runs desta sessao ficarao invalidas (ground truth ausente).")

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

        def sample_positions(min_d: float) -> list[tuple[float, float, float]]:
            positions: list[tuple[float, float, float]] = []
            max_attempts = max(4000, n_people * 800)
            attempts = 0
            while len(positions) < n_people and attempts < max_attempts:
                attempts += 1
                x = random.uniform(cx - half, cx + half)
                y = random.uniform(cy - half, cy + half)
                if min_d > 0.0 and any(math.hypot(x - px, y - py) < min_d for px, py, _ in positions):
                    continue
                positions.append((float(x), float(y), float(z)))
            return positions

        min_d = float(min_d_requested)
        positions = sample_positions(min_d)
        while len(positions) < n_people and min_d > 0.0:
            min_d = max(0.0, min_d * 0.9)
            positions = sample_positions(min_d)
        if len(positions) < n_people:
            positions = sample_positions(0.0)

        specs = [
            PersonSpawnSpec(
                prim_path=f"/World/People/person_{i}",
                asset_rel_path=asset_rel_path,
                position=p,
            )
            for i, p in enumerate(positions, start=1)
        ]
        n = spawn_people(assets_root, specs)
        self._static_people_positions = [s.position for s in specs if _is_prim_path_valid(s.prim_path)]
        if len(self._static_people_positions) != int(n_people) or n != int(n_people):
            print(f"[people] AVISO: {len(self._static_people_positions)} prims validos de {n_people} pedidas (spawn_people={n})")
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
            pos = drones_cfg[0].get("position", drone_pos)
            try:
                drone_pos = (float(pos[0]), float(pos[1]), float(pos[2]))
            except Exception:
                pass
            # spawn_on_terrain: z = altura do terreno (heightmap) + folga, para o
            # drone nao cair ~1 m no boot do PX4 (nasce "em voo", entra em
            # AUTO.LAND por failsafe e depois recusa armar em OFFBOARD).
            if bool(drones_cfg[0].get("spawn_on_terrain", True)):
                hm = _terrain_heightmap(self.config)
                if hm is not None:
                    ground = _terrain_z(hm, drone_pos[0], drone_pos[1], 0.0)
                    clearance = float(drones_cfg[0].get("spawn_clearance_m", 0.12))
                    drone_pos = (drone_pos[0], drone_pos[1], ground + clearance)
                    print(f"[drone] spawn sobre o terreno: z={drone_pos[2]:.2f} m (solo {ground:.2f} + {clearance:g})")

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
        setup_lidar(self.config, "/World/quadrotor")
        self._range_down = setup_range_down(self.config, "/World/quadrotor")
        self._light = self._ensure_drone_light("/World/quadrotor")
        self._apply_timesteps()
        self._frame_viewport()
        self._person_found_listener = PersonFoundListener("/person_found")
        self._person_found_listener.start()

    def _apply_timesteps(self) -> None:
        """world.render_hz / render_hz_gui: quanto tempo de simulacao cada frame
        renderizado avanca (a fisica continua a 250 Hz, em substeps). O loop e
        simulation_app.update(): com rendering_dt = 1/60 e RTX a ~10 fps o tempo
        de simulacao anda a 0,17x do real e o PX4 (lockstep) junto; com 1/10 e
        ~0,9x. Sem a chave, fica o padrao do Isaac (1/60)."""
        world = self.config.get("world", {}) or {}
        key = "render_hz" if _HEADLESS else "render_hz_gui"
        hz = float(world.get(key, 0) or 0)
        if hz <= 0:
            return
        try:
            RenderingManager.set_dt(1.0 / hz)
            print(f"[timesteps] rendering_dt=1/{hz:g} s ({key}); physics_dt mantido pelo Pegasus (250 Hz)")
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
        except Exception:
            pass

    def _on_sim_stopped(self, *args) -> None:
        self.stop_sim = True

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
        while simulation_app.is_running() and not self.stop_sim:
            simulation_app.update()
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

    ira = data["isaacsim.replicator.agent"]
    base_stage = Path(__file__).resolve().parent / "assets" / "ira_ground.usda"
    _terrain = _terrain_paths(config)
    if _terrain is not None and _terrain[1].exists():
        base_stage = _terrain[1]
        print(f"[terreno] IRA usa {base_stage.parent.name}/{base_stage.name} como stage raiz")
    ira["environment"]["base_stage_asset_path"] = str(base_stage)
    group = next(iter(ira["character"]["groups"].values()))
    group["num"] = int(people_cfg.get("count", 10))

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

    print(f"[ira] {group['num']} pessoas animadas (wander) carregadas")
    global _IRA_PEOPLE_LOADED
    _IRA_PEOPLE_LOADED = True
    return True


def main() -> None:
    if _PEOPLE_ANIMATED:
        # Ordem obrigatória: IRA primeiro (abre o stage raiz); drone/câmera depois.
        _setup_ira_people(_bootstrap_config, _bootstrap_root)
    OracleVisionApp().run()


if __name__ == "__main__":
    main()
