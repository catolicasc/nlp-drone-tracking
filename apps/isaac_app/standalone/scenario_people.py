"""Planejamento das pessoas do cenario: pedestres (IRA), vitimas e ground truth.

Modulo PURO (sem omni/pxr): tudo aqui e deterministico a partir de
``sim.yaml`` + ``heightmap.json`` e roda em qualquer Python, o que permite
testar o sorteio de posicoes, o rodizio de assets e o esquema do ground truth
sem subir o Isaac Sim (``tests/test_scenario_people.py``). O ``main.py`` so
aplica os planos ao stage.

Conceitos (issues #39/#40 do repo pai):

* **Pedestres**: agentes animados do IRA (``isaacsim.replicator.agent``) com
  rotina *wander*. Nascem em ``people.spawn_zones`` (caixas x/y sobre a
  NavMesh) com z do heightmap; sem posicoes explicitas o IRA 1.7.10 poe todos
  na origem quando a consulta aleatoria a NavMesh falha. Uniformes (policia,
  obras): ``people.asset_exclude`` tira do sorteio do IRA os assets reservados
  as vitimas.
* **Vitimas**: personagens estaticos, deitados (rotacao 90 graus em X), em
  ``people.victims.zones`` (encosta, leque de lama, estrada...), com assets
  distintos (roupa branca/terno) em rodizio. Nao se mexem: sao o alvo.
* **Ground truth**: ``runs/ground_truth/ground_truth_<seed>.json``, lido pelo
  ``run_manifest`` (criterio c01: confirmacao a <= 15 m de uma pessoa real).
"""

from __future__ import annotations

import json
import math
import random
from dataclasses import asdict, dataclass, field
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Sequence

GROUND_TRUTH_SCHEMA = 2

# Substrings (case-sensitive, casadas na URL do asset) que o IRA NAO sorteia
# para pedestres. Cobre F_/M_Medical_01, original_*_medical_01, F_Business_02
# e os rigs de demonstracao que o proprio IRA ja exclui por padrao.
DEFAULT_PEDESTRIAN_ASSET_EXCLUDE: tuple[str, ...] = (
    "Medical", "medical", "Business", "business", "biped_demo_meters.usd", "Biped_Setup.usd",
)

DEFAULT_VICTIM_ASSETS: tuple[str, ...] = (
    "People/Characters/F_Medical_01/F_Medical_01.usd",
    "People/Characters/M_Medical_01/M_Medical_01.usd",
    "People/Characters/F_Business_02/F_Business_02.usd",
)


# ------------------------------------------------------------------ heightmap
def load_heightmap(path: Path | str) -> dict | None:
    """heightmap.json gerado por scripts/blender/gen_cenario.py (None se nao existir)."""
    p = Path(path)
    if not p.exists():
        return None
    with open(p, encoding="utf-8") as f:
        hm = json.load(f)
    for k in ("x0", "y0", "step", "nx", "ny", "z"):
        if k not in hm:
            raise ValueError(f"heightmap {p} sem campo '{k}'")
    return hm


def terrain_z(hm: dict | None, x: float, y: float, default: float = 0.0) -> float:
    """Altura do solo em (x, y) por interpolacao bilinear; `default` fora da grade ou em buraco (None)."""
    if not hm:
        return default
    fx = (x - hm["x0"]) / hm["step"]
    fy = (y - hm["y0"]) / hm["step"]
    i, j = int(math.floor(fx)), int(math.floor(fy))
    if i < 0 or j < 0 or i + 1 >= hm["nx"] or j + 1 >= hm["ny"]:
        return default
    z = hm["z"]
    nx = hm["nx"]
    q = (z[j * nx + i], z[j * nx + i + 1], z[(j + 1) * nx + i], z[(j + 1) * nx + i + 1])
    if any(v is None for v in q):
        return default
    tx, ty = fx - i, fy - j
    return (q[0] * (1 - tx) + q[1] * tx) * (1 - ty) + (q[2] * (1 - tx) + q[3] * tx) * ty


# ----------------------------------------------------------------- amostragem
@dataclass(frozen=True)
class ZonePoint:
    x: float
    y: float
    z: float
    zone: str

    @property
    def xyz(self) -> tuple[float, float, float]:
        return (self.x, self.y, self.z)


def _valid_zones(zones: Sequence[dict] | None) -> list[dict]:
    out = []
    for i, z in enumerate(zones or []):
        xs, ys = z.get("x"), z.get("y")
        if not xs or not ys or len(xs) != 2 or len(ys) != 2:
            continue
        out.append({"name": str(z.get("name") or f"zona_{i + 1}"),
                    "x": (float(min(xs)), float(max(xs))), "y": (float(min(ys)), float(max(ys)))})
    return out


def sample_zone_points(
    zones: Sequence[dict] | None,
    n: int,
    rng: random.Random,
    hm: dict | None,
    *,
    min_distance_m: float = 2.0,
    default_z: float = 0.0,
    z_min: float | None = None,
    z_max: float | None = None,
    avoid: Sequence[tuple[float, float, float]] | None = None,
) -> list[ZonePoint]:
    """Ate n pontos nas zonas (caixas x/y em metros), z do heightmap, com distancia minima.

    As zonas sao percorridas em rodizio (cada zona recebe gente) e, se o rodizio
    nao fechar (zona pequena, filtro de z), ao acaso. Os filtros z_min/z_max so
    valem com heightmap (descartam buracos e o topo do bloco). Deterministico
    para o mesmo rng.
    """
    zs = _valid_zones(zones)
    if n <= 0 or not zs:
        return []
    pts: list[ZonePoint] = []
    taken: list[tuple[float, float]] = [(p[0], p[1]) for p in (avoid or [])]
    attempts = 0
    max_attempts = n * 500
    while len(pts) < n and attempts < max_attempts:
        attempts += 1
        zone = zs[len(pts) % len(zs)] if attempts <= n * 50 else rng.choice(zs)
        x = rng.uniform(*zone["x"])
        y = rng.uniform(*zone["y"])
        if any(math.hypot(x - px, y - py) < min_distance_m for px, py in taken):
            continue
        z = terrain_z(hm, x, y, default_z)
        if hm is not None and z_min is not None and z < z_min:
            continue
        if hm is not None and z_max is not None and z > z_max:
            continue
        pts.append(ZonePoint(x, y, z, zone["name"]))
        taken.append((x, y))
    return pts


# ------------------------------------------------------------------ pedestres
@dataclass(frozen=True)
class PedestrianSpawn:
    indice: int            # 1-based; casa com pedestrians_<indice-1> do IRA
    x: float
    y: float
    z: float
    yaw_deg: float
    zone: str


@dataclass
class PedestrianPlan:
    count: int
    seed: int | None
    spawns: list[PedestrianSpawn] = field(default_factory=list)
    asset_exclude: tuple[str, ...] = DEFAULT_PEDESTRIAN_ASSET_EXCLUDE
    zones_used: int = 0

    @property
    def complete(self) -> bool:
        return len(self.spawns) >= self.count


def plan_pedestrians(people_cfg: dict, hm: dict | None) -> PedestrianPlan:
    """Posicoes/orientacoes de spawn dos pedestres IRA a partir de people.* do sim.yaml."""
    count = int(people_cfg.get("count", 10) or 0)
    seed = people_cfg.get("seed")
    seed = int(seed) if seed is not None else None
    excl = people_cfg.get("asset_exclude")
    exclude = tuple(str(e) for e in excl) if excl is not None else DEFAULT_PEDESTRIAN_ASSET_EXCLUDE
    plan = PedestrianPlan(count=count, seed=seed, asset_exclude=exclude)
    zones = _valid_zones(people_cfg.get("spawn_zones"))
    if count <= 0 or not zones:
        return plan
    rng = random.Random(seed if seed is not None else 7)
    pts = sample_zone_points(zones, count, rng, hm,
                             min_distance_m=float(people_cfg.get("min_distance_m", 2.0)),
                             default_z=float(people_cfg.get("z", 0.0)))
    yaws = [rng.uniform(0.0, 360.0) for _ in pts]
    plan.spawns = [PedestrianSpawn(i, round(p.x, 2), round(p.y, 2), round(p.z, 2), round(yaw, 1), p.zone)
                   for i, (p, yaw) in enumerate(zip(pts, yaws), start=1)]
    plan.zones_used = len(zones)
    return plan


def apply_pedestrian_plan(ira_cfg: dict, plan: PedestrianPlan, base_stage: str) -> dict:
    """Preenche o template do IRA (chave isaacsim.replicator.agent) com o plano; devolve o dict."""
    ira = ira_cfg["isaacsim.replicator.agent"]
    ira.setdefault("environment", {})["base_stage_asset_path"] = str(base_stage)
    group = next(iter(ira["character"]["groups"].values()))
    group["num"] = plan.count
    if plan.seed is not None:
        ira["seed"] = plan.seed & 0xFFFFFFFF  # senao o IRA usa o relogio
    if plan.spawns:
        group["spawn_positions"] = [(s.x, s.y, s.z) for s in plan.spawns]
        group["spawn_orientations"] = [s.yaw_deg for s in plan.spawns]
    return ira_cfg


# -------------------------------------------------------------------- vitimas
@dataclass(frozen=True)
class VictimSpec:
    prim: str
    asset_rel_path: str
    x: float
    y: float
    z: float
    pose: str                    # "deitada" | "em_pe"
    yaw_deg: float
    zone: str

    @property
    def position(self) -> tuple[float, float, float]:
        return (self.x, self.y, self.z)

    @property
    def rotate_xyz_deg(self) -> tuple[float, float, float]:
        # deitada: 90 graus em X (de costas) + yaw; em_pe: so yaw
        return (90.0, 0.0, self.yaw_deg) if self.pose == "deitada" else (0.0, 0.0, self.yaw_deg)

    @property
    def asset_name(self) -> str:
        return self.asset_rel_path.rsplit("/", 1)[-1]


def plan_victims(people_cfg: dict, hm: dict | None,
                 avoid: Sequence[tuple[float, float, float]] | None = None) -> list[VictimSpec]:
    """Vitimas estaticas de people.victims: zonas da catastrofe, z do heightmap, assets em rodizio."""
    vic = people_cfg.get("victims") or {}
    count = int(vic.get("count", 0) or 0)
    zones = _valid_zones(vic.get("zones"))
    if count <= 0 or not zones:
        return []
    rng = random.Random(int(vic.get("seed", 7)))
    assets = [str(a) for a in (vic.get("assets") or [])]
    if not assets:
        single = vic.get("asset_rel_path")
        assets = [str(single)] if single else list(DEFAULT_VICTIM_ASSETS)
    pose = str(vic.get("pose", "deitada")).strip().lower()
    if pose not in ("deitada", "em_pe"):
        raise ValueError(f"people.victims.pose invalida: {pose!r} (use deitada | em_pe)")
    z_off = float(vic.get("z_offset_m", 0.0))
    pts = sample_zone_points(
        zones, count, rng, hm,
        min_distance_m=float(vic.get("min_distance_m", 3.0)),
        default_z=float(people_cfg.get("z", 0.0)),
        z_min=float(vic.get("min_z_m", -1.0)), z_max=float(vic.get("max_z_m", 6.0)),
        avoid=avoid,
    )
    return [
        VictimSpec(prim=f"/World/Victims/victim_{i}", asset_rel_path=assets[(i - 1) % len(assets)],
                   x=p.x, y=p.y, z=p.z + z_off, pose=pose, yaw_deg=round(rng.uniform(0.0, 360.0), 1), zone=p.zone)
        for i, p in enumerate(pts, start=1)
    ]


# --------------------------------------------------------------- ground truth
def ground_truth_payload(
    config: dict,
    victims: Sequence[VictimSpec],
    pedestrians: Sequence[PedestrianSpawn],
    static_people: Sequence[tuple[float, float, float]] = (),
    *,
    now: datetime | None = None,
) -> dict[str, Any]:
    """Esquema do ground_truth_<seed>.json (compativel com run_manifest.pessoas_do_ground_truth).

    seed = people.victims.seed quando ha vitimas (cenario de deslizamento), senao people.seed.
    """
    people_cfg = config.get("people", {}) or {}
    world_cfg = config.get("world", {}) or {}
    vic = people_cfg.get("victims") or {}
    seed = vic.get("seed") if victims else people_cfg.get("seed", vic.get("seed", 0))
    ts = (now or datetime.now(timezone.utc).astimezone()).isoformat(timespec="seconds")
    drones = config.get("drones") or [{}]
    return {
        "schema": GROUND_TRUTH_SCHEMA,
        "seed": int(seed or 0),
        "gerado_em": ts,
        "terrain": str(world_cfg.get("terrain", "")),
        "frame": "mundo do Isaac (= frame local do PX4 com o drone na origem)",
        "victims": [
            {"prim": v.prim, "x": round(v.x, 3), "y": round(v.y, 3), "z": round(v.z, 3), "classe": "vitima",
             "asset": v.asset_name, "pose": v.pose, "yaw_deg": v.yaw_deg, "zona": v.zone}
            for v in victims
        ],
        "pedestrians_spawn": [{**asdict(p), "classe": "pedestre"} for p in pedestrians],
        "people_static": [
            {"prim": f"/World/People/person_{i}", "x": round(x, 3), "y": round(y, 3), "z": round(z, 3)}
            for i, (x, y, z) in enumerate(static_people, start=1)
        ],
        "people_animated_count": int(people_cfg.get("count", 0) or 0) if bool(people_cfg.get("animated", False)) else 0,
        "drone_spawn": list(drones[0].get("position", [0.0, 0.0, 0.0])),
    }


def ground_truth_path(out_dir: Path | str, payload: dict[str, Any]) -> Path:
    return Path(out_dir) / f"ground_truth_{int(payload.get('seed', 0))}.json"
