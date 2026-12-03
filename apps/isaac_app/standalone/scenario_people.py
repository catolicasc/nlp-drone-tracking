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
  as vitimas, por NOME EXATO (``<pasta>/<arquivo>.usd`` relativo a
  ``Isaac/People/Characters/``), nunca por substring da URL (issue #47).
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
from typing import Any, Callable, Sequence

GROUND_TRUTH_SCHEMA = 2

CHARACTERS_PREFIX = "People/Characters/"

DEFAULT_VICTIM_ASSETS: tuple[str, ...] = (
    "People/Characters/F_Medical_01/F_Medical_01.usd",
    "People/Characters/M_Medical_01/M_Medical_01.usd",
    "People/Characters/F_Business_02/F_Business_02.usd",
)

# Rigs de demonstracao que o proprio IRA ja exclui por padrao (extension.toml): so o nome do arquivo.
DEMO_RIG_ASSETS: tuple[str, ...] = ("biped_demo_meters.usd", "Biped_Setup.usd")

_USD_EXT = (".usd", ".usda", ".usdc")


def normalize_asset_name(entry: Any) -> str:
    """Nome exato de um asset de personagem: ``<pasta>/<arquivo>.usd`` (ou so ``<arquivo>.usd``) relativo
    a ``Isaac/People/Characters/``. Aceita o prefixo ``People/Characters/``. Substring solta
    (``Medical``) e erro de configuracao: ela excluiria qualquer URL que a contenha."""
    e = str(entry).strip().replace("\\", "/")
    if e.startswith("Isaac/"):
        e = e[len("Isaac/"):]
    if e.startswith(CHARACTERS_PREFIX):
        e = e[len(CHARACTERS_PREFIX):]
    partes = e.split("/")
    if (not e or any(p in ("", ".", "..") for p in partes) or len(partes) > 2 or not e.lower().endswith(_USD_EXT)
            or any(c in e for c in "*?[]")):
        raise ValueError(
            f"people.asset_exclude: {entry!r} nao e o nome exato de um asset (use '<pasta>/<arquivo>.usd' "
            f"relativo a Isaac/People/Characters/, ex.: F_Medical_01/F_Medical_01.usd)"
        )
    return e


def victim_assets(people_cfg: dict) -> list[str]:
    """Assets (relativos a Isaac/) das vitimas: `victims.assets` > `victims.asset_rel_path` > padrao."""
    vic = people_cfg.get("victims") or {}
    assets = [str(a) for a in (vic.get("assets") or [])]
    if not assets:
        single = vic.get("asset_rel_path")
        assets = [str(single)] if single else list(DEFAULT_VICTIM_ASSETS)
    return assets


def default_asset_exclude(people_cfg: dict | None = None) -> tuple[str, ...]:
    """Padrao: os assets reservados as vitimas configuradas (ou os padrao) + os rigs de demonstracao."""
    return tuple(dict.fromkeys([*(normalize_asset_name(a) for a in victim_assets(people_cfg or {})),
                                *DEMO_RIG_ASSETS]))


def ira_exclude_needles(names: Sequence[str]) -> list[str]:
    """Agulhas para `/ext/isaacsim.replicator.agent/character_asset_exclude`: o IRA testa `agulha in url`.
    O '/' inicial ancora o nome no limite de um componente do caminho (``/Medical_01.usd`` nao casa com
    ``F_Medical_01.usd``; ``Medical`` solto casaria com qualquer diretorio ou arquivo)."""
    return ["/" + normalize_asset_name(n) for n in names]


def ira_excludes(url: str, needles: Sequence[str]) -> bool:
    """Reproduz o filtro do IRA 1.7.10 (`character_loader.py`: `any(e in url for e in exclude_list)`)."""
    return any(n in url for n in needles)


# Mantido por compatibilidade: padrao sem configuracao de vitimas.
DEFAULT_PEDESTRIAN_ASSET_EXCLUDE: tuple[str, ...] = default_asset_exclude({})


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
    asset_exclude: tuple[str, ...] = DEFAULT_PEDESTRIAN_ASSET_EXCLUDE   # nomes exatos (pasta/arquivo.usd)
    zones_used: int = 0
    ira_exclude: tuple[str, ...] = ()   # agulhas `in url` para o setting do IRA (ira_exclude_needles)

    @property
    def complete(self) -> bool:
        return len(self.spawns) >= self.count


def plan_pedestrians(people_cfg: dict, hm: dict | None) -> PedestrianPlan:
    """Posicoes/orientacoes de spawn dos pedestres IRA a partir de people.* do sim.yaml."""
    count = int(people_cfg.get("count", 10) or 0)
    seed = people_cfg.get("seed")
    seed = int(seed) if seed is not None else None
    excl = people_cfg.get("asset_exclude")
    exclude = (tuple(dict.fromkeys(normalize_asset_name(e) for e in excl)) if excl is not None
               else default_asset_exclude(people_cfg))
    plan = PedestrianPlan(count=count, seed=seed, asset_exclude=exclude)
    plan.ira_exclude = tuple(ira_exclude_needles(exclude))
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


# ------------------------------------------------- pedestres efetivamente compostos
IRA_CHARACTERS_ROOT = "/World/Characters"
IRA_GROUP_NAME = "pedestrians"


def pedestrian_prim_path(index0: int, group: str = IRA_GROUP_NAME, root: str = IRA_CHARACTERS_ROOT) -> str:
    """Prim da instancia `index0` (0-based) do IRA 1.7.10: `<root>/<grupo>/<grupo>_<i>`
    (`CharacterLoader.get_character_instance_prim_path`). O spawn planejado `indice` (1-based) e a
    instancia `indice - 1`."""
    return f"{root}/{group}/{group}_{int(index0)}"


@dataclass
class PedestrianCensus:
    """Pedestres IRA PEDIDOS x COMPOSTOS no stage (o setup do IRA termina "bem" com menos personagens)."""
    pedidos: int
    caminhos: dict[int, str] = field(default_factory=dict)   # indice 1-based -> prim com UsdSkel.Root

    @property
    def efetivos(self) -> int:
        return len(self.caminhos)

    @property
    def faltantes(self) -> list[int]:
        return [i for i in range(1, self.pedidos + 1) if i not in self.caminhos]

    @property
    def incompleto(self) -> bool:
        return self.efetivos < self.pedidos


def census_pedestrians(pedidos: int, tem_personagem: Callable[[str], bool], *, group: str = IRA_GROUP_NAME,
                       root: str = IRA_CHARACTERS_ROOT) -> PedestrianCensus:
    """Conta por IDENTIDADE (`pedestrians_i`) as instancias cujo prim tem um `UsdSkel.Root` (rig valido).
    `tem_personagem(prim_path)` e a consulta ao stage (main.py); aqui so a regra, testavel sem Isaac."""
    censo = PedestrianCensus(pedidos=max(int(pedidos), 0))
    for i0 in range(censo.pedidos):
        caminho = pedestrian_prim_path(i0, group, root)
        if tem_personagem(caminho):
            censo.caminhos[i0 + 1] = caminho
    return censo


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
    assets = victim_assets(people_cfg)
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
def victim_record(v: VictimSpec) -> dict[str, Any]:
    """Campos que o cenario acrescenta a uma vitima do ground truth (alem de prim/x/y/z)."""
    return {"classe": "vitima", "asset": v.asset_name, "pose": v.pose, "yaw_deg": v.yaw_deg, "zona": v.zone}


def pedestrian_records(spawns: Sequence[PedestrianSpawn]) -> list[dict[str, Any]]:
    """`pedestrians_spawn` do ground truth: onde cada pedestre IRA nasceu (eles andam; ver #36)."""
    return [{**asdict(p), "classe": "pedestre"} for p in spawns]


def enrich_ground_truth(payload: dict[str, Any], victims: Sequence[VictimSpec],
                        spawns: Sequence[PedestrianSpawn]) -> dict[str, Any]:
    """Completa o payload de v2_vlm_drone.ground_truth.montar_payload (proveniencia) com os
    metadados do cenario. `payload["victims"]` tem de estar na ordem de `victims` (mesma lista
    de prims validos que gerou as posicoes); so campos aditivos, o leitor ignora os que nao conhece.
    """
    recs = list(payload.get("victims") or [])
    if len(recs) != len(victims):
        raise ValueError(f"ground truth com {len(recs)} vitimas, plano com {len(victims)}")
    for rec, v in zip(recs, victims):
        if rec.get("prim") != v.prim:
            raise ValueError(f"ordem das vitimas divergente: {rec.get('prim')} != {v.prim}")
        rec.update(victim_record(v))
    payload["pedestrians_spawn"] = pedestrian_records(spawns)
    return payload
