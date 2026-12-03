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
import re
from dataclasses import asdict, dataclass, field
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Callable, Mapping, Sequence

# Contrato unico das seeds (issue #54 item 5; R2 do guard permite so contratos). O main.py poe o pacote no
# sys.path antes de importar este modulo; os testes, o tests/conftest.py.
from v2_vlm_drone import ground_truth as _gt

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


def exact_excludes(url: str, names: Sequence[str]) -> bool:
    """Semantica PRETENDIDA de `asset_exclude` (issue #54, item 4): a URL termina em `/<nome normalizado>`
    inteiro, ou seja, `F_Medical_01.usd` NAO exclui `F_Medical_01.usda`; para excluir os dois, liste os dois."""
    u = str(url).replace("\\", "/")
    return any(u.endswith("/" + normalize_asset_name(n)) or u == normalize_asset_name(n) for n in names)


IRA_ASSET_EXT = (".usd", ".usda")   # extensoes que o loader do IRA 1.7.10 considera personagem (nao `.backup`, texturas...)


def ira_eligible(url: str) -> bool:
    """O IRA so sorteia entradas `.usd`/`.usda`; `F_Medical_01.usd.backup`, `.png` e afins nao sao candidatos."""
    return str(url).lower().endswith(IRA_ASSET_EXT)


def ira_first_asset(folder_url: str, entries: Sequence[tuple[str, bool]]) -> str | None:
    """Reproduz a selecao do IRA 1.7.10 dentro de UMA subpasta de `Characters`.

    Fonte: `isaacsim.replicator.agent.core/scene_assembly/base_loader.py`, `_read_assets_from_directory` e
    `_find_first_asset_in_folder` (linhas ~208-302; chamado por `character_loader.py` ~410-414): o loader NAO e
    recursivo e devolve apenas o PRIMEIRO arquivo da subpasta cuja extensao (apos o ultimo ponto, minuscula) e `usd`
    ou `usda`, na ordem da listagem do `omni.client`; entradas que podem ter filhos (diretorios) sao puladas.
    So depois o filtro `character_asset_exclude` (substring) age sobre os assets assim escolhidos. Logo, so esse
    arquivo e candidato: um `.usda` listado depois do `.usd` (ou uma pasta chamada `X.usda`) nunca e sorteado.
    `entries` = pares `(relative_path, e_diretorio)` na ordem da listagem; devolve a URL ou None."""
    base = folder_url.rstrip("/")
    for nome, e_diretorio in entries:
        if e_diretorio:
            continue
        if ira_eligible(nome):
            return f"{base}/{nome}"
    return None


def ira_subfolders(entries: Sequence[tuple[str, bool]]) -> list[str]:
    """Reproduz `_get_subdirectories` do IRA 1.7.10 (`base_loader.py` ~252-266) sobre a RAIZ de `Characters`: so as
    entradas que podem ter filhos (`CAN_HAVE_CHILDREN`) e cujo nome NAO comeca com ponto; arquivos soltos e pastas
    ocultas (`.hidden/`) nao entram. `entries` = pares `(relative_path, e_diretorio)` na ordem da listagem."""
    nomes = (n.strip("/") for n, e_dir in entries if e_dir)
    return [n for n in nomes if n and not n.startswith(".")]


def ira_selected_assets(root_url: str, listar: Callable[[str], Sequence[tuple[str, bool]]]) -> list[str]:
    """Os assets que o IRA realmente sorteia: um por subpasta valida da raiz (`ira_subfolders`), o primeiro
    `.usd`/`.usda` dela (`ira_first_asset`). `listar(url)` devolve `(relative_path, e_diretorio)` na ordem do
    `omni.client`; so a guarda do app passa o listador real (esta funcao e pura)."""
    raiz = root_url.rstrip("/")
    urls: list[str] = []
    for pasta in ira_subfolders(listar(raiz)):
        escolhido = ira_first_asset(f"{raiz}/{pasta}", listar(f"{raiz}/{pasta}"))
        if escolhido:
            urls.append(escolhido)
    return urls


def needle_collisions(urls: Sequence[str], names: Sequence[str]) -> list[str]:
    """`urls` = os assets que o IRA realmente seleciona (um por subpasta, ver `ira_first_asset`). Candidatos ELEGIVEIS que o filtro `agulha in url` excluiria SEM serem o asset exato pedido (ex.: a
    agulha `/F_Medical_01.usd` casa com `.../F_Medical_01.usda`, que o IRA tambem sorteia). Como o filtro do IRA
    e por substring e nao da para ancorar o fim, o app confere a lista de candidatos e aborta se houver colisao
    (o usuario lista ambos). Entradas inelegiveis (`.usd.backup`) nunca bloqueiam o boot (issue #59, item 4)."""
    needles = ira_exclude_needles(names)
    return [u for u in urls if ira_eligible(u) and ira_excludes(u, needles) and not exact_excludes(u, names)]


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


def terrain_z(hm: dict | None, x: float, y: float, default: float | None = 0.0) -> float | None:
    """Altura do solo em (x, y) por interpolacao bilinear.

    Sem heightmap devolve `default` (o modo explicito sem mapa: `people.z`). COM heightmap, celula invalida
    (buraco = None, ou fora da grade) devolve `None`: a amostra e invalida e NAO cai em `default`
    (issue #49: `default_z=0.0` passava pelo filtro de z e punha uma vitima a z=0 sobre um buraco).
    """
    if not hm:
        return default
    fx = (x - hm["x0"]) / hm["step"]
    fy = (y - hm["y0"]) / hm["step"]
    i, j = int(math.floor(fx)), int(math.floor(fy))
    if i < 0 or j < 0 or i + 1 >= hm["nx"] or j + 1 >= hm["ny"]:
        return None
    z = hm["z"]
    nx = hm["nx"]
    q = (z[j * nx + i], z[j * nx + i + 1], z[(j + 1) * nx + i], z[(j + 1) * nx + i + 1])
    if any(v is None for v in q):
        return None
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
    avisos: list[str] | None = None,
    decimals: int | None = None,
) -> list[ZonePoint]:
    """Ate n pontos nas zonas (caixas x/y em metros), z do heightmap, com distancia minima.

    As zonas sao percorridas em rodizio (cada zona recebe gente) e, se o rodizio
    nao fechar (zona pequena, filtro de z), ao acaso. Os filtros z_min/z_max so
    valem com heightmap (descartam o topo do bloco) e comparam o z JA arredondado por `decimals`. Com heightmap, ponto sobre celula sem altura
    valida (buraco ou fora da grade) e REJEITADO, nunca resolvido por `default_z` (que so vale sem
    heightmap). Deterministico para o mesmo rng. `avisos` recebe uma linha por zona com rejeicoes por
    heightmap invalido e uma se faltaram pontos. `decimals` (issue #54, item 7): arredonda x, y e z ANTES de
    validar (zona, celula do heightmap e filtros z_min/z_max), para que o ponto enviado ao IRA e o validado
    sejam o mesmo (um x=0,997 valido que vira 1,00 pode cair na celula invalida do buraco ao lado; um z=1,504
    que vira 1,50 passa de z_max=1,50); pontos que saem da zona ao arredondar sao rejeitados.
    """
    zs = _valid_zones(zones)
    if n <= 0 or not zs:
        return []
    pts: list[ZonePoint] = []
    taken: list[tuple[float, float]] = [(p[0], p[1]) for p in (avoid or [])]
    sem_altura: dict[str, int] = {}
    attempts = 0
    max_attempts = n * 500
    while len(pts) < n and attempts < max_attempts:
        attempts += 1
        zone = zs[len(pts) % len(zs)] if attempts <= n * 50 else rng.choice(zs)
        x = rng.uniform(*zone["x"])
        y = rng.uniform(*zone["y"])
        if decimals is not None:
            x, y = round(x, decimals), round(y, decimals)
            if not (zone["x"][0] <= x <= zone["x"][1] and zone["y"][0] <= y <= zone["y"][1]):
                continue
        if any(math.hypot(x - px, y - py) < min_distance_m for px, py in taken):
            continue
        z = terrain_z(hm, x, y, default_z)
        if z is None:  # heightmap sem altura valida neste ponto
            sem_altura[zone["name"]] = sem_altura.get(zone["name"], 0) + 1
            continue
        if decimals is not None:
            z = round(z, decimals)  # valida o z FINAL (o enviado ao IRA), como x/y acima
        if hm is not None and z_min is not None and z < z_min:
            continue
        if hm is not None and z_max is not None and z > z_max:
            continue
        pts.append(ZonePoint(x, y, z, zone["name"]))
        taken.append((x, y))
    if avisos is not None:
        for nome, k in sem_altura.items():
            avisos.append(f"zona '{nome}': {k} amostra(s) rejeitada(s) por celula sem altura valida no heightmap "
                          "(buraco ou fora da grade)")
        if len(pts) < n:
            avisos.append(f"{len(pts)} ponto(s) de {n} pedidos nas zonas")
    return pts


def plan_static_people(
    n: int, min_distance_m: float, half_extent_m: float, center_xy: tuple[float, float], z: float,
    rng: random.Random,
) -> tuple[list[tuple[float, float, float]], float]:
    """Posicoes das pessoas ESTATICAS (cenario plano) numa caixa centrada, com `rng` LOCAL (`random.Random(seed)`):
    nunca o RNG global, que qualquer outro codigo do processo consome (issue #49). Relaxa `min_distance_m`
    (x0,9) ate caber; ultimo recurso sem distancia. Retorna (posicoes, distancia minima efetivamente usada)."""
    half = max(1.0, float(half_extent_m))
    cx, cy = float(center_xy[0]), float(center_xy[1])
    z = float(z)

    def sample(min_d: float) -> list[tuple[float, float, float]]:
        positions: list[tuple[float, float, float]] = []
        max_attempts = max(4000, n * 800)
        attempts = 0
        while len(positions) < n and attempts < max_attempts:
            attempts += 1
            x = rng.uniform(cx - half, cx + half)
            y = rng.uniform(cy - half, cy + half)
            if min_d > 0.0 and any(math.hypot(x - px, y - py) < min_d for px, py, _ in positions):
                continue
            positions.append((float(x), float(y), z))
        return positions

    min_d = max(0.0, float(min_distance_m))
    positions = sample(min_d)
    while len(positions) < n and min_d > 0.0:
        min_d = max(0.0, min_d * 0.9)
        positions = sample(min_d)
    if len(positions) < n:
        positions, min_d = sample(0.0), 0.0
    return positions, min_d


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
    avisos: list[str] = field(default_factory=list)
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
    rng = random.Random(_gt.seed_pedestres_plano(people_cfg))
    pts = sample_zone_points(zones, count, rng, hm,
                             min_distance_m=float(people_cfg.get("min_distance_m", 2.0)),
                             default_z=float(people_cfg.get("z", 0.0)), avisos=plan.avisos,
                             decimals=2)  # o ponto validado = o ponto enviado ao IRA (arredondado)
    yaws = [rng.uniform(0.0, 360.0) for _ in pts]
    plan.spawns = [PedestrianSpawn(i, p.x, p.y, p.z, round(yaw, 1), p.zone)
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
    caminhos: dict[int, str] = field(default_factory=dict)   # indice 1-based -> prim da INSTANCIA (devolvido pelo censo)
    rigs: dict[int, str] = field(default_factory=dict)       # indice 1-based -> prim do rig (UsdSkel.Root) que o Fabric move
    group: str = IRA_GROUP_NAME                              # nome do grupo no template do IRA (pode ser renomeado)
    root: str = IRA_CHARACTERS_ROOT

    @property
    def efetivos(self) -> int:
        return len(self.caminhos)

    @property
    def faltantes(self) -> list[int]:
        return [i for i in range(1, self.pedidos + 1) if i not in self.caminhos]

    @property
    def incompleto(self) -> bool:
        return self.efetivos < self.pedidos


def census_pedestrians(pedidos: int, rig_de: Callable[[str], str | None], *, group: str = IRA_GROUP_NAME,
                       root: str = IRA_CHARACTERS_ROOT) -> PedestrianCensus:
    """Conta por IDENTIDADE (`<grupo>_i`) as instancias cujo prim tem um `UsdSkel.Root` (rig valido).
    `rig_de(prim_path)` e a consulta ao stage (main.py): devolve o CAMINHO do rig (o `UsdSkel.Root`, a propria
    instancia ou um descendente, que o Fabric desloca) ou None se a instancia nao tem rig. O censo guarda os
    dois caminhos e o nome do grupo; o resto do codigo usa estes caminhos, nunca o padrao reconstruido (issue #54)."""
    censo = PedestrianCensus(pedidos=max(int(pedidos), 0), group=group, root=root)
    for i0 in range(censo.pedidos):
        caminho = pedestrian_prim_path(i0, group, root)
        rig = rig_de(caminho)
        if rig:
            censo.caminhos[i0 + 1] = caminho
            censo.rigs[i0 + 1] = rig
    return censo


def ira_character_root(ira_data: Mapping[str, Any] | None) -> str:
    """Raiz dos personagens no stage: `character.root_prim_path` do template do IRA (padrao `/World/Characters`).
    O censo e o diagnostico usam esta raiz, nao a constante (issue #59, item 6)."""
    ext = (ira_data or {}).get("isaacsim.replicator.agent") or {}
    raiz = str(((ext.get("character") or {}).get("root_prim_path")) or "").strip().rstrip("/")
    return raiz or IRA_CHARACTERS_ROOT


def rig_path_under(stage: Any, prim_path: str) -> str | None:
    """Caminho do 1o `UsdSkel.Root` sob a instancia (o rig que o Fabric move) ou None. Importa `pxr` so aqui."""
    from pxr import Usd, UsdSkel

    prim = stage.GetPrimAtPath(prim_path)
    if not prim or not prim.IsValid():
        return None
    return next((str(p.GetPath()) for p in Usd.PrimRange(prim) if p.IsA(UsdSkel.Root)), None)


def census_rigs(census: PedestrianCensus | None) -> list[tuple[int, str]]:
    """`(indice, rig)` dos pedestres compostos, pelos caminhos EXATOS do censo (um rig por instancia, mesmo que a
    instancia tenha outros `UsdSkel.Root`): e o que o diagnostico le, em vez de percorrer o stage (issue #59)."""
    return sorted(census.rigs.items()) if census is not None else []


def count_moved(motions: Sequence["PedestrianMotion"], limit_m: float = 1.0) -> int:
    """Pedestres que sairam mais de `limit_m` do ponto inicial efetivo (`d` desconhecido nao conta)."""
    return sum(1 for m in motions if m.deslocamento_m is not None and m.deslocamento_m > limit_m)


def pedestrian_index_from_path(prim_path: str, group: str = IRA_GROUP_NAME) -> int | None:
    """Indice do spawn planejado (1-based) a que um prim pertence, pela IDENTIDADE da instancia
    (`.../<grupo>/<grupo>_<i>/...`, `i` 0-based); None se o caminho nao e de um pedestre do grupo."""
    m = re.search(rf"/{re.escape(group)}_(\d+)(?:/|$)", str(prim_path))
    return int(m.group(1)) + 1 if m else None


def _xyz(p: Any) -> tuple[float, float, float] | None:
    try:
        v = (float(p[0]), float(p[1]), float(p[2]))
    except (TypeError, ValueError, IndexError, KeyError):
        return None
    return v if all(math.isfinite(c) for c in v) else None


def pedestrian_spawn_records(
    spawns: Sequence["PedestrianSpawn"],
    census: PedestrianCensus | None,
    read_position: Callable[[str], Any],
) -> list[dict[str, Any]]:
    """`pedestrians_spawn` do GT: por pedestre, o ponto PEDIDO (`pedido`, null se o IRA sorteou na NavMesh)
    e o EFETIVO (`efetivo`, lido do stage por caminho da instancia depois do ajuste do IRA a NavMesh e
    antes de o movimento comecar). `composto` = a instancia existe com rig (censo). `x, y, z` = o
    efetivo; so ha registro com posicao para instancia composta (nao composta: `x/y/z/efetivo = null`).
    `read_position(prim)` e a leitura do stage (main.py)."""
    por_indice = {s.indice: s for s in spawns}
    n = max(max(por_indice, default=0), census.pedidos if census is not None else 0)
    out: list[dict[str, Any]] = []
    for i in range(1, n + 1):
        s = por_indice.get(i)
        composto = bool(census is not None and i in census.caminhos)
        # Caminho DEVOLVIDO pelo censo (grupo renomeado no template continua lido) e posicao do RIG: e o prim que
        # o diagnostico e o Fabric movem; ler o Xform da instancia compararia origens diferentes (offset local).
        prim = census.caminhos[i] if composto else pedestrian_prim_path(
            i - 1, census.group if census is not None else IRA_GROUP_NAME,
            census.root if census is not None else IRA_CHARACTERS_ROOT)
        rig = census.rigs.get(i, prim) if composto else prim
        ef = _xyz(read_position(rig)) if composto else None
        if s is None and not composto:
            continue
        pedido = None if s is None else {"x": s.x, "y": s.y, "z": s.z}
        out.append({
            "indice": i, "prim": prim, "rig": rig if composto else None, "zone": s.zone if s else None, "yaw_deg": s.yaw_deg if s else None,
            "classe": "pedestre",
            "x": None if ef is None else round(ef[0], 3),
            "y": None if ef is None else round(ef[1], 3),
            "z": None if ef is None else round(ef[2], 3),
            "pedido": pedido,
            "efetivo": None if ef is None else {"x": round(ef[0], 3), "y": round(ef[1], 3), "z": round(ef[2], 3)},
            "composto": composto,
            "deslocamento_m": None if (ef is None or s is None) else round(math.hypot(ef[0] - s.x, ef[1] - s.y), 2),
        })
    return out


def effective_pedestrian_points(records: Sequence[dict[str, Any]]) -> list[tuple[float, float, float]]:
    """Pontos EFETIVOS (instancias compostas) para afastar as vitimas; pedestres nao compostos nao existem no stage."""
    pts = []
    for r in records:
        ef = r.get("efetivo")
        if isinstance(ef, dict) and r.get("composto"):
            p = _xyz((ef.get("x"), ef.get("y"), ef.get("z")))
            if p:
                pts.append(p)
    return pts


@dataclass(frozen=True)
class PedestrianMotion:
    prim: str
    indice: int | None            # spawn a que a instancia pertence (por identidade); None = caminho desconhecido
    x: float
    y: float
    inicial: tuple[float, float, float] | None
    deslocamento_m: float | None  # None se a instancia nao tem ponto inicial conhecido


def pedestrian_motion(
    current: Sequence[tuple[str, Any]],
    initial: Mapping[int, Any],
    group: str = IRA_GROUP_NAME,
) -> list[PedestrianMotion]:
    """Compara cada pedestre (por CAMINHO) com o seu proprio ponto inicial, nunca por ordinal da travessia:
    se o 1o rig faltar, os demais continuam comparados com o SEU spawn. `current` = [(prim, (x, y, z))];
    `initial` = {indice 1-based: (x, y, z)} (os efetivos de `pedestrian_spawn_records`)."""
    rows: list[PedestrianMotion] = []
    for prim, pos in current:
        cur = _xyz(pos)
        if cur is None:
            continue
        idx = pedestrian_index_from_path(prim, group)
        ini = _xyz(initial.get(idx)) if idx is not None and idx in initial else None
        d = None if ini is None else math.hypot(cur[0] - ini[0], cur[1] - ini[1])
        rows.append(PedestrianMotion(str(prim), idx, cur[0], cur[1], ini, d))
    return rows


# ------------------------------------------------- personagens compostos (vitimas e estaticas)
@dataclass(frozen=True)
class PrimReading:
    """O que o stage diz de um prim de pessoa DEPOIS do spawn (main.py monta com pxr; aqui so a regra)."""
    prim: str
    existe: bool = False
    geometria: str | None = None                        # caminho do 1o UsdSkel.Root/Mesh descendente
    mundo: tuple[float, float, float] | None = None     # ComputeLocalToWorldTransform(...).ExtractTranslation()

    @property
    def composto(self) -> bool:
        """Referencia que compos geometria: um Xform vazio (camada sem defaultPrim) NAO e uma pessoa."""
        return bool(self.existe and self.geometria and _xyz(self.mundo) is not None)

    def motivo_falha(self) -> str:
        if not self.existe:
            return "prim inexistente no stage"
        if not self.geometria:
            return "prim valido mas sem UsdSkel.Root/Mesh (referencia nao compos geometria)"
        return "posicao no mundo ilegivel"


def first_active_mesh(nodes: Any) -> str | None:
    """Caminho da 1a malha ATIVA entre `nodes` = iteravel de `(caminho, e_malha, ativo)` (regra pura da vitima
    composta, issue #54 item 2). `SkelRoot` sozinho NAO e geometria: um rig vazio, ou com a malha desativada
    pelo asset, nao fornece alvo a c01."""
    for caminho, e_malha, ativo in nodes:
        if e_malha and ativo:
            return str(caminho)
    return None


def read_prim(stage: Any, prim_path: str) -> PrimReading:
    """O que o stage diz de `prim_path` DEPOIS do spawn: existe, tem geometria composta (um `UsdGeom.Mesh` ATIVO
    descendente, inclusive sob o `SkelRoot` e atraves de instancias; um Xform vazio de camada sem defaultPrim ou
    um rig sem malha ativa nao contam) e a posicao no MUNDO (`ComputeLocalToWorldTransform`), nao a planejada
    (issues #48 e #54). Importa `pxr` so aqui (o resto do modulo e puro)."""
    from pxr import Usd, UsdGeom

    prim = stage.GetPrimAtPath(prim_path)
    if not prim or not prim.IsValid():
        return PrimReading(prim_path)
    geom = first_active_mesh(
        (str(p.GetPath()), p.IsA(UsdGeom.Mesh), p.IsActive())
        for p in Usd.PrimRange(prim, Usd.TraverseInstanceProxies())
    )
    t = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default()).ExtractTranslation()
    return PrimReading(prim_path, True, geom, (float(t[0]), float(t[1]), float(t[2])))


def composed_people(
    planned: Sequence[tuple[str, tuple[float, float, float]]],
    readings: Mapping[str, PrimReading],
) -> tuple[list[dict[str, Any]], list[str]]:
    """Registros so das pessoas COMPOSTAS, com o caminho original do prim (`victim_3` continua `victim_3` num
    spawn parcial), a posicao no MUNDO lida do stage (`x,y,z`) e o ponto planejado (`plano`). Devolve
    (registros, falhas) com uma linha por prim que nao compos geometria."""
    registros: list[dict[str, Any]] = []
    falhas: list[str] = []
    for prim, plano in planned:
        r = readings.get(prim)
        if r is None:
            falhas.append(f"{prim}: sem leitura do stage")
        elif not r.composto:
            falhas.append(f"{prim}: {r.motivo_falha()}")
        else:
            w = _xyz(r.mundo)
            registros.append({"prim": prim, "x": w[0], "y": w[1], "z": w[2], "geometria": r.geometria,
                              "plano": [float(plano[0]), float(plano[1]), float(plano[2])]})
    return registros, falhas


# ------------------------------------------------------------------ drone
@dataclass(frozen=True)
class DroneSpawn:
    position: tuple[float, float, float]     # posicao EFETIVA aplicada ao drone
    configured: tuple[float, float, float]
    ground: float | None = None              # altura do terreno sob o drone (None = sem ajuste)
    clearance: float = 0.0
    on_terrain: bool = False
    aviso: str = ""


def drone_spawn(drone_cfg: dict | None, hm: dict | None) -> DroneSpawn:
    """Posicao em que o drone NASCE: `drones[0].position` e, com `spawn_on_terrain` (padrao) e heightmap,
    z = altura do terreno + `spawn_clearance_m`. UNICO lugar que calcula isso: o spawn do Pegasus e o
    `drone_spawn` do ground truth usam o mesmo valor."""
    cfg = drone_cfg or {}
    cfgd = _xyz(cfg.get("position", (0.0, 0.0, 0.0))) or (0.0, 0.0, 0.0)
    if bool(cfg.get("spawn_on_terrain", True)) and hm:
        ground = terrain_z(hm, cfgd[0], cfgd[1], 0.0)
        clearance = float(cfg.get("spawn_clearance_m", 0.12))
        aviso = ""
        if ground is None:  # heightmap sem altura valida sob o drone: cai no plano de chao z=0 (DefaultGroundPlane)
            ground = 0.0
            aviso = f"heightmap sem altura valida em ({cfgd[0]:g}, {cfgd[1]:g}); spawn do drone sobre o plano z=0"
        return DroneSpawn((cfgd[0], cfgd[1], ground + clearance), cfgd, ground, clearance, True, aviso)
    return DroneSpawn(cfgd, cfgd)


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
                 avoid: Sequence[tuple[float, float, float]] | None = None,
                 avisos: list[str] | None = None) -> list[VictimSpec]:
    """Vitimas estaticas de people.victims: zonas da catastrofe, z do heightmap, assets em rodizio."""
    vic = people_cfg.get("victims") or {}
    count = int(vic.get("count", 0) or 0)
    zones = _valid_zones(vic.get("zones"))
    if count <= 0 or not zones:
        return []
    rng = random.Random(_gt.seed_vitimas(vic))  # `seed: null` = padrao, como no GT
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
        avoid=avoid, avisos=avisos,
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
    """Registro minimo (so o ponto PEDIDO, sem leitura do stage) por pedestre; o app usa
    `pedestrian_spawn_records`, que acrescenta o ponto efetivo."""
    return [{**asdict(p), "classe": "pedestre", "pedido": {"x": p.x, "y": p.y, "z": p.z}, "efetivo": None,
             "composto": None} for p in spawns]


def zone_radial_range(zone: dict, origin_xy: tuple[float, float] = (0.0, 0.0)) -> tuple[float, float]:
    """(menor, maior) distancia horizontal da `origin_xy` a uma zona (caixa x/y): o ponto da caixa mais perto
    (origem projetada na caixa) e o canto mais longe. Base da conferencia do anel de vitimas (issue #93)."""
    (x0, x1), (y0, y1) = zone["x"], zone["y"]
    ox, oy = origin_xy
    perto = math.hypot(min(max(ox, x0), x1) - ox, min(max(oy, y0), y1) - oy)
    longe = max(math.hypot(x - ox, y - oy) for x in (x0, x1) for y in (y0, y1))
    return perto, longe


def zones_outside_ring(zones: Sequence[dict] | None, ring_m: Sequence[float] | None,
                       origin_xy: tuple[float, float] = (0.0, 0.0)) -> list[str]:
    """Uma linha por zona que NAO cabe inteira no anel [min, max] m da decolagem (`scenario.victim_ring_m`);
    sem anel = []. Erro de projeto do cenario: a zona gera vitima fora do que o perfil promete."""
    if not ring_m:
        return []
    lo, hi = float(ring_m[0]), float(ring_m[1])
    out = []
    for z in _valid_zones(zones):
        perto, longe = zone_radial_range(z, origin_xy)
        if perto < lo - 1e-9 or longe > hi + 1e-9:
            out.append(f"zona '{z['name']}': distancia da decolagem {perto:.1f}-{longe:.1f} m fora do anel {lo:g}-{hi:g} m")
    return out


def victim_distances(victims: Sequence[dict[str, Any]], origin_xy: tuple[float, float]) -> dict[str, float]:
    """prim -> distancia horizontal (m) da decolagem, dos registros de vitima do GT (`prim`, `x`, `y`)."""
    return {str(v["prim"]): round(math.hypot(float(v["x"]) - origin_xy[0], float(v["y"]) - origin_xy[1]), 2)
            for v in victims if "prim" in v}


def perfil_cenario_gt(scenario_cfg: dict | None, dists: dict[str, float]) -> dict[str, Any]:
    """Bloco `perfil_cenario` do GT (aditivo): perfil, raio de voo, anel prometido e a distancia REAL de cada vitima
    composta; `fora_do_anel` lista as que ficaram fora (o spawn respeita zonas, mas a conferencia e do GT)."""
    scen = scenario_cfg or {}
    ring = scen.get("victim_ring_m")
    lo, hi = (float(ring[0]), float(ring[1])) if ring else (None, None)
    fora = sorted(p for p, d in dists.items() if ring and not (lo - 1e-9 <= d <= hi + 1e-9))
    return {"perfil": str(scen.get("profile") or "c01"), "raio_voo_m": float(scen.get("flight_radius_m", 15.0)),
            "anel_vitimas_m": [lo, hi] if ring else None, "dist_vitimas_decolagem_m": dict(sorted(dists.items())),
            "dist_min_m": min(dists.values()) if dists else None, "dist_max_m": max(dists.values()) if dists else None,
            "fora_do_anel": fora}


def enrich_ground_truth(payload: dict[str, Any], victims: Sequence[VictimSpec],
                        pedestrians: Sequence[Any], scenario_cfg: dict | None = None) -> dict[str, Any]:
    """Completa o payload de v2_vlm_drone.ground_truth.montar_payload (proveniencia) com os
    metadados do cenario. `victims` = o PLANO (todas as vitimas planejadas); cada registro do payload
    casa com o plano pelo CAMINHO do prim (`victim_3` continua `victim_3` num spawn parcial: so as
    compostas estao no payload). Prim do payload fora do plano = payload corrompido (ValueError).
    `pedestrians` = registros de `pedestrian_spawn_records` (ou `PedestrianSpawn`, so o ponto pedido).
    So campos aditivos; o leitor ignora os que nao conhece.
    """
    por_prim = {v.prim: v for v in victims}
    for rec in payload.get("victims") or []:
        v = por_prim.get(rec.get("prim"))
        if v is None:
            raise ValueError(f"vitima {rec.get('prim')} do ground truth nao esta no plano ({sorted(por_prim)})")
        rec.update(victim_record(v))
    payload["pedestrians_spawn"] = [
        r if isinstance(r, dict) else pedestrian_records([r])[0] for r in pedestrians
    ]
    drone = payload.get("drone_spawn") or [0.0, 0.0, 0.0]
    dists = victim_distances(payload.get("victims") or [], (float(drone[0]), float(drone[1])))
    for rec in payload.get("victims") or []:
        rec["dist_decolagem_m"] = dists.get(str(rec.get("prim")))
    payload["perfil_cenario"] = perfil_cenario_gt(scenario_cfg, dists)
    return payload
