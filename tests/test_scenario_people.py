"""Testes do planejamento de pessoas do cenario (puro, sem Isaac): pedestres IRA, vitimas, ground truth.

Roda em qualquer Python 3.10+: `python3 -m pytest tests/test_scenario_people.py -q`.
Issues #39 (todos nascem na origem) e #40 (vitimas deitadas e distintas) do repo pai.
"""

from __future__ import annotations

import math
import random
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "apps" / "isaac_app" / "standalone"))

import scenario_people as sp  # noqa: E402

TERRAIN_DIR = ROOT / "apps" / "isaac_app" / "standalone" / "assets" / "terrains" / "cenario_deslizamento"


def heightmap_sintetico(nx: int = 11, ny: int = 11, step: float = 1.0) -> dict:
    """Plano inclinado z = 0.5*x (x em [0, 10]), com um buraco (None) em (5, 5)."""
    z = []
    for j in range(ny):
        for i in range(nx):
            z.append(None if (i, j) == (5, 5) else 0.5 * i * step)
    return {"x0": 0.0, "y0": 0.0, "step": step, "nx": nx, "ny": ny, "z": z}


# ----------------------------------------------------------------- heightmap
def test_terrain_z_interpola_bilinear_e_respeita_bordas():
    hm = heightmap_sintetico()
    assert sp.terrain_z(hm, 4.0, 2.0) == pytest.approx(2.0)
    assert sp.terrain_z(hm, 4.5, 2.3) == pytest.approx(2.25)
    assert sp.terrain_z(hm, -1.0, 2.0, default=-9.0) == -9.0      # fora da grade
    assert sp.terrain_z(hm, 5.2, 5.2, default=-9.0) == -9.0       # celula com buraco
    assert sp.terrain_z(None, 1.0, 1.0, default=0.3) == 0.3


def test_load_heightmap_valida_campos(tmp_path):
    bad = tmp_path / "heightmap.json"
    bad.write_text('{"x0": 0}', encoding="utf-8")
    with pytest.raises(ValueError):
        sp.load_heightmap(bad)
    assert sp.load_heightmap(tmp_path / "nao_existe.json") is None


@pytest.mark.skipif(not (TERRAIN_DIR / "heightmap.json").exists(), reason="terreno nao gerado")
def test_heightmap_real_da_encosta_sobe_para_x_positivo():
    hm = sp.load_heightmap(TERRAIN_DIR / "heightmap.json")
    assert sp.terrain_z(hm, 20.0, 0.0) > sp.terrain_z(hm, 0.0, 0.0) + 1.0


# ---------------------------------------------------------------- amostragem
def test_sample_zone_points_rodizio_distancia_e_filtro_z():
    hm = heightmap_sintetico()
    zones = [{"name": "baixa", "x": [0, 2], "y": [0, 10]}, {"name": "alta", "x": [8, 10], "y": [0, 10]}]
    pts = sp.sample_zone_points(zones, 6, random.Random(1), hm, min_distance_m=1.5)
    assert len(pts) == 6
    assert [p.zone for p in pts] == ["baixa", "alta"] * 3          # rodizio entre zonas
    for a in pts:
        for b in pts:
            if a is not b:
                assert math.hypot(a.x - b.x, a.y - b.y) >= 1.5
    assert all(p.z == pytest.approx(0.5 * p.x) for p in pts)        # z vem do heightmap

    so_baixo = sp.sample_zone_points(zones, 4, random.Random(1), hm, min_distance_m=0.0, z_max=1.5)
    assert so_baixo and all(p.zone == "baixa" for p in so_baixo)   # 'alta' (z>=4) descartada


def test_sample_zone_points_e_deterministico_e_evita_pontos_ocupados():
    zones = [{"name": "a", "x": [-5, 5], "y": [-5, 5]}]
    p1 = sp.sample_zone_points(zones, 5, random.Random(7), None, min_distance_m=1.0)
    p2 = sp.sample_zone_points(zones, 5, random.Random(7), None, min_distance_m=1.0)
    assert p1 == p2
    ocupado = [(0.0, 0.0, 0.0)]
    pts = sp.sample_zone_points(zones, 20, random.Random(3), None, min_distance_m=2.0, avoid=ocupado)
    assert all(math.hypot(p.x, p.y) >= 2.0 for p in pts)


def test_sample_zone_points_zona_invalida_ou_pequena():
    assert sp.sample_zone_points([{"name": "x", "x": [0], "y": [0, 1]}], 3, random.Random(0), None) == []
    assert sp.sample_zone_points([], 3, random.Random(0), None) == []
    minuscula = [{"name": "m", "x": [0, 0.1], "y": [0, 0.1]}]
    assert len(sp.sample_zone_points(minuscula, 5, random.Random(0), None, min_distance_m=2.0)) == 1


# ----------------------------------------------------------------- pedestres
POLICIA = "omniverse://srv/Library/Medical/Isaac/People/Characters/male_adult_police_04/male_adult_police_04.usd"
MEDICA = "https://cdn/Assets/Isaac/People/Characters/F_Medical_01/F_Medical_01.usd"
RIG = "https://cdn/Assets/Isaac/People/Characters/Biped_Setup/Biped_Setup.usd"

PEOPLE_CFG = {
    "count": 4, "seed": 7, "min_distance_m": 2.0, "animated": True, "z": 0.0,
    "spawn_zones": [{"name": "clareira", "x": [-12, 3], "y": [-12, 12]},
                    {"name": "estrada", "x": [-40, -8], "y": [-40, -36]}],
}


def test_plan_pedestrians_cobre_todos_com_seed_e_exclusao_padrao():
    plan = sp.plan_pedestrians(PEOPLE_CFG, None)
    assert plan.count == 4 and plan.seed == 7 and plan.complete
    assert [s.indice for s in plan.spawns] == [1, 2, 3, 4]
    assert {s.zone for s in plan.spawns} == {"clareira", "estrada"}
    assert all(0.0 <= s.yaw_deg < 360.0 for s in plan.spawns)
    assert "F_Medical_01/F_Medical_01.usd" in plan.asset_exclude and "F_Business_02/F_Business_02.usd" in plan.asset_exclude
    assert "Medical" not in plan.asset_exclude and "Biped_Setup.usd" in plan.asset_exclude   # nome exato, nao substring
    assert sp.plan_pedestrians(PEOPLE_CFG, None) == plan                # deterministico


def test_plan_pedestrians_sem_zonas_nao_quebra_e_exclusao_configuravel():
    cfg = {**PEOPLE_CFG, "spawn_zones": [], "asset_exclude": ["foo/foo.usd"]}
    plan = sp.plan_pedestrians(cfg, None)
    assert plan.spawns == [] and not plan.complete and plan.asset_exclude == ("foo/foo.usd",)
    assert plan.ira_exclude == ("/foo/foo.usd",)


def test_apply_pedestrian_plan_preenche_template_do_ira():
    template = {"isaacsim.replicator.agent": {"version": "1.6.0", "environment": {"base_stage_asset_path": ""},
                                              "character": {"groups": {"pedestrians": {"num": 10, "routines": []}}}}}
    plan = sp.plan_pedestrians(PEOPLE_CFG, None)
    out = sp.apply_pedestrian_plan(template, plan, "C:/x/ira_env.usda")
    ira = out["isaacsim.replicator.agent"]
    g = ira["character"]["groups"]["pedestrians"]
    assert ira["seed"] == 7 and ira["environment"]["base_stage_asset_path"] == "C:/x/ira_env.usda"
    assert g["num"] == 4 and len(g["spawn_positions"]) == 4 and len(g["spawn_orientations"]) == 4
    assert g["spawn_positions"][0] == (plan.spawns[0].x, plan.spawns[0].y, plan.spawns[0].z)


# ------------------------------------------------------------------- vitimas
VICTIMS_CFG = {
    "z": 0.0,
    "victims": {"count": 3, "seed": 7, "min_distance_m": 1.0, "pose": "deitada", "min_z_m": -1.0, "max_z_m": 9.0,
                "assets": ["People/Characters/F_Medical_01/F_Medical_01.usd",
                           "People/Characters/M_Medical_01/M_Medical_01.usd"],
                "zones": [{"name": "encosta", "x": [6, 10], "y": [0, 10]}]},
}


def test_plan_victims_deitadas_assets_em_rodizio_e_zona():
    hm = heightmap_sintetico()
    vs = sp.plan_victims(VICTIMS_CFG, hm)
    assert [v.prim for v in vs] == ["/World/Victims/victim_1", "/World/Victims/victim_2", "/World/Victims/victim_3"]
    assert [v.asset_name for v in vs] == ["F_Medical_01.usd", "M_Medical_01.usd", "F_Medical_01.usd"]
    assert all(v.pose == "deitada" and v.rotate_xyz_deg[:2] == (90.0, 0.0) and v.zone == "encosta" for v in vs)
    assert all(3.0 <= v.z <= 5.0 for v in vs)                           # z da encosta (0.5*x, x em [6,10])


def test_plan_victims_em_pe_offset_e_pose_invalida():
    cfg = {"victims": {**VICTIMS_CFG["victims"], "pose": "em_pe", "z_offset_m": 0.2, "count": 1}}
    v = sp.plan_victims(cfg, None)[0]
    assert v.rotate_xyz_deg[:2] == (0.0, 0.0) and v.z == pytest.approx(0.2)
    with pytest.raises(ValueError):
        sp.plan_victims({"victims": {**VICTIMS_CFG["victims"], "pose": "sentada"}}, None)
    assert sp.plan_victims({"victims": {"count": 0}}, None) == []


def test_plan_victims_evita_pedestres():
    plan = sp.plan_pedestrians({**PEOPLE_CFG, "spawn_zones": [{"name": "z", "x": [6, 10], "y": [0, 10]}]}, None)
    vs = sp.plan_victims({**VICTIMS_CFG, "victims": {**VICTIMS_CFG["victims"], "min_distance_m": 3.0}}, None,
                         avoid=[(s.x, s.y, s.z) for s in plan.spawns])
    for v in vs:
        assert all(math.hypot(v.x - s.x, v.y - s.y) >= 3.0 for s in plan.spawns)


# -------------------------------------------------------------- ground truth
def _gt_module():
    sys.path.insert(0, str(ROOT / "ros2_ws" / "src" / "v2_vlm_drone"))
    from v2_vlm_drone import ground_truth as gt
    from v2_vlm_drone import run_manifest as rm
    return gt, rm


def test_enrich_ground_truth_adiciona_metadados_e_mantem_compatibilidade_com_o_leitor():
    gt, rm = _gt_module()
    config = {"world": {"terrain": "cenario_deslizamento"}, "people": {**PEOPLE_CFG, **VICTIMS_CFG},
              "drones": [{"position": [0.0, 0.0, 0.2]}]}
    plan = sp.plan_pedestrians(config["people"], None)
    vs = sp.plan_victims(config["people"], None)
    payload = gt.montar_payload(people_cfg=config["people"], world_cfg=config["world"], drone_spawn=[0, 0, 0.2],
                                session_id="s1", vitimas=[v.position for v in vs], pessoas_estaticas=[],
                                vitimas_pedidas=3, pessoas_pedidas=0, ira_carregado=True, completo=True)
    out = sp.enrich_ground_truth(payload, vs, plan.spawns)
    assert out is payload and payload["seed"] == 7 and payload["seed_origem"] == "victims.seed"
    v0 = payload["victims"][0]
    assert v0["prim"] == "/World/Victims/victim_1" and v0["classe"] == "vitima" and v0["zona"] == "encosta"
    assert v0["asset"] == "F_Medical_01.usd" and v0["pose"] == "deitada" and v0["x"] == round(vs[0].x, 3)
    assert len(payload["pedestrians_spawn"]) == 4 and payload["pedestrians_spawn"][0]["classe"] == "pedestre"
    assert payload["pedestrians_spawn"][0]["zone"] in {"clareira", "estrada"}
    sessao = {"session_id": "s1", "completo": True}
    assert gt.validar(payload, seed=7, terrain="cenario_deslizamento", sessao=sessao) == ""      # leitor aceita
    assert len(rm.pessoas_do_ground_truth(payload)) == 3                           # so vitimas sao alvo


def test_enrich_ground_truth_recusa_payload_desalinhado():
    gt, _ = _gt_module()
    vs = sp.plan_victims(VICTIMS_CFG, None)
    payload = gt.montar_payload(people_cfg=VICTIMS_CFG, world_cfg={}, drone_spawn=None, session_id="s",
                                vitimas=[v.position for v in vs[:2]], pessoas_estaticas=[], completo=True)
    with pytest.raises(ValueError):
        sp.enrich_ground_truth(payload, vs, [])                                    # 2 no payload, 3 no plano
    payload = gt.montar_payload(people_cfg=VICTIMS_CFG, world_cfg={}, drone_spawn=None, session_id="s",
                                vitimas=[v.position for v in vs], pessoas_estaticas=[], completo=True)
    payload["victims"][1]["prim"] = "/World/Victims/victim_9"
    with pytest.raises(ValueError):
        sp.enrich_ground_truth(payload, vs, [])


# ------------------------------------------------------ #47 achado 4: exclusao por nome exato
def test_exclusao_exata_nao_pega_diretorio_pai_chamado_medical():
    """O substring 'Medical' excluia ate os assets de policia sob um diretorio pai Medical/."""
    plan = sp.plan_pedestrians(PEOPLE_CFG, None)
    assert sp.ira_excludes(POLICIA, ["Medical", "medical"]) is True            # comportamento antigo (o defeito)
    assert sp.ira_excludes(POLICIA, plan.ira_exclude) is False                 # agora: policia continua sorteavel
    assert sp.ira_excludes(MEDICA, plan.ira_exclude) is True                   # reservado as vitimas
    assert sp.ira_excludes(RIG, plan.ira_exclude) is True                      # rig de demonstracao pelo nome do arquivo
    assert sp.ira_excludes(MEDICA.replace("F_Medical_01.usd", "XF_Medical_01.usd"), plan.ira_exclude) is False


def test_exclusao_padrao_acompanha_os_assets_das_vitimas_configuradas():
    cfg = {**PEOPLE_CFG, **VICTIMS_CFG}
    plan = sp.plan_pedestrians(cfg, None)
    for a in VICTIMS_CFG["victims"]["assets"]:
        assert a.removeprefix("People/Characters/") in plan.asset_exclude


@pytest.mark.parametrize("entrada", ["Medical", "medical", "*.usd", "../x/y.usd", "a/b/c.usd", "F_Medical_01", "", "dir/"])
def test_exclusao_rejeita_substring_e_formas_nao_exatas(entrada):
    with pytest.raises(ValueError, match="nome exato"):
        sp.plan_pedestrians({**PEOPLE_CFG, "asset_exclude": [entrada]}, None)


def test_exclusao_aceita_prefixo_people_characters_e_normaliza():
    plan = sp.plan_pedestrians({**PEOPLE_CFG, "asset_exclude": ["People/Characters/Foo/foo.usd", "Foo/foo.usd"]}, None)
    assert plan.asset_exclude == ("Foo/foo.usd",)


# ------------------------------------------- #47 achado 4: contagem efetiva dos pedestres IRA
def test_censo_conta_por_identidade_so_instancias_com_rig():
    compostos = {sp.pedestrian_prim_path(i) for i in (0, 1, 3)}                # pedestrians_2 sem rig valido
    censo = sp.census_pedestrians(4, lambda p: p in compostos)
    assert (censo.pedidos, censo.efetivos) == (4, 3) and censo.incompleto
    assert censo.faltantes == [3] and censo.caminhos[1] == "/World/Characters/pedestrians/pedestrians_0"
    assert sp.census_pedestrians(4, lambda p: True).incompleto is False
    zero = sp.census_pedestrians(10, lambda p: False)                          # grupo sem asset: setup "termina bem"
    assert zero.efetivos == 0 and zero.faltantes == list(range(1, 11))


def test_gt_registra_pedidos_e_efetivos_de_pedestres_e_marca_incompleto():
    gt, rm = _gt_module()
    cfg = {**PEOPLE_CFG, **VICTIMS_CFG}
    vs = sp.plan_victims(cfg, None)
    payload = gt.montar_payload(people_cfg=cfg, world_cfg={"terrain": "cenario_deslizamento"}, drone_spawn=None,
                                session_id="s", vitimas=[v.position for v in vs], pessoas_estaticas=[],
                                vitimas_pedidas=3, ira_carregado=True, pedestres_pedidos=10, pedestres_efetivos=7,
                                completo=True)
    assert payload["people_animated_count"] == 7                               # nunca o pedido
    assert payload["spawn"]["pedestres_pedidos"] == 10 and payload["spawn"]["pedestres_efetivos"] == 7
    assert payload["spawn"]["incompleto"] is True and any("7 compostos de 10" in d for d in payload["spawn"]["diagnostico"])
    motivo = gt.validar(payload, seed=7, terrain="cenario_deslizamento", sessao={"session_id": "s", "completo": True})
    assert "spawn incompleto" in motivo and "7 compostos de 10" in motivo
    # zero pedestres reais: nao pode declarar a populacao inteira (people.count)
    zero = gt.montar_payload(people_cfg=cfg, world_cfg={"terrain": "cenario_deslizamento"}, drone_spawn=None,
                             session_id="s", vitimas=[v.position for v in vs], pessoas_estaticas=[],
                             vitimas_pedidas=3, ira_carregado=True, pedestres_pedidos=10, pedestres_efetivos=0,
                             completo=True)
    assert zero["people_animated_count"] == 0 and zero["spawn"]["incompleto"] is True
