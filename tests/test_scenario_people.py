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
    assert sp.terrain_z(hm, -1.0, 2.0, default=-9.0) is None     # fora da grade (COM heightmap: invalido, sem default)
    assert sp.terrain_z(hm, 5.2, 5.2, default=-9.0) is None      # celula com buraco
    assert sp.terrain_z(None, 1.0, 1.0, default=0.3) == 0.3      # sem heightmap vale o default (people.z)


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
HASH_CENA = "c" * 64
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
                                vitimas_pedidas=3, pessoas_pedidas=0, ira_carregado=True, cena_hash=HASH_CENA, completo=True)
    out = sp.enrich_ground_truth(payload, vs, plan.spawns)
    assert out is payload and payload["seed"] == 7 and payload["seed_origem"] == "victims.seed"
    v0 = payload["victims"][0]
    assert v0["prim"] == "/World/Victims/victim_1" and v0["classe"] == "vitima" and v0["zona"] == "encosta"
    assert v0["asset"] == "F_Medical_01.usd" and v0["pose"] == "deitada" and v0["x"] == round(vs[0].x, 6)
    assert len(payload["pedestrians_spawn"]) == 4 and payload["pedestrians_spawn"][0]["classe"] == "pedestre"
    assert payload["pedestrians_spawn"][0]["zone"] in {"clareira", "estrada"}
    sessao = {"session_id": "s1", "completo": True}
    assert gt.validar(payload, seed=7, terrain="cenario_deslizamento", sessao=sessao, cena_hash=HASH_CENA) == ""      # leitor aceita
    assert len(rm.pessoas_do_ground_truth(payload)) == 3                           # so vitimas sao alvo


def test_enrich_ground_truth_recusa_payload_desalinhado():
    gt, _ = _gt_module()
    vs = sp.plan_victims(VICTIMS_CFG, None)
    payload = gt.montar_payload(people_cfg=VICTIMS_CFG, world_cfg={}, drone_spawn=None, session_id="s",
                                vitimas=[v.position for v in vs[:2]], pessoas_estaticas=[], completo=True)
    sp.enrich_ground_truth(payload, vs, [])        # spawn parcial (2 de 3): casa por caminho do prim, nao e erro
    assert [v["prim"] for v in payload["victims"]] == ["/World/Victims/victim_1", "/World/Victims/victim_2"]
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
    censo = sp.census_pedestrians(4, lambda p: p if p in compostos else None)
    assert (censo.pedidos, censo.efetivos) == (4, 3) and censo.incompleto
    assert censo.faltantes == [3] and censo.caminhos[1] == "/World/Characters/pedestrians/pedestrians_0"
    assert sp.census_pedestrians(4, lambda p: p).incompleto is False
    zero = sp.census_pedestrians(10, lambda p: None)                          # grupo sem asset: setup "termina bem"
    assert zero.efetivos == 0 and zero.faltantes == list(range(1, 11))


def test_gt_registra_pedidos_e_efetivos_de_pedestres_e_marca_incompleto():
    gt, rm = _gt_module()
    cfg = {**PEOPLE_CFG, **VICTIMS_CFG}
    vs = sp.plan_victims(cfg, None)
    payload = gt.montar_payload(people_cfg=cfg, world_cfg={"terrain": "cenario_deslizamento"}, drone_spawn=None,
                                session_id="s", vitimas=[v.position for v in vs], pessoas_estaticas=[],
                                vitimas_pedidas=3, ira_carregado=True, pedestres_pedidos=10, pedestres_efetivos=7,
                                cena_hash=HASH_CENA, completo=True)
    assert payload["people_animated_count"] == 7                               # nunca o pedido
    assert payload["spawn"]["pedestres_pedidos"] == 10 and payload["spawn"]["pedestres_efetivos"] == 7
    assert payload["spawn"]["incompleto"] is True and any("7 compostos de 10" in d for d in payload["spawn"]["diagnostico"])
    motivo = gt.validar(payload, seed=7, terrain="cenario_deslizamento", sessao={"session_id": "s", "completo": True}, cena_hash=HASH_CENA)
    assert "spawn incompleto" in motivo and "7 compostos de 10" in motivo
    # zero pedestres reais: nao pode declarar a populacao inteira (people.count)
    zero = gt.montar_payload(people_cfg=cfg, world_cfg={"terrain": "cenario_deslizamento"}, drone_spawn=None,
                             session_id="s", vitimas=[v.position for v in vs], pessoas_estaticas=[],
                             vitimas_pedidas=3, ira_carregado=True, pedestres_pedidos=10, pedestres_efetivos=0,
                             completo=True)
    assert zero["people_animated_count"] == 0 and zero["spawn"]["incompleto"] is True


# ------------------------------------------- #48 achado 2: so personagens COMPOSTOS contam
def _leitura(prim, *, existe=True, geometria="skel", mundo=(1.0, 2.0, 0.5)):
    return sp.PrimReading(prim, existe, geometria if existe else None, mundo if existe else None)


def test_xform_valido_sem_geometria_nao_conta_como_vitima():
    """Caso do revisor: AddReference de camada sem defaultPrim deixa o Xform valido e vazio."""
    vs = sp.plan_victims(VICTIMS_CFG, None)
    leituras = {
        vs[0].prim: _leitura(vs[0].prim, mundo=(6.0, 1.0, 0.3)),
        vs[1].prim: _leitura(vs[1].prim, geometria=None),                      # Xform vazio: referencia nao compos
        vs[2].prim: _leitura(vs[2].prim, existe=False),
    }
    regs, falhas = sp.composed_people([(v.prim, v.position) for v in vs], leituras)
    assert [r["prim"] for r in regs] == ["/World/Victims/victim_1"]
    assert len(falhas) == 2 and "sem UsdSkel.Root/Mesh" in falhas[0] and "inexistente" in falhas[1]
    assert regs[0]["geometria"] == "skel" and regs[0]["plano"] == [vs[0].x, vs[0].y, vs[0].z]


def test_spawn_parcial_preserva_indices_e_grava_a_posicao_do_mundo_lida_do_stage():
    gt, rm = _gt_module()
    vs = sp.plan_victims({**VICTIMS_CFG, "victims": {**VICTIMS_CFG["victims"], "count": 4}}, None)
    leituras = {v.prim: _leitura(v.prim, mundo=(v.x + 0.5, v.y, v.z)) for v in vs}
    leituras[vs[1].prim] = _leitura(vs[1].prim, geometria=None)                # victim_2 falha
    regs, falhas = sp.composed_people([(v.prim, v.position) for v in vs], leituras)
    cfg = {**PEOPLE_CFG, **VICTIMS_CFG, "victims": {**VICTIMS_CFG["victims"], "count": 4}}
    payload = gt.montar_payload(people_cfg=cfg, world_cfg={"terrain": "cenario_deslizamento"}, drone_spawn=None,
                                session_id="s", vitimas=regs, pessoas_estaticas=[], vitimas_pedidas=4,
                                falhas_spawn=falhas, ira_carregado=True, pedestres_pedidos=4, pedestres_efetivos=4,
                                cena_hash=HASH_CENA, completo=True)
    sp.enrich_ground_truth(payload, vs, [])
    prims = [v["prim"] for v in payload["victims"]]
    assert prims == ["/World/Victims/victim_1", "/World/Victims/victim_3", "/World/Victims/victim_4"]   # sem renumerar
    assert payload["victims"][0]["x"] == round(vs[0].x + 0.5, 6)               # mundo lido, nao o planejado
    assert payload["victims"][0]["plano"][0] == round(vs[0].x, 6) and payload["victims"][0]["classe"] == "vitima"
    assert payload["victims"][1]["asset"] == vs[2].asset_name                  # metadados casam pelo prim
    assert payload["spawn"]["incompleto"] is True and payload["spawn"]["vitimas_criadas"] == 3
    assert any("victim_2" in d and "falha de composicao" in d for d in payload["spawn"]["diagnostico"])
    assert "spawn incompleto" in gt.validar(payload, seed=7, terrain="cenario_deslizamento",
                                            sessao={"session_id": "s", "completo": True}, cena_hash=HASH_CENA)


def test_enrich_recusa_prim_que_nao_esta_no_plano():
    gt, _ = _gt_module()
    vs = sp.plan_victims(VICTIMS_CFG, None)
    payload = gt.montar_payload(people_cfg=VICTIMS_CFG, world_cfg={}, drone_spawn=None, session_id="s",
                                vitimas=[{"prim": "/World/Victims/victim_9", "x": 1, "y": 1, "z": 0}],
                                pessoas_estaticas=[], completo=True)
    with pytest.raises(ValueError, match="nao esta no plano"):
        sp.enrich_ground_truth(payload, vs, [])


def test_pessoas_estaticas_tambem_so_contam_compostas_e_mantem_o_indice():
    gt, _ = _gt_module()
    planejadas = [(f"/World/People/person_{i}", (float(i), 0.0, 0.0)) for i in (1, 2, 3)]
    leituras = {p: _leitura(p, mundo=pos) for p, pos in planejadas}
    leituras["/World/People/person_2"] = _leitura("/World/People/person_2", geometria=None)
    regs, falhas = sp.composed_people(planejadas, leituras)
    payload = gt.montar_payload(people_cfg={"count": 3, "seed": 3}, world_cfg={}, drone_spawn=None, session_id="s",
                                vitimas=[], pessoas_estaticas=regs, pessoas_pedidas=3, falhas_spawn=falhas, completo=True)
    assert [p["prim"] for p in payload["people_static"]] == ["/World/People/person_1", "/World/People/person_3"]
    assert payload["spawn"]["incompleto"] is True and payload["spawn"]["pessoas_estaticas_criadas"] == 2


# ----------------------------------- #48 achado 6: posicoes EFETIVAS dos pedestres (pos-NavMesh)
def _plano4():
    return sp.plan_pedestrians(PEOPLE_CFG, None)


def test_registros_de_pedestres_trazem_pedido_e_efetivo_por_caminho():
    plan = _plano4()
    s1 = plan.spawns[0]
    efetivas = {sp.pedestrian_prim_path(0): (s1.x + 3.0, s1.y, s1.z + 0.4),      # IRA ajustou 3 m a NavMesh
                sp.pedestrian_prim_path(1): (0.0, 0.0, 0.0),                       # snap falhou: origem
                sp.pedestrian_prim_path(3): (plan.spawns[3].x, plan.spawns[3].y, plan.spawns[3].z)}
    censo = sp.census_pedestrians(4, lambda p: p if p in efetivas else None)                      # pedestrians_2 nao compos
    recs = sp.pedestrian_spawn_records(plan.spawns, censo, lambda p: efetivas.get(p))
    assert [r["indice"] for r in recs] == [1, 2, 3, 4] and [r["composto"] for r in recs] == [True, True, False, True]
    r1 = recs[0]
    assert r1["pedido"] == {"x": s1.x, "y": s1.y, "z": s1.z} and r1["efetivo"]["x"] == round(s1.x + 3.0, 3)
    assert r1["x"] == r1["efetivo"]["x"] and r1["deslocamento_m"] == pytest.approx(3.0, abs=0.01)
    assert recs[1]["efetivo"] == {"x": 0.0, "y": 0.0, "z": 0.0} and recs[1]["deslocamento_m"] > 5.0   # fallback na origem
    assert recs[2]["efetivo"] is None and recs[2]["x"] is None                     # nao composto: sem posicao inventada
    assert recs[2]["pedido"] is not None


def test_vitimas_se_afastam_dos_pedestres_pelas_posicoes_efetivas():
    plan = sp.plan_pedestrians({**PEOPLE_CFG, "spawn_zones": [{"name": "z", "x": [6, 10], "y": [0, 10]}]}, None)
    # IRA moveu todos para longe da zona das vitimas: as PEDIDAS nao representam mais onde eles estao
    efetivas = {sp.pedestrian_prim_path(i): (-50.0 - i, -50.0, 0.0) for i in range(4)}
    censo = sp.census_pedestrians(4, lambda p: p if p in efetivas else None)
    recs = sp.pedestrian_spawn_records(plan.spawns, censo, lambda p: efetivas[p])
    avoid_ef = sp.effective_pedestrian_points(recs)
    assert len(avoid_ef) == 4 and all(p[0] < -40 for p in avoid_ef)
    cfg = {**VICTIMS_CFG, "victims": {**VICTIMS_CFG["victims"], "min_distance_m": 3.0}}
    # com as efetivas, a vitima pode nascer onde o pedestre PEDIDO estaria; com as pedidas ela o evita
    com_ef = sp.plan_victims(cfg, None, avoid=avoid_ef)
    com_pedidas = sp.plan_victims(cfg, None, avoid=[(s.x, s.y, s.z) for s in plan.spawns])
    assert any(math.hypot(v.x - s.x, v.y - s.y) < 3.0 for v in com_ef for s in plan.spawns) or com_ef != com_pedidas
    for v in com_ef:
        assert all(math.hypot(v.x - p[0], v.y - p[1]) >= 3.0 for p in avoid_ef)
    # instancia nao composta nao entra na lista de afastamento
    censo2 = sp.census_pedestrians(4, lambda p: p if p != sp.pedestrian_prim_path(0) and p in efetivas else None)
    recs2 = sp.pedestrian_spawn_records(plan.spawns, censo2, lambda p: efetivas[p])
    assert len(sp.effective_pedestrian_points(recs2)) == 3


def test_diag_compara_cada_instancia_com_o_proprio_ponto_inicial_nao_por_ordinal():
    """Caso do revisor: 1o rig ausente desloca os ordinais da travessia e o diag comparava com o spawn alheio."""
    iniciais = {2: (10.0, 10.0, 0.0), 3: (20.0, 20.0, 0.0), 4: (30.0, 30.0, 0.0)}      # pedestrians_0 nao compos
    atuais = [
        ("/World/Characters/pedestrians/pedestrians_1/male_01/ManRoot", (10.0, 10.0, 0.0)),   # parado no spawn 2
        ("/World/Characters/pedestrians/pedestrians_2/female_02/ManRoot", (20.0, 25.0, 0.0)),  # andou 5 m do spawn 3
        ("/World/Characters/pedestrians/pedestrians_3/male_03/ManRoot", (30.0, 30.0, 0.0)),
    ]
    mov = sp.pedestrian_motion(atuais, iniciais)
    assert [m.indice for m in mov] == [2, 3, 4]
    assert [round(m.deslocamento_m, 1) for m in mov] == [0.0, 5.0, 0.0]
    # o metodo antigo (ordinal da travessia contra o plano) compararia o 1o rig com o spawn 1 (nao composto)
    ordinal = [math.hypot(c[0] - iniciais.get(i, (0, 0, 0))[0], c[1] - iniciais.get(i, (0, 0, 0))[1])
               for i, (_, c) in enumerate(atuais, start=1)]
    assert ordinal != [m.deslocamento_m for m in mov]
    desconhecido = sp.pedestrian_motion([("/World/Outro/prim", (1.0, 1.0, 0.0))], iniciais)
    assert desconhecido[0].indice is None and desconhecido[0].deslocamento_m is None


@pytest.mark.parametrize("caminho,esperado", [
    ("/World/Characters/pedestrians/pedestrians_0", 1), ("/World/Characters/pedestrians/pedestrians_12/x/y", 13),
    ("/World/Characters/pedestrians", None), ("/World/Characters/pedestrians_x", None),
])
def test_indice_do_pedestre_pela_identidade_do_caminho(caminho, esperado):
    assert sp.pedestrian_index_from_path(caminho) == esperado


# ----------------------------------- #48 achado 8: drone_spawn do GT = posicao efetiva aplicada
def test_drone_spawn_efetivo_sobre_o_terreno_e_unico():
    hm = heightmap_sintetico()                                                   # z = 0.5 * x
    cfg = {"position": [4.0, 2.0, 1.0], "spawn_on_terrain": True, "spawn_clearance_m": 0.12}
    ds = sp.drone_spawn(cfg, hm)
    assert ds.position == pytest.approx((4.0, 2.0, 2.12)) and ds.configured == (4.0, 2.0, 1.0) and ds.on_terrain
    assert sp.drone_spawn({**cfg, "spawn_on_terrain": False}, hm).position == (4.0, 2.0, 1.0)   # configurado
    assert sp.drone_spawn(cfg, None).position == (4.0, 2.0, 1.0)                                  # sem heightmap
    assert sp.drone_spawn({}, None).position == (0.0, 0.0, 0.0)


def test_gt_grava_o_z_efetivo_do_drone_e_o_configurado_a_parte():
    gt, _ = _gt_module()
    ds = sp.drone_spawn({"position": [4.0, 2.0, 1.0], "spawn_clearance_m": 0.12}, heightmap_sintetico())
    p = gt.montar_payload(people_cfg={"count": 1, "seed": 1}, world_cfg={}, drone_spawn=list(ds.position),
                          drone_configurado=list(ds.configured), session_id="s", vitimas=[], pessoas_estaticas=[],
                          completo=True)
    assert p["drone_spawn"] == pytest.approx([4.0, 2.0, 2.12]) and p["drone_spawn_configurado"] == [4.0, 2.0, 1.0]


@pytest.mark.skipif(not (TERRAIN_DIR / "heightmap.json").exists(), reason="terreno nao gerado")
def test_drone_spawn_do_sim_yaml_real_nao_sai_com_z_configurado():
    """Caso do revisor: com o YAML e o heightmap do checkout o GT saia com z=1,0 e o spawn calcula ~0,17."""
    yaml = pytest.importorskip("yaml")
    cfg = yaml.safe_load((ROOT / "config" / "sim.yaml").read_text(encoding="utf-8"))
    hm = sp.load_heightmap(TERRAIN_DIR / "heightmap.json")
    d0 = cfg["drones"][0]
    ds = sp.drone_spawn(d0, hm)
    assert d0["position"][2] == 1.0 and ds.position[2] != 1.0
    assert ds.position[2] == pytest.approx(sp.terrain_z(hm, d0["position"][0], d0["position"][1], 0.0)
                                           + float(d0.get("spawn_clearance_m", 0.12)))


# ------------------------------------------- #49 achado 7: buracos do heightmap sao rejeitados
def heightmap_com_buraco_grande() -> dict:
    """Plano inclinado z = 0.5*x em x,y em [0, 10], com o buraco (None) cobrindo toda a regiao [3, 7]x[3, 7]."""
    nx = ny = 11
    z = [None if (3 <= i <= 7 and 3 <= j <= 7) else 0.5 * i for j in range(ny) for i in range(nx)]
    return {"x0": 0.0, "y0": 0.0, "step": 1.0, "nx": nx, "ny": ny, "z": z}


def test_zona_inteira_sobre_buraco_rende_zero_pontos_e_aviso():
    """Caso do revisor: celula sem altura virava default_z=0.0, que passa no filtro [-1, 9], e a vitima nascia a z=0."""
    hm = heightmap_com_buraco_grande()
    zonas = [{"name": "buraco", "x": [4.0, 6.0], "y": [4.0, 6.0]}]
    avisos: list[str] = []
    pts = sp.sample_zone_points(zonas, 3, random.Random(1), hm, default_z=0.0, z_min=-1.0, z_max=9.0, avisos=avisos)
    assert pts == []
    assert any("'buraco'" in a and "sem altura valida" in a for a in avisos) and any("0 ponto(s) de 3" in a for a in avisos)
    # a mesma zona SEM heightmap vale people.z (modo explicito sem mapa)
    sem = sp.sample_zone_points(zonas, 3, random.Random(1), None, default_z=0.4, min_distance_m=0.1)
    assert len(sem) == 3 and all(p.z == 0.4 for p in sem)


def test_z_e_arredondado_antes_de_validar_z_max():
    """#58 achado 10: z=1,504 vira 1,50 ao enviar ao IRA; o filtro compara o valor FINAL, nao o bruto."""
    hm = {"x0": 0.0, "y0": 0.0, "step": 1.0, "nx": 3, "ny": 3, "z": [1.504] * 9}
    zonas = [{"name": "plana", "x": [0.2, 1.8], "y": [0.2, 1.8]}]
    com = sp.sample_zone_points(zonas, 3, random.Random(1), hm, min_distance_m=0.1, z_max=1.5, decimals=2)
    assert len(com) == 3 and all(p.z == 1.5 for p in com)
    sem = sp.sample_zone_points(zonas, 3, random.Random(1), hm, min_distance_m=0.1, z_max=1.5)   # sem arredondar: 1,504 > 1,5
    assert sem == []


def test_vitimas_e_pedestres_nunca_nascem_sobre_buraco_ou_fora_da_grade():
    hm = heightmap_com_buraco_grande()
    zonas = [{"name": "mista", "x": [2.0, 12.0], "y": [0.0, 10.0]}]          # parte sobre buraco, parte fora da grade
    cfg = {"z": 0.0, "victims": {"count": 6, "seed": 3, "min_distance_m": 0.5, "zones": zonas}}
    avisos: list[str] = []
    vs = sp.plan_victims(cfg, hm, avisos=avisos)
    assert vs and avisos
    for v in vs:
        assert sp.terrain_z(hm, v.x, v.y, None) is not None                    # so celulas validas
        assert not (3 < v.x < 7 and 3 < v.y < 7) and v.x < 10.0
    plano = sp.plan_pedestrians({"count": 4, "seed": 3, "spawn_zones": zonas, "min_distance_m": 0.5, "z": 0.0}, hm)
    assert plano.spawns and all(sp.terrain_z(hm, p.x, p.y, None) is not None for p in plano.spawns)
    assert plano.avisos


def test_drone_sobre_buraco_avisa_e_cai_no_plano_z0():
    hm = heightmap_com_buraco_grande()
    ds = sp.drone_spawn({"position": [5.0, 5.0, 1.0], "spawn_clearance_m": 0.12}, hm)
    assert ds.position[2] == pytest.approx(0.12) and "sem altura valida" in ds.aviso


# ------------------------------------------- #49 achado 5: Random local no spawn estatico
def test_spawn_estatico_usa_random_local_e_ignora_o_rng_global():
    args = (6, 3.0, 20.0, (0.0, 0.0), 0.0)
    random.seed(111)
    a, _ = sp.plan_static_people(*args, random.Random(7))
    random.seed(999)                                   # outro codigo mexe no RNG global entre as duas chamadas
    random.random(); random.random()
    b, _ = sp.plan_static_people(*args, random.Random(7))
    c, _ = sp.plan_static_people(*args, random.Random(8))
    assert a == b and a != c and len(a) == 6
    # nao consome o RNG global
    random.seed(5)
    esperado = random.random()
    random.seed(5)
    sp.plan_static_people(*args, random.Random(7))
    assert random.random() == esperado


def test_main_nao_usa_o_rng_global_do_python():
    src = (ROOT / "apps" / "isaac_app" / "standalone" / "main.py").read_text(encoding="utf-8")
    assert "random.seed(" not in src and "random.uniform(" not in src
    assert "random.Random(" in src


# =========================================================== issue #54 (residuais do Codex na #41)
# ---------------------------------------------- item 2: so malha ATIVA compoe vitima (inclusive sob SkelRoot)
def test_first_active_mesh_ignora_skelroot_sozinho_e_malha_desativada():
    assert sp.first_active_mesh([("/v/Skel", False, True)]) is None                   # SkelRoot sem malha
    assert sp.first_active_mesh([("/v/Skel", False, True), ("/v/Skel/Body", True, False)]) is None
    assert sp.first_active_mesh([("/v/Skel", False, True), ("/v/Skel/Body", True, True)]) == "/v/Skel/Body"


def test_skelroot_sem_malha_ativa_vira_spawn_incompleto_no_gt():
    gt, _ = _gt_module()
    vs = sp.plan_victims(VICTIMS_CFG, None)
    leituras = {v.prim: _leitura(v.prim, geometria=None) for v in vs[:2]}             # rig vazio / malha desativada
    leituras[vs[2].prim] = _leitura(vs[2].prim, geometria="/World/Victims/victim_3/Skel/Body")
    regs, falhas = sp.composed_people([(v.prim, v.position) for v in vs], leituras)
    assert [r["prim"] for r in regs] == [vs[2].prim] and len(falhas) == 2
    payload = gt.montar_payload(people_cfg={**PEOPLE_CFG, **VICTIMS_CFG}, world_cfg={}, drone_spawn=None, session_id="s",
                                vitimas=regs, pessoas_estaticas=[], vitimas_pedidas=3, falhas_spawn=falhas, completo=True)
    assert payload["spawn"]["incompleto"] is True and payload["spawn"]["vitimas_criadas"] == 1


def test_openusd_em_memoria_so_malha_ativa_compoe_a_vitima():
    pytest.importorskip("pxr")
    from pxr import Usd, UsdGeom, UsdSkel

    stage = Usd.Stage.CreateInMemory()
    for nome, malha in (("ok", "ativa"), ("malha_desativada", "inativa"), ("rig_vazio", None)):
        UsdGeom.Xform.Define(stage, f"/Assets/{nome}")
        UsdSkel.Root.Define(stage, f"/Assets/{nome}/Skel")
        if malha:
            m = UsdGeom.Mesh.Define(stage, f"/Assets/{nome}/Skel/Body")
            if malha == "inativa":
                m.GetPrim().SetActive(False)
    for i, nome in enumerate(("ok", "malha_desativada", "rig_vazio"), start=1):
        v = UsdGeom.Xform.Define(stage, f"/World/Victims/victim_{i}")
        v.GetPrim().GetReferences().AddInternalReference(f"/Assets/{nome}")
        UsdGeom.XformCommonAPI(v).SetTranslate((float(i), 2.0, 0.5))
    UsdGeom.Xform.Define(stage, "/World/Victims/victim_4")                              # Xform vazio (sem referencia)
    lidas = [sp.read_prim(stage, f"/World/Victims/victim_{i}") for i in (1, 2, 3, 4)]
    assert [r.composto for r in lidas] == [True, False, False, False]
    assert lidas[0].geometria == "/World/Victims/victim_1/Skel/Body" and lidas[0].mundo == (1.0, 2.0, 0.5)
    assert "sem UsdSkel.Root/Mesh" in lidas[1].motivo_falha() and "sem UsdSkel.Root/Mesh" in lidas[2].motivo_falha()


# ------------------------------------- item 4: censo no fallback e exclusao por nome completo
def test_fallback_estatico_completo_preserva_pedidos_e_efetivos_e_marca_incompleto():
    gt, _ = _gt_module()
    cfg = {**PEOPLE_CFG, "count": 10}
    censo = sp.census_pedestrians(10, lambda p: None)                                  # zero rigs: IRA "terminou bem"
    p = gt.montar_payload(people_cfg=cfg, world_cfg={"terrain": "cenario_deslizamento"}, drone_spawn=None, session_id="s",
                          vitimas=[], pessoas_estaticas=[(1.0, 1.0, 0.0)] * 10, pessoas_pedidas=10, ira_carregado=False,
                          pedestres_pedidos=censo.pedidos, pedestres_efetivos=censo.efetivos, cena_hash=HASH_CENA,
                          completo=True)
    sp_ = p["spawn"]
    assert (sp_["pedestres_pedidos"], sp_["pedestres_efetivos"]) == (10, 0)             # antes: 0 e 0
    assert sp_["incompleto"] is True and sp_["degradado"] is True
    assert any("0 compostos de 10" in d for d in sp_["diagnostico"])
    assert p["people_animated_count"] == 0


def test_asset_exclude_usd_nao_exclui_usda_e_colisao_e_detectada():
    usd = "https://cdn/Isaac/People/Characters/F_Medical_01/F_Medical_01.usd"
    usda = usd + "a"
    assert sp.exact_excludes(usd, ["F_Medical_01/F_Medical_01.usd"]) is True
    assert sp.exact_excludes(usda, ["F_Medical_01/F_Medical_01.usd"]) is False
    assert sp.exact_excludes(usda, ["F_Medical_01/F_Medical_01.usd", "F_Medical_01/F_Medical_01.usda"]) is True
    assert sp.exact_excludes(usd.replace("F_Medical_01.usd", "XF_Medical_01.usd"), ["F_Medical_01/F_Medical_01.usd"]) is False
    # o filtro do IRA e por substring: a agulha do .usd pegaria o .usda -> colisao reportada (app aborta)
    assert sp.needle_collisions([usd, usda], ["F_Medical_01/F_Medical_01.usd"]) == [usda]
    assert sp.needle_collisions([usd, usda], ["F_Medical_01/F_Medical_01.usd", "F_Medical_01/F_Medical_01.usda"]) == []
    assert sp.needle_collisions([usd], ["F_Medical_01/F_Medical_01.usd"]) == []


def test_guarda_de_exclusao_so_bloqueia_candidato_elegivel_do_ira():
    """Issue #59, item 4: a guarda usa a mesma elegibilidade do loader do IRA (`.usd`/`.usda`; sem `.backup`)."""
    pasta = "https://cdn/Isaac/People/Characters/F_Medical_01/"
    nomes = ["F_Medical_01/F_Medical_01.usd"]
    exato, usda, backup, textura = (pasta + "F_Medical_01.usd", pasta + "F_Medical_01.usda",
                                    pasta + "F_Medical_01.usd.backup", pasta + "F_Medical_01.usd.png")
    assert sp.ira_eligible(exato) and sp.ira_eligible(usda) and not sp.ira_eligible(backup) and not sp.ira_eligible(textura)
    assert sp.needle_collisions([exato, usda], nomes) == [usda]                          # vizinho elegivel: bloqueia
    assert sp.needle_collisions([exato, backup, textura], nomes) == []                   # inelegiveis: nao bloqueia
    assert sp.needle_collisions([exato, usda, backup], nomes + ["F_Medical_01/F_Medical_01.usda"]) == []


def test_guarda_reproduz_a_selecao_do_loader_do_ira_primeiro_arquivo_por_subpasta():
    """Issue #64, item 4: so o primeiro .usd/.usda de cada subpasta (diretorios ignorados) e candidato do IRA."""
    pasta = "https://cdn/Isaac/People/Characters/F_Medical_01"
    nomes = ["F_Medical_01/F_Medical_01.usd"]

    def colisoes(entradas):
        escolhido = sp.ira_first_asset(pasta + "/", entradas)
        return sp.needle_collisions([escolhido] if escolhido else [], nomes)

    # `.usda` listado primeiro: o IRA o seleciona e a agulha do `.usd` o casaria -> bloqueia
    assert colisoes([("F_Medical_01.usda", False), ("F_Medical_01.usd", False)]) == [pasta + "/F_Medical_01.usda"]
    # `.usd` primeiro e `.usda` depois: o IRA seleciona so o `.usd` (o pedido) -> nao bloqueia
    assert sp.ira_first_asset(pasta, [("F_Medical_01.usd", False), ("F_Medical_01.usda", False)]) == pasta + "/F_Medical_01.usd"
    assert colisoes([("F_Medical_01.usd", False), ("F_Medical_01.usda", False)]) == []
    # entrada-diretorio com o mesmo sufixo (`F_Medical_01.usda/`) e ignorada pelo loader -> nao bloqueia
    assert colisoes([("F_Medical_01.usda", True), ("F_Medical_01.usd", False)]) == []
    # `.usd.backup`/textura antes do `.usd` nao contam; extensao em maiuscula conta; sem arquivo valido -> None
    assert sp.ira_first_asset(pasta, [("a.usd.backup", False), ("t.png", False), ("README", False), ("F.USDA", False)]) == pasta + "/F.USDA"
    assert sp.ira_first_asset(pasta, [("t.png", False), ("sub.usd", True)]) is None


def test_guarda_reproduz_a_selecao_de_subpastas_da_raiz_do_ira():
    """#66 (adendo do Codex, #41 rodada 5): `_get_subdirectories` do IRA so considera entradas com CAN_HAVE_CHILDREN e
    descarta nomes iniciados por ponto; arquivos soltos e pastas ocultas na raiz nao podem bloquear o boot."""
    raiz = "https://cdn/Isaac/People/Characters"
    nomes = ["F_Medical_01.usd"]
    catalogo = {
        raiz: [("F_Medical_01/", True), (".hidden/", True), ("solto.usda", False), ("original_female/", True)],
        raiz + "/F_Medical_01": [("F_Medical_01.usd", False), ("F_Medical_01.usda", False)],
        raiz + "/.hidden": [("F_Medical_01.usda", False)],      # o IRA nunca lista esta pasta
        raiz + "/original_female": [("female.usd", False)],
    }
    assert sp.ira_subfolders(catalogo[raiz]) == ["F_Medical_01", "original_female"]
    urls = sp.ira_selected_assets(raiz + "/", catalogo.__getitem__)
    assert urls == [raiz + "/F_Medical_01/F_Medical_01.usd", raiz + "/original_female/female.usd"]
    assert sp.needle_collisions(urls, nomes) == []                                      # `.hidden/F_Medical_01.usda` nao bloqueia
    # controle negativo: sem o filtro da raiz (todas as entradas) a pasta oculta bloquearia, e e o que o adendo corrige
    todas = [raiz + "/.hidden/F_Medical_01.usda"]
    assert sp.needle_collisions(todas, nomes) == todas
    # uma subpasta valida cujo primeiro asset e o `.usda` continua bloqueando
    catalogo[raiz + "/F_Medical_01"] = [("F_Medical_01.usda", False), ("F_Medical_01.usd", False)]
    assert sp.needle_collisions(sp.ira_selected_assets(raiz, catalogo.__getitem__), nomes) == [raiz + "/F_Medical_01/F_Medical_01.usda"]


# ----------------------------------------------------- item 5: seed nula nao lanca TypeError
def test_victims_seed_nula_usa_o_mesmo_default_no_planejador_e_no_gt():
    gt, _ = _gt_module()
    nula = {**VICTIMS_CFG, "victims": {**VICTIMS_CFG["victims"], "seed": None}}
    sete = {**VICTIMS_CFG, "victims": {**VICTIMS_CFG["victims"], "seed": 7}}
    assert sp.plan_victims(nula, None) == sp.plan_victims(sete, None) and sp.plan_victims(nula, None)
    assert gt.seed_efetiva({**PEOPLE_CFG, **nula})[0] == gt.SEED_PADRAO_VITIMAS == 7
    ausente = {**VICTIMS_CFG, "victims": {k: v for k, v in VICTIMS_CFG["victims"].items() if k != "seed"}}
    assert sp.plan_victims(ausente, None) == sp.plan_victims(sete, None)
    # plano de pedestres: people.seed nula = mesmo default no RNG e no GT
    sem = {k: v for k, v in PEOPLE_CFG.items() if k != "seed"}
    assert sp.plan_pedestrians({**sem, "seed": None}, None).spawns == sp.plan_pedestrians({**PEOPLE_CFG, "seed": 7}, None).spawns
    assert gt.seeds_efetivas({**sem, "seed": None})["pedestres_plano"] == 7


# ---------------------------- item 6: caminho do censo e rig lido pelo Fabric, mesmo prim no diag
def test_rig_imovel_com_offset_local_de_2m_nao_aparece_deslocado():
    """Caso do revisor: posicao inicial lida no Xform da instancia e corrente no rig comparavam origens diferentes."""
    inst = sp.pedestrian_prim_path(0)
    rig = inst + "/male_01/ManRoot"
    posicoes = {inst: (0.0, 0.0, 0.0), rig: (2.0, 0.0, 0.0)}                            # rig com offset local de 2 m
    censo = sp.census_pedestrians(1, lambda p: rig if p == inst else None)
    assert censo.caminhos[1] == inst and censo.rigs[1] == rig
    plan = sp.plan_pedestrians({**PEOPLE_CFG, "count": 1}, None)
    recs = sp.pedestrian_spawn_records(plan.spawns, censo, posicoes.get)
    assert recs[0]["rig"] == rig and recs[0]["efetivo"] == {"x": 2.0, "y": 0.0, "z": 0.0}
    iniciais = {r["indice"]: (r["efetivo"]["x"], r["efetivo"]["y"], r["efetivo"]["z"]) for r in recs}
    mov = sp.pedestrian_motion([(rig, posicoes[rig])], iniciais)                        # o Fabric nao moveu o rig
    assert mov[0].indice == 1 and mov[0].deslocamento_m == 0.0


def test_grupo_renomeado_no_template_preserva_leitura_efetiva_e_afastamento():
    grupo = "caminhantes"
    caminho = sp.pedestrian_prim_path(0, grupo)
    pos = {caminho: (-30.0, -30.0, 0.0)}
    censo = sp.census_pedestrians(1, lambda p: p if p in pos else None, group=grupo)
    assert censo.caminhos == {1: caminho} and censo.group == grupo
    plan = sp.plan_pedestrians({**PEOPLE_CFG, "count": 1}, None)
    recs = sp.pedestrian_spawn_records(plan.spawns, censo, pos.get)                     # sem reconstruir o caminho padrao
    assert recs[0]["composto"] is True and recs[0]["efetivo"]["x"] == -30.0
    assert sp.effective_pedestrian_points(recs) == [(-30.0, -30.0, 0.0)]
    mov = sp.pedestrian_motion([(caminho, (-30.0, -30.0, 0.0))], {1: (-30.0, -30.0, 0.0)}, grupo)
    assert mov[0].indice == 1 and mov[0].deslocamento_m == 0.0


# ------------------------------------ item 7: validar o ponto DEPOIS do arredondamento enviado ao IRA
class _RngSequencia:
    """uniform() devolve valores pre-definidos (x, y, x, y, ...), para reproduzir a amostra do revisor."""
    def __init__(self, valores):
        self.v = list(valores)

    def uniform(self, a, b):
        return self.v.pop(0)

    def choice(self, seq):
        return seq[0]


def test_ponto_valido_que_vira_celula_invalida_ao_arredondar_e_rejeitado_e_resorteado():
    hm = heightmap_sintetico()                       # buraco no no (5,5): celulas com x,y em [4,6) sao invalidas
    zona = [{"name": "z", "x": [0, 10], "y": [0, 10]}]
    assert sp.terrain_z(hm, 3.997, 4.5) is not None and sp.terrain_z(hm, 4.0, 4.5) is None   # o caso do revisor
    pts = sp.sample_zone_points(zona, 1, _RngSequencia([3.997, 4.5, 3.0, 4.5]), hm, min_distance_m=0.0, decimals=2)
    assert [(p.x, p.y) for p in pts] == [(3.0, 4.5)]                                   # o 1o ponto arredondado caia no buraco
    sem_arredondar = sp.sample_zone_points(zona, 1, _RngSequencia([3.997, 4.5]), hm, min_distance_m=0.0)
    assert sem_arredondar[0].x == 3.997                                                # sem `decimals` mantem a precisao


def test_plano_de_pedestres_junto_a_buraco_nunca_envia_ponto_em_celula_invalida():
    hm = heightmap_sintetico()
    cfg = {**PEOPLE_CFG, "count": 8, "min_distance_m": 0.0, "spawn_zones": [{"name": "borda", "x": [3.9, 4.1], "y": [4.2, 4.8]}]}
    for seed in range(20):
        plan = sp.plan_pedestrians({**cfg, "seed": seed}, hm)
        assert plan.spawns, seed
        for s in plan.spawns:                                     # (x, y) exatamente como vao ao IRA
            assert sp.terrain_z(hm, s.x, s.y) is not None, (seed, s)
            assert s.x == round(s.x, 2) and s.y == round(s.y, 2)


# --------------- issue #59, item 6: leitura corrente pelos rigs do censo e raiz configurada no template
def _stage_pedestre_com_rigs(raiz: str, rigs: dict[str, tuple[float, float, float]]):
    from pxr import Usd, UsdGeom, UsdSkel

    stage = Usd.Stage.CreateInMemory()
    inst = sp.pedestrian_prim_path(0, root=raiz)
    UsdGeom.Xform.Define(stage, inst)
    for nome, pos in rigs.items():
        UsdSkel.Root.Define(stage, f"{inst}/{nome}")
        UsdGeom.XformCommonAPI(UsdGeom.Xformable(stage.GetPrimAtPath(f"{inst}/{nome}"))).SetTranslate(pos)
    return stage, inst


def test_instancia_imovel_com_dois_rigs_nao_conta_movimento():
    pytest.importorskip("pxr")
    stage, inst = _stage_pedestre_com_rigs(sp.IRA_CHARACTERS_ROOT, {"A_rig": (2.0, 0.0, 0.0), "B_rig": (9.0, 0.0, 0.0)})
    censo = sp.census_pedestrians(1, lambda p: sp.rig_path_under(stage, p))
    assert censo.rigs == {1: inst + "/A_rig"}                                           # so o 1o rig e registrado
    plan = sp.plan_pedestrians({**PEOPLE_CFG, "count": 1}, None)
    recs = sp.pedestrian_spawn_records(plan.spawns, censo, lambda p: sp.read_prim(stage, p).mundo)
    iniciais = {r["indice"]: (r["efetivo"]["x"], r["efetivo"]["y"], r["efetivo"]["z"]) for r in recs}
    # o diagnostico le SO os rigs do censo (nada de percorrer todos os UsdSkel.Root da instancia)
    correntes = [(rig, sp.read_prim(stage, rig).mundo) for _i, rig in sp.census_rigs(censo)]
    mov = sp.pedestrian_motion(correntes, iniciais, censo.group)
    assert len(mov) == 1 and sp.count_moved(mov) == 0                                   # antes: total=2 moveram>1m=1
    # o 2o rig a 7 m do primeiro apareceria como "moveu" se fosse comparado com o spawn da instancia
    legado = sp.pedestrian_motion([(inst + "/B_rig", (9.0, 0.0, 0.0))], iniciais, censo.group)
    assert sp.count_moved(legado) == 1
    assert sp.census_rigs(None) == []


def test_raiz_configurada_no_template_entra_no_censo():
    pytest.importorskip("pxr")
    ira = {"isaacsim.replicator.agent": {"character": {"root_prim_path": "/World/Atores/"}}}
    assert sp.ira_character_root(ira) == "/World/Atores"
    assert sp.ira_character_root({"isaacsim.replicator.agent": {"character": {}}}) == sp.IRA_CHARACTERS_ROOT
    assert sp.ira_character_root(None) == sp.IRA_CHARACTERS_ROOT
    stage, inst = _stage_pedestre_com_rigs("/World/Atores", {"Rig": (1.0, 2.0, 0.0)})
    censo = sp.census_pedestrians(1, lambda p: sp.rig_path_under(stage, p), root=sp.ira_character_root(ira))
    assert (censo.efetivos, censo.pedidos) == (1, 1) and censo.rigs[1] == inst + "/Rig"   # antes: 0 de 1
    padrao = sp.census_pedestrians(1, lambda p: sp.rig_path_under(stage, p))               # raiz padrao: nao ve /World/Atores
    assert padrao.efetivos == 0
