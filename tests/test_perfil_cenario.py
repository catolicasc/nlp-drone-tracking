"""Perfil de cenario c02 (issue #93): vitimas a 18-35 m, raio de voo 40 m, `cena_hash` cobrindo, GT com distancias.

Puro (sem Isaac): usa o `config/sim.yaml` REAL, o `heightmap.json` do cenario e o planejador `plan_victims`.
"""

from __future__ import annotations

import copy
import hashlib
import json
import math
import subprocess
import sys
from pathlib import Path

import pytest
import yaml

import config_loader
import scenario_people as sp
from v2_vlm_drone import ground_truth as gt

ROOT = Path(__file__).resolve().parents[1]
SIM = yaml.safe_load((ROOT / "config" / "sim.yaml").read_text(encoding="utf-8"))
HM = sp.load_heightmap(ROOT / "apps" / "isaac_app" / "standalone" / "assets" / "terrains" / "cenario_deslizamento" / "heightmap.json")
PROPS = {"casa": (14, -25, 5.5), "pickup": (4, 13, 3.5), "entulho1": (10, -9, 4.5), "entulho2": (19, 7, 4.5),
         "entulho3": (-6, 24, 4.5)}


def efetivo(perfil: str) -> dict:
    cfg = copy.deepcopy(SIM)
    cfg["scenario"]["profile"] = perfil
    return gt.aplicar_perfil(cfg)


# ------------------------------------------------------------------ mecanismo de perfis
def test_c01_e_o_arquivo_como_esta_sem_o_bloco_profiles():
    e = efetivo("c01")
    assert "profiles" not in e and e["scenario"] == {"profile": "c01", "flight_radius_m": 15.0}
    assert e["people"] == SIM["people"] and e["sensors"] == SIM["sensors"] and e["ros2"] == SIM["ros2"]
    assert gt.raio_voo_m(e) == 15.0 and gt.perfil_cena(e) is None
    assert e["sensors"]["camera"]["instances"]["enabled"] is False and e["ros2"]["people_poses"]["enabled"] is False


def test_c02_mescla_por_cima_substituindo_listas_e_preserva_o_resto():
    e = efetivo("c02")
    v = e["people"]["victims"]
    assert gt.raio_voo_m(e) == 40.0 and e["scenario"]["victim_ring_m"] == [18.0, 35.0]
    assert v["count"] == 5 and len(v["zones"]) == 5 and v["seed"] == SIM["people"]["victims"]["seed"]
    assert v["assets"] == SIM["people"]["victims"]["assets"] and v["pose"] == "deitada"       # nao tocados
    assert {z["name"] for z in v["zones"]}.isdisjoint({z["name"] for z in SIM["people"]["victims"]["zones"]})  # lista SUBSTITUIDA
    assert e["sensors"]["camera"]["instances"] == {"enabled": True, "topic": "instances", "hz": 15}
    assert e["sensors"]["camera"]["width"] == 960 and e["ros2"]["people_poses"] == {"enabled": True, "hz": 2.0}
    assert e["people"]["spawn_zones"] == SIM["people"]["spawn_zones"]                           # pedestres iguais ao c01
    assert SIM["scenario"]["profile"] == "c01"                                                  # entrada nao e mutada


def test_perfil_desconhecido_e_erro_de_configuracao_nunca_queda_para_c01():
    cfg = copy.deepcopy(SIM)
    cfg["scenario"]["profile"] = "c03"
    with pytest.raises(ValueError, match="c03"):
        gt.aplicar_perfil(cfg)
    assert gt.aplicar_perfil(None)["scenario"]["profile"] == "c01"                              # sem arquivo: padrao


def test_config_loader_aplica_o_perfil_do_arquivo_real():
    cfg, root = config_loader.load_config(ROOT / "apps" / "isaac_app" / "standalone")
    assert root == ROOT and cfg["scenario"]["profile"] == "c01" and "profiles" not in cfg


# ------------------------------------------------------------------ cena_hash cobre o perfil
def _hash(perfil: str) -> str:
    e = efetivo(perfil)
    return gt.cena_hash(e["people"], HM, gt.perfil_cena(e))


def test_cena_hash_do_c01_e_identico_ao_formato_anterior_e_o_c02_difere():
    corpo = json.dumps({"people": SIM["people"], "heightmap": HM}, sort_keys=True, separators=(",", ":"),
                       ensure_ascii=True, default=str)
    assert _hash("c01") == hashlib.sha256(corpo.encode("utf-8")).hexdigest() == gt.cena_hash(SIM["people"], HM)
    assert _hash("c02") != _hash("c01")


def test_cena_hash_muda_com_o_raio_de_voo_e_com_as_zonas():
    e = efetivo("c02")
    base = gt.cena_hash(e["people"], HM, gt.perfil_cena(e))
    e["scenario"]["flight_radius_m"] = 30.0
    assert gt.cena_hash(e["people"], HM, gt.perfil_cena(e)) != base                              # raio entra no hash
    e2 = efetivo("c02")
    e2["people"]["victims"]["zones"][0]["x"] = [8.0, 17.0]
    assert gt.cena_hash(e2["people"], HM, gt.perfil_cena(e2)) != base                            # zona entra (people)
    c01 = efetivo("c01")
    c01["scenario"]["flight_radius_m"] = 40.0
    assert gt.perfil_cena(c01) == {"nome": "c01", "raio_voo_m": 40.0}                            # c01 com raio mudado != c01 padrao


# ------------------------------------------------------------------ zonas do c02
def test_todas_as_zonas_do_c02_cabem_no_anel_18_35_e_as_do_c01_nao():
    e = efetivo("c02")
    assert sp.zones_outside_ring(e["people"]["victims"]["zones"], e["scenario"]["victim_ring_m"]) == []
    for z in e["people"]["victims"]["zones"]:
        perto, longe = sp.zone_radial_range(z)
        assert 18.0 <= perto and longe <= 35.0, z
    avisos = sp.zones_outside_ring(SIM["people"]["victims"]["zones"], [18.0, 35.0])
    assert len(avisos) == 4 and all("fora do anel" in a for a in avisos)
    assert sp.zones_outside_ring(SIM["people"]["victims"]["zones"], None) == []                  # sem anel: sem conferencia


def test_zone_radial_range_com_origem_dentro_da_caixa_e_deslocada():
    assert sp.zone_radial_range({"x": (-3.0, 4.0), "y": (-3.0, 3.0)}) == (0.0, 5.0)
    perto, longe = sp.zone_radial_range({"x": (10.0, 20.0), "y": (0.0, 0.0)}, (5.0, 0.0))
    assert (perto, longe) == (5.0, 15.0)


@pytest.mark.parametrize("seed", [1, 2, 3, 4, 5, 6, 7, 8])
def test_vitimas_do_c02_nascem_fora_do_raio_do_c01_no_anel_e_longe_dos_props(seed):
    e = efetivo("c02")
    e["people"]["victims"]["seed"] = seed
    avisos: list[str] = []
    drone = sp.drone_spawn(e["drones"][0], HM)
    vit = sp.plan_victims(e["people"], HM, avisos=avisos)
    assert len(vit) == 5 and avisos == [], avisos
    assert sorted(v.zone for v in vit) == sorted(z["name"] for z in e["people"]["victims"]["zones"])   # 1 por zona (rodizio)
    for v in vit:
        d = math.hypot(v.x - drone.position[0], v.y - drone.position[1])
        assert 18.0 <= d <= 35.0 and d > gt.RAIO_VOO_PADRAO_M, (v, d)                          # fora do raio de 15 m do c01
        assert d <= gt.raio_voo_m(e)                                                            # e dentro do voo de 40 m
        assert -1.0 <= v.z <= 9.0                                                               # z do heightmap valido
        assert all(math.hypot(v.x - px, v.y - py) > r for px, py, r in PROPS.values()), v      # nao dentro de prop
    assert min(math.hypot(a.x - b.x, a.y - b.y) for i, a in enumerate(vit) for b in vit[i + 1:]) >= 4.0


# ------------------------------------------------------------------ GT com distancias
def _payload(vits):
    return {"victims": vits, "drone_spawn": [0.0, 0.0, 0.2]}


def test_gt_ganha_dist_decolagem_e_bloco_perfil_cenario():
    e = efetivo("c02")
    vit = sp.plan_victims(e["people"], HM)
    payload = _payload([{"prim": v.prim, "x": v.x, "y": v.y, "z": v.z} for v in vit])
    sp.enrich_ground_truth(payload, vit, [], e["scenario"])
    bloco = payload["perfil_cenario"]
    assert bloco["perfil"] == "c02" and bloco["raio_voo_m"] == 40.0 and bloco["anel_vitimas_m"] == [18.0, 35.0]
    assert bloco["fora_do_anel"] == [] and 18.0 <= bloco["dist_min_m"] <= bloco["dist_max_m"] <= 35.0
    assert all(r["dist_decolagem_m"] == bloco["dist_vitimas_decolagem_m"][r["prim"]] for r in payload["victims"])


def test_gt_aponta_vitima_fora_do_anel_e_c01_sem_anel_nao_acusa_nada():
    vit = [sp.VictimSpec("/World/Victims/victim_1", "a.usd", 5.0, 0.0, 0.0, "deitada", 0.0, "z"),
           sp.VictimSpec("/World/Victims/victim_2", "a.usd", 30.0, 0.0, 0.0, "deitada", 0.0, "z")]
    regs = [{"prim": v.prim, "x": v.x, "y": v.y, "z": v.z} for v in vit]
    c02 = sp.enrich_ground_truth(_payload([dict(r) for r in regs]), vit, [], efetivo("c02")["scenario"])
    assert c02["perfil_cenario"]["fora_do_anel"] == ["/World/Victims/victim_1"]
    c01 = sp.enrich_ground_truth(_payload([dict(r) for r in regs]), vit, [], efetivo("c01")["scenario"])
    assert c01["perfil_cenario"]["fora_do_anel"] == [] and c01["perfil_cenario"]["anel_vitimas_m"] is None
    assert c01["perfil_cenario"]["raio_voo_m"] == 15.0 and c01["victims"][0]["dist_decolagem_m"] == 5.0


# ------------------------------------------------------------------ CLI para os scripts do WSL
def _simcfg(*args: str) -> subprocess.CompletedProcess:
    return subprocess.run([sys.executable, str(ROOT / "scripts" / "lib" / "simcfg.py"), *args],
                          capture_output=True, text=True, check=False)


def test_simcfg_imprime_raio_como_float_chave_e_erro_de_perfil():
    r = _simcfg("raio_voo_m")
    assert r.returncode == 0 and r.stdout.strip() == "15.0"
    assert _simcfg("scenario.profile").stdout.strip() == "c01"
    assert json.loads(_simcfg("people.victims.zones").stdout)[0]["name"] == "encosta"
    assert _simcfg("nao.existe").returncode == 1 and _simcfg().returncode == 2
