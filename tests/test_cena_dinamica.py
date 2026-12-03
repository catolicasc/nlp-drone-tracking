"""GT dinamico da cena (issue #93, epico #91): classe por prim, caixas do anotador, decimacao e JSON das poses.

Puro (sem ROS/Isaac): `cena_dinamica` e o contrato entre o app Isaac (anotador_instancias, pedestres_poses) e o
recorder; o teste fixa o formato pelos mesmos leitores/escritores que os dois lados importam.
"""

from __future__ import annotations

import json

import numpy as np
import pytest

from v2_vlm_drone import cena_dinamica as cd

DTYPE = np.dtype([("semanticId", "<u4"), ("x_min", "<i4"), ("y_min", "<i4"), ("x_max", "<i4"), ("y_max", "<i4"),
                  ("occlusionRatio", "<f4")])


def _caixas(*linhas):
    return np.array(list(linhas), dtype=DTYPE)


def test_classificar_prim_pelo_caminho_e_nao_pela_taxonomia_do_ira():
    assert cd.classificar_prim("/World/Victims/victim_3") == cd.CLASSE_VITIMA
    assert cd.classificar_prim("/World/Characters/pedestrians/pedestrians_4") == cd.CLASSE_PEDESTRE
    assert cd.classificar_prim("/World/Characters/pedestrians/pedestrians_4/Body") == cd.CLASSE_PEDESTRE
    assert cd.classificar_prim("/World/People/person_1") == cd.CLASSE_PESSOA_ESTATICA
    assert cd.classificar_prim("/World/Terrain/rock") is None
    assert cd.classificar_prim("/World/Characters2/x") is None                       # prefixo exato, nao substring
    # raiz do IRA renomeada no template (`character.root_prim_path`)
    assert cd.classificar_prim("/World/Atores/g/g_0", "/World/Atores/") == cd.CLASSE_PEDESTRE
    assert set(cd.CLASSES) == {"vitima", "pedestre", "pessoa_estatica"}


def test_instancias_do_anotador_filtra_classe_caixa_degenerada_e_calcula_visibilidade():
    data = _caixas((0, 100, 50, 140, 90, 0.25), (1, 10, 10, 10, 30, 0.0), (2, 300, 200, 340, 260, 0.0),
                   (3, 5, 5, 15, 25, 0.0))
    info = {"primPaths": ["/World/Victims/victim_1", "/World/Victims/victim_2", "/World/Terrain/pedra",
                          "/World/Characters/pedestrians/pedestrians_0"]}
    inst = cd.instancias_do_anotador(data, info)
    assert [(i.prim.rsplit("/", 1)[-1], i.classe) for i in inst] == [("victim_1", "vitima"), ("pedestrians_0", "pedestre")]
    v = inst[0]
    assert (v.x_min, v.y_min, v.x_max, v.y_max) == (100, 50, 140, 90) and v.visibilidade == pytest.approx(0.75)
    assert v.centro_tamanho == (120.0, 70.0, 40.0, 40.0)


def test_pedestre_anotado_no_rig_vira_a_instancia_e_caixas_da_mesma_instancia_se_unem():
    data = _caixas((0, 100, 100, 140, 180, 0.5), (1, 120, 90, 160, 170, 0.2), (2, 400, 50, 420, 70, 0.0))
    ped = "/World/Characters/pedestrians/pedestrians_3"
    info = {"primPaths": [f"{ped}/ManRoot/male_adult_construction_01", f"{ped}/ManRoot/outra_malha",
                          "/World/Characters/pedestrians/pedestrians_7/ManRoot/rig"]}
    inst = cd.instancias_do_anotador(data, info)
    assert [i.prim for i in inst] == [ped, "/World/Characters/pedestrians/pedestrians_7"]
    p = inst[0]
    assert (p.x_min, p.y_min, p.x_max, p.y_max) == (100, 90, 160, 180) and p.visibilidade == pytest.approx(0.8)
    assert cd.prim_da_instancia("/World/Victims/victim_1", cd.CLASSE_VITIMA) == "/World/Victims/victim_1"
    assert cd.prim_da_instancia("/World/Characters/pedestrians", cd.CLASSE_PEDESTRE) == "/World/Characters/pedestrians"


def test_instancias_do_anotador_sem_prim_paths_alinhado_e_erro_nao_identidade_inventada():
    data = _caixas((0, 0, 0, 10, 10, 0.0))
    with pytest.raises(cd.FormatoCenaErro, match="primPaths"):
        cd.instancias_do_anotador(data, {})
    with pytest.raises(cd.FormatoCenaErro):
        cd.instancias_do_anotador(data, {"primPaths": ["a", "b"]})
    assert cd.instancias_do_anotador(_caixas(), {}) == []          # quadro sem instancia visivel
    assert cd.instancias_do_anotador(None, None) == []


def test_oclusao_invalida_vira_visibilidade_limitada():
    data = _caixas((0, 0, 0, 10, 10, 1.7), (1, 0, 0, 10, 10, float("nan")))
    info = {"primPaths": ["/World/Victims/victim_1", "/World/Victims/victim_2"]}
    assert [i.visibilidade for i in cd.instancias_do_anotador(data, info)] == [0.0, 1.0]


def test_deve_publicar_decima_por_tempo_de_simulacao_e_aceita_relogio_que_recua():
    assert cd.deve_publicar(0.0, None, 2.0)
    assert not cd.deve_publicar(0.4, 0.0, 2.0) and cd.deve_publicar(0.5, 0.0, 2.0) and cd.deve_publicar(0.45, 0.0, 2.0)
    assert cd.deve_publicar(0.064, 0.0, 15.0)         # quadro da camera a 64 ms (15,6 Hz) com alvo de 15 Hz: nao perde metade
    assert cd.deve_publicar(0.0, 12.0, 2.0)                                     # stop/play: o tempo voltou
    assert not cd.deve_publicar(5.0, None, 0.0)                                 # hz <= 0: nunca
    # quadros a 31,25 Hz de simulacao com alvo de 2 Hz: ~1 amostra a cada 16 quadros (0,512 s), nunca menos de 0,45 s
    t, ultimo, pubs = 0.0, None, []
    for _ in range(200):
        t += 1 / 31.25
        if cd.deve_publicar(t, ultimo, 2.0):
            pubs.append(t)
            ultimo = t
    assert all(b - a >= 0.45 - 1e-6 for a, b in zip(pubs, pubs[1:])) and 11 <= len(pubs) <= 14


def test_poses_ida_e_volta_com_identidade_e_velocidade():
    texto = cd.montar_poses(12.3456, [{"prim": "/World/Characters/pedestrians/pedestrians_1", "x": 1.23456, "y": -2.0,
                                       "z": 0.1, "v": 1.2}, {"prim": "/World/Characters/pedestrians/pedestrians_0",
                                                             "x": 9.0, "y": 8.0, "z": 0.0}])
    obj = json.loads(texto)
    assert tuple(obj) == cd.POSES_CHAVES and obj["t_sim_s"] == 12.346
    assert "v" in obj["pedestres"][0] and "v" not in obj["pedestres"][1]
    t, ped = cd.ler_poses(texto)
    assert t == pytest.approx(12.346) and ped[0]["x"] == 1.235
    ordem = cd.ordenar_por_prim(ped)
    assert [p["prim"].rsplit("_", 1)[-1] for p in ordem] == ["0", "1"]


@pytest.mark.parametrize("texto,trecho", [
    ("{nao e json", "JSON invalido"),
    ('{"t_sim_s": 1.0}', "faltam chaves"),
    ('[1, 2]', "faltam chaves"),
    ('{"t_sim_s": 1.0, "pedestres": [{"prim": "p", "x": 1}]}', r"sem \['y', 'z'\]"),
    ('{"t_sim_s": 1.0, "pedestres": [{"prim": "p", "x": "a", "y": 1, "z": 2}]}', "nao numerica"),
    ('{"t_sim_s": "x", "pedestres": []}', "t_sim_s nao numerico"),
])
def test_ler_poses_recusa_formato_invalido_com_mensagem(texto, trecho):
    with pytest.raises(cd.FormatoCenaErro, match=trecho):
        cd.ler_poses(texto)


# ------------------------------------------------------------------ render product explicito da camera (#105)
CAMERA = "/World/quadrotor/body/Camera"
RES = (960, 540)


def _rp(path, cameras=(CAMERA,), res=RES):
    return {"path": path, "cameras": list(cameras), "resolucao": res}


def test_render_product_declarado_pelo_grafo_vence_mesmo_com_outro_da_mesma_camera():
    # dois produtos apontam para a camera (ex.: um de depuracao): o do grafo, explicito, e o escolhido; nunca o "primeiro"
    cand = [_rp("/Render/OmniverseKit/HydraTextures/Replicator"), _rp("/Render/OmniverseKit/HydraTextures/ros_cam")]
    assert cd.escolher_render_product(cand, CAMERA, RES, preferido="/Render/OmniverseKit/HydraTextures/ros_cam") \
        == "/Render/OmniverseKit/HydraTextures/ros_cam"


def test_render_product_sem_declaracao_exige_candidato_unico():
    assert cd.escolher_render_product([_rp("/R/a"), _rp("/R/lidar", cameras=("/World/lidar",))], CAMERA, RES) == "/R/a"
    with pytest.raises(cd.RenderProductErro, match="ambiguo"):
        cd.escolher_render_product([_rp("/R/a"), _rp("/R/b")], CAMERA, RES)
    with pytest.raises(cd.RenderProductErro, match="nenhum render product"):
        cd.escolher_render_product([_rp("/R/lidar", cameras=("/World/lidar",))], CAMERA, RES)


def test_render_product_declarado_inexistente_ou_de_outra_camera_levanta():
    with pytest.raises(cd.RenderProductErro, match="nao existe"):
        cd.escolher_render_product([_rp("/R/a")], CAMERA, RES, preferido="/R/fantasma")
    with pytest.raises(cd.RenderProductErro, match="nao aponta para a camera"):
        cd.escolher_render_product([_rp("/R/a"), _rp("/R/b", cameras=("/World/outra",))], CAMERA, RES, preferido="/R/b")


@pytest.mark.parametrize("res", [(1280, 720), (960, 541), (540, 960), None])
def test_render_product_com_resolucao_diferente_da_camera_levanta(res):
    with pytest.raises(cd.RenderProductErro, match="resolucao"):
        cd.escolher_render_product([_rp("/R/a", res=res)], CAMERA, RES, preferido="/R/a")
    with pytest.raises(cd.RenderProductErro, match="resolucao"):
        cd.escolher_render_product([_rp("/R/a", res=res)], CAMERA, RES)


def test_render_product_aceita_resolucao_como_lista_e_inteiros_numpy():
    assert cd.escolher_render_product([_rp("/R/a", res=[np.int32(960), np.int64(540)])], CAMERA, (960, 540)) == "/R/a"
