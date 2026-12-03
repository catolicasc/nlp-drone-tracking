"""Contrato `instancias` ponta a ponta (issue #93; parecer do guardiao, achado 3): escritor (anotador) -> transporte
(/drone/camera/instances, chave = carimbo do image_raw) -> `ros_tools` -> classificacao do `run_manifest`.

O escritor sintetico e a MESMA funcao que o app Isaac chama (`cena_dinamica.instancias_do_quadro`); a classificacao e a
do leitor (`confirmacao_instancia.instancia_da_caixa`). Sem ROS os testes do `ros_tools` sao pulados.
"""

from __future__ import annotations

from types import SimpleNamespace

import pytest

from v2_vlm_drone import cena_dinamica as cd
from v2_vlm_drone import status_events as se
from v2_vlm_drone.confirmacao_instancia import instancia_da_caixa

VITIMA = cd.Instancia("/World/Victims/victim_2", cd.CLASSE_VITIMA, 500, 280, 720, 296, 1.0)
PED = cd.Instancia("/World/Characters/pedestrians/pedestrians_0", cd.CLASSE_PEDESTRE, 100, 200, 140, 280, 0.9)
ESTATICA = cd.Instancia("/World/People/person_1", cd.CLASSE_PESSOA_ESTATICA, 10, 10, 30, 50, 1.0)


def test_constantes_do_escritor_sao_as_do_contrato_do_leitor():
    assert (cd.CLASSE_VITIMA, cd.CLASSE_PEDESTRE) == (se.INSTANCIA_CLASSE_VITIMA, se.INSTANCIA_CLASSE_PEDESTRE)
    lista = cd.instancias_do_quadro([VITIMA, PED, ESTATICA])
    assert [tuple(sorted(i)) for i in lista] == [(se.INSTANCIA_BBOX, se.INSTANCIA_CLASSE, se.INSTANCIA_PRIM)] * 2
    assert [i[se.INSTANCIA_CLASSE] for i in lista] == ["vitima", "pedestre"]          # pessoa estatica nao entra
    assert lista[0][se.INSTANCIA_BBOX] == [500.0, 280.0, 720.0, 296.0]


def test_ida_e_volta_escritor_leitor_classifica_pela_caixa_do_quadro():
    lista = cd.instancias_do_quadro([VITIMA, PED])
    assert instancia_da_caixa([505, 281, 715, 297], lista)[:2] == (se.CLASSE_INSTANCIA_VITIMA, VITIMA.prim)
    assert instancia_da_caixa([98, 205, 142, 282], lista)[:2] == (se.CLASSE_INSTANCIA_PEDESTRE, PED.prim)
    assert instancia_da_caixa([300, 100, 340, 140], lista)[0] == se.CLASSE_INSTANCIA_NENHUMA
    assert instancia_da_caixa([505, 281, 715, 297], None)[0] == se.CLASSE_INSTANCIA_SEM_GT
    assert instancia_da_caixa([505, 281, 715, 297], [{"prim": "x", "classe": "vitima"}])[0] == se.CLASSE_INSTANCIA_GT_INVALIDO


def test_chave_do_quadro_e_o_carimbo_em_ns_e_o_carimbo_do_anotador_ida_e_volta():
    sec, nano = cd.carimbo(12.345)
    assert (sec, nano) == (12, 345_000_000) and cd.chave_quadro(sec, nano) == 12_345_000_000
    assert cd.carimbo(0.072) == (0, 72_000_000) and cd.carimbo(5.0) == (5, 0)       # sem erro de 1 ns na truncagem
    assert cd.carimbo(0.9999999996) == (1, 0)


# ------------------------------------------------------------------ ros_tools (pareamento por chave)
ros_tools = pytest.importorskip("v2_vlm_drone.ros_tools")


def _msg(sec, nano, dets):
    det = [SimpleNamespace(id=p, results=[SimpleNamespace(hypothesis=SimpleNamespace(class_id=c, score=1.0))],
                           bbox=SimpleNamespace(center=SimpleNamespace(position=SimpleNamespace(x=cx, y=cy)),
                                                size_x=w, size_y=h)) for p, c, cx, cy, w, h in dets]
    return SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=sec, nanosec=nano)), detections=det)


def _imagem(sec, nano):
    return SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=sec, nanosec=nano)))


def _tools():
    return ros_tools.V2RosTools.__new__(ros_tools.V2RosTools)


def test_ros_tools_pareia_instancias_pela_chave_da_imagem_analisada_nao_pelo_ultimo_recebido():
    t = _tools()
    assert t._instancias_do_frame(_imagem(1, 0)) == {}                                 # topico nunca chegou (c01)
    t._on_instancias(_msg(1, 100, [(VITIMA.prim, "vitima", 610.0, 288.0, 220.0, 16.0)]))
    t._on_instancias(_msg(1, 200, [(PED.prim, "pedestre", 120.0, 240.0, 40.0, 80.0),
                                   (ESTATICA.prim, "pessoa_estatica", 20.0, 30.0, 20.0, 40.0)]))
    a = t._instancias_do_frame(_imagem(1, 100))
    assert [i["prim"] for i in a[se.INSTANCIAS_CAMPO]] == [VITIMA.prim] and a["instancias_chave_ns"] == 1_000_000_100
    b = t._instancias_do_frame(_imagem(1, 200))
    assert [i["prim"] for i in b[se.INSTANCIAS_CAMPO]] == [PED.prim]
    # 1 ns de diferenca no arredondamento do carimbo (Isaac) ainda pareia; 1 ms de diferenca (outro quadro) nao
    assert se.INSTANCIAS_CAMPO in t._instancias_do_frame(_imagem(1, 101))
    assert se.INSTANCIAS_CAMPO in t._instancias_do_frame(_imagem(1, 98))
    assert se.INSTANCIAS_CAMPO not in t._instancias_do_frame(_imagem(1, 1_000_100))
    # imagem de um quadro sem mensagem de instancias: NAO herda a do ultimo recebido (sem o campo = sem_gt_por_frame)
    c = t._instancias_do_frame(_imagem(1, 300))
    assert se.INSTANCIAS_CAMPO not in c and c["instancias_chave_ns"] == 1_000_000_300
    # quadro com a mensagem presente e VAZIA (ninguem visivel) e GT valido: lista vazia, nao ausencia
    t._on_instancias(_msg(2, 0, []))
    assert t._instancias_do_frame(_imagem(2, 0))[se.INSTANCIAS_CAMPO] == []


def test_ros_tools_guarda_so_os_ultimos_quadros():
    t = _tools()
    for k in range(ros_tools._INSTANCIAS_MAX_QUADROS + 10):
        t._on_instancias(_msg(0, k, []))
    assert len(t._instancias_quadro) == ros_tools._INSTANCIAS_MAX_QUADROS
    assert se.INSTANCIAS_CAMPO not in t._instancias_do_frame(_imagem(0, 0))             # o mais antigo saiu
