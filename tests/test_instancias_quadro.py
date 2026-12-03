"""Contrato `instancias` ponta a ponta (issue #93; #104): escritor (anotador) -> transporte (/drone/camera/instances, chave =
carimbo do image_raw) -> leitor do gravador (`cena_dinamica.instancias_da_mensagem` + `pareamento_gt`) -> classificacao do
`run_manifest`. O agente so carimba o quadro (`instancias_chave_ns`).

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


# ------------------------------------------------------------------ leitor da mensagem (gravador) e chave do agente
def _msg(sec, nano, dets):
    det = [SimpleNamespace(id=p, results=[SimpleNamespace(hypothesis=SimpleNamespace(class_id=c, score=1.0))],
                           bbox=SimpleNamespace(center=SimpleNamespace(position=SimpleNamespace(x=cx, y=cy)),
                                                size_x=w, size_y=h)) for p, c, cx, cy, w, h in dets]
    return SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=sec, nanosec=nano)), detections=det)


def test_leitor_da_mensagem_e_o_inverso_do_escritor_e_descarta_o_que_o_protocolo_nao_pontua():
    """`Detection2DArray` -> `instancias` (o que o gravador entrega ao pareador): inverso de `instancias_do_quadro`."""
    msg = _msg(1, 200, [(PED.prim, "pedestre", 120.0, 240.0, 40.0, 80.0), (VITIMA.prim, "vitima", 610.0, 288.0, 220.0, 16.0),
                        (ESTATICA.prim, "pessoa_estatica", 20.0, 30.0, 20.0, 40.0)])
    msg.detections.append(SimpleNamespace(id="/World/Victims/sem_resultado", results=[], bbox=None))     # sem hipotese: descarta
    lido = cd.instancias_da_mensagem(msg.detections)
    assert [i[se.INSTANCIA_PRIM] for i in lido] == [PED.prim, VITIMA.prim]
    assert lido[0][se.INSTANCIA_BBOX] == [100.0, 200.0, 140.0, 280.0] and lido[1][se.INSTANCIA_BBOX] == [500.0, 280.0, 720.0, 296.0]
    assert cd.instancias_da_mensagem(_msg(0, 0, []).detections) == []                                    # ninguem visivel = GT valido
    assert cd.instancias_do_quadro([PED, VITIMA]) == lido                                                # ida e volta


# ------------------------------------------------------------------ ros_tools (o agente so carimba o quadro)
ros_tools = pytest.importorskip("v2_vlm_drone.ros_tools")


def _imagem(sec, nano):
    return SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=sec, nanosec=nano)))


def test_o_agente_publica_so_a_chave_do_quadro_analisado_e_nao_tem_mais_o_gt():
    chave = ros_tools.V2RosTools._chave_do_frame(_imagem(1, 100))
    assert chave == {se.INSTANCIAS_CHAVE_NS_CAMPO: 1_000_000_100}                  # = cena_dinamica.chave_quadro do carimbo
    assert chave[se.INSTANCIAS_CHAVE_NS_CAMPO] == cd.chave_quadro(1, 100)
    for resto in ("_on_instancias", "_instancias_do_frame", "_instancias_quadro", "_INSTANCIAS_MAX_QUADROS"):
        assert not hasattr(ros_tools.V2RosTools, resto) and not hasattr(ros_tools, resto), resto
