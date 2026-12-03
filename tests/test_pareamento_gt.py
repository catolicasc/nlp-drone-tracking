"""Pareamento quadro <-> GT por instancia no gravador (issue #104, achado 1 da revisao da #93). Puro, sem ROS.

A propriedade central: o desfecho de um quadro NAO depende da ordem em que imagem (via `tool_result`) e GT chegam.
"""

from __future__ import annotations

import itertools

import pytest

from v2_vlm_drone import cena_dinamica as cd
from v2_vlm_drone import pareamento_gt as pg
from v2_vlm_drone import status_events as se

NS = 1_000_000_000
PERIODO = 66_666_667                       # 15 Hz
VITIMA = {"prim": "/World/Victims/v1", "classe": "vitima", "bbox": [305.0, 295.0, 425.0, 345.0]}
PED = {"prim": "/World/Characters/pedestrians/pedestrians_0", "classe": "pedestre", "bbox": [10.0, 20.0, 50.0, 90.0]}


def quadro(i: int) -> int:
    return 5 * NS + i * PERIODO


def estados(p: pg.PareadorGt) -> list[tuple[int | None, str]]:
    return [(q.chave_ns, q.estado) for q in p.fechar_run()]


# ------------------------------------------------------------------ casamento
def test_gt_que_chega_antes_do_quadro_casa_na_hora():
    p = pg.PareadorGt()
    p.on_instancias(quadro(0), [VITIMA])
    q = p.registrar_quadro(quadro(0))
    assert (q.estado, q.instancias) == (se.GT_ESTADO_CASADO, [VITIMA]) and p.pendentes == 0


def test_gt_que_chega_depois_do_quadro_casa_quando_chega_e_nao_vira_projecao():
    p = pg.PareadorGt()
    assert p.registrar_quadro(quadro(0)) is None and p.pendentes == 1       # espera, nao decide
    p.on_instancias(quadro(0), [VITIMA, PED])
    assert p.pendentes == 0
    (q,) = p.fechar_run()
    assert (q.chave_ns, q.estado, q.instancias) == (quadro(0), se.GT_ESTADO_CASADO, [VITIMA, PED])


def test_tolerancia_de_ns_do_contrato_e_a_mesma_do_agente_antigo():
    p = pg.PareadorGt()
    p.on_instancias(quadro(0) + 1, [VITIMA])                  # o anotador arredonda 1 ns diferente do image_raw
    # so ha candidata aproximada: o quadro espera a janela (uma exata tardia ainda venceria, #110) e casa ao fechar
    assert p.registrar_quadro(quadro(0)) is None and p.pendentes == 1
    assert estados(p) == [(quadro(0), se.GT_ESTADO_CASADO)]
    p1 = pg.PareadorGt()
    p1.on_instancias(quadro(0) + 1, [VITIMA])
    assert p1.registrar_quadro(quadro(0) + 1_000_000) is None  # 1 ms = outro quadro: nunca herda o GT do vizinho
    assert estados(p1) == [(quadro(0) + 1_000_000, se.GT_ESTADO_EXPIRADO)]
    p2 = pg.PareadorGt()
    p2.registrar_quadro(quadro(1))
    p2.on_instancias(quadro(1) - 2, [PED])
    assert estados(p2) == [(quadro(1), se.GT_ESTADO_CASADO)]
    p3 = pg.PareadorGt()                                       # a janela fecha: a aproximada casa sem esperar o run acabar
    p3.on_instancias(quadro(0) + 1, [VITIMA])
    p3.registrar_quadro(quadro(0))
    p3.on_instancias(quadro(0) + 2 * NS, [])
    assert p3.pendentes == 0 and estados(p3) == [(quadro(0), se.GT_ESTADO_CASADO)]


def test_lista_vazia_e_gt_valido_nao_ausencia():
    p = pg.PareadorGt()
    p.on_instancias(quadro(0), [])
    q = p.registrar_quadro(quadro(0))
    assert q.estado == se.GT_ESTADO_CASADO and q.instancias == []
    assert pg.instancias_por_chave([q]) == {quadro(0): []}


# ------------------------------------------------------------------ espera limitada: expirado
def test_quadro_pendente_expira_quando_o_fluxo_de_gt_avanca_a_espera_sem_o_carimbo():
    p = pg.PareadorGt(espera_s=2.0)
    assert p.registrar_quadro(quadro(0)) is None
    p.on_instancias(quadro(1), [])                            # o fluxo andou 1 quadro: ainda dentro da espera
    p.on_instancias(quadro(0) + 2 * NS - 1, [])               # 1 ns antes de fechar a janela
    assert p.pendentes == 1
    p.on_instancias(quadro(0) + 2 * NS, [])                   # a janela fechou e o carimbo nao veio
    assert p.pendentes == 0 and estados(p) == [(quadro(0), se.GT_ESTADO_EXPIRADO)]


def test_gt_com_o_carimbo_do_quadro_depois_da_espera_nao_ressuscita_o_quadro():
    p = pg.PareadorGt(espera_s=1.0)
    p.registrar_quadro(quadro(0))
    p.on_instancias(quadro(0) + NS, [])                       # expira
    p.on_instancias(quadro(0), [VITIMA])                      # reordenacao extrema: o desfecho ja foi decidido
    assert estados(p) == [(quadro(0), se.GT_ESTADO_EXPIRADO)]


def test_fechar_o_run_expira_o_que_ainda_esperava():
    p = pg.PareadorGt()
    p.registrar_quadro(quadro(0))
    assert p.pendentes == 1
    assert estados(p) == [(quadro(0), se.GT_ESTADO_EXPIRADO)]


def test_topico_que_nunca_publicou_deixa_todos_os_quadros_expirados():
    p = pg.PareadorGt()
    for i in range(3):
        p.registrar_quadro(quadro(i))
    assert [e for _, e in estados(p)] == [se.GT_ESTADO_EXPIRADO] * 3 and p.mensagens == 0


def test_quadro_registrado_depois_de_o_fluxo_passar_da_espera_decide_na_hora_sem_pendencia():
    p = pg.PareadorGt(espera_s=2.0)
    for i in range(0, 200):                                   # ~13 s de GT; quadro(5) nunca foi publicado
        if i != 5:
            p.on_instancias(quadro(i), [])
    q = p.registrar_quadro(quadro(5))
    assert q.estado == se.GT_ESTADO_EXPIRADO and p.pendentes == 0


# ------------------------------------------------------------------ perdido
def test_quadro_mais_antigo_que_a_retencao_e_perdido_nao_expirado():
    p = pg.PareadorGt(espera_s=2.0, retencao_quadros=10)
    for i in range(50):
        p.on_instancias(quadro(i), [VITIMA])
    antigo = p.registrar_quadro(quadro(3))                    # o GT existiu, mas saiu do buffer antes do tool_result
    recente = p.registrar_quadro(quadro(49))
    assert antigo.estado == se.GT_ESTADO_PERDIDO and recente.estado == se.GT_ESTADO_CASADO
    assert p.registrar_quadro(quadro(100 + 5)) is None        # futuro dentro da espera: pendente, nao perdido


def test_quadro_analisado_sem_carimbo_e_perdido_e_conta_uma_vez_por_analise():
    p = pg.PareadorGt()
    assert p.registrar_quadro(None).estado == se.GT_ESTADO_PERDIDO
    assert p.registrar_quadro(None).estado == se.GT_ESTADO_PERDIDO
    assert [(q.chave_ns, q.estado) for q in p.fechar_run()] == [(None, se.GT_ESTADO_PERDIDO)] * 2


def test_mesmo_quadro_analisado_duas_vezes_conta_uma_vez():
    p = pg.PareadorGt()
    p.on_instancias(quadro(0), [VITIMA])
    p.registrar_quadro(quadro(0))
    assert p.registrar_quadro(quadro(0)).estado == se.GT_ESTADO_CASADO
    assert len(p.fechar_run()) == 1


# ------------------------------------------------------------------ run e relogio
def test_iniciar_run_zera_desfechos_mas_mantem_o_gt_recebido_antes_do_started():
    p = pg.PareadorGt()
    p.on_instancias(quadro(0), [VITIMA])                      # chegou antes do `started` (quadro analisado logo depois)
    p.registrar_quadro(quadro(7))
    p.iniciar_run()
    assert p.fechar_run() == []                               # o run anterior nao vaza para o novo
    assert p.registrar_quadro(quadro(0)).estado == se.GT_ESTADO_CASADO


def test_relogio_de_simulacao_que_recua_zera_o_buffer():
    p = pg.PareadorGt()
    p.on_instancias(quadro(0) + 100 * NS, [VITIMA])
    p.on_instancias(quadro(0), [PED])                         # Isaac reiniciado: tempo de simulacao voltou a ~5 s
    p.on_instancias(quadro(1), [PED, VITIMA])                 # o fluxo da epoca nova segue
    assert p.registrar_quadro(quadro(0) + 100 * NS) is None   # a chave antiga NAO casa com o GT da sessao anterior
    assert p.registrar_quadro(quadro(1)).instancias == [PED, VITIMA]
    # a 1a mensagem da epoca nova e julgada contra o fluxo ANTERIOR (K+100 s): para o quadro dela a janela ja tinha fechado
    assert p.registrar_quadro(quadro(0)) is None
    assert estados(p) == [(quadro(1), se.GT_ESTADO_CASADO), (quadro(0), se.GT_ESTADO_EXPIRADO),
                          (quadro(0) + 100 * NS, se.GT_ESTADO_EXPIRADO)]


def test_parametros_invalidos_sao_erro():
    with pytest.raises(ValueError):
        pg.PareadorGt(espera_s=-1)
    with pytest.raises(ValueError):
        pg.PareadorGt(retencao_quadros=0)


# ------------------------------------------------------------------ a propriedade: a ordem de chegada nao decide
def _desfecho(sequencia, espera_s=2.0):
    p = pg.PareadorGt(espera_s=espera_s)
    for passo in sequencia:
        if passo[0] == "gt":
            p.on_instancias(passo[1], passo[2])
        else:
            p.registrar_quadro(passo[1])
    return {q.chave_ns: (q.estado, q.instancias) for q in p.fechar_run()}


def test_o_desfecho_de_cada_quadro_e_o_mesmo_com_o_gt_antes_ou_depois_do_tool_result():
    """Dentro da janela de espera, GT antes do tool_result, depois, ou intercalado dao o MESMO resultado por quadro."""
    gt = [("gt", quadro(i), [VITIMA] if i % 2 == 0 else []) for i in range(6)]
    tr = [("tr", quadro(i)) for i in (1, 2, 4)]
    esperado = None
    for k in range(len(gt) + 1):                              # o tool_result de cada quadro entra em qualquer posicao
        for ordem in itertools.permutations(tr):
            seq = list(gt)
            for q in ordem:
                seq.insert(min(k, len(seq)), q)
            r = _desfecho(seq)
            esperado = esperado or r
            assert r == esperado, (k, ordem)
    assert esperado == {quadro(1): (se.GT_ESTADO_CASADO, []), quadro(2): (se.GT_ESTADO_CASADO, [VITIMA]),
                        quadro(4): (se.GT_ESTADO_CASADO, [VITIMA])}


def test_quadro_sem_gt_no_fluxo_expira_igual_com_tool_result_cedo_ou_tarde():
    """O quadro 3 nunca foi publicado: expirado com o tool_result registrado antes OU muito depois do fluxo passar."""
    gt = [("gt", quadro(i), []) for i in range(0, 120) if i != 3]
    cedo = _desfecho([("tr", quadro(3)), *gt])
    tarde = _desfecho([*gt, ("tr", quadro(3))])
    assert cedo == tarde == {quadro(3): (se.GT_ESTADO_EXPIRADO, None)}


# ------------------------------------------------------------------ resultado de percepcao -> quadros analisados
def test_chaves_dos_resultados_de_cada_tool():
    detect = {"ok": True, "found": True, "frame_t_wall": 1.0, se.INSTANCIAS_CHAVE_NS_CAMPO: 42}
    assert pg.chaves_dos_resultados(detect) == [42]
    scan = {"ok": True, "observations": [
        {"ok": True, "found": False, se.INSTANCIAS_CHAVE_NS_CAMPO: 10},
        {"ok": True, "found": True, se.INSTANCIAS_CHAVE_NS_CAMPO: 20},
        {"ok": False, "error": "sem imagem"},                                          # nao analisou quadro
        {"ok": True, "found": False, "frame_t_wall": 3.0},                              # analisou sem carimbo
        {"ok": True, "found": False}]}                                                  # nem quadro: ignora
    assert pg.chaves_dos_resultados(scan) == [10, 20, None]
    assert pg.chaves_dos_resultados({"ok": False, se.INSTANCIAS_CHAVE_NS_CAMPO: 1}) == []
    assert pg.chaves_dos_resultados({"ok": True, "found": False}) == [None]            # detect sem carimbo: perdido
    assert pg.chaves_dos_resultados({"ok": True, se.INSTANCIAS_CHAVE_NS_CAMPO: True}) == [None]   # bool nao e chave
    assert pg.chaves_dos_resultados([]) == [] and pg.chaves_dos_resultados({}) == []


# ------------------------------------------------------------------ contagem e indice
def test_contagem_fecha_a_conta_e_rejeita_estado_desconhecido():
    quadros = [{"chave_ns": 1, "estado": "casado", "instancias": []}, {"chave_ns": 2, "estado": "expirado", "instancias": None},
               pg.QuadroGt(None, se.GT_ESTADO_PERDIDO), pg.QuadroGt(3, se.GT_ESTADO_CASADO, [VITIMA])]
    n = pg.contagem_gt_por_frame(quadros)
    assert n == {"analisados": 4, "casados": 2, "perdidos": 1, "expirados": 1}
    assert tuple(n) == se.GT_POR_FRAME_CAMPOS and n["analisados"] == n["casados"] + n["perdidos"] + n["expirados"]
    assert pg.contagem_gt_por_frame([]) == dict.fromkeys(se.GT_POR_FRAME_CAMPOS, 0)
    with pytest.raises(ValueError, match="desconhecido"):
        pg.contagem_gt_por_frame([{"estado": "quase"}])
    assert pg.instancias_por_chave(quadros) == {1: [], 3: [VITIMA]}


def test_o_escritor_do_isaac_e_o_pareador_concordam_na_chave():
    """A chave do `image_raw` e o carimbo do anotador saem do mesmo `carimbo(t)`: sem erro de 1 ns na truncagem."""
    chave_img = cd.chave_quadro(*cd.carimbo(12.345))
    p = pg.PareadorGt()
    p.on_instancias(cd.chave_quadro(*cd.carimbo(12.345)), cd.instancias_do_quadro([cd.Instancia(VITIMA["prim"], "vitima", 305, 295, 425, 345, 1.0)]))
    assert p.registrar_quadro(chave_img).instancias == [VITIMA]
