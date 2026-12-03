"""O agregador (repositorio pai, skill analise-resultados) espelha o vocabulario da confirmacao estruturada (#92) e
valida o manifest que o `run_manifest` gera. Pula quando o repositorio pai nao esta presente."""

from __future__ import annotations

from test_manifest_confirmacao import PEDESTRE, VITIMA, obs_c02
from test_run_manifest import _agregador, _build, _com_deteccao, eventos_sucesso
from v2_vlm_drone import status_events as se
from v2_vlm_drone import tool_defs as td


def test_agregador_espelha_o_vocabulario_da_confirmacao():
    ar = _agregador()
    assert ar.POSTURAS == set(td.POSTURAS) and ar.BOX_ORIGENS == set(td.BOX_ORIGENS)
    assert ar.CLASSES_INSTANCIA == set(se.CLASSES_INSTANCIA)
    assert ar.CRITERIOS_CLASSE == {se.CRITERIO_CLASSE_INSTANCIA, se.CRITERIO_CLASSE_PROJECAO, se.CRITERIO_CLASSE_DISTANCIA}


def test_agregador_valida_o_manifest_gerado_com_e_sem_gt_por_frame_e_o_da_c01():
    ar = _agregador()
    for ins in ([VITIMA], [PEDESTRE], None):
        m = _build(_com_deteccao([obs_c02(instancias=ins)]))
        prob, _ = ar.validar_aditivos(m)
        assert prob == [], prob
    assert ar.validar_aditivos(_build(eventos_sucesso()))[0] == []   # c01: campos novos ausentes = aceito


def test_agregador_espelha_a_regra_unica_da_confirmacao_que_conta():
    """#96 (adendo do guardiao): nucleo, re-pontuacao, manifest e agregador dao a MESMA resposta nos casos de borda."""
    from test_confirmacao_rodada1_96 import CASOS_CONTA
    from v2_vlm_drone import confirmacao_instancia as ci
    from v2_vlm_drone import projecao_alvo as pa

    ar = _agregador()
    for conf, conta in CASOS_CONTA:
        assert ci.confirmacao_conta(conf)[0] is conta
        assert (pa.caixa_escolhida(conf) is not None) is conta
        if isinstance(conf, dict) and "found" not in conf:
            continue      # a lista do manifest so tem confirmacoes elegiveis e nao grava `found`: o espelho o aceita ausente
        assert ar.confirmacao_conta(conf) is conta, conf


def test_agregador_reprova_confirmacao_com_found_true_lying_e_box_null():
    ar = _agregador()
    m = _build(_com_deteccao([obs_c02(instancias=[VITIMA])]))
    assert ar.validar_aditivos(m)[0] == []
    m["deteccao"]["confirmacoes"][0]["box"] = None
    assert any("semantica unica" in p for p in ar.validar_aditivos(m)[0])


def test_agregador_aceita_o_vocabulario_novo_da_projecao_e_do_empate():
    ar = _agregador()
    m = _build(_com_deteccao([obs_c02(instancias=None)]))        # sem contexto: nao_verificavel por projecao
    assert m["deteccao"]["confirmacoes"][0]["criterio_classe"] == "projecao"
    assert ar.validar_aditivos(m)[0] == []
    m["deteccao"]["confirmacoes"][0]["dist_proj_m"] = "perto"
    assert any("dist_proj_m" in p for p in ar.validar_aditivos(m)[0])
