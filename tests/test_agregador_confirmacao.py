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
    assert ar.CRITERIOS_CLASSE == {se.CRITERIO_CLASSE_INSTANCIA, se.CRITERIO_CLASSE_DISTANCIA}


def test_agregador_valida_o_manifest_gerado_com_e_sem_gt_por_frame_e_o_da_c01():
    ar = _agregador()
    for ins in ([VITIMA], [PEDESTRE], None):
        m = _build(_com_deteccao([obs_c02(instancias=ins)]))
        prob, _ = ar.validar_aditivos(m)
        assert prob == [], prob
    assert ar.validar_aditivos(_build(eventos_sucesso()))[0] == []   # c01: campos novos ausentes = aceito
