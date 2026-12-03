"""O agregador (repositorio pai, skill analise-resultados) espelha o vocabulario e a regra da associacao do quadro (#102)
e valida o manifest que o `run_manifest` gera. Pula quando o repositorio pai nao esta presente."""

from __future__ import annotations

import copy

from test_associacao_quadro_102 import _manifesto
from test_manifest_confirmacao import assoc_quadro, obs_c02
from test_run_manifest import _agregador, _build, _com_deteccao
from v2_vlm_drone import frame_pose as fp
from v2_vlm_drone import run_manifest as rm
from v2_vlm_drone import status_events as se


def test_agregador_espelha_o_vocabulario_da_associacao():
    ar = _agregador()
    assert ar.ASSOCIACOES_QUADRO == set(fp.ASSOCIACOES_QUADRO)
    assert ar.MOTIVOS_PROJECAO_ASSOCIACAO == set(se.MOTIVOS_PROJECAO_ASSOCIACAO)
    assert ar.CAMPOS_ASSOCIACAO == rm.CAMPOS_ASSOCIACAO
    assert {"pose_dt_max_s", "camera_info_dt_max_s"} <= set(ar.AMOSTRAGEM_NUMEROS)


def test_agregador_valida_o_manifest_gerado_com_e_sem_associacao():
    ar = _agregador()
    for assoc in (assoc_quadro(), assoc_quadro(pose="indisponivel"), assoc_quadro(camera_info="indisponivel")):
        prob, _ = ar.validar_aditivos(_manifesto(assoc))
        assert prob == [], prob
    ev = _com_deteccao([obs_c02()], amostragem={"pose_dt_max_s": 0.1, "camera_info_dt_max_s": 0.5})
    assert ar.validar_aditivos(_build(ev))[0] == []


def test_agregador_reprova_projecao_pontuada_sem_associacao_e_tipos_errados():
    ar = _agregador()
    m = _manifesto(assoc_quadro())
    assert _prob(ar, m) == []
    for campo, valor, trecho in (("associacao", "recepcao", "fora de"), ("calibracao", "talvez", "fora de"),
                                 ("pose_dt_s", "rapido", "pose_dt_s"), ("motivo_associacao", 3, "motivo_associacao")):
        ruim = copy.deepcopy(m)
        ruim["deteccao"]["confirmacoes"][0][campo] = valor
        assert any(trecho in p for p in _prob(ar, ruim)), campo
    # `verdadeira` por projecao sem pose associada: o builder nunca a grava; o validador a reprova
    ruim = copy.deepcopy(m)
    ruim["deteccao"]["confirmacoes"][0]["associacao"] = "indisponivel"
    assert any("exige pose e calibracao associadas" in p for p in _prob(ar, ruim))
    ruim = copy.deepcopy(m)
    ruim["deteccao"]["confirmacoes"][0]["motivo_projecao"] = "pose_nao_associada"      # motivo de nao verificavel em classe verdadeira
    assert any("exige classe nao_verificavel" in p for p in _prob(ar, ruim))
    # amostragem com tolerancia nao numerica
    ruim = copy.deepcopy(m)
    ruim["config"]["amostragem"] = {"pose_dt_max_s": "0,1"}
    assert any("pose_dt_max_s" in p for p in _prob(ar, ruim))


def _prob(ar, m):
    return ar.validar_aditivos(m)[0]
