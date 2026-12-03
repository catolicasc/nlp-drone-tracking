"""confirmacao_instancia + anotacao_caixas (issue #92): selecao, abstencao e postura por instancia. Puro, sem ROS."""

from __future__ import annotations

import json

import numpy as np
import pytest

from v2_vlm_drone import anotacao_caixas, confirmacao_instancia as ci
from v2_vlm_drone.postura_caixa import classificar_postura
from v2_vlm_drone.tool_defs import (
    BOX_ORIGEM_VLM, BOX_ORIGEM_YOLO, CONFIRMACAO_CAMPOS, CONFIRMACAO_CAMPOS_OPCIONAIS, MOTIVO_BOX_ID_INVALIDO,
    MOTIVO_CAIXA_INVALIDA, MOTIVO_NAO_DEITADA, MOTIVO_POSTURA_INCERTA, MOTIVO_POSTURA_INVALIDA,
    MOTIVO_RESPOSTA_INVALIDA, MOTIVO_SEM_CAIXA, MOTIVO_SEM_DETECCAO, MOTIVO_VLM_ABSTEVE, MOTIVOS_CONFIRMACAO,
    POSTURA_CONFIRMADORA, POSTURA_LYING, POSTURA_STANDING, POSTURA_UNKNOWN,
)

pytestmark = pytest.mark.usefixtures("politica_classificador")    # mecanica do classificador (b); o default (a): test_postura_politica.py

FRAME = (960.0, 540.0)
DEITADA = [300.0, 300.0, 420.0, 340.0]    # 120 x 40: r = 3,0
EM_PE = [500.0, 200.0, 540.0, 300.0]      # 40 x 100: r = 0,4
AMBIGUA = [100.0, 100.0, 150.0, 150.0]    # 50 x 50: r = 1,0


def det(box, conf=0.8):
    return {"confidence": conf, "bbox_xyxy": list(box)}


# ---------------------------------------------------------------- postura por caixa (razao; a geometria: test_postura_caixa.py)
def _postura(box, frame=FRAME):
    return classificar_postura(box, frame)[0]


@pytest.mark.parametrize("box,esperado", [
    (DEITADA, POSTURA_LYING), (EM_PE, POSTURA_STANDING), (AMBIGUA, POSTURA_UNKNOWN),
    ([0, 0, 0, 0], POSTURA_UNKNOWN), ([10, 10, 5, 20], POSTURA_UNKNOWN), ([1, 2, 3], POSTURA_UNKNOWN),
    ([1, 2, float("nan"), 4], POSTURA_UNKNOWN),
])
def test_postura_por_caixa(box, esperado):
    assert _postura(box) == esperado


def test_postura_limiares_inclusivos():
    assert _postura([0 + 100, 100, 100 + 120, 200]) == POSTURA_LYING      # r = 1,2 exato
    assert _postura([100, 100, 180, 200]) == POSTURA_STANDING             # r = 0,8 exato
    assert _postura([100, 100, 219, 200]) == POSTURA_UNKNOWN              # r = 1,19


def test_postura_caixa_cortada_nao_decide():
    # corpo em pe cortado embaixo parece largo: lying vira unknown (nao confirma)
    assert _postura([300, 480, 480, 540]) == POSTURA_UNKNOWN
    # deitada cortada na lateral parece estreita: standing vira unknown
    assert _postura([0, 200, 40, 300]) == POSTURA_UNKNOWN
    # sem o quadro nao ha como saber da borda: regra da razao pura
    assert _postura([300, 480, 480, 540], None) == POSTURA_LYING


def test_unica_postura_que_confirma_e_lying():
    assert POSTURA_CONFIRMADORA == POSTURA_LYING


# ---------------------------------------------------------------- selecao pelo YOLO (yolo_only, varredura, hybrid sem VLM)
def test_yolo_escolhe_a_deitada_de_maior_confianca_e_ignora_a_de_pe():
    c = ci.por_yolo([det(EM_PE, 0.99), det(DEITADA, 0.6), det([600, 300, 720, 340], 0.9)], FRAME)
    assert (c.found, c.posture, c.box_origem, c.abstain, c.motivo) == (True, POSTURA_LYING, BOX_ORIGEM_YOLO, False, "")
    assert c.box == (600.0, 300.0, 720.0, 340.0) and c.box_id == 3 and c.box_conf == 0.9 and c.n_candidatos == 3


def test_yolo_so_pessoa_em_pe_e_negativa_clara_nao_abstencao():
    c = ci.por_yolo([det(EM_PE), det([700, 100, 740, 200])], FRAME)
    assert (c.found, c.posture, c.abstain, c.motivo, c.box) == (False, POSTURA_STANDING, False, MOTIVO_NAO_DEITADA, None)


def test_yolo_postura_indecidivel_sem_deitada_abstem():
    c = ci.por_yolo([det(EM_PE), det(AMBIGUA)], FRAME)
    assert (c.found, c.abstain, c.motivo, c.box) == (False, True, MOTIVO_POSTURA_INCERTA, None)


def test_yolo_deitada_prevalece_sobre_ambigua():
    assert ci.por_yolo([det(AMBIGUA, 0.99), det(DEITADA, 0.5)], FRAME).found is True


def test_yolo_sem_caixas():
    c = ci.por_yolo([], FRAME)
    assert (c.found, c.abstain, c.motivo, c.box_origem, c.n_candidatos) == (False, False, MOTIVO_SEM_DETECCAO, BOX_ORIGEM_YOLO, 0)


# ---------------------------------------------------------------- hibrido: o VLM escolhe UMA caixa numerada
def resp(**kw):
    base = {"box_id": 2, "posture": "lying", "abstain": False, "confidence": "high", "description": "pessoa no chao"}
    base.update(kw)
    return json.dumps(base)


DETS = [det(EM_PE, 0.9), det(DEITADA, 0.7), det(AMBIGUA, 0.5)]


def test_hibrido_confirma_a_caixa_escolhida_pelo_vlm():
    c = ci.por_vlm_hibrido(resp(), DETS)
    assert (c.found, c.posture, c.box_origem, c.abstain) == (True, POSTURA_LYING, BOX_ORIGEM_YOLO, False)
    assert c.box == tuple(DEITADA) and c.box_id == 2 and c.box_conf == 0.7 and c.n_candidatos == 3
    assert c.description == "pessoa no chao"


def test_hibrido_a_caixa_vem_do_yolo_nao_do_texto_do_vlm():
    # o VLM escolhe o NUMERO; a regra de postura por razao NAO e consultada (o veredito de postura e do VLM)
    c = ci.por_vlm_hibrido(resp(box_id=1), DETS)
    assert c.found and c.box == tuple(EM_PE)


@pytest.mark.parametrize("bid", [0, 4, -1, 2.5, "2", True, [2]])
def test_hibrido_box_id_invalido_abstem(bid):
    c = ci.por_vlm_hibrido(resp(box_id=bid), DETS)
    assert (c.found, c.abstain, c.motivo, c.box) == (False, True, MOTIVO_BOX_ID_INVALIDO, None)


def test_hibrido_lying_sem_box_id_abstem():
    c = ci.por_vlm_hibrido(resp(box_id=None), DETS)
    assert (c.found, c.abstain, c.motivo) == (False, True, MOTIVO_SEM_CAIXA)


def test_hibrido_abstencao_explicita_do_vlm():
    c = ci.por_vlm_hibrido(resp(abstain=True), DETS)
    assert (c.found, c.abstain, c.motivo) == (False, True, MOTIVO_VLM_ABSTEVE)


def test_hibrido_em_pe_nao_confirma_e_nao_e_abstencao():
    c = ci.por_vlm_hibrido(resp(posture="standing", box_id=1), DETS)
    assert (c.found, c.posture, c.abstain, c.motivo, c.box) == (False, POSTURA_STANDING, False, MOTIVO_NAO_DEITADA, None)


def test_hibrido_postura_unknown_abstem():
    c = ci.por_vlm_hibrido(resp(posture="unknown"), DETS)
    assert (c.found, c.abstain, c.motivo) == (False, True, MOTIVO_POSTURA_INCERTA)


def test_hibrido_postura_fora_do_vocabulario_ou_resposta_ilegivel_nao_confirma():
    assert ci.por_vlm_hibrido(resp(posture="sitting"), DETS).motivo == MOTIVO_POSTURA_INVALIDA
    for texto in ("ha uma pessoa deitada", "", "{}", '{"posture": 3}', resp(abstain="false")):
        c = ci.por_vlm_hibrido(texto, DETS)
        assert (c.found, c.abstain, c.motivo) == (False, True, MOTIVO_RESPOSTA_INVALIDA)


def test_hibrido_aceita_cerca_markdown_e_texto_em_volta():
    assert ci.por_vlm_hibrido("```json\n" + resp() + "\n```", DETS).found
    assert ci.por_vlm_hibrido("Resposta: " + resp() + " fim", DETS).found


# ---------------------------------------------------------------- vlm_only: o VLM devolve a caixa normalizada
def resp_caixa(**kw):
    base = {"posture": "lying", "box": [0.25, 0.5, 0.5, 0.6], "abstain": False, "confidence": "medium", "description": "vitima"}
    base.update(kw)
    return json.dumps(base)


def test_vlm_only_confirma_e_converte_a_caixa_para_pixels():
    c = ci.por_vlm_caixa(resp_caixa(), FRAME)
    assert (c.found, c.posture, c.box_origem, c.abstain) == (True, POSTURA_LYING, BOX_ORIGEM_VLM, False)
    assert c.box == pytest.approx((240.0, 270.0, 480.0, 324.0)) and c.box_norm == (0.25, 0.5, 0.5, 0.6)
    assert c.box_id is None and c.box_conf is None


@pytest.mark.parametrize("box", [
    [240, 270, 480, 324],            # pixels em vez de 0-1
    [0.5, 0.5, 0.25, 0.6],           # x1 > x2
    [0.1, 0.1, 0.1, 0.2],            # degenerada
    [0.1, 0.1, 0.105, 0.5],          # estreita demais
    [0.0, 0.0, 1.0, 1.0],            # o quadro inteiro nao e UMA instancia
    [0.1, 0.1, 0.2],                 # 3 numeros
    ["a", 0.1, 0.2, 0.3],
    [-0.1, 0.1, 0.2, 0.3],
    "0.1,0.1,0.2,0.3",
])
def test_vlm_only_caixa_invalida_abstem(box):
    c = ci.por_vlm_caixa(resp_caixa(box=box), FRAME)
    assert (c.found, c.abstain, c.motivo, c.box) == (False, True, MOTIVO_CAIXA_INVALIDA, None)


def test_vlm_only_lying_sem_caixa_abstem():
    c = ci.por_vlm_caixa(resp_caixa(box=None), FRAME)
    assert (c.found, c.abstain, c.motivo) == (False, True, MOTIVO_SEM_CAIXA)


def test_vlm_only_em_pe_e_abstencao_seguem_a_mesma_semantica_do_hibrido():
    assert ci.por_vlm_caixa(resp_caixa(posture="standing"), FRAME).motivo == MOTIVO_NAO_DEITADA
    assert ci.por_vlm_caixa(resp_caixa(abstain=True), FRAME).motivo == MOTIVO_VLM_ABSTEVE
    assert ci.por_vlm_caixa(resp_caixa(posture="unknown"), FRAME).abstain is True
    assert ci.por_vlm_caixa("texto livre", FRAME).motivo == MOTIVO_RESPOSTA_INVALIDA


def test_found_booleano_legado_do_vlm_nao_confirma():
    """O formato da c01 (`found: true`, sem postura) nao confirma mais: so `posture=lying`."""
    assert ci.por_vlm_caixa('{"found": true, "confidence": "high", "description": "x"}', FRAME).found is False
    assert ci.por_vlm_hibrido('{"found": true}', DETS).found is False


# ---------------------------------------------------------------- contrato
def test_to_dict_tem_os_campos_do_contrato_e_os_opcionais_so_quando_presentes():
    d = ci.por_vlm_hibrido(resp(), DETS).to_dict()
    assert set(CONFIRMACAO_CAMPOS) <= set(d) and set(d) - set(CONFIRMACAO_CAMPOS) <= set(CONFIRMACAO_CAMPOS_OPCIONAIS)
    assert d["box"] == [300.0, 300.0, 420.0, 340.0]
    json.dumps(d)
    nu = ci.confirmacao_vazia(BOX_ORIGEM_VLM, MOTIVO_SEM_DETECCAO).to_dict()
    assert set(nu) == set(CONFIRMACAO_CAMPOS) and nu["box"] is None


def test_todo_motivo_produzido_esta_no_vocabulario():
    produzidos = [
        ci.por_yolo([], FRAME), ci.por_yolo([det(EM_PE)], FRAME), ci.por_yolo([det(AMBIGUA)], FRAME),
        ci.por_yolo([det(DEITADA)], FRAME), ci.por_vlm_hibrido(resp(), DETS), ci.por_vlm_hibrido("x", DETS),
        ci.por_vlm_caixa(resp_caixa(), FRAME), ci.por_vlm_caixa(resp_caixa(box=None), FRAME),
    ]
    assert {c.motivo for c in produzidos} <= MOTIVOS_CONFIRMACAO


def test_prompts_trazem_o_formato_exigido():
    h = ci.prompt_hibrido("mulher de camisa azul", 3)
    assert "1 a 3" in h and "box_id" in h and "abstain" in h and "mulher de camisa azul" in h
    v = ci.prompt_vlm_only("")
    assert "NORMALIZADAS" in v and '"box"' in v and "posture" in v and "descrição:" not in v
    assert "box_id" not in v


def test_extrair_objeto_json():
    assert ci.extrair_objeto_json('xx {"a": 1} yy') == {"a": 1}
    assert ci.extrair_objeto_json("[1, 2]") is None and ci.extrair_objeto_json("") is None


# ---------------------------------------------------------------- anotacao_caixas
def test_desenha_caixas_numeradas_sem_alterar_a_entrada():
    img = np.full((100, 200, 3), 50, dtype=np.uint8)
    orig = img.copy()
    out = anotacao_caixas.desenhar_caixas_numeradas(img, [[40, 40, 120, 90], [150, 40, 190, 90]])
    assert np.array_equal(img, orig) and out.shape == img.shape
    assert tuple(out[40, 60]) == anotacao_caixas.CORES[0]       # borda superior da caixa 1
    assert tuple(out[40, 160]) == anotacao_caixas.CORES[1]      # borda superior da caixa 2
    assert tuple(out[65, 80]) == (50, 50, 50)                   # interior intacto
    assert (out != img).any(axis=2).sum() > 0


def test_numero_dois_digitos_e_caixa_na_borda_nao_estouram():
    img = np.zeros((60, 80, 3), dtype=np.uint8)
    caixas = [[0, 0, 79, 59]] * 12 + [[float("nan")] * 4, [-20, -20, 500, 500]]
    out = anotacao_caixas.desenhar_caixas_numeradas(img, caixas)
    assert out.shape == img.shape


def test_rgb_invalido_levanta():
    with pytest.raises(ValueError):
        anotacao_caixas.desenhar_caixas_numeradas(np.zeros((4, 4), dtype=np.uint8), [])
