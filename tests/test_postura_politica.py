"""Politica de postura dos bracos sem VLM (issue #111): (b) `classificador` x (a) `qualquer_pessoa`, trocada num ponto so
(`confirmacao_instancia.POLITICA_POSTURA_SEM_VLM` / `politica_postura_sem_vlm()`), e a evidencia que a sustenta
(`docs/validacao_postura.json`, gravado por `scripts/validar_postura.py`). Puro, sem ROS."""

from __future__ import annotations

import json
from pathlib import Path

import pytest

from v2_vlm_drone import confirmacao_instancia as ci
from v2_vlm_drone import postura_caixa as pc
from v2_vlm_drone.tool_defs import (
    BOX_ORIGEM_YOLO, MOTIVO_CAIXA_INVALIDA, MOTIVO_NAO_DEITADA, MOTIVO_POSTURA_INCERTA, MOTIVO_POSTURA_NAO_AVALIADA,
    MOTIVO_SEM_DETECCAO, MOTIVOS_CONFIRMACAO, POLITICA_POSTURA_CLASSIFICADOR, POLITICA_POSTURA_QUALQUER_PESSOA,
    POLITICAS_POSTURA_SEM_VLM, POSTURA_CONFIRMADORA, POSTURA_LYING,
)
from test_postura_caixa import FRAME, INTR, MONTAGEM, deitada, em_pe, pose

ROOT = Path(__file__).resolve().parents[1]
DEITADA = [300.0, 300.0, 420.0, 340.0]
EM_PE = [500.0, 200.0, 540.0, 300.0]
AMBIGUA = [100.0, 100.0, 150.0, 150.0]


def det(box, conf=0.8):
    return {"confidence": conf, "bbox_xyxy": list(box)}


# ---------------------------------------------------------------- a constante unica e a evidencia que a sustenta
def test_a_politica_efetiva_e_a_da_medicao_registrada_em_docs():
    j = json.loads((ROOT / "docs" / "validacao_postura.json").read_text(encoding="utf-8"))
    assert ci.politica_postura_sem_vlm() == j["politica"] == ci.POLITICA_POSTURA_SEM_VLM
    assert j["politica"] in POLITICAS_POSTURA_SEM_VLM
    # (b) so com a medicao VALIDADA; qualquer outra coisa (reprovada, inconclusiva) = (a)
    assert (j["politica"] == POLITICA_POSTURA_CLASSIFICADOR) == (j["status"] == "validada")
    if j["status"] == "validada":
        assert j["acuracia"] >= j["limiar_acuracia"] and all(r >= j["limiar_acuracia"] for r in j["recall"].values())
        assert all(n >= j["n_min_por_classe"] for n in j["n_por_classe"].values())


def test_trocar_de_politica_e_editar_uma_constante(monkeypatch):
    caixas = [det(EM_PE)]
    monkeypatch.setattr(ci, "POLITICA_POSTURA_SEM_VLM", POLITICA_POSTURA_QUALQUER_PESSOA)
    assert ci.politica_postura_sem_vlm() == POLITICA_POSTURA_QUALQUER_PESSOA and ci.por_yolo(caixas, FRAME).found is True
    monkeypatch.setattr(ci, "POLITICA_POSTURA_SEM_VLM", POLITICA_POSTURA_CLASSIFICADOR)
    assert ci.politica_postura_sem_vlm() == POLITICA_POSTURA_CLASSIFICADOR and ci.por_yolo(caixas, FRAME).found is False


@pytest.mark.parametrize("valor", ["", "b", None, "QUALQUER_PESSOA"])
def test_politica_invalida_e_erro_explicito_nunca_um_padrao_silencioso(monkeypatch, valor):
    monkeypatch.setattr(ci, "POLITICA_POSTURA_SEM_VLM", valor)
    with pytest.raises(ValueError):
        ci.politica_postura_sem_vlm()
    with pytest.raises(ValueError):
        ci.por_yolo([det(EM_PE)], FRAME)
    with pytest.raises(ValueError):
        ci.por_yolo([det(EM_PE)], FRAME, politica="x")


def test_regra_confirmacao_registra_a_politica_e_as_constantes_da_geometria():
    r = ci.regra_confirmacao()
    assert r["politica_postura_sem_vlm"] == ci.politica_postura_sem_vlm()
    assert (r["razao_deitada_min"], r["razao_em_pe_max"]) == (pc.RAZAO_DEITADA_MIN, pc.RAZAO_EM_PE_MAX)
    assert (r["altura_pe_min_m"], r["extensao_deitada_min_m"], r["extensao_deitada_max_m"]) == (
        pc.ALTURA_PE_MIN_M, pc.EXTENSAO_DEITADA_MIN_M, pc.EXTENSAO_DEITADA_MAX_M)
    json.dumps(r)                       # vai a `started.amostragem` -> manifest


# ---------------------------------------------------------------- (b) classificador
def test_classificador_confirma_so_a_deitada_e_abstem_na_duvida():
    c = ci.por_yolo([det(EM_PE, 0.99), det(DEITADA, 0.6)], FRAME, politica=POLITICA_POSTURA_CLASSIFICADOR)
    assert (c.found, c.posture, c.box_origem, c.motivo) == (True, POSTURA_LYING, BOX_ORIGEM_YOLO, "") and c.box_id == 2
    c = ci.por_yolo([det(EM_PE)], FRAME, politica=POLITICA_POSTURA_CLASSIFICADOR)
    assert (c.found, c.abstain, c.motivo) == (False, False, MOTIVO_NAO_DEITADA)
    c = ci.por_yolo([det(EM_PE), det(AMBIGUA)], FRAME, politica=POLITICA_POSTURA_CLASSIFICADOR)
    assert (c.found, c.abstain, c.motivo) == (False, True, MOTIVO_POSTURA_INCERTA)


def test_o_classificador_usa_a_geometria_quando_recebe_pose_e_intrinsecos():
    box = deitada(6.0, 0.0, p=pose(3.0))                    # deitada na visada: a razao a ve como "em pe"
    sem = ci.por_yolo([det(box)], FRAME, politica=POLITICA_POSTURA_CLASSIFICADOR)
    com = ci.por_yolo([det(box)], FRAME, pose(3.0), INTR, montagem=MONTAGEM, politica=POLITICA_POSTURA_CLASSIFICADOR)
    assert sem.found is False and com.found is True and com.posture == POSTURA_LYING
    de_pe = em_pe(12.0)
    assert ci.por_yolo([det(de_pe)], FRAME, pose(), INTR, montagem=MONTAGEM, politica=POLITICA_POSTURA_CLASSIFICADOR).found is False


def test_por_yolo_so_chama_o_classificador_unico():
    """`por_yolo` e o baseline decidem pela MESMA funcao: nenhuma segunda regra de postura no modulo."""
    fonte = (ROOT / "ros2_ws" / "src" / "v2_vlm_drone" / "v2_vlm_drone" / "confirmacao_instancia.py").read_text(encoding="utf-8")
    assert "classificar_postura(" in fonte and "RAZAO_DEITADA_MIN <=" not in fonte and "def postura_por_caixa" not in fonte
    assert not hasattr(ci, "postura_por_caixa")


# ---------------------------------------------------------------- (a) qualquer pessoa
def test_qualquer_pessoa_confirma_a_caixa_valida_de_maior_confianca_sem_avaliar_a_postura():
    c = ci.por_yolo([det(EM_PE, 0.7), det(DEITADA, 0.6), det(AMBIGUA, 0.9)], FRAME, politica=POLITICA_POSTURA_QUALQUER_PESSOA)
    assert (c.found, c.posture, c.abstain, c.motivo, c.box_origem) == (
        True, POSTURA_CONFIRMADORA, False, MOTIVO_POSTURA_NAO_AVALIADA, BOX_ORIGEM_YOLO)
    assert c.box == tuple(AMBIGUA) and c.box_id == 3 and c.box_conf == 0.9 and c.n_candidatos == 3
    assert MOTIVO_POSTURA_NAO_AVALIADA in MOTIVOS_CONFIRMACAO
    assert ci.confirmacao_conta(c.to_dict()) == (True, "")      # a MESMA regra do manifest e do agregador conta a confirmacao


def test_qualquer_pessoa_ignora_caixa_invalida_e_se_abstem_sem_nenhuma_valida():
    c = ci.por_yolo([det([10, 10, 5, 20], 0.99), det(EM_PE, 0.5), det([900, 100, 1100, 140], 0.9)], FRAME,
                    politica=POLITICA_POSTURA_QUALQUER_PESSOA)
    assert c.found is True and c.box == tuple(EM_PE) and c.box_id == 2
    c = ci.por_yolo([det([10, 10, 5, 20]), det([1, 2, float("nan"), 4])], FRAME, politica=POLITICA_POSTURA_QUALQUER_PESSOA)
    assert (c.found, c.abstain, c.motivo) == (False, True, MOTIVO_CAIXA_INVALIDA)


def test_sem_caixas_e_sem_deteccao_nas_duas_politicas():
    for politica in POLITICAS_POSTURA_SEM_VLM:
        c = ci.por_yolo([], FRAME, politica=politica)
        assert (c.found, c.abstain, c.motivo, c.n_candidatos) == (False, False, MOTIVO_SEM_DETECCAO, 0)


def test_o_default_do_repositorio_vale_para_o_agente_e_o_baseline(monkeypatch):
    """Sem `politica` explicita `por_yolo` le a constante: o agente (`ros_tools`) e o baseline nao passam politica."""
    for valor in POLITICAS_POSTURA_SEM_VLM:
        monkeypatch.setattr(ci, "POLITICA_POSTURA_SEM_VLM", valor)
        assert ci.por_yolo([det(EM_PE)], FRAME).to_dict() == ci.por_yolo([det(EM_PE)], FRAME, politica=valor).to_dict()
    for arq in (ROOT / "ros2_ws" / "src" / "v2_vlm_drone" / "v2_vlm_drone" / "ros_tools.py", ROOT / "scripts" / "baseline_varredura.py"):
        chamadas = [ln for ln in arq.read_text(encoding="utf-8").splitlines() if "por_yolo(" in ln and "import" not in ln]
        assert all("politica" not in ln for ln in chamadas), arq.name
    baseline = (ROOT / "scripts" / "baseline_varredura.py").read_text(encoding="utf-8")
    assert "RAZAO_" not in baseline and "postura_por_caixa" not in baseline and "detect_person_in_frame" in baseline   # via as tools do agente
