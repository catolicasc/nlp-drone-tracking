"""Nucleo puro da verificacao do GT dinamico (issue #105): projecao, erro do centro da caixa, serie e deslocamento."""

from __future__ import annotations

import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts" / "lib"))
import gt_overlay as go  # noqa: E402

from v2_vlm_drone import postura_caixa as pc  # noqa: E402

WH = (960.0, 540.0)
FX = 18.0 / 20.955 * 960
INTR = {"width": 960, "height": 540, "fx": FX, "fy": 18.0 / 11.785 * 540, "cx": 480.0, "cy": 270.0}
MONT = pc.MontagemCamera(25.0, (0.18, 0.0, -0.01))
POSE = {"x": 0.0, "y": 0.0, "z": 5.0, "yaw_deg": 0.0}


def test_interpolar_linear_e_nunca_extrapola_nem_atravessa_buraco():
    s = [(0.0, (0.0, 0.0, 0.0)), (0.5, (1.0, 2.0, 0.0)), (1.0, (2.0, 4.0, 0.0)), (5.0, (10.0, 4.0, 0.0))]
    assert go.interpolar(s, 0.25) == pytest.approx((0.5, 1.0, 0.0))
    assert go.interpolar(s, 1.0) == pytest.approx((2.0, 4.0, 0.0))
    assert go.interpolar(s, -0.1) is None and go.interpolar(s, 5.1) is None
    assert go.interpolar(s, 3.0) is None                      # buraco de 4 s entre 1.0 e 5.0 (> janela_max_s)
    assert go.interpolar(s[:1], 0.0) is None                  # uma amostra so nao define movimento


def test_pose_mais_proxima_respeita_a_tolerancia_e_devolve_o_sinal_do_dt():
    a = [(1.0, {"k": 1}), (2.0, {"k": 2}), (3.0, {"k": 3})]
    assert go.pose_mais_proxima(a, 2.4, 0.5) == ({"k": 2}, pytest.approx(-0.4))
    assert go.pose_mais_proxima(a, 2.6, 0.5) == ({"k": 3}, pytest.approx(0.4))
    assert go.pose_mais_proxima(a, 2.5, 0.1) is None
    assert go.pose_mais_proxima([], 1.0, 9.0) is None
    assert go.pose_mais_proxima(a, 10.0, 0.5) is None


def test_erro_do_centro_zero_na_ida_e_volta_e_mede_o_deslocamento_em_pixels():
    alvo = (14.0, 1.5, 0.0)
    centro = (alvo[0], alvo[1], alvo[2] + go.ALTURA_PEDESTRE_M / 2)
    u, v, _ = go.centro_projetado(centro, POSE, INTR, MONT, WH)
    caixa = (u - 12, v - 40, u + 12, v + 40)
    e0 = go.erro_do_centro(caixa, centro, POSE, INTR, MONT, WH)
    assert e0["dist"] == pytest.approx(0.0, abs=1e-6) and e0["rel"] == pytest.approx(0.0, abs=1e-6)
    deslocada = (caixa[0] + 9, caixa[1] - 3, caixa[2] + 9, caixa[3] - 3)
    e1 = go.erro_do_centro(deslocada, centro, POSE, INTR, MONT, WH)
    assert (e1["du"], e1["dv"]) == pytest.approx((9.0, -3.0))
    assert e1["dist"] == pytest.approx(math.hypot(9, 3)) and e1["rel"] == pytest.approx(math.hypot(9, 3) / 80)


def test_erro_do_centro_none_para_alvo_atras_da_camera():
    assert go.erro_do_centro((0, 0, 10, 10), (-20.0, 0.0, 0.0), POSE, INTR, MONT, WH) is None


def test_alvo_pode_ser_medido_exclui_borda_e_oclusao():
    assert go.alvo_pode_ser_medido((100, 100, 140, 200), 0.9, WH)
    assert not go.alvo_pode_ser_medido((0, 100, 40, 200), 0.9, WH)         # toca a borda esquerda
    assert not go.alvo_pode_ser_medido((100, 100, 140, 539), 0.9, WH)      # toca a borda de baixo
    assert not go.alvo_pode_ser_medido((100, 100, 140, 200), 0.3, WH)      # muito ocluida


def test_caixa_de_pe_em_pe_cobre_o_centro_e_tem_iou_alto_com_ela_mesma_deslocada_pouco():
    pos = (12.0, -2.0, 0.0)
    cx = go.caixa_de_pe_em_pe(pos, POSE, INTR, MONT, WH)
    assert cx is not None and cx[2] > cx[0] and cx[3] > cx[1]
    u, v, _ = go.centro_projetado((pos[0], pos[1], pos[2] + go.ALTURA_PEDESTRE_M / 2), POSE, INTR, MONT, WH)
    assert cx[0] < u < cx[2] and cx[1] < v < cx[3]
    desl = (cx[0] + 2, cx[1] + 2, cx[2] + 2, cx[3] + 2)
    assert go.iou_xyxy(cx, cx) == pytest.approx(1.0) and 0.7 < go.iou_xyxy(cx, desl) < 1.0
    assert go.iou_xyxy((0, 0, 10, 10), (20, 20, 30, 30)) == 0.0


def test_melhor_deslocamento_acha_o_desvio_de_tempo_que_zera_o_erro():
    # alvo andando a 1,2 m/s em +y, camera parada: poses publicadas com 0,2 s de atraso em relacao ao quadro
    def pos(t):
        return (14.0, 1.2 * t, 0.0)

    atraso = 0.2
    serie = [(k * 0.5, pos(k * 0.5 - atraso)) for k in range(0, 21)]        # a posicao "real" em t e pos(t - atraso)
    erros = {}
    for s in (-0.4, -0.2, 0.0, 0.2, 0.4):
        e = []
        for t_quadro in (2.0, 3.1, 4.3, 5.6, 7.0):
            p_pose = go.interpolar(serie, t_quadro + s)
            p_real = pos(t_quadro)
            centro = (p_real[0], p_real[1], go.ALTURA_PEDESTRE_M / 2)
            u, v, _ = go.centro_projetado(centro, POSE, INTR, MONT, WH)
            caixa = (u - 10, v - 40, u + 10, v + 40)
            alvo = (p_pose[0], p_pose[1], go.ALTURA_PEDESTRE_M / 2)
            e.append(go.erro_do_centro(caixa, alvo, POSE, INTR, MONT, WH)["dist"])
        erros[s] = e
    # a pose lida em (t + s) = pos(t + s - atraso): zera em s = +atraso
    assert go.melhor_deslocamento(erros)[0] == pytest.approx(0.2)
    assert go.melhor_deslocamento({}) is None and go.melhor_deslocamento({0.0: []}) is None


def test_resumo_mediana_p90_e_vazio():
    assert go.resumo([]) == {"n": 0, "mediana": None, "p90": None, "max": None}
    r = go.resumo([1, 2, 3, 4, 100, float("nan")])
    assert r["n"] == 5 and r["mediana"] == 3 and r["max"] == 100 and r["p90"] == 100
