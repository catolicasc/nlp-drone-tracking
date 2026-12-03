"""Carimbos em ns inteiros e calibracao valida para a projecao (issue #109, achados 8 e 10 da rodada 2 da #93).

Achado 8: `42.0 - 41.9` em float dava 0.10000000000000142 e rejeitava o atraso nominal de 0,1 s; em tempo de parede
(`1700000000 s + 0 ns` x `+1 ns`) a conversao para segundos apagava a ordem e aceitava pose POSTERIOR ao quadro. Agora o
carimbo e inteiro em ns ate a comparacao, a tolerancia vira ns uma vez e o limite e inclusivo.

Achado 10: `CameraInfo` 480x540 para quadro 960x540 (ou focais zero) era declarado `origem` pelo agente e pontuava
`verdadeira` com a camera do `sim.yaml`; agora a validade dos intrinsecos (`frame_pose.motivo_intrinsecos_invalidos`,
a mesma da evidencia) entra na associacao: invalida = `calibracao_indisponivel`.

Parte pura (sem ROS); os callbacks reais das tools (imagem, pose e CameraInfo com carimbos ns) ficam em
`test_ns_calibracao_tools_109.py`."""

from __future__ import annotations

import pytest

from test_manifest_confirmacao import conf_dict, obs_c02
from test_run_manifest import _build, _com_deteccao
from v2_vlm_drone import evidence as ev
from v2_vlm_drone import frame_pose as fp

NS = 1_000_000_000
TOL_POSE_NS = 100_000_000                 # 0,1 s
SIM = 42 * NS                             # quadro em tempo simulado
PAREDE = 1_700_000_000 * NS               # quadro em tempo de parede (epoch)
WH = (960, 540)


def _hist(*amostras_ns):
    b = fp.PoseBuffer()
    for i, t in enumerate(amostras_ns):
        b.add(10.0 + i, float(i), 0.0, 5.0, 0.0, t_origem_ns=t)
    return b


def _pose(t_pose_ns, t_quadro_ns, base, tol_s=0.1):
    return fp.associar_pose_ao_quadro(_hist(t_pose_ns), t_quadro_ns, base, tol_s)


def _intr(t_ns, frame_id="drone_camera", **kw):
    return {"fonte": "camera_info", "frame_id": frame_id, "width": 960, "height": 540, "fx": 824.0, "fy": 824.0,
            "cx": 480.0, "cy": 270.0, "t_origem_ns": t_ns, "t_origem_s": t_ns / NS, **kw}


# ============================================================ achado 8: pose x quadro, limite exato e ns adjacentes
@pytest.mark.parametrize("quadro,base", [(SIM, fp.BASE_SIM), (PAREDE, fp.BASE_PAREDE)], ids=["sim", "parede"])
def test_pose_no_limite_exato_da_tolerancia_e_aceita_e_nos_dois_ns_adjacentes_se_decide(quadro, base):
    amostra, a = _pose(quadro - TOL_POSE_NS, quadro, base)               # |dt| == tolerancia: INCLUSIVO
    assert amostra is not None and a.associada and a.dt_s == pytest.approx(0.1, abs=1e-12)
    amostra, a = _pose(quadro - TOL_POSE_NS + 1, quadro, base)           # 1 ns mais recente que o limite
    assert amostra is not None and a.associada
    amostra, a = _pose(quadro - TOL_POSE_NS - 1, quadro, base)           # 1 ns alem do limite
    assert amostra is None and not a.associada and "ha 0.10s" in a.motivo and "> 0.1s" in a.motivo


@pytest.mark.parametrize("quadro,base", [(SIM, fp.BASE_SIM), (PAREDE, fp.BASE_PAREDE)], ids=["sim", "parede"])
def test_pose_um_ns_posterior_ao_quadro_e_rejeitada_em_sim_e_em_parede(quadro, base):
    """Sondagem do complemento do achado 8: `1700000000 s + 0 ns` (imagem) x `+1 ns` (pose) colapsava em `dt_s=0.0`."""
    amostra, a = _pose(quadro + 1, quadro, base)
    assert amostra is None and not a.associada and "anterior ao frame" in a.motivo
    amostra, a = _pose(quadro, quadro, base)                              # mesmo ns: associada, dt = 0
    assert amostra is not None and a.dt_s == 0.0
    amostra, a = _pose(quadro - 1, quadro, base)                          # 1 ns ANTES: associada, dt = 1 ns
    assert amostra is not None and a.dt_s == pytest.approx(1e-9)


def test_o_caso_do_codex_42_menos_41_9_nao_depende_mais_do_float():
    assert 42.0 - 41.9 > 0.1                                              # o float que rejeitava o limite nominal
    amostra, a = _pose(41 * NS + 900_000_000, SIM, fp.BASE_SIM)
    assert amostra is not None and a.associada and a.dt_s == pytest.approx(0.1, abs=1e-12)
    amostra, _ = _pose(fp.ns_de_segundos(41.9), fp.ns_de_segundos(42.0), fp.BASE_SIM)   # a entrada legada em segundos tambem
    assert amostra is not None


def test_tolerancia_e_convertida_para_ns_uma_vez():
    assert fp.tolerancia_ns(0.1) == 100_000_000 and fp.tolerancia_ns(0.5) == 500_000_000 and fp.tolerancia_ns(0.125) == 125_000_000
    assert fp.tolerancia_ns(0.0) == 0
    amostra, a = _pose(SIM, SIM, fp.BASE_SIM, tol_s=0.0)                  # tolerancia zero: so o mesmo ns
    assert amostra is not None and a.dt_s == 0.0
    amostra, _ = _pose(SIM - 1, SIM, fp.BASE_SIM, tol_s=0.0)
    assert amostra is None
    for ruim in (-0.1, float("nan"), float("inf")):
        with pytest.raises(ValueError, match="tolerancia"):
            fp.tolerancia_ns(ruim)


def test_carimbos_inteiros_nao_perdem_ns_em_epoch_e_a_base_vem_do_ns():
    assert (PAREDE + 1) / NS == PAREDE / NS                               # o float em segundos nao distingue +1 ns em epoch
    b = _hist(PAREDE + 1)
    (s,) = list(b._buf)
    assert s.t_origem_ns == PAREDE + 1 and s.base_origem == fp.BASE_PAREDE
    assert fp.base_do_carimbo_ns(0) == fp.BASE_DESCONHECIDA and fp.base_do_carimbo_ns(None) == fp.BASE_DESCONHECIDA
    assert fp.base_do_carimbo_ns(SIM) == fp.BASE_SIM and fp.base_do_carimbo_ns(PAREDE) == fp.BASE_PAREDE
    assert fp.base_do_carimbo_ns(-1) == fp.BASE_DESCONHECIDA


# ============================================================ achado 8: CameraInfo x quadro (limite simetrico)
@pytest.mark.parametrize("quadro,base", [(SIM, fp.BASE_SIM), (PAREDE, fp.BASE_PAREDE)], ids=["sim", "parede"])
def test_camera_info_no_limite_exato_e_aceita_antes_ou_depois_e_1_ns_alem_e_rejeitado(quadro, base):
    tol_ns = 500_000_000
    for sinal in (-1, 1):
        a = fp.associar_camera_info_ao_quadro(_intr(quadro + sinal * tol_ns), "drone_camera", quadro, base, 0.5, WH)
        assert a.associada and a.dt_s == pytest.approx(0.5, abs=1e-12), sinal
        a = fp.associar_camera_info_ao_quadro(_intr(quadro + sinal * (tol_ns + 1)), "drone_camera", quadro, base, 0.5, WH)
        assert not a.associada and "> 0.5s" in a.motivo, sinal
        a = fp.associar_camera_info_ao_quadro(_intr(quadro + sinal * (tol_ns - 1)), "drone_camera", quadro, base, 0.5, WH)
        assert a.associada, sinal


def test_camera_info_so_com_t_origem_s_deriva_o_ns_dos_segundos():
    """Dicionario de intrinsecos de antes da #109 (so `t_origem_s`): a associacao continua funcionando."""
    intr = {k: v for k, v in _intr(SIM).items() if k != "t_origem_ns"}
    assert fp.associar_camera_info_ao_quadro(intr, "drone_camera", SIM, fp.BASE_SIM, 0.5, WH).associada


# ============================================================ achado 10: calibracao valida para o quadro (funcao pura unica)
def test_a_validade_dos_intrinsecos_e_uma_funcao_unica_usada_pela_evidencia_e_pela_associacao():
    assert ev.motivo_intrinsecos_invalidos is fp.motivo_intrinsecos_invalidos
    assert fp.motivo_intrinsecos_invalidos(_intr(SIM), 960, 540) == ""


@pytest.mark.parametrize("ruim,trecho", [
    ({"width": 480}, "480x540 difere da imagem do frame 960x540"),
    ({"fx": 0.0}, "focal nao positiva"),
    ({"fy": 0.0}, "focal nao positiva"),
    ({"fx": float("nan")}, "nao finitos"),
])
def test_camera_info_invalida_para_o_quadro_nao_e_calibracao_disponivel(ruim, trecho):
    intr = _intr(SIM, **ruim)
    motivo = fp.motivo_intrinsecos_invalidos(intr, *WH)
    assert trecho in motivo
    a = fp.associar_camera_info_ao_quadro(intr, "drone_camera", SIM, fp.BASE_SIM, 0.5, WH)     # mesmo id e mesmo carimbo
    assert a.associacao == fp.ASSOCIACAO_INDISPONIVEL and not a.associada and a.motivo == motivo and a.dt_s == 0.0
    assert ev.motivo_intrinsecos_invalidos(intr, *WH) == motivo                                   # a mesma resposta da evidencia


def test_dimensoes_do_quadro_desconhecidas_nao_validam_a_calibracao():
    a = fp.associar_camera_info_ao_quadro(_intr(SIM), "drone_camera", SIM, fp.BASE_SIM, 0.5, None)
    assert not a.associada and "dimensoes da imagem do frame desconhecidas" in a.motivo


def test_manifest_com_calibracao_indisponivel_por_intrinsecos_invalidos_nao_pontua_verdadeira():
    """O bloco `associacao_quadro.camera_info` que a tool real produz para 480x540 em frame 960x540 chega ao manifest."""
    from test_associacao_quadro_102 import CAIXA, _conf0, _pe_sobre
    from test_manifest_projecao import ctx_plano

    a = fp.associar_camera_info_ao_quadro(_intr(SIM, width=480), "drone_camera", SIM, fp.BASE_SIM, 0.5, WH)
    assoc = {"pose": {"associacao": "origem", "base": "simulacao", "dt_s": 0.02, "tol_s": 0.1, "motivo": ""},
             "camera_info": a.to_dict()}
    obs = obs_c02(x=0.0, y=0.0, confirmacao=conf_dict(box=CAIXA, box_conf=0.8), associacao=assoc)
    obs["pose"]["z"] = 5.0
    m = _build(_com_deteccao([obs]), gt=_pe_sobre(), projecao=ctx_plano())
    c = _conf0(m)
    assert (c["classe"], c["motivo_projecao"], c["calibracao"]) == ("nao_verificavel", "calibracao_indisponivel", "indisponivel")
    assert "480x540" in c["motivo_associacao"] and m["resultado"]["sucesso"] is False
