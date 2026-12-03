"""Associacao de pose e CameraInfo ao QUADRO por base de tempo comum (issue #102; achados 5 e (ii) da rodada 2 da #92).

O fallback por projecao (<= 3 m, sem GT por frame) so vale com pose e intrinsecos do INSTANTE do quadro: carimbos de origem
na MESMA base temporal (simulacao x simulacao, parede x parede) e atraso <= tolerancia; senao `nao_verificavel` com
`pose_nao_associada` / `calibracao_indisponivel`, nunca `verdadeira`. O IoU com o GT do proprio quadro nao depende disso.
Parte pura (sem ROS); as tools reais (as duas sondagens) ficam em `test_associacao_quadro_tools_102.py`."""

from __future__ import annotations

import pytest

from test_manifest_confirmacao import assoc_quadro, conf_dict, obs_c02
from test_manifest_projecao import ctx_plano, gt_vitima_em
from test_run_manifest import _build, _com_deteccao
from v2_vlm_drone import frame_pose as fp
from v2_vlm_drone import projecao_alvo as pa
from v2_vlm_drone import status_events as se

CAIXA = [300.0, 300.0, 420.0, 340.0]
WH = (960, 540)                                   # dimensoes da imagem do quadro nos testes da calibracao


def _ns(t_s):
    """Carimbo em segundos -> ns inteiro (a associacao compara ns; #109)."""
    return fp.ns_de_segundos(t_s)


# ============================================================ nucleo puro: pose x quadro
def _hist(*amostras):
    """PoseBuffer com (t_origem, x) por amostra; a recepcao e irrelevante para a associacao por origem."""
    b = fp.PoseBuffer()
    for i, (t_origem, x) in enumerate(amostras):
        b.add(10.0 + i, x, 0.0, 5.0, 0.0, t_origem=t_origem)
    return b


def test_pose_na_mesma_base_com_dt_pequeno_associa():
    amostra, a = fp.associar_pose_ao_quadro(_hist((41.0, 1.0), (41.97, 2.0)), _ns(42.0), fp.BASE_SIM, 0.1)
    assert amostra.x == 2.0 and a.associacao == fp.ASSOCIACAO_ORIGEM and a.associada
    assert a.base == fp.BASE_SIM and a.dt_s == pytest.approx(0.03) and a.tol_s == 0.1 and a.motivo == ""


def test_pose_de_parede_x_imagem_simulada_nao_associa_mesmo_recebida_um_centesimo_antes():
    """Sondagem (a): imagem de carimbo 42 s (simulacao), pose em 1700000000,05 s (parede)."""
    amostra, a = fp.associar_pose_ao_quadro(_hist((1700000000.05, 3.0)), _ns(42.0), fp.BASE_SIM, 0.1)
    assert amostra is None and a.associacao == fp.ASSOCIACAO_INDISPONIVEL and not a.associada
    assert "base temporal distinta" in a.motivo and fp.BASE_SIM in a.motivo and fp.BASE_PAREDE in a.motivo and a.dt_s is None
    # e o inverso: imagem em parede, poses em simulacao
    amostra, a = fp.associar_pose_ao_quadro(_hist((41.9, 3.0)), _ns(1700000000.0), fp.BASE_PAREDE, 0.1)
    assert amostra is None and "base temporal distinta" in a.motivo


def test_pose_de_parede_x_imagem_de_parede_associa():
    amostra, a = fp.associar_pose_ao_quadro(_hist((1700000000.00, 1.0), (1700000000.04, 2.0)), _ns(1700000000.05), fp.BASE_PAREDE, 0.1)
    assert amostra.x == 2.0 and a.associada and a.base == fp.BASE_PAREDE


def test_pose_com_atraso_acima_da_tolerancia_nao_associa_e_a_posterior_nunca_serve():
    amostra, a = fp.associar_pose_ao_quadro(_hist((41.5, 1.0)), _ns(42.0), fp.BASE_SIM, 0.1)
    assert amostra is None and not a.associada and "0.50s" in a.motivo and "0.1s" in a.motivo
    amostra, a = fp.associar_pose_ao_quadro(_hist((42.01, 1.0)), _ns(42.0), fp.BASE_SIM, 0.1)     # 10 ms DEPOIS do quadro
    assert amostra is None and "anterior ao frame" in a.motivo
    amostra, a = fp.associar_pose_ao_quadro(_hist((41.5, 1.0)), _ns(42.0), fp.BASE_SIM, 1.0)      # a mesma amostra, tolerancia maior
    assert amostra is not None and a.dt_s == pytest.approx(0.5)


def test_quadro_sem_carimbo_de_origem_nao_associa():
    for t, base in ((None, fp.BASE_SIM), (42.0, fp.BASE_DESCONHECIDA), (None, fp.BASE_DESCONHECIDA)):
        amostra, a = fp.associar_pose_ao_quadro(_hist((41.99, 1.0)), _ns(t), base, 0.1)
        assert amostra is None and not a.associada and "sem carimbo de origem" in a.motivo
    amostra, a = fp.associar_pose_ao_quadro(fp.PoseBuffer(), _ns(42.0), fp.BASE_SIM, 0.1)         # sem nenhuma pose
    assert amostra is None and "sem pose com carimbo de origem" in a.motivo


@pytest.mark.parametrize("tol", [-0.1, float("nan"), float("inf")])
def test_tolerancia_invalida_falha_explicita(tol):
    with pytest.raises(ValueError, match="tolerancia"):
        fp.associar_pose_ao_quadro(_hist((41.99, 1.0)), _ns(42.0), fp.BASE_SIM, tol)
    with pytest.raises(ValueError, match="tolerancia"):
        fp.associar_camera_info_ao_quadro({"frame_id": "c", "t_origem_s": 42.0}, "c", _ns(42.0), fp.BASE_SIM, tol, WH)


# ============================================================ nucleo puro: CameraInfo x quadro
def _intr(frame_id="drone_camera", t=42.0):
    return {"fonte": "camera_info", "frame_id": frame_id, "width": 960, "height": 540, "fx": 824.0, "fy": 824.0,
            "cx": 480.0, "cy": 270.0, "t_origem_s": t}


def test_camera_info_do_mesmo_frame_id_com_dt_pequeno_e_aceita():
    a = fp.associar_camera_info_ao_quadro(_intr(t=42.03), "drone_camera", _ns(42.0), fp.BASE_SIM, 0.5, WH)
    assert a.associada and a.dt_s == pytest.approx(0.03) and a.base == fp.BASE_SIM and a.motivo == ""


def test_camera_info_de_outra_camera_com_carimbo_55_nao_serve_a_imagem_42():
    """Sondagem (b): CameraInfo de `outra_camera` (carimbo 55) para imagem de `drone_camera` (carimbo 42)."""
    a = fp.associar_camera_info_ao_quadro(_intr("outra_camera", 55.0), "drone_camera", _ns(42.0), fp.BASE_SIM, 0.5, WH)
    assert not a.associada and a.associacao == fp.ASSOCIACAO_INDISPONIVEL and "frame_id" in a.motivo
    # mesmo frame_id, mas a 13 s: outra epoca
    a = fp.associar_camera_info_ao_quadro(_intr("drone_camera", 55.0), "drone_camera", _ns(42.0), fp.BASE_SIM, 0.5, WH)
    assert not a.associada and a.dt_s == pytest.approx(13.0) and "13.00s" in a.motivo


@pytest.mark.parametrize("intr,frame_id,t,base,trecho", [
    (None, "drone_camera", 42.0, fp.BASE_SIM, "sem /drone/camera/camera_info"),
    (_intr(t=1700000000.0), "drone_camera", 42.0, fp.BASE_SIM, "base temporal distinta"),
    (_intr(t=None), "drone_camera", 42.0, fp.BASE_SIM, "camera_info sem carimbo"),
    (_intr(), "", 42.0, fp.BASE_SIM, "imagem sem frame_id"),
    (_intr(frame_id=" "), " ", 42.0, fp.BASE_SIM, "imagem sem frame_id"),
    (_intr(), "drone_camera", None, fp.BASE_DESCONHECIDA, "quadro sem carimbo"),
])
def test_camera_info_nao_associa(intr, frame_id, t, base, trecho):
    a = fp.associar_camera_info_ao_quadro(intr, frame_id, _ns(t), base, 0.5, WH)
    assert not a.associada and trecho in a.motivo


def test_vocabulario_da_associacao_e_os_padroes_sao_declarados():
    assert fp.ASSOCIACOES_QUADRO == (fp.ASSOCIACAO_ORIGEM, fp.ASSOCIACAO_INDISPONIVEL) == ("origem", "indisponivel")
    assert (se.MOTIVO_PROJECAO_POSE_NAO_ASSOCIADA, se.MOTIVO_PROJECAO_CALIBRACAO_INDISPONIVEL) == (
        "pose_nao_associada", "calibracao_indisponivel")
    assert (fp.POSE_DT_MAX_S_PADRAO, fp.CAMERA_INFO_DT_MAX_S_PADRAO) == (0.1, 0.5)
    assert pa.motivo_sem_associacao("origem", "origem") == ""
    assert pa.motivo_sem_associacao("indisponivel", "origem") == "pose_nao_associada"
    assert pa.motivo_sem_associacao("origem", "indisponivel") == "calibracao_indisponivel"
    assert pa.motivo_sem_associacao("indisponivel", "indisponivel") == "pose_nao_associada"      # a pose primeiro
    assert pa.motivo_sem_associacao(None, None) == "pose_nao_associada"                          # resultado sem o bloco


# ============================================================ manifest: build_manifest (puro)
def _pe_sobre(vitima_xy=None):
    """GT com a vitima exatamente sob o pe da caixa vista do drone em (0, 0, z=5): a projecao daria `verdadeira`."""
    pose = {"x": 0.0, "y": 0.0, "z": 5.0, "yaw_deg": 0.0}
    ponto, motivo = pa.projetar_pe(ctx_plano(), pose, CAIXA)
    assert ponto is not None, motivo
    return gt_vitima_em(ponto)


def _conf0(m):
    return m["deteccao"]["confirmacoes"][0]


def _manifesto(associacao, **kw):
    obs = obs_c02(x=0.0, y=0.0, confirmacao=conf_dict(box=CAIXA, box_conf=0.8), associacao=associacao, **kw)
    obs["pose"]["z"] = 5.0
    return _build(_com_deteccao([obs]), gt=_pe_sobre(), projecao=ctx_plano())


def test_caso_feliz_pose_e_calibracao_associadas_projetam_e_dao_verdadeira_com_o_dt_registrado():
    m = _manifesto(assoc_quadro(pose_dt=0.02, ci_dt=0.01))
    c = _conf0(m)
    assert (c["classe"], c["criterio_classe"], c["motivo_projecao"]) == ("verdadeira", "projecao", "")
    assert (c["associacao"], c["calibracao"], c["base_origem"]) == ("origem", "origem", "simulacao")
    assert (c["pose_dt_s"], c["camera_info_dt_s"], c["motivo_associacao"]) == (0.02, 0.01, "")
    assert m["resultado"]["sucesso"] is True


@pytest.mark.parametrize("assoc,motivo", [
    (assoc_quadro(pose="indisponivel"), "pose_nao_associada"),
    (assoc_quadro(camera_info="indisponivel"), "calibracao_indisponivel"),
    (assoc_quadro(pose="indisponivel", camera_info="indisponivel"), "pose_nao_associada"),
])
def test_sem_associacao_a_projecao_e_nao_verificavel_nunca_verdadeira(assoc, motivo):
    m = _manifesto(assoc)
    c = _conf0(m)
    assert c["classe"] == "nao_verificavel" and c["motivo_projecao"] == motivo and c["dist_proj_m"] is None
    assert m["deteccao"]["verdadeiras"] == 0 and m["resultado"]["sucesso"] is False
    assert c["motivo_associacao"] and "nao associada" in c["motivo_associacao"]


def test_resultado_sem_o_bloco_de_associacao_nao_projeta():
    """Resultado anterior a #102 nao prova a associacao: nao_verificavel (e os campos de associacao nem aparecem)."""
    obs = obs_c02(x=0.0, y=0.0, confirmacao=conf_dict(box=CAIXA, box_conf=0.8))
    obs["pose"]["z"] = 5.0
    del obs["associacao_quadro"]
    c = _conf0(_build(_com_deteccao([obs]), gt=_pe_sobre(), projecao=ctx_plano()))
    assert c["classe"] == "nao_verificavel" and c["motivo_projecao"] == "pose_nao_associada"
    assert "associacao" not in c and "pose_dt_s" not in c


def test_iou_com_o_gt_do_proprio_quadro_independe_da_associacao():
    from test_manifest_confirmacao import VITIMA
    m = _build(_com_deteccao([obs_c02(instancias=[VITIMA], associacao=assoc_quadro(pose="indisponivel", camera_info="indisponivel"))]))
    c = _conf0(m)
    assert (c["classe"], c["criterio_classe"]) == ("verdadeira", "instancia") and "motivo_projecao" not in c


def test_tolerancias_vao_a_config_amostragem_pelo_started():
    ev = _com_deteccao([obs_c02(x=0.0, y=0.0, associacao=assoc_quadro())],
                       amostragem={"pose_dt_max_s": 0.1, "camera_info_dt_max_s": 0.5})
    am = _build(ev)["config"]["amostragem"]
    assert (am["pose_dt_max_s"], am["camera_info_dt_max_s"]) == (0.1, 0.5)


