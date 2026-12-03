"""Projecao com os intrinsecos VALIDADOS do quadro e precedencia da espera do GT (issue #110, achados 14 e 16 da #93).

Achado 14: `ros_tools` valida a CameraInfo contra a imagem do quadro (#109), mas o manifest projetava o pe da caixa com o
modelo de camera do `sim.yaml` (`ContextoProjecao.cam`). Frame e CameraInfo compativeis de 480x540 com contexto de 960x540:
`verdadeira` a 0,00 m (contexto) contra `falso_positivo` a 4,85 m (intrinsecos recebidos). Agora a tool grava os
intrinsecos validados em `associacao_quadro.camera_info.intrinsecos`; o manifest projeta com eles (montagem e terreno do
contexto) e, se forem de outro modelo que o do contexto, ou faltarem, a confirmacao e `nao_verificavel` /
`calibracao_indisponivel`.

Achado 16: o parametro efetivo do gravador (`config.amostragem.espera_gt_s`) prevalece sobre `started.amostragem`.
"""

from __future__ import annotations

import dataclasses
import json

import pytest

from test_gt_pareado_gravador import novo
from test_manifest_confirmacao import CAIXA, INTRINSECOS_960, assoc_quadro, conf_dict, obs_c02
from test_manifest_projecao import _conf0, ctx_plano, gt_vitima_em, pose
from test_run_manifest import POSES, _agregador, _build, _com_deteccao
from v2_vlm_drone import frame_pose as fp
from v2_vlm_drone import projecao_alvo as pa
from v2_vlm_drone import run_manifest as rm
from v2_vlm_drone import status_events as se

DRONE = (-25.0, -20.0)


def _intrinsecos_480(fator=1.0) -> dict:
    """CameraInfo 480x540 de uma camera que NAO e a do contexto (960x540): metade da largura, mesma focal em pixels."""
    return {"width": 480, "height": 540, "fx": INTRINSECOS_960["fx"] * fator, "fy": INTRINSECOS_960["fy"], "cx": 240.0, "cy": 270.0}


def _manifest(intrinsecos, *, gt=None, caixa=CAIXA, ctx=None):
    o = obs_c02(x=DRONE[0], y=DRONE[1], confirmacao=conf_dict(box=caixa, box_conf=0.8), associacao=assoc_quadro(intrinsecos=intrinsecos))
    return _build(_com_deteccao([o]), gt=gt, projecao=ctx or ctx_plano())


def _alvo_do_contexto():
    ponto, motivo = pa.projetar_pe(ctx_plano(), pose(*DRONE), CAIXA)
    assert ponto is not None, motivo
    return ponto


# ------------------------------------------------------------------ a associacao leva os intrinsecos validados
def _ci(**kw):
    t = 7 * 1_000_000_000
    base = {"fonte": "camera_info", "frame_id": "cam", "width": 960, "height": 540, "fx": 823.0, "fy": 810.0, "cx": 480.0,
            "cy": 270.0, "t_origem_ns": t, "t_origem_s": 7.0}
    return {**base, **kw}, t


def test_associacao_valida_grava_os_intrinsecos_do_quadro_e_so_ela():
    intr, t = _ci()
    ok = fp.associar_camera_info_ao_quadro(intr, "cam", t, "simulacao", 0.5, (960, 540))
    assert ok.associada and ok.intrinsecos == {"width": 960, "height": 540, "fx": 823.0, "fy": 810.0, "cx": 480.0, "cy": 270.0}
    assert ok.to_dict()["intrinsecos"] == ok.intrinsecos
    for ruim in (fp.associar_camera_info_ao_quadro(intr, "cam", t, "simulacao", 0.5, (480, 540)),     # dimensao do quadro
                 fp.associar_camera_info_ao_quadro(intr, "outra", t, "simulacao", 0.5, (960, 540)),     # outro frame_id
                 fp.associar_camera_info_ao_quadro(None, "cam", t, "simulacao", 0.5, (960, 540))):
        assert not ruim.associada and ruim.intrinsecos is None and "intrinsecos" not in ruim.to_dict()


def test_associacao_da_pose_nao_leva_intrinsecos():
    assert "intrinsecos" not in fp.AssociacaoQuadro(fp.ASSOCIACAO_ORIGEM, "simulacao", 0.01, 0.1).to_dict()


# ------------------------------------------------------------------ achado 14: o caso do Codex
def test_caso_do_codex_camera_info_480_com_contexto_960_nao_pontua_pelo_contexto():
    # a vitima fica EXATAMENTE onde o MODELO DO CONTEXTO projeta o pe da caixa: o codigo antigo dava `verdadeira` a 0,00 m
    m = _manifest(_intrinsecos_480(), gt=gt_vitima_em(_alvo_do_contexto()))
    c = _conf0(m)
    assert c["classe"] == "nao_verificavel" and c["classe_instancia"] == "sem_gt_por_frame" and c["dist_proj_m"] is None
    assert c["motivo_projecao"] == se.MOTIVO_PROJECAO_CALIBRACAO_INDISPONIVEL
    assert "480x540" in c["motivo_associacao"] and "960x540" in c["motivo_associacao"]      # o motivo diz o que divergiu
    assert m["deteccao"]["verdadeiras"] == 0 and m["resultado"]["sucesso"] is False and m["deteccao"]["nao_verificaveis"] == 1


def test_da_associacao_da_tool_ate_o_manifest_com_frame_e_camera_info_de_480x540():
    """O percurso inteiro do caso do Codex: a tool associa e valida a CameraInfo 480x540 ao quadro 480x540, grava o bloco
    `associacao_quadro`, e o manifest (contexto 960x540) recusa a projecao em vez de usar o modelo do contexto."""
    intr, t = _ci(width=480, height=540, cx=240.0, cy=270.0, fx=INTRINSECOS_960["fx"], fy=INTRINSECOS_960["fy"])
    ci = fp.associar_camera_info_ao_quadro(intr, "cam", t, "simulacao", 0.5, (480, 540))
    assert ci.associada                                                              # a calibracao SERVE ao quadro
    bloco = {"pose": fp.AssociacaoQuadro(fp.ASSOCIACAO_ORIGEM, "simulacao", 0.02, 0.1).to_dict(), "camera_info": ci.to_dict()}
    o = obs_c02(x=DRONE[0], y=DRONE[1], confirmacao=conf_dict(box=CAIXA, box_conf=0.8), associacao=json.loads(json.dumps(bloco)))
    m = _build(_com_deteccao([o]), gt=gt_vitima_em(_alvo_do_contexto()), projecao=ctx_plano())
    c = _conf0(m)
    assert (c["classe"], c["motivo_projecao"]) == ("nao_verificavel", se.MOTIVO_PROJECAO_CALIBRACAO_INDISPONIVEL)
    # com um contexto da MESMA camera (480x540) o ponto projetado e o dos intrinsecos recebidos
    cam480 = dataclasses.replace(ctx_plano().cam, width=480, height=540, fx=INTRINSECOS_960["fx"], fy=INTRINSECOS_960["fy"],
                                 cx=240.0, cy=270.0)
    ctx480 = dataclasses.replace(ctx_plano(), cam=cam480)
    alvo = pa.projetar_pe(ctx480, pose(*DRONE), CAIXA)[0]
    m2 = _build(_com_deteccao([o]), gt=gt_vitima_em(alvo), projecao=ctx480)
    assert _conf0(m2)["classe"] == "verdadeira" and _conf0(m2)["dist_proj_m"] <= 0.01


def test_o_manifest_da_divergencia_passa_no_validador_do_agregador():
    ar = _agregador()
    m = _manifest(_intrinsecos_480(), gt=gt_vitima_em(_alvo_do_contexto()))
    assert ar.validar_aditivos(m)[0] == []


@pytest.mark.parametrize("intr", [None, {"width": 960, "height": 540}, {**INTRINSECOS_960, "fx": float("nan")},
                                  {**INTRINSECOS_960, "fx": -1.0}, {**INTRINSECOS_960, "width": "960"},
                                  {**INTRINSECOS_960, "fy": INTRINSECOS_960["fy"] * 1.01},      # 1 % de focal: outra camera
                                  {**INTRINSECOS_960, "cx": 470.0}])
def test_sem_intrinsecos_do_quadro_ou_com_outro_modelo_e_calibracao_indisponivel(intr):
    m = _manifest(intr, gt=gt_vitima_em(_alvo_do_contexto()))
    c = _conf0(m)
    assert (c["classe"], c["motivo_projecao"]) == ("nao_verificavel", se.MOTIVO_PROJECAO_CALIBRACAO_INDISPONIVEL), intr
    assert c["dist_proj_m"] is None and m["deteccao"]["verdadeiras"] == 0 and c["calibracao"] == "origem"


def test_intrinsecos_do_quadro_iguais_ao_modelo_projetam_como_antes():
    m = _manifest(INTRINSECOS_960, gt=gt_vitima_em(_alvo_do_contexto()))
    c = _conf0(m)
    assert (c["classe"], c["criterio_classe"]) == ("verdadeira", "projecao") and c["dist_proj_m"] <= 0.01
    assert "intrinsecos_quadro" not in c and "intrinsecos" not in json.dumps(m["deteccao"])   # o manifest nao ganha o campo interno


def test_a_projecao_usa_os_valores_recebidos_e_nao_os_do_contexto():
    ctx = ctx_plano()
    recebido = {**INTRINSECOS_960, "fx": INTRINSECOS_960["fx"] * 1.0009, "cx": INTRINSECOS_960["cx"] + 0.4}   # dentro de 0,1 %
    aplicado, detalhe = pa.contexto_com_intrinsecos_do_quadro(ctx, recebido)
    assert detalhe == "" and aplicado.cam.fx == recebido["fx"] and aplicado.cam.cx == recebido["cx"]
    assert aplicado.cam.fx != ctx.cam.fx and ctx.cam.fx == pa.camera_de_sim_cfg(
        {"width": 960, "height": 540, "focal_length_mm": 18.0, "horizontal_aperture_mm": 20.955, "vertical_aperture_mm": 11.785,
         "position": [0.18, 0.0, -0.01], "pitch_down_deg": 25.0}).fx                                          # o contexto nao muda
    # montagem, terreno e alcance continuam os do contexto
    assert (aplicado.cam.offset_corpo, aplicado.cam.pitch_down_deg, aplicado.cam.alcance_m) == (
        ctx.cam.offset_corpo, ctx.cam.pitch_down_deg, ctx.cam.alcance_m)
    assert aplicado.hm is ctx.hm and aplicado.terreno == ctx.terreno
    # e o ponto projetado e o do modelo com os valores recebidos
    esperado = pa.projetar_pe(dataclasses.replace(ctx, cam=dataclasses.replace(ctx.cam, fx=recebido["fx"], cx=recebido["cx"])),
                              pose(*DRONE), CAIXA)[0]
    ponto = pa.projetar_pe(aplicado, pose(*DRONE), CAIXA)[0]
    assert ponto == esperado and ponto != _alvo_do_contexto()
    m = _manifest(recebido, gt=gt_vitima_em(esperado))
    assert _conf0(m)["classe"] == "verdadeira" and _conf0(m)["dist_proj_m"] <= 0.01


def test_contexto_indisponivel_mantem_o_proprio_motivo_sem_olhar_os_intrinsecos():
    ctx = pa.ContextoProjecao(motivo="heightmap do terreno 'x' ausente")
    assert pa.contexto_com_intrinsecos_do_quadro(ctx, None) == (ctx, "")
    assert pa.contexto_com_intrinsecos_do_quadro(None, INTRINSECOS_960) == (None, "")
    m = _manifest(_intrinsecos_480(), ctx=ctx)
    assert "heightmap" in _conf0(m)["motivo_projecao"]


def test_instancia_do_gt_por_frame_nao_depende_dos_intrinsecos():
    """O criterio por instancia (IoU) nao projeta: a calibracao indisponivel so afeta a projecao."""
    from test_manifest_confirmacao import VITIMA

    o = obs_c02(x=DRONE[0], y=DRONE[1], instancias=[VITIMA], associacao=assoc_quadro(intrinsecos=_intrinsecos_480()))
    m = _build(_com_deteccao([o]), projecao=ctx_plano())
    assert (_conf0(m)["classe"], _conf0(m)["criterio_classe"]) == ("verdadeira", "instancia")


def test_resultado_anterior_a_110_sem_intrinsecos_gravados_nao_pontua_por_projecao():
    m = _manifest(None, gt=gt_vitima_em(_alvo_do_contexto()))
    c = _conf0(m)
    assert c["classe"] == "nao_verificavel" and "ausentes" in c["motivo_associacao"] and POSES


# ------------------------------------------------------------------ achado 16: a espera do GT e do gravador
def test_gravador_prevalece_sobre_started_na_espera_do_gt():
    am = rm._campo_amostragem({"amostragem": {"camera_hz": 15, "espera_gt_s": 0.25}},
                              {"amostragem": {"camera_hz": 10, "espera_gt_s": 5.0, "max_steps": 25}})
    assert am == {"amostragem": {"camera_hz": 10, "espera_gt_s": 0.25, "max_steps": 25}}      # o evento vence o resto, nao a espera
    # sem a chave no gravador (run anterior a #107 reconstruida), o evento continua valendo
    assert rm._campo_amostragem({}, {"amostragem": {"espera_gt_s": 5.0}}) == {"amostragem": {"espera_gt_s": 5.0}}
    assert rm._campo_amostragem({"amostragem": {"camera_hz": 15}}, {"amostragem": {"espera_gt_s": 5.0}}) == {
        "amostragem": {"camera_hz": 15, "espera_gt_s": 5.0}}


def test_manifest_do_gravador_real_registra_a_espera_efetiva_mesmo_com_started_discordando(tmp_path):
    core = novo(tmp_path, espera_gt_s=0.25)
    for i, ev in enumerate(_com_deteccao([obs_c02()], amostragem={"espera_gt_s": 5.0, "camera_hz": 10})):
        core.on_status({k: v for k, v in ev.items() if not k.startswith("_")}, 100.0 + i, 100.0 + i)
    m = json.loads((tmp_path / "c" / "run_001_7" / "manifest.json").read_text(encoding="utf-8"))
    assert m["config"]["amostragem"]["espera_gt_s"] == 0.25 and m["config"]["amostragem"]["camera_hz"] == 10
    assert core.pareador.espera_ns == 250_000_000                                              # e e o que o pareador usou


@pytest.mark.parametrize("valor,aceito", [(0.0, True), (2.0, True), (-1.0, False), (-0.001, False), (None, True)])
def test_agregador_exige_espera_gt_finita_e_nao_negativa_e_aceita_manifest_antigo(valor, aceito):
    ar = _agregador()
    m = _build(_com_deteccao([obs_c02()]))
    assert "espera_gt_s" not in m["config"].get("amostragem", {})                                # manifest sem o campo
    assert ar.validar_aditivos(m)[0] == []                                                       # antigo: aceito
    m["config"]["amostragem"] = {**m["config"].get("amostragem", {}), "espera_gt_s": valor}
    problemas = ar.validar_aditivos(m)[0]
    assert (problemas == []) is aceito, problemas
    if not aceito:
        assert any("espera_gt_s" in p and ">= 0" in p for p in problemas)


@pytest.mark.parametrize("valor", [float("nan"), float("inf"), "0.25", True])
def test_agregador_continua_recusando_espera_nao_numerica_ou_nao_finita(valor):
    m = _build(_com_deteccao([obs_c02()]))
    m["config"]["amostragem"] = {"espera_gt_s": valor}
    assert any("espera_gt_s" in p for p in _agregador().validar_aditivos(m)[0])
