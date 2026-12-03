"""Manifest da c02 (#96, achados 1 e 6 do Codex em #92): a confirmacao estruturada NUNCA e pontuada pela posicao do drone.

Sem GT por frame, o pe da caixa e projetado no heightmap (injetado: o scorer nao le disco) e vale <= 3 m de vitima;
sem projecao confiavel = nao_verificavel. Com GT por frame, IoU >= 0,5 (empate entre classes = nao_verificavel). Puro."""

from __future__ import annotations

import json
from pathlib import Path

import pytest

from test_manifest_confirmacao import CAIXA, PEDESTRE, VITIMA, conf_dict, inst, obs_c02
from test_run_manifest import GT, _build, _com_deteccao, eventos_sucesso
from v2_vlm_drone import projecao_alvo as pa
from v2_vlm_drone import run_manifest as rm
from v2_vlm_drone.confirmacao_instancia import iou_xyxy

ROOT = Path(__file__).resolve().parents[1]
CAMERA = {"width": 960, "height": 540, "focal_length_mm": 18.0, "horizontal_aperture_mm": 20.955,
          "vertical_aperture_mm": 11.785, "position": [0.18, 0.0, -0.01], "pitch_down_deg": 25.0}
PLANO = {"x0": -100.0, "y0": -100.0, "step": 1.0, "nx": 201, "ny": 201, "z": [0.0] * (201 * 201)}


def ctx_plano() -> pa.ContextoProjecao:
    return pa.ContextoProjecao(cam=pa.camera_de_sim_cfg(CAMERA), hm=PLANO, terreno="plano", heightmap_sha256="abc", motivo="")


def pose(x, y, z=5.0, yaw=0.0) -> dict:
    return {"x": x, "y": y, "z": z, "yaw_deg": yaw}


def gt_vitima_em(ponto) -> dict:
    return {**GT, "victims": [{"x": ponto[0], "y": ponto[1], "z": 0.0}]}


def _conf0(m):
    return m["deteccao"]["confirmacoes"][0]


def _proj(drone_xy, box=CAIXA):
    ponto, motivo = pa.projetar_pe(ctx_plano(), pose(*drone_xy), box)
    assert ponto is not None, motivo
    return ponto


# ---------------------------------------------------------------- achado 1: o drone perto nunca pontua
@pytest.mark.parametrize("box", [None, [], [0, 0, 0], [300, 300, 300, 340], [420, 340, 300, 300], [1, 2, float("nan"), 4]])
def test_caixa_ausente_ou_invalida_nao_pontua_nem_com_o_drone_a_1_4_m_da_vitima(box):
    # drone em (4,3): a 1,41 m da vitima (5,4). A regra legada daria verdadeira e sucesso.
    ev = _com_deteccao([obs_c02(x=4.0, y=3.0, confirmacao=conf_dict(box=box, box_conf=0.8))])
    m = _build(ev, projecao=ctx_plano())
    # sem caixa valida a confirmacao nem conta (`confirmacao_conta`): candidata, nunca pontuada pela posicao do drone
    assert m["deteccao"]["confirmadas"] == 0 and m["deteccao"]["candidatos_nao_pontuados"] == 1
    assert m["deteccao"]["verdadeiras"] == 0 and m["resultado"]["sucesso"] is False


def test_gt_por_frame_com_caixa_invalida_e_sem_ground_truth_nunca_verdadeira():
    # defesa em profundidade do classificador (mesmo que a elegibilidade deixasse passar): caixa invertida
    c = {"confirmacao": conf_dict(box=[420.0, 340.0, 300.0, 300.0]), "instancias": [VITIMA], "pose": pose(4.0, 3.0)}
    assert rm._classe_estruturada(c, [(5.0, 4.0, 0.3)], ctx_plano()) == "sem_ground_truth"
    assert c["classe_instancia"] == "sem_caixa"
    c2 = {"confirmacao": conf_dict(box=None), "pose": pose(4.0, 3.0)}                 # sem instancias e sem caixa
    assert rm._classe_estruturada(c2, [(5.0, 4.0, 0.3)], ctx_plano()) == "sem_ground_truth"


def test_drone_perto_mas_vitima_projetada_longe_e_falso_positivo():
    # drone a 1,41 m da vitima; a caixa projeta o pe a dezenas de metros dela
    longe = [10.0, 100.0, 40.0, 130.0]                  # pe perto do centro (u~25, v=130): raio muito inclinado
    p = _proj((4.0, 3.0), longe)
    assert ((p[0] - 5.0) ** 2 + (p[1] - 4.0) ** 2) ** 0.5 > 3.0
    m = _build(_com_deteccao([obs_c02(x=4.0, y=3.0, confirmacao=conf_dict(box=longe, box_conf=0.8))]), projecao=ctx_plano())
    c = _conf0(m)
    assert (c["classe"], c["criterio_classe"], c["classe_instancia"]) == ("falso_positivo", "projecao", "sem_gt_por_frame")
    assert c["dist_proj_m"] > 3.0 and c["dist_m"] == pytest.approx(1.41, abs=0.01)    # a do drone e so informativa
    assert m["deteccao"]["verdadeiras"] == 0 and m["resultado"]["sucesso"] is False


def test_pe_da_caixa_sobre_a_vitima_e_verdadeira_mesmo_com_o_drone_longe():
    drone, mira = (-25.0, -20.0), [300.0, 100.0, 420.0, 150.0]       # pe alto no quadro: ~17 m a frente do drone
    alvo = _proj(drone, mira)
    m = _build(_com_deteccao([obs_c02(x=drone[0], y=drone[1], t_sim=47.9, confirmacao=conf_dict(box=mira, box_conf=0.8))]),
               gt=gt_vitima_em(alvo), projecao=ctx_plano())
    c = _conf0(m)
    assert (c["classe"], c["criterio_classe"]) == ("verdadeira", "projecao")
    assert c["dist_proj_m"] <= 0.01 and c["dist_m"] > 15.0        # o drone esta alem do raio legado de 15 m
    assert m["deteccao"]["verdadeiras"] == 1 and m["resultado"]["sucesso"] is True
    assert m["resultado"]["t_primeira_verdadeira_s"] is not None            # TTD verdadeiro deriva do mesmo resultado


def test_raio_de_3_m_e_inclusivo_e_nao_arredonda():
    drone = (0.0, 0.0)
    alvo = _proj(drone)
    for desloc, esperado in ((2.999, "verdadeira"), (3.0, "verdadeira"), (3.004, "falso_positivo")):
        gt = gt_vitima_em((alvo[0] + desloc, alvo[1]))
        m = _build(_com_deteccao([obs_c02(x=0.0, y=0.0, confirmacao=conf_dict(box=CAIXA, box_conf=0.8))]), gt=gt, projecao=ctx_plano())
        assert _conf0(m)["classe"] == esperado, desloc


def test_criterio_descreve_a_projecao_e_nunca_o_raio_de_15_m_do_drone():
    drone = (-25.0, -20.0)
    m = _build(_com_deteccao([obs_c02(x=drone[0], y=drone[1], confirmacao=conf_dict(box=CAIXA, box_conf=0.8))]),
               gt=gt_vitima_em(_proj(drone)), projecao=ctx_plano())
    crit = m["resultado"]["criterio"]
    assert "projecao_pe_caixa<=3m_de_vitima" in crit and "15m" not in crit and "instancia_iou" not in crit


def test_iou_valido_a_38_m_descreve_o_criterio_da_instancia():
    m = _build(_com_deteccao([obs_c02(x=-30.0, y=20.0, instancias=[VITIMA])]), projecao=ctx_plano())
    c = _conf0(m)
    assert c["classe"] == "verdadeira" and c["dist_m"] > 38.0 and m["resultado"]["sucesso"] is True
    crit = m["resultado"]["criterio"]
    assert "instancia_iou>=0.5" in crit and "15m" not in crit and "projecao" not in crit


# ---------------------------------------------------------------- sem projecao confiavel = nao_verificavel
@pytest.mark.parametrize("projecao,motivo", [
    (None, "contexto de projecao nao fornecido"),
    (pa.ContextoProjecao(motivo="heightmap do terreno 'x' ausente"), "heightmap"),
    (pa.ContextoProjecao(motivo="sim.yaml sem sensors.camera"), "camera"),
])
def test_sem_contexto_de_projecao_a_confirmacao_e_nao_verificavel_com_motivo(projecao, motivo):
    m = _build(_com_deteccao([obs_c02(x=4.0, y=3.0)]), projecao=projecao)
    c = _conf0(m)
    assert c["classe"] == "nao_verificavel" and c["dist_proj_m"] is None and motivo in c["motivo_projecao"]
    assert m["deteccao"]["nao_verificaveis"] == 1 and m["deteccao"]["verdadeiras"] == 0 and m["resultado"]["sucesso"] is False
    assert m["config"]["projecao_alvo"]["disponivel"] is False


def test_pose_nao_medida_ou_raio_para_o_ceu_e_nao_verificavel():
    sem_pose = _build(_com_deteccao([obs_c02(pose_medida=False)]), projecao=ctx_plano())
    assert _conf0(sem_pose)["classe"] == "nao_verificavel" and "pose" in _conf0(sem_pose)["motivo_projecao"]
    ceu = _build(_com_deteccao([obs_c02(x=90.0, y=0.0, confirmacao=conf_dict(box=[300.0, 0.0, 420.0, 20.0], box_conf=0.8))]),
                 projecao=ctx_plano())
    assert _conf0(ceu)["classe"] == "nao_verificavel" and "interseccao" in _conf0(ceu)["motivo_projecao"]


def test_proveniencia_da_projecao_so_aparece_na_run_com_confirmacao_estruturada():
    com = _build(_com_deteccao([obs_c02(x=4.0, y=3.0)]), projecao=ctx_plano())
    p = com["config"]["projecao_alvo"]
    assert p["disponivel"] is True and p["raio_m"] == 3.0 and p["heightmap_sha256"] == "abc" and p["camera"]["fx"] > 800
    assert "projecao_alvo" not in _build(eventos_sucesso())["config"]


# ---------------------------------------------------------------- c01 intacta
def test_run_c01_sem_confirmacao_continua_pelo_raio_do_drone_e_com_o_texto_antigo():
    m = _build(eventos_sucesso(), projecao=ctx_plano())     # projecao presente mas sem `confirmacao`: ignorada
    c = _conf0(m)
    assert c["classe"] == "verdadeira" and "criterio_classe" not in c and "dist_proj_m" not in c
    assert "confirmacao_elegivel_a_<=15m_de_pessoa_estatica" in m["resultado"]["criterio"]


# ---------------------------------------------------------------- achado 6: empate de IoU
def _ordens(a, b):
    return ([a, b], [b, a])


def test_empate_de_iou_entre_classes_e_nao_verificavel_nas_duas_permutacoes():
    vit = inst("/World/Victims/v1", "vitima", [300.0, 300.0, 420.0, 340.0])
    ped = inst("/World/People/p3", "pedestre", [300.0, 300.0, 420.0, 340.0])       # caixa identica: IoU = 1 nas duas
    for ordem in _ordens(vit, ped):
        m = _build(_com_deteccao([obs_c02(instancias=ordem)]), projecao=ctx_plano())
        c = _conf0(m)
        assert (c["classe"], c["classe_instancia"], c["instancia_prim"]) == ("nao_verificavel", "empate_iou", None)
        assert c["iou_instancia"] == 1.0 and m["resultado"]["sucesso"] is False and m["deteccao"]["nao_verificaveis"] == 1


def test_vitima_prevalece_so_com_iou_estritamente_maior_nas_duas_permutacoes():
    vit = inst("/World/Victims/v1", "vitima", [300.0, 300.0, 420.0, 340.0])                # IoU 1,0
    ped = inst("/World/People/p3", "pedestre", [310.0, 300.0, 420.0, 340.0])               # IoU < 1
    assert iou_xyxy(CAIXA, vit["bbox"]) > iou_xyxy(CAIXA, ped["bbox"])
    for ordem in _ordens(vit, ped):
        assert _conf0(_build(_com_deteccao([obs_c02(instancias=ordem)]), projecao=ctx_plano()))["classe"] == "verdadeira"
    for ordem in _ordens(PEDESTRE, VITIMA):                                                 # o pedestre cobre mais
        assert _conf0(_build(_com_deteccao([obs_c02(instancias=ordem)]), projecao=ctx_plano()))["classe"] == "falso_positivo"


def test_empate_na_mesma_classe_escolhe_o_menor_prim_independente_da_ordem():
    a = inst("/World/Victims/a", "vitima", [300.0, 300.0, 420.0, 340.0])
    b = inst("/World/Victims/b", "vitima", [300.0, 300.0, 420.0, 340.0])
    for ordem in _ordens(a, b):
        c = _conf0(_build(_com_deteccao([obs_c02(instancias=ordem)]), projecao=ctx_plano()))
        assert (c["classe"], c["instancia_prim"]) == ("verdadeira", "/World/Victims/a")


def test_iou_gravado_sem_arredondar_distingue_valor_logo_abaixo_do_limiar():
    # IoU = 0,49996: round(.,4) daria 0,5000 e pareceria no limiar; o manifest guarda o valor inteiro e classifica FP
    caixa = [0.0, 0.0, 100.0, 100.0]
    ins = inst("/World/Victims/v1", "vitima", [0.0, 0.0, 100.0, 49.996])
    assert iou_xyxy(caixa, ins["bbox"]) == pytest.approx(0.49996)
    m = _build(_com_deteccao([obs_c02(confirmacao=conf_dict(box=caixa, box_conf=0.8), instancias=[ins])]), projecao=ctx_plano())
    c = _conf0(m)
    assert c["classe"] == "falso_positivo" and c["iou_instancia"] < 0.5 and round(c["iou_instancia"], 4) == 0.5
    assert c["iou_instancia"] == pytest.approx(0.49996, abs=1e-9)
