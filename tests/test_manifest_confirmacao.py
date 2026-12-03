"""run_manifest com a confirmacao estruturada (issue #92): posture/box/box_origem/abstain, classificacao por
instancia (GT por frame, issue #93) e compatibilidade com os manifests da c01. Puro, sem ROS."""

from __future__ import annotations

import copy
import json

import pytest

from test_run_manifest import GT, T0, _build, _com_deteccao, _tool, eventos_sucesso, obs
from v2_vlm_drone import confirmacao_instancia as ci
from v2_vlm_drone import run_manifest as rm
from v2_vlm_drone.status_events import (
    CLASSE_INSTANCIA_GT_INVALIDO, CLASSE_INSTANCIA_NENHUMA, CLASSE_INSTANCIA_PEDESTRE, CLASSE_INSTANCIA_SEM_GT,
    CLASSE_INSTANCIA_VITIMA, CRITERIO_CLASSE_INSTANCIA, CRITERIO_CLASSE_PROJECAO, IOU_INSTANCIA_MIN,
)

CAIXA = [300.0, 300.0, 420.0, 340.0]


def conf_dict(found=True, posture="lying", box=CAIXA, origem="yolo", abstain=False, motivo="", **extra) -> dict:
    return {"found": found, "posture": posture, "box": box, "box_origem": origem, "abstain": abstain,
            "motivo": motivo, **extra}


# intrinsecos do modelo de camera dos testes de projecao (`sensors.camera` 960x540, 18 mm, aberturas 20,955 x 11,785 mm)
INTRINSECOS_960 = {"width": 960, "height": 540, "fx": 18.0 / 20.955 * 960, "fy": 18.0 / 11.785 * 540, "cx": 480.0, "cy": 270.0}


def assoc_quadro(pose="origem", camera_info="origem", base="simulacao", pose_dt=0.02, ci_dt=0.0, intrinsecos=...) -> dict:
    """`associacao_quadro` do resultado de percepcao (#102): por padrao pose e CameraInfo associadas ao quadro; a CameraInfo
    associada leva os intrinsecos validados do quadro (`intrinsecos=None` os omite, como um resultado anterior a #110)."""
    def bloco(valor, dt):
        return {"associacao": valor, "base": base, "dt_s": dt if valor == "origem" else None, "tol_s": 0.1,
                "motivo": "" if valor == "origem" else f"{valor}: nao associada"}
    ci = bloco(camera_info, ci_dt)
    intr = INTRINSECOS_960 if intrinsecos is ... else intrinsecos
    if camera_info == "origem" and intr is not None:
        ci["intrinsecos"] = dict(intr)
    return {"pose": bloco(pose, pose_dt), "camera_info": ci}


def obs_c02(step=3, *, x=4.0, y=3.0, confirmacao=None, instancias=None, backend="yolo+vlm", associacao=None, **kw) -> dict:
    o = obs(step, True, x, y, backend=backend, **kw)
    o["confirmacao"] = confirmacao if confirmacao is not None else conf_dict(box_conf=0.8)
    o["associacao_quadro"] = associacao if associacao is not None else assoc_quadro()
    if instancias is not None:
        o["instancias"] = instancias
    return o


def inst(prim, classe, bbox):
    return {"prim": prim, "classe": classe, "bbox": bbox}


VITIMA = inst("/World/Victims/v1", "vitima", [305.0, 295.0, 425.0, 345.0])
PEDESTRE = inst("/World/People/p3", "pedestre", [310.0, 300.0, 415.0, 338.0])
FUNDO_FORA = inst("/World/People/p9", "pedestre", [600.0, 100.0, 640.0, 200.0])


def _conf0(m):
    return m["deteccao"]["confirmacoes"][0]


# ---------------------------------------------------------------- campos novos na confirmacao
def test_confirmacao_do_manifest_traz_posture_box_origem_abstain():
    m = _build(_com_deteccao([obs_c02()]))
    c = _conf0(m)
    assert (c["posture"], c["box"], c["box_origem"], c["abstain"]) == ("lying", CAIXA, "yolo", False)
    # sem `instancias` e sem contexto de projecao: NUNCA a distancia do drone (#96): nao verificavel, com o motivo
    assert (c["classe_instancia"], c["criterio_classe"]) == (CLASSE_INSTANCIA_SEM_GT, CRITERIO_CLASSE_PROJECAO)
    assert c["classe"] == "nao_verificavel" and m["deteccao"]["verdadeiras"] == 0 and c["motivo_projecao"]
    assert m["deteccao"]["abstencoes"] == 0
    assert "instancia_prim" not in c


def test_run_c01_sem_confirmacao_nao_ganha_campos_novos():
    m = _build(eventos_sucesso())
    c = _conf0(m)
    novos = {"posture", "box", "box_origem", "abstain", "classe_instancia", "criterio_classe", "instancia_prim", "iou_instancia"}
    assert not novos & set(c) and "abstencoes" not in m["deteccao"]


# ---------------------------------------------------------------- classificacao por instancia
def test_caixa_sobre_a_vitima_e_verdadeira_por_instancia_mesmo_com_drone_longe():
    # drone a ~30 m da vitima (a regra de distancia da c01 daria nao_verificavel/falso positivo): a instancia decide
    m = _build(_com_deteccao([obs_c02(x=-25.0, y=-20.0, instancias=[VITIMA, FUNDO_FORA])]))
    c = _conf0(m)
    assert (c["classe"], c["classe_instancia"], c["criterio_classe"]) == ("verdadeira", CLASSE_INSTANCIA_VITIMA, CRITERIO_CLASSE_INSTANCIA)
    assert c["instancia_prim"] == "/World/Victims/v1" and c["iou_instancia"] >= IOU_INSTANCIA_MIN
    assert m["deteccao"]["verdadeiras"] == 1 and m["deteccao"]["falsos_positivos"] == 0
    assert m["resultado"]["sucesso"] is True


def test_pedestre_confirmado_e_falso_positivo_mesmo_perto_da_vitima():
    # o drone esta sobre a vitima (distancia 1,4 m), mas a CAIXA cobre um pedestre
    m = _build(_com_deteccao([obs_c02(instancias=[PEDESTRE, inst("/World/Victims/v1", "vitima", [700.0, 100.0, 760.0, 200.0])])]))
    c = _conf0(m)
    assert (c["classe"], c["classe_instancia"], c["instancia_prim"]) == ("falso_positivo", CLASSE_INSTANCIA_PEDESTRE, "/World/People/p3")
    assert m["deteccao"]["falsos_positivos"] == 1 and m["deteccao"]["verdadeiras"] == 0 and m["deteccao"]["nao_verificaveis"] == 0
    assert m["resultado"]["sucesso"] is False


def test_caixa_sobre_fundo_e_falso_positivo_com_iou_abaixo_do_minimo():
    # IoU da caixa com a vitima = ~0,45 < 0,5
    desloc = inst("/World/Victims/v1", "vitima", [345.0, 300.0, 465.0, 340.0])
    assert ci.iou_xyxy(CAIXA, desloc["bbox"]) < IOU_INSTANCIA_MIN
    m = _build(_com_deteccao([obs_c02(instancias=[desloc])]))
    c = _conf0(m)
    assert (c["classe"], c["classe_instancia"], c["instancia_prim"]) == ("falso_positivo", CLASSE_INSTANCIA_NENHUMA, None)


def test_lista_de_instancias_vazia_e_valida_nenhuma_pessoa_no_quadro():
    c = _conf0(_build(_com_deteccao([obs_c02(instancias=[])])))
    assert c["classe_instancia"] == CLASSE_INSTANCIA_NENHUMA and c["classe"] == "falso_positivo"


@pytest.mark.parametrize("ruim", [
    [{"prim": "/x", "classe": "vitima"}],                                     # sem bbox
    [{"prim": "/x", "classe": "alien", "bbox": [0, 0, 10, 10]}],             # classe fora do vocabulario
    [{"prim": "", "classe": "vitima", "bbox": [0, 0, 10, 10]}],              # prim vazio
    [{"prim": "/x", "classe": "vitima", "bbox": [10, 10, 0, 0]}],            # caixa invertida
    [VITIMA, {"prim": "/y", "classe": "vitima", "bbox": [0, 0, float("nan"), 5]}],   # uma entrada ruim invalida o quadro
    "vitima",
])
def test_gt_por_frame_invalido_nunca_vira_vitima(ruim):
    m = _build(_com_deteccao([obs_c02(instancias=ruim)]))
    c = _conf0(m)
    assert (c["classe"], c["classe_instancia"]) == ("sem_ground_truth", CLASSE_INSTANCIA_GT_INVALIDO)
    assert m["deteccao"]["verdadeiras"] == 0 and m["deteccao"]["sem_ground_truth"] == 1
    assert m["resultado"]["sucesso"] is False


def test_instancia_de_maior_iou_decide_quando_ha_sobreposicao():
    iou_p, iou_v = ci.iou_xyxy(CAIXA, PEDESTRE["bbox"]), ci.iou_xyxy(CAIXA, VITIMA["bbox"])
    assert iou_p > iou_v >= IOU_INSTANCIA_MIN                      # as duas passam do minimo; o pedestre cobre mais
    for ordem in ([PEDESTRE, VITIMA], [VITIMA, PEDESTRE]):         # independe da ordem da lista
        c = _conf0(_build(_com_deteccao([obs_c02(instancias=ordem)])))
        assert c["classe_instancia"] == CLASSE_INSTANCIA_PEDESTRE and c["classe"] == "falso_positivo"


# ---------------------------------------------------------------- semantica unica e abstencao
def test_confirmacao_sem_posture_lying_ou_com_abstencao_nao_e_elegivel():
    for conf in (conf_dict(posture="standing", box=None), conf_dict(abstain=True, found=False, box=None),
                 conf_dict(posture="unknown", found=False, box=None)):
        o = obs_c02(confirmacao=conf)
        ok, motivo = rm.elegibilidade(o, "hybrid", 0.5)
        assert ok is False and "posture=lying" in motivo
    assert rm.elegibilidade(obs_c02(), "hybrid", 0.5)[0] is True


def test_abstencoes_sao_contadas_e_nao_pontuam():
    abst = obs(1, False, 0.0, 0.0)
    abst.update(confirmacao=conf_dict(found=False, posture="unknown", box=None, abstain=True, motivo="vlm_absteve"))
    outra = obs(2, False, 0.0, 0.0)
    outra.update(confirmacao=conf_dict(found=False, posture="standing", box=None, motivo="nao_deitada"))
    m = _build(_com_deteccao([abst, outra, obs_c02(step=3)]))
    assert m["deteccao"]["abstencoes"] == 1 and m["deteccao"]["confirmadas"] == 1


def test_elegibilidade_yolo_only_usa_box_conf_da_caixa_escolhida():
    o = obs_c02(backend="yolo", vlm_confirmed=False, conf_yolo=0.95, confirmacao=conf_dict(box_conf=0.6))
    assert rm.elegibilidade(o, "yolo_only", 0.5) == (True, "")
    assert rm.elegibilidade(o, "yolo_only", 0.7)[0] is False        # a best (0,95) passaria; a caixa escolhida (0,6) nao
    legado = obs(1, True, 0.0, 0.0, backend="yolo", vlm_confirmed=False, conf_yolo=0.95)
    assert rm.elegibilidade(legado, "yolo_only", 0.7)[0] is True    # c01: continua a `best`


# ---------------------------------------------------------------- compatibilidade com a c01
def test_confirmacoes_do_manifest_c01_continuam_validas_com_campos_aditivos():
    """Um manifest com os campos novos e o mesmo manifest sem eles diferem SO nas chaves aditivas."""
    base = _build(eventos_sucesso())
    com = _build(_com_deteccao([obs_c02(instancias=[VITIMA])]))
    antigos = {k for k in _conf0(base)}
    assert antigos <= set(_conf0(com))
    # as colunas que o agregador da c01 le (classe, dist_m, backend, ...) seguem presentes e com o mesmo tipo
    for k in ("t_s", "tool", "classe", "dist_m", "backend", "conf_yolo", "mission_id", "frame_t_wall", "frame_t_sim", "evidencia"):
        assert k in _conf0(com)
    json.dumps(com)


def test_vocabulario_de_classes_da_instancia_cobre_o_que_o_manifest_produz():
    from v2_vlm_drone.status_events import CLASSES_INSTANCIA

    vistos = set()
    for ins in ([VITIMA], [PEDESTRE], [], [{"prim": "x"}], None):
        m = _build(_com_deteccao([obs_c02(instancias=ins)]))
        vistos.add(_conf0(m)["classe_instancia"])
    assert vistos <= CLASSES_INSTANCIA and len(vistos) == 5


def test_instancia_da_caixa_funcoes_puras():
    assert ci.instancia_da_caixa(CAIXA, [VITIMA])[0] == CLASSE_INSTANCIA_VITIMA
    assert ci.instancia_da_caixa(None, [VITIMA])[0] == "sem_caixa"
    assert ci.instancia_da_caixa(CAIXA, None) == (CLASSE_INSTANCIA_SEM_GT, None, None)
    assert ci.iou_xyxy([0, 0, 10, 10], [0, 0, 10, 10]) == 1.0 and ci.iou_xyxy([0, 0, 10, 10], [20, 20, 30, 30]) == 0.0
    assert ci.iou_xyxy([0, 0, 10, 10], [5, 0, 15, 10]) == pytest.approx(50.0 / 150.0)
    # IoU exatamente no limiar conta (>=), sem arredondar
    a, b = [0, 0, 10, 10], [0, 0, 10, 5]                      # IoU = 0,5
    assert ci.instancia_da_caixa(a, [inst("/p", "vitima", b)])[0] == CLASSE_INSTANCIA_VITIMA


def test_manifest_com_evento_repetido_nao_muta_a_entrada():
    ev = _com_deteccao([obs_c02(instancias=[VITIMA])])
    copia = copy.deepcopy(ev)
    _build(ev)
    assert ev == copia
