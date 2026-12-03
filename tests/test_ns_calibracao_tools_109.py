"""Carimbos em ns e calibracao valida pelas TOOLS reais (issue #109, achados 8 e 10): mensagens ROS com `header.stamp`
exatos passam pelos callbacks `_on_image`, `_on_pose` e `_on_camera_info`, `_perceive_person` e `build_manifest`.
Precisa de rclpy (WSL com Jazzy); sem ROS e pulado. A parte pura esta em `test_ns_calibracao_109.py`."""

from __future__ import annotations

import json

import pytest

pytest.importorskip("rclpy")
pytest.importorskip("mavros_msgs")

from geometry_msgs.msg import PoseStamped  # noqa: E402
from sensor_msgs.msg import CameraInfo, Image  # noqa: E402

from test_associacao_quadro_102 import _conf0, _pe_sobre  # noqa: E402
from test_manifest_projecao import ctx_plano  # noqa: E402
from test_ns_calibracao_109 import NS, PAREDE, SIM, TOL_POSE_NS  # noqa: E402
from test_perception_mode import make_real_tools  # noqa: E402
from test_run_manifest import _build, _com_deteccao  # noqa: E402
from v2_vlm_drone import frame_pose as fp  # noqa: E402


def _stamp(msg, t_ns: int):
    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(int(t_ns), NS)


def _imagem(t_ns: int, w=960, h=540) -> Image:
    img = Image()
    img.width, img.height, img.step, img.encoding, img.data = w, h, 3 * w, "rgb8", bytes(3 * w * h)
    img.header.frame_id = "drone_camera"
    _stamp(img, t_ns)
    return img


def _pose_msg(t_ns: int) -> PoseStamped:
    m = PoseStamped()
    m.pose.position.z = 5.0
    m.pose.orientation.w = 1.0
    _stamp(m, t_ns)
    return m


def _camera_info(t_ns: int, *, w=960, h=540, fx=824.0) -> CameraInfo:
    m = CameraInfo()
    m.header.frame_id = "drone_camera"
    _stamp(m, t_ns)
    m.width, m.height = w, h
    m.k = [fx, 0.0, 480.0, 0.0, fx, 270.0, 0.0, 0.0, 1.0]
    m.distortion_model = "plumb_bob"
    return m


def _tools_pelos_callbacks(t_img_ns, t_pose_ns, *, t_ci_ns=None, ci_kw=None):
    t = make_real_tools("hybrid", image=False)
    t._pose_hist = fp.PoseBuffer()
    t._on_pose(_pose_msg(t_pose_ns))                       # a pose CHEGA antes da imagem (recepcao), carimbos de origem ns
    t._on_image(_imagem(t_img_ns))
    t._on_camera_info(_camera_info(t_img_ns if t_ci_ns is None else t_ci_ns, **(ci_kw or {})))
    return t


@pytest.mark.parametrize("img_ns,base", [(SIM, "simulacao"), (PAREDE, "parede")], ids=["sim", "parede"])
def test_pelos_callbacks_reais_o_limite_inclusivo_e_a_ordem_de_1_ns(img_ns, base):
    casos = [(img_ns - TOL_POSE_NS, "origem"),            # |dt| == tolerancia
             (img_ns - TOL_POSE_NS - 1, "indisponivel"),  # 1 ns alem
             (img_ns + 1, "indisponivel"),                # 1 ns POSTERIOR ao quadro
             (img_ns, "origem"), (img_ns - 1, "origem")]
    for t_pose, esperado in casos:
        r = _tools_pelos_callbacks(img_ns, t_pose)._perceive_person("x")
        assert r["associacao_quadro"]["pose"]["associacao"] == esperado, (t_pose - img_ns, r["associacao_quadro"]["pose"])
        assert r["associacao_quadro"]["pose"]["base"] == base
        assert r["frame_base_origem"] == base


def test_pelos_callbacks_reais_dt_s_do_manifest_vem_dos_ns_em_segundos():
    r = _tools_pelos_callbacks(PAREDE, PAREDE - 250_000_000)._perceive_person("x")        # pose 0,25 s antes: acima de 0,1 s
    assert r["associacao_quadro"]["pose"]["associacao"] == "indisponivel"
    t = _tools_pelos_callbacks(PAREDE, PAREDE - 40_000_000, t_ci_ns=PAREDE + 10_000_000)
    r = t._perceive_person("x")
    assert r["associacao_quadro"]["pose"]["dt_s"] == pytest.approx(0.04) and r["pose"]["idade_s"] == pytest.approx(0.04)
    assert r["associacao_quadro"]["camera_info"]["dt_s"] == pytest.approx(0.01)
    m = _build(_com_deteccao([json.loads(json.dumps({**r, "step": 3}))]), gt=_pe_sobre(), projecao=ctx_plano())
    c = _conf0(m)
    assert (c["pose_dt_s"], c["camera_info_dt_s"]) == (pytest.approx(0.04), pytest.approx(0.01))


@pytest.mark.parametrize("ci_kw,trecho", [({"w": 480}, "480x540 difere da imagem do frame 960x540"), ({"fx": 0.0}, "focal nao positiva")],
                         ids=["480x540_para_960x540", "focais_zero"])
def test_pelas_tools_camera_info_invalida_vira_calibracao_indisponivel_no_manifest_e_na_evidencia(tmp_path, ci_kw, trecho):
    """Achado 10: o manifest nao grava `calibracao=origem` + `verdadeira` quando a evidencia rejeita os intrinsecos."""
    t = _tools_pelos_callbacks(SIM, SIM - 20_000_000, ci_kw=ci_kw)
    t._yolo_save_evidence, t._evidence_dir = True, tmp_path
    r = t._perceive_person("x")
    ci = r["associacao_quadro"]["camera_info"]
    assert ci["associacao"] == "indisponivel" and trecho in ci["motivo"]
    evid = json.loads(open(t._maybe_save_evidence(r, label="person_found")["meta_path"], encoding="utf-8").read())
    assert evid["intrinsecos"] is None and trecho in evid["intrinsecos_motivo"]
    m = _build(_com_deteccao([json.loads(json.dumps({**r, "step": 3}))]), gt=_pe_sobre(), projecao=ctx_plano())
    c = _conf0(m)
    assert (c["classe"], c["motivo_projecao"], c["calibracao"]) == ("nao_verificavel", "calibracao_indisponivel", "indisponivel")
    assert m["deteccao"]["verdadeiras"] == 0 and m["resultado"]["sucesso"] is False


def test_pelas_tools_camera_info_valida_segue_dando_verdadeira():
    r = _tools_pelos_callbacks(SIM, SIM - 20_000_000)._perceive_person("x")
    assert r["associacao_quadro"]["camera_info"]["associacao"] == "origem"
    c = _conf0(_build(_com_deteccao([json.loads(json.dumps({**r, "step": 3}))]), gt=_pe_sobre(), projecao=ctx_plano()))
    assert (c["classe"], c["associacao"], c["calibracao"]) == ("verdadeira", "origem", "origem")
