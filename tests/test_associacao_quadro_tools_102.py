"""Associacao de pose e CameraInfo ao quadro pelas TOOLS REAIS (issue #102): as duas sondagens da rodada 2 da #92 e o
caso feliz, do resultado de `_perceive_person` ate o `build_manifest`. Precisa de rclpy (WSL com Jazzy); sem ROS e pulado."""

from __future__ import annotations

import json
import time

import pytest

pytest.importorskip("rclpy")
pytest.importorskip("mavros_msgs")

from sensor_msgs.msg import CameraInfo, Image  # noqa: E402

from test_associacao_quadro_102 import CAIXA, _conf0, _pe_sobre  # noqa: E402,F401
from test_manifest_projecao import ctx_plano  # noqa: E402
from test_perception_mode import make_real_tools  # noqa: E402
from test_run_manifest import _build, _com_deteccao  # noqa: E402
from v2_vlm_drone import frame_pose as fp  # noqa: E402
from v2_vlm_drone.evidence import intrinsecos_de_camera_info  # noqa: E402


def _camera_info(frame_id: str, stamp_s: float) -> CameraInfo:
    msg = CameraInfo()
    msg.header.frame_id = frame_id
    msg.header.stamp.sec, msg.header.stamp.nanosec = int(stamp_s), int(round((stamp_s % 1.0) * 1e9))
    msg.width, msg.height = 960, 540
    msg.k = [824.0, 0.0, 480.0, 0.0, 824.0, 270.0, 0.0, 0.0, 1.0]
    msg.distortion_model = "plumb_bob"
    return msg


def _tools(*, t_origem=42.0, base=fp.BASE_SIM, frame_id="drone_camera", pose_origem=41.98, camera_info=None, salvar=None):
    """Tools reais com um quadro (960x540) recebido AGORA e UMA pose recebida 0,01 s antes dele, com carimbo
    `pose_origem` (None = sem pose); `camera_info` = (frame_id, carimbo) do ultimo CameraInfo."""
    t = make_real_tools("hybrid")
    img = Image()
    img.width, img.height, img.step, img.encoding, img.data = 960, 540, 2880, "rgb8", bytes(2880 * 540)
    img.header.frame_id = frame_id
    mono = time.monotonic()
    t._frame_reg = fp.FrameRegistro(image=img, t_mono=mono, t_wall=time.time(), t_sim=50.0, t_origem=t_origem,
                                    base_origem=base, frame_id=frame_id)
    t._pose_hist = fp.PoseBuffer()
    if pose_origem is not None:
        t._pose_hist.add(mono - 0.01, 0.0, 0.0, 5.0, 0.0, quat=(0.0, 0.0, 0.0, 1.0), t_origem=pose_origem)
    if camera_info is not None:
        t._on_camera_info(_camera_info(*camera_info))
    if salvar is not None:
        t._yolo_save_evidence, t._evidence_dir = True, salvar
    return t


def _manifesto_da_tool(r: dict, gt=None):
    """O resultado REAL da tool vai ao `build_manifest` (so o carimbo/`step` do roteiro e acrescentado)."""
    r = json.loads(json.dumps({**r, "step": 3}))
    return _build(_com_deteccao([r]), gt=gt or _pe_sobre(), projecao=ctx_plano())


def test_caso_feliz_pelas_tools_sim_x_sim_vira_pose_6dof_e_projecao_verdadeira(tmp_path):
    t = _tools(camera_info=("drone_camera", 42.0), salvar=tmp_path)
    r = t._perceive_person("x")
    assert r["found"] is True and r["pose"]["associacao"] == "origem" and r["pose"]["base_origem"] == "simulacao"
    ap, ac = r["associacao_quadro"]["pose"], r["associacao_quadro"]["camera_info"]
    assert (ap["associacao"], ap["base"], ac["associacao"]) == ("origem", "simulacao", "origem")
    assert ap["dt_s"] == pytest.approx(0.02) and ac["dt_s"] == pytest.approx(0.0, abs=1e-6)
    ev = json.loads(open(t._maybe_save_evidence(r, label="person_found")["meta_path"], encoding="utf-8").read())
    assert ev["pose_6dof"]["associacao"] == "origem" and ev["intrinsecos"]["frame_id"] == "drone_camera"
    # os intrinsecos validados do quadro vao no proprio resultado (o manifest projeta com eles, #110) e sao os da evidencia
    assert ac["intrinsecos"] == {k: ev["intrinsecos"][k] for k in ("width", "height", "fx", "fy", "cx", "cy")}
    assert "intrinsecos" not in ap
    m = _manifesto_da_tool(r)
    c = _conf0(m)
    assert (c["classe"], c["associacao"], c["calibracao"]) == ("verdadeira", "origem", "origem")
    assert c["pose_dt_s"] == pytest.approx(0.02) and m["resultado"]["sucesso"] is True


def test_sondagem_a_pose_de_parede_recebida_antes_nao_vira_pose_6dof_nem_projecao(tmp_path):
    """Imagem em 42 s simulados, pose em 1700000000,05 s de parede recebida 0,01 s antes: antes da #102 isto dava
    `pose_6dof` com `associacao=recepcao` e `verdadeira`/`sucesso=true`."""
    t = _tools(pose_origem=1700000000.05, camera_info=("drone_camera", 42.0), salvar=tmp_path)
    r = t._perceive_person("x")
    assert r["found"] is True and r["pose"]["associacao"] == "recepcao"     # a medida informativa segue (distancia do drone)
    assert r["associacao_quadro"]["pose"]["associacao"] == "indisponivel"
    assert "base temporal distinta" in r["associacao_quadro"]["pose"]["motivo"]
    ev = json.loads(open(t._maybe_save_evidence(r, label="person_found")["meta_path"], encoding="utf-8").read())
    assert ev["pose_6dof"] is None and "base temporal distinta" in ev["pose_6dof_motivo"]
    m = _manifesto_da_tool(r)
    c = _conf0(m)
    assert (c["classe"], c["motivo_projecao"], c["associacao"]) == ("nao_verificavel", "pose_nao_associada", "indisponivel")
    assert m["deteccao"]["verdadeiras"] == 0 and m["resultado"]["sucesso"] is False


def test_sondagem_b_camera_info_de_outra_camera_com_carimbo_55_nao_serve_a_imagem_42(tmp_path):
    t = _tools(camera_info=("outra_camera", 55.0), salvar=tmp_path)       # dimensoes iguais as da imagem (960x540)
    r = t._perceive_person("x")
    assert r["associacao_quadro"]["pose"]["associacao"] == "origem"
    ci = r["associacao_quadro"]["camera_info"]
    assert ci["associacao"] == "indisponivel" and "outra_camera" in ci["motivo"] and "drone_camera" in ci["motivo"]
    ev = json.loads(open(t._maybe_save_evidence(r, label="person_found")["meta_path"], encoding="utf-8").read())
    assert ev["intrinsecos"] is None and "frame_id" in ev["intrinsecos_motivo"] and ev["pose_6dof"] is not None
    c = _conf0(_manifesto_da_tool(r))
    assert (c["classe"], c["motivo_projecao"], c["calibracao"]) == ("nao_verificavel", "calibracao_indisponivel", "indisponivel")


def test_camera_info_do_mesmo_frame_id_mas_de_outra_epoca_ou_ausente_nao_serve():
    r = _tools(camera_info=("drone_camera", 55.0))._perceive_person("x")
    assert r["associacao_quadro"]["camera_info"]["associacao"] == "indisponivel"
    assert r["associacao_quadro"]["camera_info"]["dt_s"] is None or r["associacao_quadro"]["camera_info"]["dt_s"] > 0.5
    r = _tools(camera_info=None)._perceive_person("x")
    assert "sem /drone/camera/camera_info" in r["associacao_quadro"]["camera_info"]["motivo"]
    assert _conf0(_manifesto_da_tool(r))["motivo_projecao"] == "calibracao_indisponivel"


def test_pose_na_mesma_base_mas_velha_demais_fica_sem_pose_e_a_tolerancia_e_configuravel():
    t = _tools(pose_origem=41.7, camera_info=("drone_camera", 42.0))       # 0,3 s antes do quadro
    r = t._perceive_person("x")
    assert r["pose"] is None and r["pose_medida"] is False and r["associacao_quadro"]["pose"]["associacao"] == "indisponivel"
    assert _conf0(_manifesto_da_tool(r))["motivo_projecao"] == "pose_nao_associada"
    t._pose_dt_max_s = 0.5                                                     # parametro do no (`pose_dt_max_s`)
    r = t._perceive_person("x")
    assert r["pose"]["associacao"] == "origem" and r["associacao_quadro"]["pose"]["dt_s"] == pytest.approx(0.3)
    assert t.amostragem_associacao() == {"pose_dt_max_s": 0.5, "camera_info_dt_max_s": 0.5, "camera_pitch_down_deg": None}


def test_camera_info_so_conta_com_o_frame_id_gravado_no_quadro():
    msg = _camera_info("drone_camera", 42.5)
    intr = intrinsecos_de_camera_info(msg)
    assert intr["frame_id"] == "drone_camera" and intr["t_origem_s"] == pytest.approx(42.5)
    t = _tools(frame_id="", camera_info=("drone_camera", 42.0))                # imagem sem frame_id
    assert "imagem sem frame_id" in t._perceive_person("x")["associacao_quadro"]["camera_info"]["motivo"]
