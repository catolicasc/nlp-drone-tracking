"""Classificador de postura pelas TOOLS REAIS (issue #111): `_perceive_person` entrega a `por_yolo` a pose 6-DoF e os
intrinsecos SO quando associados ao quadro (`associacao_quadro`, #102) e a montagem da camera e conhecida; senao a razao da
caixa. Precisa de rclpy (WSL com Jazzy); sem ROS e pulado."""

from __future__ import annotations

import time

import pytest

pytest.importorskip("rclpy")
pytest.importorskip("mavros_msgs")

from sensor_msgs.msg import CameraInfo, Image  # noqa: E402

from test_perception_mode import make_real_tools  # noqa: E402
from test_postura_caixa import MONTAGEM_SIMPLES, caixa_de, pose, prisma  # noqa: E402
from v2_vlm_drone import frame_pose as fp  # noqa: E402
from v2_vlm_drone.postura_caixa import MontagemCamera  # noqa: E402
from v2_vlm_drone.tool_defs import (  # noqa: E402
    MOTIVO_NAO_DEITADA, MOTIVO_POSTURA_NAO_AVALIADA, POLITICA_POSTURA_CLASSIFICADOR, POLITICA_POSTURA_QUALQUER_PESSOA,
)

Z_DRONE = 3.0
POSE = pose(Z_DRONE)
DEITADA_NA_VISADA = caixa_de(prisma((6.0, 0.0), 1.8, 0.5, 0.25, 0.0), POSE, MONTAGEM_SIMPLES)    # razao: "em pe"
EM_PE_LONGE = caixa_de(prisma((8.0, 0.0), 0.5, 0.3, 1.75, 0.0), POSE, MONTAGEM_SIMPLES)
CAIXA_LARGA = [300.0, 300.0, 420.0, 340.0]                                                         # razao: deitada


def _camera_info(frame_id: str = "drone_camera", stamp_s: float = 42.0) -> CameraInfo:
    msg = CameraInfo()
    msg.header.frame_id = frame_id
    msg.header.stamp.sec, msg.header.stamp.nanosec = int(stamp_s), int(round((stamp_s % 1.0) * 1e9))
    msg.width, msg.height = 960, 540
    msg.k = [824.6242, 0.0, 480.0, 0.0, 824.7773, 270.0, 0.0, 0.0, 1.0]
    msg.distortion_model = "plumb_bob"
    return msg


def _tools(caixas, *, mode="yolo_only", montagem=MONTAGEM_SIMPLES, pose_origem=41.98, camera_info_frame="drone_camera"):
    """Tools reais com um quadro 960x540 (carimbo de origem 42 s, em simulacao), UMA pose (0, 0, 3) com quaternion
    identidade a 0,02 s dele (`pose_origem`; None = sem pose), o CameraInfo do `camera_info_frame` e as `caixas` do YOLO."""
    t = make_real_tools(mode)
    img = Image()
    img.width, img.height, img.step, img.encoding, img.data = 960, 540, 2880, "rgb8", bytes(2880 * 540)
    img.header.frame_id = "drone_camera"
    mono = time.monotonic()
    t._frame_reg = fp.FrameRegistro(image=img, t_mono=mono, t_wall=time.time(), t_sim=50.0, t_origem=42.0,
                                    base_origem=fp.BASE_SIM, frame_id="drone_camera")
    t._pose_hist = fp.PoseBuffer()
    if pose_origem is not None:
        t._pose_hist.add(mono - 0.01, 0.0, 0.0, Z_DRONE, 0.0, quat=(0.0, 0.0, 0.0, 1.0), t_origem=pose_origem)
    t._on_camera_info(_camera_info(camera_info_frame))
    t._montagem_camera = montagem
    dets = [{"class_id": 0, "class_name": "person", "confidence": 0.9 - 0.01 * i, "bbox_xyxy": list(b)} for i, b in enumerate(caixas)]
    t._run_yolo_detection = lambda image=None: {"ok": True, "found": bool(dets), "count": len(dets),
                                                "best": dets[0] if dets else None, "detections": dets}
    return t


def test_geometria_do_quadro_so_com_pose_e_intrinsecos_associados_e_montagem():
    t = _tools([DEITADA_NA_VISADA])
    g = t._geometria_do_quadro(t._capture_frame())
    assert set(g) == {"pose_6dof", "intrinsecos", "montagem"}
    assert g["pose_6dof"]["associacao"] == "origem" and g["pose_6dof"]["quat_xyzw"] == [0.0, 0.0, 0.0, 1.0]
    assert g["intrinsecos"]["fx"] == pytest.approx(824.6242) and g["montagem"] == MONTAGEM_SIMPLES
    for t in (_tools([DEITADA_NA_VISADA], pose_origem=None), _tools([DEITADA_NA_VISADA], montagem=None),
              _tools([DEITADA_NA_VISADA], camera_info_frame="outra_camera"),
              _tools([DEITADA_NA_VISADA], pose_origem=10.0)):         # sem pose; sem montagem; CameraInfo de outra camera; pose velha
        assert t._geometria_do_quadro(t._capture_frame()) == {}


@pytest.mark.usefixtures("politica_classificador")
def test_yolo_only_confirma_a_deitada_na_visada_pela_geometria_e_so_com_a_associacao():
    r = _tools([DEITADA_NA_VISADA])._perceive_person("x")
    c = r["confirmacao"]
    assert (r["found"], c["found"], c["posture"], c["abstain"], c["box_origem"]) == (True, True, "lying", False, "yolo")
    # a MESMA caixa sem geometria utilizavel cai na razao ("em pe": a regra de antes nao a confirmava)
    for t in (_tools([DEITADA_NA_VISADA], montagem=None), _tools([DEITADA_NA_VISADA], pose_origem=None),
              _tools([DEITADA_NA_VISADA], camera_info_frame="outra_camera")):
        r = t._perceive_person("x")
        assert r["found"] is False and r["confirmacao"]["motivo"] == MOTIVO_NAO_DEITADA


@pytest.mark.usefixtures("politica_classificador")
def test_yolo_only_pessoa_em_pe_longe_nao_confirma_pela_geometria():
    r = _tools([EM_PE_LONGE])._perceive_person("x")
    assert r["found"] is False and r["confirmacao"]["posture"] == "standing" and r["confirmacao"]["motivo"] == MOTIVO_NAO_DEITADA


@pytest.mark.usefixtures("politica_classificador")
def test_hibrido_sem_vlm_continua_candidato_e_usa_a_mesma_funcao():
    r = _tools([DEITADA_NA_VISADA], mode="hybrid")._perceive_person("x", confirm_vlm=False)
    assert r["found"] is False and r["candidato_sem_confirmacao"] is True and r["confirmacao"]["motivo"] == "sem_veredito_vlm"


def test_a_politica_a_confirma_qualquer_pessoa_no_yolo_only_e_o_hibrido_sem_vlm_segue_candidato(monkeypatch):
    from v2_vlm_drone import confirmacao_instancia as ci

    monkeypatch.setattr(ci, "POLITICA_POSTURA_SEM_VLM", POLITICA_POSTURA_QUALQUER_PESSOA)
    r = _tools([EM_PE_LONGE])._perceive_person("x")
    assert r["found"] is True and r["confirmacao"]["motivo"] == MOTIVO_POSTURA_NAO_AVALIADA and r["confirmacao"]["box_origem"] == "yolo"
    r = _tools([EM_PE_LONGE], mode="hybrid")._perceive_person("x", confirm_vlm=False)
    assert r["found"] is False and r["candidato_sem_confirmacao"] is True      # o hibrido nunca confirma sem o veredito do VLM
    monkeypatch.setattr(ci, "POLITICA_POSTURA_SEM_VLM", POLITICA_POSTURA_CLASSIFICADOR)
    assert _tools([EM_PE_LONGE])._perceive_person("x")["found"] is False


def test_amostragem_registra_a_inclinacao_da_camera_usada_pela_geometria():
    assert _tools([CAIXA_LARGA]).amostragem_associacao()["camera_pitch_down_deg"] == 25.0
    assert _tools([CAIXA_LARGA], montagem=None).amostragem_associacao()["camera_pitch_down_deg"] is None
    t = make_real_tools("yolo_only")
    t._montagem_camera = MontagemCamera(18.5)
    assert t.amostragem_associacao()["camera_pitch_down_deg"] == 18.5
