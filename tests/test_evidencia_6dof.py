"""Evidencia do frame (issue #92): mission_id, carimbos, pose 6-DoF (quaternion) e intrinsecos efetivos no JSON.

Precisa de rclpy/sensor_msgs (WSL com ROS 2 Jazzy); sem ROS os testes sao pulados. V2RosTools sem Node (`__new__`).
"""

from __future__ import annotations

import json
import math

import pytest

pytest.importorskip("rclpy")
pytest.importorskip("mavros_msgs")

from geometry_msgs.msg import PoseStamped  # noqa: E402
from sensor_msgs.msg import CameraInfo, Image  # noqa: E402

from v2_vlm_drone import evidence  # noqa: E402
from v2_vlm_drone.frame_pose import PoseBuffer  # noqa: E402
from v2_vlm_drone.memory import V2Memory  # noqa: E402
from v2_vlm_drone.ros_tools import V2RosTools  # noqa: E402
from test_manifest_confirmacao import assoc_quadro  # noqa: E402


def _imagem() -> Image:
    msg = Image()
    msg.width, msg.height, msg.step, msg.encoding = 4, 2, 12, "rgb8"
    msg.data = bytes(range(24))
    return msg


def _camera_info() -> CameraInfo:
    msg = CameraInfo()
    msg.header.frame_id = "drone_camera"
    msg.width, msg.height = 4, 2          # as dimensoes da imagem do teste (`_imagem`): so entram se casam (#96)
    msg.k = [1030.0, 0.0, 480.0, 0.0, 1031.0, 270.0, 0.0, 0.0, 1.0]
    msg.d = [0.0] * 5
    msg.distortion_model = "plumb_bob"
    return msg


def _pose_msg(x, y, z, q) -> PoseStamped:
    p = PoseStamped()
    p.pose.position.x, p.pose.position.y, p.pose.position.z = x, y, z
    p.pose.orientation.x, p.pose.orientation.y, p.pose.orientation.z, p.pose.orientation.w = q
    return p


def _tools(tmp_path):
    t = V2RosTools.__new__(V2RosTools)
    t._memory = V2Memory()
    t._pose_hist = PoseBuffer()
    t._pose = PoseStamped()
    t._have_pose = False
    t._pose_recv_wall = 0.0
    t._evidence_dir = tmp_path / "search_evidence"
    t._yolo_save_evidence = True
    t._analyzed_image = _imagem()
    t._frame_reg = None
    return t


# roll 0,10 rad, pitch -0,20 rad, yaw 0,50 rad (ZYX) como quaternion
def _quat(roll, pitch, yaw):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


def test_pose_do_frame_guarda_o_quaternion_completo(tmp_path):
    t = _tools(tmp_path)
    q = _quat(0.10, -0.20, 0.50)
    t._on_pose(_pose_msg(1.0, 2.0, 3.0, q))
    amostra_t = t._pose_hist._buf[-1].t
    pose, motivo = t._pose_do_frame(amostra_t + 0.01)
    assert motivo == "" and pose["quat_xyzw"] == pytest.approx(list(q))
    assert pose["x"] == 1.0 and pose["yaw_deg"] == pytest.approx(math.degrees(0.50), abs=0.1)


def test_amostra_legada_sem_quaternion_nao_inventa_orientacao():
    buf = PoseBuffer()
    buf.add(1.0, 0.0, 0.0, 2.0, 0.3)
    amostra, _ = buf.no_frame(1.1)
    assert amostra.quat is None
    assert evidence.pose_6dof_do_frame({"x": 0.0, "y": 0.0, "z": 2.0, "yaw_deg": 17.2}) is None


def test_evidencia_grava_mission_id_carimbos_pose6dof_e_intrinsecos(tmp_path):
    t = _tools(tmp_path)
    t.mission_id = "abc123def456"
    t._on_camera_info(_camera_info())
    q = _quat(0.1, -0.2, 0.5)
    meta = {
        "event": "target_found", "frame_t_wall": 1700000000.5, "frame_t_sim": 42.25,
        "pose": {"x": 1.0, "y": 2.0, "z": 3.0, "yaw_deg": 28.6, "idade_s": 0.004, "quat_xyzw": list(q)},
        "pose_medida": True, "associacao_quadro": assoc_quadro(),
    }
    paths = t._maybe_save_evidence(meta, label="target_step_001")
    dados = json.loads(open(paths["meta_path"], encoding="utf-8").read())
    assert dados["mission_id"] == "abc123def456"
    assert dados["frame_t_wall"] == 1700000000.5 and dados["frame_t_sim"] == 42.25
    p6 = dados["pose_6dof"]
    assert p6["quat_xyzw"] == pytest.approx(list(q)) and (p6["x"], p6["y"], p6["z"]) == (1.0, 2.0, 3.0)
    assert "ENU" in p6["convencao"]
    intr = dados["intrinsecos"]
    assert (intr["fx"], intr["fy"], intr["cx"], intr["cy"]) == (1030.0, 1031.0, 480.0, 270.0)
    assert (intr["width"], intr["height"], intr["frame_id"], intr["fonte"]) == (4, 2, "drone_camera", "camera_info")
    assert "pose_6dof_motivo" not in dados and "intrinsecos_motivo" not in dados


def test_evidencia_sem_pose_ou_camera_info_diz_o_motivo(tmp_path):
    t = _tools(tmp_path)  # sem mission_id, sem camera_info
    paths = t._maybe_save_evidence({"event": "person_found", "pose": None, "pose_motivo": "sem pose anterior ao frame"},
                                   label="person_found")
    dados = json.loads(open(paths["meta_path"], encoding="utf-8").read())
    assert dados["mission_id"] is None
    assert dados["pose_6dof"] is None and dados["pose_6dof_motivo"] == "sem pose anterior ao frame"
    assert dados["intrinsecos"] is None and "camera_info" in dados["intrinsecos_motivo"]


def test_pose_com_valor_nao_finito_nao_vira_6dof():
    base = {"x": 0.0, "y": 0.0, "z": 1.0, "quat_xyzw": [0.0, 0.0, 0.0, 1.0]}
    assert evidence.pose_6dof_do_frame(base) is not None
    assert evidence.pose_6dof_do_frame({**base, "z": float("nan")}) is None
    assert evidence.pose_6dof_do_frame({**base, "quat_xyzw": [0.0, 0.0, float("inf"), 1.0]}) is None
    assert evidence.pose_6dof_do_frame({**base, "quat_xyzw": [0.0, 0.0, 1.0]}) is None
    assert evidence.pose_6dof_do_frame(None) is None
