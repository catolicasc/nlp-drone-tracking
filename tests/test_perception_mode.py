"""perception_mode (issue #2): yolo_only | vlm_only | hybrid nas tools de percepcao.

Precisa de rclpy/mavros_msgs no ambiente (roda no WSL com o ROS 2 Jazzy):
    python3 -m pytest tests/test_perception_mode.py -q
Sem ROS, os testes sao pulados. O V2RosTools e instanciado sem Node (__new__)
e YOLO/VLM/espera sao substituidos por stubs: nenhum modelo e carregado.
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2_ws" / "src" / "v2_vlm_drone"))

pytest.importorskip("rclpy")
pytest.importorskip("mavros_msgs")

from v2_vlm_drone.memory import V2Memory  # noqa: E402
from v2_vlm_drone.ros_tools import V2RosTools  # noqa: E402


class _State:
    armed = True
    mode = "OFFBOARD"
    connected = True


def make_tools(mode: str, *, yolo_found: bool, vlm_found: bool, confirm_env: bool = True):
    """V2RosTools sem ROS: so os atributos usados pelas tools de percepcao."""
    t = V2RosTools.__new__(V2RosTools)
    t._perception_mode = V2RosTools.normalize_perception_mode(mode)
    t._memory = V2Memory()
    t._yolo_confirm_vlm = confirm_env
    t._yolo_save_evidence = False
    t._last_image = None
    t._have_state = True
    t._state = _State()
    t._have_pose = False
    t._cmd_x = t._cmd_y = t._cmd_z = t._cmd_yaw = 0.0
    t._stream_setpoints = False
    t._abort_requested = False
    t._abort_reason = ""
    t._last_battery_pct = 90.0
    t._search_timeout_sec = 180.0
    t._min_battery_pct = 15.0
    t.setpoints_clamped = 0
    t.calls = {"yolo": 0, "vlm": 0}

    def yolo():
        t.calls["yolo"] += 1
        return {"ok": True, "found": yolo_found, "count": int(yolo_found), "best": {"confidence": 0.8} if yolo_found else None}

    def vlm(description=""):
        t.calls["vlm"] += 1
        return {"ok": True, "found": vlm_found, "confidence": "high", "description": f"vlm:{description}"}

    t._run_yolo_detection = yolo
    t._vlm_person_confirmation = vlm
    t._wait = lambda sec: None
    t._connected = lambda: True
    return t


# ---------------------------------------------------------------- _perceive_person
def test_hybrid_chama_vlm_so_com_candidato_yolo():
    t = make_tools("hybrid", yolo_found=True, vlm_found=True)
    r = t._perceive_person("mulher de azul")
    assert r["found"] and r["vlm_confirmed"] and r["backend"] == "hybrid"
    assert t.calls == {"yolo": 1, "vlm": 1}
    t2 = make_tools("hybrid", yolo_found=False, vlm_found=True)
    r2 = t2._perceive_person()
    assert not r2["found"] and t2.calls == {"yolo": 1, "vlm": 0}


def test_hybrid_vlm_rejeita_candidato():
    t = make_tools("hybrid", yolo_found=True, vlm_found=False)
    r = t._perceive_person("x")
    assert r["found"] is False and r["vlm_confirmed"] is False and "yolo" in r and "vlm" in r


def test_yolo_only_nunca_chama_vlm_mesmo_com_confirm_vlm():
    t = make_tools("yolo_only", yolo_found=True, vlm_found=False)
    r = t._perceive_person("x", confirm_vlm=True)
    assert r["found"] is True and r["vlm_confirmed"] is False and r["backend"] == "yolo_only"
    assert r["confidence"] == "high" and t.calls == {"yolo": 1, "vlm": 0}


def test_vlm_only_nunca_chama_yolo():
    t = make_tools("vlm_only", yolo_found=False, vlm_found=True)
    r = t._perceive_person("homem de chapéu")
    assert r["found"] and r["vlm_confirmed"] and r["backend"] == "vlm_only" and "yolo" not in r
    assert r["description"] == "vlm:homem de chapéu"
    assert t.calls == {"yolo": 0, "vlm": 1}


def test_modo_invalido_e_aliases():
    assert V2RosTools.normalize_perception_mode("hibrido") == "hybrid"
    assert V2RosTools.normalize_perception_mode("YOLO-ONLY") == "yolo_only"
    assert V2RosTools.normalize_perception_mode(None) == "hybrid"
    with pytest.raises(ValueError):
        V2RosTools.normalize_perception_mode("tudo")


# ---------------------------------------------------------------- tools completas
@pytest.mark.parametrize("mode,yolo_found,vlm_found,esperado,chamadas", [
    ("hybrid", True, True, True, {"yolo": 1, "vlm": 1}),
    ("hybrid", True, False, False, {"yolo": 8, "vlm": 8}),   # 8 passos, VLM rejeita todos
    ("yolo_only", True, False, True, {"yolo": 1, "vlm": 0}),
    ("vlm_only", False, True, True, {"yolo": 0, "vlm": 1}),
    ("vlm_only", False, False, False, {"yolo": 0, "vlm": 8}),
])
def test_scan_for_people_por_modo(mode, yolo_found, vlm_found, esperado, chamadas):
    t = make_tools(mode, yolo_found=yolo_found, vlm_found=vlm_found)
    r = json.loads(t.scan_for_people({"sweeps": 1, "step_deg": 45}))
    assert r["ok"] and r["found"] is esperado and r["backend"] == t.perception_mode
    assert t.calls == chamadas
    assert len(r["observations"]) == (1 if esperado else 8)


def test_search_for_target_confirma_alvo_por_modo():
    for mode, yf, vf in (("hybrid", True, True), ("yolo_only", True, False), ("vlm_only", False, True)):
        t = make_tools(mode, yolo_found=yf, vlm_found=vf)
        r = json.loads(t.search_for_target({"target_description": "criança de vermelho", "sweeps": 1}))
        assert r["ok"] and r["found"] is True and r["step"] == 1, mode
        assert t._memory.target_found is True and t._memory.target_description == "criança de vermelho"
        assert r["candidates_checked"] == 1


def test_search_for_target_yolo_only_nao_confirma_sem_deteccao():
    t = make_tools("yolo_only", yolo_found=False, vlm_found=True)
    r = json.loads(t.search_for_target({"target_description": "x", "sweeps": 1, "step_deg": 90}))
    assert r["found"] is False and "varredura completa" in r["abort_reason"]
    assert t.calls == {"yolo": 4, "vlm": 0} and t._memory.target_found is False


def test_detect_person_in_frame_respeita_modo():
    t = make_tools("vlm_only", yolo_found=False, vlm_found=True)
    r = json.loads(t.detect_person_in_frame({}))
    assert r["found"] and r["backend"] == "vlm_only" and "pose" in r
    t = make_tools("hybrid", yolo_found=True, vlm_found=False, confirm_env=True)
    r = json.loads(t.detect_person_in_frame({"confirm_vlm": False}))
    assert r["found"] is True and r["vlm_confirmed"] is False and t.calls["vlm"] == 0
