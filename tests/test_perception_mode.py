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
    t._task_done = False
    t._task_result = None
    t.calls = {"yolo": 0, "vlm": 0}

    def yolo(image=None):
        t.calls["yolo"] += 1
        return {"ok": True, "found": yolo_found, "count": int(yolo_found), "best": {"confidence": 0.8} if yolo_found else None}

    def vlm(description="", image=None):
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


# ---------------------------------------------------------------- rigor da confirmacao (issue #33)
@pytest.mark.parametrize("resposta,found,valido", [
    ('{"found": true, "confidence": "high", "description": "x"}', True, True),
    ('{"found": false}', False, True),
    ('{"found": "false"}', False, True),          # string "false" NAO vira verdadeiro
    ('{"found": "true"}', True, True),
    ('{"found": "talvez"}', False, False),       # ambiguo nao confirma
    ('```json\n{"found": true}\n```', True, True),
    ('Claro! {"found": true, "description": "pessoa"} espero ter ajudado', True, True),
    ('Ha uma pessoa no centro da imagem.', False, False),  # texto livre nao confirma
    ('nao vejo pessoa', False, False),
])
def test_parser_do_vlm_exige_found_booleano(resposta, found, valido):
    r = V2RosTools._parse_person_detection(resposta)
    assert r["found"] is found and r["parse_ok"] is valido


def test_vlm_only_found_string_false_nao_confirma():
    t = make_tools("vlm_only", yolo_found=False, vlm_found=False)
    t._vlm_person_confirmation = lambda description="", image=None: {
        "ok": True, **V2RosTools._parse_person_detection('{"found": "false"}')}
    r = t._perceive_person("x")
    assert r["found"] is False and r["vlm_confirmed"] is False


def test_complete_task_invalido_nao_encerra_a_missao():
    t = make_tools("hybrid", yolo_found=False, vlm_found=False)
    for args in ({}, {"summary": "x"}, {"success": True}, {"summary": 3, "success": True}, {"summary": "x", "success": "sim"}):
        r = json.loads(t.complete_task(args))
        assert r["ok"] is False and t.task_done is False and t.task_result is None
    ok = json.loads(t.complete_task({"summary": "feito", "success": True}))
    assert ok["ok"] is True and t.task_done and t.task_result["terminal_tool"] == "complete_task"


def test_pose_so_quando_medida_nunca_o_setpoint():
    from geometry_msgs.msg import PoseStamped

    t = make_tools("yolo_only", yolo_found=True, vlm_found=False)
    t._cmd_x, t._cmd_y, t._cmd_z = 12.0, 3.0, 5.0  # setpoint comandado != posicao medida
    r = t._perceive_person("x")
    assert r["pose"] is None and r["pose_medida"] is False and "frame_t_wall" in r
    t._pose = PoseStamped()
    t._pose.pose.position.x, t._pose.pose.position.y, t._pose.pose.position.z = 1.0, 2.0, 3.0
    t._pose.pose.orientation.w = 1.0
    t._have_pose = True
    r = t._perceive_person("x")
    assert r["pose_medida"] is True and (r["pose"]["x"], r["pose"]["y"], r["pose"]["z"]) == (1.0, 2.0, 3.0)


def test_pose_do_frame_nao_e_a_de_depois_da_inferencia():
    """A pose e fotografada junto com a imagem; se o drone se mover durante a inferencia, vale a do frame."""
    from geometry_msgs.msg import PoseStamped

    t = make_tools("yolo_only", yolo_found=True, vlm_found=False)
    t._pose = PoseStamped()
    t._pose.pose.position.x = 1.0
    t._pose.pose.orientation.w = 1.0
    t._have_pose = True
    orig = t._run_yolo_detection

    def yolo_e_move(image=None):
        t._pose.pose.position.x = 99.0  # o drone anda enquanto o YOLO roda
        return orig(image)

    t._run_yolo_detection = yolo_e_move
    assert t._perceive_person("x")["pose"]["x"] == 1.0


def test_orcamento_de_tempo_na_base_simulada_e_teto_de_parede():
    import time as _t

    t = make_tools("hybrid", yolo_found=False, vlm_found=False)
    assert t.deadline_exceeded() == (False, "")  # missao nao iniciada
    t._sim_now, t._sim_recv_wall = 100.0, _t.monotonic()
    t.start_mission(deadline_s=600.0, wall_cap_s=3600.0)
    t._sim_now = 100.0 + 599.0
    t._sim_recv_wall = _t.monotonic()
    assert t.mission_elapsed()[1] == "simulacao" and t.deadline_exceeded()[0] is False
    t._sim_now = 100.0 + 601.0
    estourou, motivo = t.deadline_exceeded()
    assert estourou and "601" in motivo and "simulacao" in motivo
    # /clock parado: sem sim vivo, vale a parede; e o teto de parede pega o clock congelado
    t._sim_recv_wall = _t.monotonic() - 60.0
    assert t.mission_elapsed()[1] == "parede"
    # /clock publicando um valor congelado (sim avanca 10 s em 4000 s de parede): so o teto de parede pega
    t._sim_now, t._sim_recv_wall = 100.0 + 10.0, _t.monotonic()
    t._mission_t0_mono = _t.monotonic() - 4000.0
    assert t.mission_elapsed() == (pytest.approx(10.0), "simulacao")
    assert "teto de parede" in t.deadline_exceeded()[1]
    ok, motivo = t._safety_check(_t.monotonic())
    assert ok is False and motivo.startswith("timeout_tempo")
