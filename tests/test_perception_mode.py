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

# mecanica do classificador de caixa (b) nos bracos sem VLM; o default (a): test_postura_politica.py
pytestmark = pytest.mark.usefixtures("politica_classificador")

pytest.importorskip("rclpy")
pytest.importorskip("mavros_msgs")

from v2_vlm_drone import confirmacao_instancia as ci  # noqa: E402
from v2_vlm_drone.frame_pose import FrameRegistro, PoseBuffer  # noqa: E402
from v2_vlm_drone.memory import V2Memory  # noqa: E402
from v2_vlm_drone.ros_tools import (  # noqa: E402
    ABORT_ACAO_LAND, ABORT_ACAO_NENHUMA, ABORT_ACAO_RTL, MODO_LAND, MODO_RTL, V2RosTools,
)
from v2_vlm_drone.run_manifest import (  # noqa: E402
    TERMINO_ABORT_NAO_CONFIRMADO, TERMINO_ABORT_RECUSADO, TERMINO_LAND_SEGURANCA, build_manifest,
)
from v2_vlm_drone.tool_defs import (  # noqa: E402
    ABORT_CAMPOS_ACEITO,
    ERRO_DETECTOR_INDISPONIVEL,
    ERRO_IMAGEM_DESATUALIZADA,
    ERRO_IMAGEM_INVALIDA,
    ERRO_SEM_IMAGEM,
    ERROS_PERCEPCAO,
)
from v2_vlm_drone.vlm_client import (  # noqa: E402
    PrazoMissaoExcedido, VlmClient, VlmEncerraMissao, VlmIndisponivelError, redigir_segredos,
)


class _State:
    armed = True
    mode = "OFFBOARD"
    connected = True


def registra_frame(t, image, *, idade_s: float = 0.0, t_wall: float | None = None, t_sim: float | None = None):
    """Publica o registro de frame como o callback de imagem faz: imagem + recepcao (mono, parede, sim)."""
    import time as _t

    t_mono = _t.monotonic() - idade_s
    reg = FrameRegistro(image=image, t_mono=t_mono, t_wall=_t.time() - idade_s if t_wall is None else t_wall, t_sim=t_sim)
    t._frame_reg = reg  # unico estado do frame; `_last_image` e derivada
    return reg


CAIXA_DEITADA = [300.0, 300.0, 420.0, 340.0]   # 120 x 40: razao 3,0 = lying (dentro de um quadro 960x540)
FRAME_960 = (960.0, 540.0)


def deteccoes_yolo(found: bool):
    return [{"class_id": 0, "class_name": "person", "confidence": 0.8, "bbox_xyxy": CAIXA_DEITADA}] if found else []


def resposta_vlm(modo: str, found: bool, descricao: str = "pessoa") -> str:
    """Resposta do VLM no formato da c02: hibrido escolhe `box_id`; vlm_only devolve a caixa normalizada."""
    posture = "lying" if found else "standing"
    if modo == "hybrid":
        return json.dumps({"box_id": 1 if found else None, "posture": posture, "abstain": False,
                           "confidence": "high", "description": descricao})
    return json.dumps({"posture": posture, "box": [0.25, 0.5, 0.5, 0.6] if found else None, "abstain": False,
                       "confidence": "high", "description": descricao})


def make_tools(mode: str, *, yolo_found: bool, vlm_found: bool, confirm_env: bool = True, frame: bool = True):
    """V2RosTools sem ROS: so os atributos usados pelas tools de percepcao."""
    t = V2RosTools.__new__(V2RosTools)
    t._perception_mode = V2RosTools.normalize_perception_mode(mode)
    t._memory = V2Memory()
    t._yolo_confirm_vlm = confirm_env
    t._vlm = _VlmEspia()
    t._yolo_save_evidence = False
    t._frame_reg = None
    t._pose_hist = PoseBuffer()
    if frame:  # frame recebido agora (a imagem em si e irrelevante para os stubs de YOLO/VLM)
        from sensor_msgs.msg import Image

        registra_frame(t, Image())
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
    t._confirm_timeout_s = 0.0
    t._last_statustext = ""
    t._statustext_history = []
    t._min_alt_m, t._max_alt_m, t._max_radius_m = 0.5, 10.0, 15.0
    t._task_done = False
    t._task_result = None
    t.calls = {"yolo": 0, "vlm": 0}

    def yolo(image=None):
        t.calls["yolo"] += 1
        dets = deteccoes_yolo(yolo_found)
        return {"ok": True, "found": yolo_found, "count": len(dets), "best": dets[0] if dets else None, "detections": dets}

    def vlm(description="", image=None, deteccoes=None):
        t.calls["vlm"] += 1
        resp = resposta_vlm("vlm_only" if deteccoes is None else "hybrid", vlm_found, f"vlm:{description}")
        conf = ci.por_vlm_caixa(resp, FRAME_960) if deteccoes is None else ci.por_vlm_hibrido(resp, deteccoes)
        return {"ok": True, "confirmacao": conf, "raw_answer": resp}

    t._run_yolo_detection = yolo
    t._vlm_confirmar = vlm
    t._wait = lambda sec: None
    t._connected = lambda: True
    return t


# ---------------------------------------------------------------- _perceive_person
def test_hybrid_chama_vlm_so_com_candidato_yolo():
    t = make_tools("hybrid", yolo_found=True, vlm_found=True)
    r = t._perceive_person("mulher de azul")
    assert r["found"] and r["vlm_confirmed"] and r["backend"] == "yolo+vlm" and r["perception_mode"] == "hybrid"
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
    assert r["found"] is True and r["vlm_confirmed"] is False and r["backend"] == "yolo" and r["perception_mode"] == "yolo_only"
    assert r["confidence"] == "high" and t.calls == {"yolo": 1, "vlm": 0}


def test_vlm_only_nunca_chama_yolo():
    t = make_tools("vlm_only", yolo_found=False, vlm_found=True)
    r = t._perceive_person("homem de chapéu")
    assert r["found"] and r["vlm_confirmed"] and r["backend"] == "vlm" and r["perception_mode"] == "vlm_only" and "yolo" not in r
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
    assert r["ok"] and r["found"] is esperado and r["perception_mode"] == t.perception_mode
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
    assert r["found"] and r["backend"] == "vlm" and r["perception_mode"] == "vlm_only" and "pose" in r
    t = make_tools("hybrid", yolo_found=True, vlm_found=False, confirm_env=True)
    r = json.loads(t.detect_person_in_frame({"confirm_vlm": False}))
    # c02 (#96): hybrid sem veredito do VLM = candidato do YOLO, nunca confirmacao
    assert r["found"] is False and r["vlm_confirmed"] is False and t.calls["vlm"] == 0


# ---------------------------------------------------------------- rigor da confirmacao (issues #33, #50 C7, #92)
@pytest.mark.parametrize("mode", ["hybrid", "vlm_only"])
@pytest.mark.parametrize("resposta", [
    '{"found": true, "confidence": "high", "description": "x"}',         # formato da c01: sem postura nao confirma
    '{"posture": "lying", "abstain": "false", "box_id": 1, "box": [0.1, 0.1, 0.3, 0.2]}',   # abstain string
    '{"posture": "yes", "box_id": 1, "box": [0.1, 0.1, 0.3, 0.2]}',      # postura fora do vocabulario
    '{"posture": "standing", "box_id": 1, "box": [0.1, 0.1, 0.3, 0.2]}',  # em pe nao confirma
    '{"posture": "lying", "box_id": 7, "box": [10, 10, 30, 20]}',        # id/caixa invalidos
    'Ha uma pessoa deitada no centro da imagem.',                         # texto livre nao confirma
    '',
])
def test_so_posture_lying_com_caixa_valida_confirma_pelo_vlm(mode, resposta):
    t = make_real_tools(mode, vlm_resposta=resposta)
    r = t._perceive_person("x")
    assert r["found"] is False and r["vlm_confirmed"] is False and r["confirmacao"]["found"] is False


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
    r = t._perceive_person("x")      # a pose "mais recente" sem amostra no historico NAO e pose do frame (#55 C5)
    assert r["pose"] is None and r["pose_medida"] is False and "sem historico" in r["pose_motivo"]
    t._pose_hist.add(t._frame_reg.t_mono - 0.1, 1.0, 2.0, 3.0, 0.0)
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
    t._pose_hist.add(t._frame_reg.t_mono - 0.1, 1.0, 0.0, 0.0, 0.0)
    orig = t._run_yolo_detection

    def yolo_e_move(image=None):
        t._pose.pose.position.x = 99.0  # o drone anda enquanto o YOLO roda
        t._pose_hist.add(t._frame_reg.t_mono + 0.5, 99.0, 0.0, 0.0, 0.0)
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
    t._relogio.t0_mono = _t.monotonic() - 4000.0
    assert t.mission_elapsed() == (pytest.approx(10.0), "simulacao")
    assert "teto de parede" in t.deadline_exceeded()[1]
    ok, motivo = t._safety_check(_t.monotonic())
    assert ok is False and motivo.startswith("timeout_tempo")


# ---------------------------------------------------------------- isolamento no dispatcher (issue #34)
CONTRATO = {"ok", "found", "vlm_confirmed", "perception_mode", "backend", "confirmacao"}


class _VlmEspia:
    """VlmClient falso: registra cada chamada (tipo) e responde conforme `resposta`."""

    def __init__(self, resposta=None):
        self.resposta = resposta if resposta is not None else resposta_vlm("hybrid", True)
        self.chamadas: list[str] = []
        self.mensagens: list = []

    def chat(self, messages, *, tools=None, temperature=0.2, kind="planejamento"):
        self.chamadas.append(kind)
        self.mensagens.append(messages)
        return {"choices": [{"message": {"role": "assistant", "content": self.resposta}}]}

    assistant_message = staticmethod(VlmClient.assistant_message)
    redigir = staticmethod(redigir_segredos)


def make_real_tools(mode: str, *, yolo_found=True, vlm_resposta=None, confirm_env=True, image=True):
    """V2RosTools com o encadeamento REAL (execute -> tool -> _perceive_person -> _inspect_image -> cliente);
    so o YOLO e o cliente VLM sao espioes, e ha uma imagem de verdade (2x2 rgb8)."""
    from sensor_msgs.msg import Image

    t = make_tools(mode, yolo_found=yolo_found, vlm_found=True, confirm_env=confirm_env, frame=False)
    del t._run_yolo_detection, t._vlm_confirmar  # volta aos metodos reais
    t.calls = {"yolo": 0}
    t._vlm = _VlmEspia(vlm_resposta if vlm_resposta is not None else resposta_vlm(mode, True))
    if image:
        img = Image()
        img.width, img.height, img.step, img.encoding = 960, 540, 2880, "rgb8"  # a CAIXA_DEITADA cabe no quadro
        img.data = bytes(2880 * 540)
        registra_frame(t, img)

    def yolo(image=None):
        t.calls["yolo"] += 1
        if image is None and t._last_image is None:
            return {"ok": False, "error": "sem imagem"}
        dets = deteccoes_yolo(yolo_found)
        return {"ok": True, "found": yolo_found, "count": len(dets), "best": dets[0] if dets else None, "detections": dets}

    t._run_yolo_detection = yolo
    t._handlers = t._build_handlers()
    return t


def _chama_todas(t):
    out = {}
    for nome, args in (
        ("inspect_camera", {"question": "onde estao as pessoas?"}),
        ("detect_person_in_frame", {"confirm_vlm": True}),
        ("scan_for_people", {"sweeps": 1, "step_deg": 120, "confirm_vlm": True}),
        ("search_for_target", {"target_description": "homem de azul", "sweeps": 1, "step_deg": 120, "confirm_vlm": True}),
    ):
        out[nome] = json.loads(t.execute(nome, args))
    return out


def test_modos_isolam_backend_visual_no_dispatcher():
    from v2_vlm_drone.tool_defs import json_tool_protocol_prompt, system_prompt, tool_schemas

    # --- yolo_only: zero chamadas visuais ao VLM, inclusive via inspect_camera
    t = make_real_tools("yolo_only")
    r = _chama_todas(t)
    assert t._vlm.chamadas == [] and t.calls["yolo"] > 0
    assert r["inspect_camera"]["ok"] is False and r["inspect_camera"]["blocked"] is True
    for nome in ("detect_person_in_frame", "scan_for_people", "search_for_target"):
        assert r[nome]["found"] is True and r[nome]["vlm_confirmed"] is False and r[nome]["backend"] == "yolo", nome
    # o modelo nem enxerga a tool nos schemas nem no prompt
    assert "inspect_camera" not in {x["function"]["name"] for x in tool_schemas("yolo_only")}
    assert "inspect_camera" not in json_tool_protocol_prompt("yolo_only")
    assert "inspect_camera" not in system_prompt("yolo_only") and "yolo_only" in system_prompt("yolo_only")
    assert "inspect_camera" in {x["function"]["name"] for x in tool_schemas("hybrid")}
    assert "inspect_camera" in system_prompt("hybrid")
    # defesa em profundidade: mesmo chamando o backend direto, nada chega ao VLM
    assert t._inspect_image("q")["ok"] is False and t._vlm.chamadas == []

    # --- vlm_only: zero chamadas ao YOLO; todas as chamadas do VLM sao de visao
    t = make_real_tools("vlm_only", yolo_found=False)
    r = _chama_todas(t)
    assert t.calls["yolo"] == 0 and t._vlm.chamadas and set(t._vlm.chamadas) == {"visao"}
    for nome in ("detect_person_in_frame", "scan_for_people", "search_for_target"):
        assert r[nome]["backend"] == "vlm" and r[nome]["perception_mode"] == "vlm_only" and r[nome]["vlm_confirmed"] is True
    assert r["inspect_camera"]["ok"] is True
    # a memoria do agente cita a origem real, nunca "YOLO" em vlm_only
    memoria = " ".join(map(str, t._memory.findings)) if hasattr(t._memory, "findings") else t._memory.summary()
    assert "YOLO" not in memoria and "VLM" in memoria


def test_hibrido_candidato_sem_confirmacao_e_found_string_false_nao_sao_confirmacao():
    # confirm_vlm=false: candidato YOLO, sem chamada VLM, nao confirmado pelo backend do c01
    t = make_real_tools("hybrid")
    r = json.loads(t.execute("detect_person_in_frame", {"confirm_vlm": False}))
    assert r["found"] is False and r["vlm_confirmed"] is False and r["backend"] == "yolo"
    assert r["candidato_sem_confirmacao"] is True and t._vlm.chamadas == []
    from v2_vlm_drone.run_manifest import elegibilidade
    assert elegibilidade(r, "hybrid", 0.5)[0] is False

    # VLM responde {"found": "false"} (string): nao confirma
    t = make_real_tools("hybrid", vlm_resposta='{"found": "false", "description": "so uma sombra"}')
    r = json.loads(t.execute("detect_person_in_frame", {"confirm_vlm": True}))
    assert r["found"] is False and r["vlm_confirmed"] is False and r["backend"] == "yolo+vlm"
    assert t._vlm.chamadas == ["visao"]

    # confirmacao real: elegivel
    t = make_real_tools("hybrid")
    r = json.loads(t.execute("detect_person_in_frame", {"confirm_vlm": True}))
    assert r["found"] and r["vlm_confirmed"] and elegibilidade(r, "hybrid", 0.5)[0] is True


@pytest.mark.parametrize("mode", ["hybrid", "yolo_only", "vlm_only"])
def test_contrato_estavel_em_positivo_negativo_e_erro(mode):
    positivo = make_real_tools(mode, yolo_found=True)
    negativo = make_real_tools(mode, yolo_found=False, vlm_resposta=resposta_vlm("hybrid" if mode == "hybrid" else "vlm_only", False, "nada"))
    sem_imagem = make_real_tools(mode, image=False)
    sem_imagem._frame_reg = None
    nao_armado = make_real_tools(mode)
    nao_armado._state.armed = False
    saidas = []
    for t, nome, args in (
        (positivo, "detect_person_in_frame", {}), (negativo, "detect_person_in_frame", {}),
        (sem_imagem, "detect_person_in_frame", {}),
        (positivo, "scan_for_people", {"sweeps": 1, "step_deg": 120}), (negativo, "scan_for_people", {"sweeps": 1, "step_deg": 120}),
        (positivo, "search_for_target", {"target_description": "x", "sweeps": 1, "step_deg": 120}),
        (negativo, "search_for_target", {"target_description": "x", "sweeps": 1, "step_deg": 120}),
        (negativo, "search_for_target", {}),  # erro: sem descricao
        (nao_armado, "scan_for_people", {}),  # erro: nao armado
        (nao_armado, "search_for_target", {"target_description": "x"}),
    ):
        r = json.loads(t.execute(nome, args))
        saidas.append((nome, r))
        assert CONTRATO <= set(r), (nome, sorted(r))
        assert r["perception_mode"] == mode and isinstance(r["found"], bool) and isinstance(r["vlm_confirmed"], bool)
        if r["ok"] is False:
            assert r["found"] is False and r["vlm_confirmed"] is False and r.get("error")
        for o in r.get("observations") or []:  # observacoes (inclusive as com erro) no mesmo formato
            assert CONTRATO <= set(o), (nome, o)
    assert any(r["ok"] is False for _, r in saidas) and any(r["found"] for _, r in saidas)


# ---------------------------------------------------------------- frescor, voo e aborto (issue #35, C8)
def _envelhece_estado(t, idade_s=30.0):
    import time as _t

    t._state_recv_mono = _t.monotonic() - idade_s


def test_safety_status_exige_estado_recente_offboard_e_pose_recente():
    import time as _t

    t = make_tools("yolo_only", yolo_found=False, vlm_found=False)
    del t._connected  # volta ao metodo real (usa _have_state/_state.connected)
    assert t._safety_status(_t.monotonic()) == (True, "", "")
    t._state_recv_mono = _t.monotonic()
    assert t._safety_status(_t.monotonic())[0] is True
    _envelhece_estado(t)
    ok, motivo, cat = t._safety_status(_t.monotonic())
    assert not ok and cat == "infra" and "estado MAVROS desatualizado" in motivo
    t._state_recv_mono = _t.monotonic()
    t._state.mode = "AUTO.LOITER"  # PX4 saiu de OFFBOARD (failsafe)
    ok, motivo, cat = t._safety_status(_t.monotonic())
    assert not ok and cat == "infra" and "fora de OFFBOARD" in motivo
    t._state.mode = "OFFBOARD"
    t._have_pose, t._pose_recv_wall = True, _t.monotonic() - 10.0
    from geometry_msgs.msg import PoseStamped

    t._pose = PoseStamped()
    ok, motivo, cat = t._safety_status(_t.monotonic())
    assert not ok and cat == "infra" and "pose MAVROS desatualizada" in motivo
    t._state.armed = False
    t._pose_recv_wall = _t.monotonic()
    assert t._safety_status(_t.monotonic())[1].startswith("drone desarmado")


def test_scan_para_antes_de_detectar_se_o_estado_envelhece_durante_a_espera():
    t = make_tools("yolo_only", yolo_found=True, vlm_found=False)
    del t._connected
    import time as _t

    t._state_recv_mono = _t.monotonic()
    t._wait = lambda sec: _envelhece_estado(t)  # MAVROS some durante o settle
    r = json.loads(t.scan_for_people({"sweeps": 1, "step_deg": 90}))
    # o passo 0 roda (sem espera); o estado envelhece na espera do passo 1 e o scan para ANTES do 2o YOLO
    assert r["ok"] and r["found"] is True  # 1o frame (ainda valido) achou: stop_on_found
    t2 = make_tools("yolo_only", yolo_found=True, vlm_found=False)
    del t2._connected
    t2._state_recv_mono = _t.monotonic()
    r2 = json.loads(t2.scan_for_people({"sweeps": 1, "step_deg": 90, "stop_on_found": False}))
    assert r2["found"] is True and len(r2["observations"]) == 4
    t3 = make_tools("yolo_only", yolo_found=False, vlm_found=False)
    del t3._connected
    t3._state_recv_mono = _t.monotonic()
    t3._wait = lambda sec: _envelhece_estado(t3)
    r3 = json.loads(t3.scan_for_people({"sweeps": 1, "step_deg": 90}))
    assert r3["found"] is False and "estado MAVROS desatualizado" in r3["abort_reason"]
    assert t3.calls["yolo"] == 1 and len(r3["observations"]) == 1  # nao rodou o YOLO em voo perdido


def test_search_descarta_a_deteccao_se_o_voo_se_perde_durante_a_inferencia():
    import time as _t

    t = make_tools("yolo_only", yolo_found=True, vlm_found=False)
    del t._connected
    t._state_recv_mono = _t.monotonic()
    orig = t._run_yolo_detection

    def yolo_e_perde_mavros(image=None):
        r = orig(image)
        _envelhece_estado(t)  # o estado envelhece enquanto o YOLO roda
        return r

    t._run_yolo_detection = yolo_e_perde_mavros
    r = json.loads(t.search_for_target({"target_description": "x", "sweeps": 1}))
    assert r["found"] is False and "estado MAVROS desatualizado" in r["abort_reason"]
    assert t._memory.target_found is False  # a deteccao feita em voo perdido nao confirma o alvo
    assert r["observations"][-1].get("descartada_por_seguranca")


def test_deteccao_recusa_imagem_desatualizada():
    import time as _t

    t = make_real_tools("yolo_only")
    registra_frame(t, t._last_image, idade_s=30.0)
    r = json.loads(t.execute("detect_person_in_frame", {}))
    assert r["ok"] is False and "imagem desatualizada" in r["error"] and r["found"] is False
    assert t.calls["yolo"] == 0 and t._vlm.chamadas == []
    # C12: nada rodou, entao `backend` nao e o previsto (yolo/vlm) e a causa vem em `erro_percepcao`
    assert r["backend"] is None and r["erro_percepcao"] == "imagem_desatualizada" and r["perception_mode"] == "yolo_only"
    registra_frame(t, t._last_image)
    assert json.loads(t.execute("detect_person_in_frame", {}))["found"] is True


@pytest.mark.parametrize("rtl,rtl_conf,land,land_conf,ok,acao", [
    (True, True, None, None, True, ABORT_ACAO_RTL),
    (True, False, True, True, True, ABORT_ACAO_LAND),      # RTL aceito sem confirmacao => LAND
    (True, False, True, False, False, ABORT_ACAO_LAND),    # LAND aceito mas nao observado: ok=false
    (False, False, True, True, True, ABORT_ACAO_LAND),
    (False, False, False, False, False, ABORT_ACAO_NENHUMA.split(":")[0]),
])
def test_safe_abort_so_e_ok_com_modo_observado_no_px4(rtl, rtl_conf, land, land_conf, ok, acao):
    t = make_tools("yolo_only", yolo_found=False, vlm_found=False)
    pedidos = []
    aceita = {MODO_RTL: rtl, MODO_LAND: land}
    confirma = {MODO_RTL: rtl_conf, MODO_LAND: land_conf}

    def set_mode(mode):
        pedidos.append(mode)
        if confirma[mode]:
            t._state.mode = mode
        return aceita[mode], "mode_sent=True" if aceita[mode] else "recusado"

    t._set_mode = set_mode
    r = json.loads(t.safe_abort({"reason": "teste"}))
    assert r["ok"] is ok and r["action"].startswith(acao)
    assert t.task_done is True and t.task_result["terminal_tool"] == "safe_abort"
    assert t.task_result["abort_recusado"] is (not ok) and r["rtl_aceito"] is rtl
    assert r["rtl_confirmado_px4"] is rtl_conf
    assert pedidos == ([MODO_RTL] if rtl_conf else [MODO_RTL, MODO_LAND])


@pytest.mark.parametrize("rtl,rtl_conf,land,land_conf,termino", [
    (True, True, None, None, TERMINO_LAND_SEGURANCA),                       # RTL confirmado no PX4
    (True, False, True, True, TERMINO_LAND_SEGURANCA),                      # RTL sem confirmacao, LAND confirmado
    (True, False, True, False, TERMINO_ABORT_NAO_CONFIRMADO),               # ambos aceitos, nenhum observado
    (True, False, False, False, TERMINO_ABORT_NAO_CONFIRMADO),              # so o RTL foi aceito
    (False, False, True, False, TERMINO_ABORT_NAO_CONFIRMADO),              # so o LAND foi aceito
    (False, False, False, False, TERMINO_ABORT_RECUSADO),                   # nada aceito
])
def test_resultado_real_do_safe_abort_vira_termino_no_manifest(rtl, rtl_conf, land, land_conf, termino):
    """Efeito observavel (#74): escritor (`safe_abort`) e leitor (`_abort_aceito`) so concordam via `ABORT_CAMPOS_ACEITO`."""
    t = make_tools("yolo_only", yolo_found=False, vlm_found=False)
    aceita = {MODO_RTL: rtl, MODO_LAND: land}
    confirma = {MODO_RTL: rtl_conf, MODO_LAND: land_conf}

    def set_mode(mode):
        if confirma[mode]:
            t._state.mode = mode
        return aceita[mode], "mode_sent=True" if aceita[mode] else "recusado"

    t._set_mode = set_mode
    resultado = t.safe_abort({"reason": "teste"})  # string JSON, como o agente a publica em /v2/status
    assert {k for k in json.loads(resultado) if k in ABORT_CAMPOS_ACEITO} == set(ABORT_CAMPOS_ACEITO)
    t0 = 1_000_000.0
    eventos = [
        {"event": "started", "task": "teste", "max_steps": 5, "perception_mode": "yolo_only", "_t": t0},
        {"event": "tool_result", "tool": "safe_abort", "result": resultado, "_t": t0 + 1},
        {"event": "finished", "success": False, "aborted": True, "terminal_tool": "safe_abort", "_t": t0 + 2},
    ]
    m = build_manifest(
        campanha="c00_piloto", run="run_001_7", seed=7, condicao="yolo_only", eventos=eventos, pose_rows=[],
        range_rows=[], ground_truth=None, config={}, commit_tracking="abc1234", t0_wall=t0, t1_wall=t0 + 2,
    )
    assert m["resultado"]["termino"] == termino and m["resultado"]["sucesso"] is False


def test_safe_abort_tenta_land_quando_o_servico_rtl_lanca_excecao():
    t = make_tools("yolo_only", yolo_found=False, vlm_found=False)
    pedidos = []

    def set_mode(mode):
        pedidos.append(mode)
        if mode == MODO_RTL:
            raise RuntimeError("servico MAVROS caiu")
        t._state.mode = mode
        return True, "mode_sent=True"

    t._set_mode = set_mode
    r = json.loads(t.safe_abort({"reason": "teste"}))   # a tool real, sem simular _set_mode_confirmado
    assert pedidos == [MODO_RTL, MODO_LAND]
    assert r["ok"] is True and r["action"] == ABORT_ACAO_LAND and r["confirmado_px4"] is True
    assert r["rtl_aceito"] is False and "servico MAVROS caiu" in r["rtl_erro_servico"]
    assert t._stream_setpoints is False


def test_land_separa_comando_aceito_de_modo_confirmado_pelo_px4():
    t = make_tools("yolo_only", yolo_found=False, vlm_found=False)
    t._set_mode = lambda mode: (True, "mode_sent=True")
    t._memory.confirm_target()
    r = json.loads(t.land({}))
    assert r["ok"] is True and r["aceito_pelo_servico"] is True and r["confirmado_px4"] is False  # estado ainda OFFBOARD
    t._state.mode = "AUTO.LAND"
    assert json.loads(t.land({}))["confirmado_px4"] is True
    t._set_mode = lambda mode: (False, "recusado")
    assert json.loads(t.land({}))["ok"] is False
    t2 = make_tools("yolo_only", yolo_found=False, vlm_found=False)
    assert json.loads(t2.land({}))["ok"] is False  # pouso normal sem alvo confirmado continua bloqueado


# ---------------------------------------------------------------- #50 C5: pose associada ao frame
def test_pose_do_frame_ignora_a_pose_recebida_depois_da_imagem():
    """Caso do revisor: a pose recebida DEPOIS da imagem (o drone andou) era associada ao frame."""
    from v2_vlm_drone.frame_pose import PoseBuffer

    import time as _t

    t = make_real_tools("yolo_only")
    t._have_pose = True
    t._pose_hist = PoseBuffer()
    agora = t._frame_reg.t_mono
    t._pose_hist.add(agora - 0.3, 1.0, 2.0, 3.0, 0.0)
    t._pose_hist.add(agora + 0.3, 99.0, 99.0, 3.0, 0.0)      # chegou depois da imagem
    r = t._perceive_person("x")
    assert r["pose_medida"] is True and (r["pose"]["x"], r["pose"]["y"]) == (1.0, 2.0)
    assert r["pose"]["idade_s"] == pytest.approx(0.3, abs=1e-3)   # atraso da pose em relacao ao frame


def test_pose_do_frame_so_posterior_ou_antiga_demais_vira_sem_pose_com_motivo():
    from v2_vlm_drone.frame_pose import PoseBuffer

    import time as _t

    t = make_real_tools("yolo_only")
    t._have_pose = True
    t._pose_hist = PoseBuffer()
    agora = t._frame_reg.t_mono
    t._pose_hist.add(agora + 0.4, 5.0, 5.0, 5.0, 0.0)
    r = t._perceive_person("x")
    assert r["pose"] is None and r["pose_medida"] is False and "sem pose anterior" in r["pose_motivo"]
    t._pose_hist = PoseBuffer()
    t._pose_hist.add(agora - 10.0, 5.0, 5.0, 5.0, 0.0)        # 10 s antes do frame
    r = t._perceive_person("x")
    assert r["pose"] is None and "pose anterior ao frame ha 10.00s" in r["pose_motivo"]


def test_pose_serializada_sem_arredondar_x_y_z():
    """15,0004 m nao pode virar 15,000 na serializacao: o criterio compara em precisao integral."""
    from geometry_msgs.msg import PoseStamped

    t = make_tools("yolo_only", yolo_found=True, vlm_found=False)
    t._pose = PoseStamped()
    t._pose.pose.position.x, t._pose.pose.position.y, t._pose.pose.position.z = 15.0004123, -0.00004, 3.1234567
    t._pose.pose.orientation.w = 1.0
    t._have_pose = True
    t._pose_hist.add(t._frame_reg.t_mono - 0.1, 15.0004123, -0.00004, 3.1234567, 0.0)
    r = t._perceive_person("x")
    assert (r["pose"]["x"], r["pose"]["y"], r["pose"]["z"]) == (15.0004123, -0.00004, 3.1234567)


# ---------------------------------------------------------------- #55 C5: registro unico imagem + carimbos
def _imagem(valor: int):
    from sensor_msgs.msg import Image

    img = Image()
    img.width, img.height, img.step, img.encoding = 2, 2, 6, "rgb8"
    img.data = bytes([valor]) * 12
    return img


def test_callback_intercalado_durante_a_selecao_nao_troca_o_frame():
    """O callback de imagem dispara DENTRO da selecao da pose: imagem, pose e relogios seguem sendo os do frame lido."""
    t = make_real_tools("yolo_only")
    reg_a = t._frame_reg
    t._pose_hist.add(reg_a.t_mono - 0.2, 1.0, 1.0, 3.0, 0.0)      # pose do frame A
    t._pose_hist.add(reg_a.t_mono + 5.0, 50.0, 50.0, 3.0, 0.0)    # pose do drone ja no frame B
    orig = t._pose_do_frame

    def pose_e_chega_frame_b(t_frame, *resto):
        registra_frame(t, _imagem(200), t_sim=777.0)               # callback intercala no meio da selecao
        return orig(t_frame, *resto)

    t._pose_do_frame = pose_e_chega_frame_b
    r = t._perceive_person("x")
    assert r["pose_medida"] is True and (r["pose"]["x"], r["pose"]["y"]) == (1.0, 1.0)     # pose de A, nao a de B
    assert r["frame_t_wall"] == reg_a.t_wall and r["frame_t_sim"] == reg_a.t_sim            # relogios de A
    assert t._analyzed_image is reg_a.image                                                  # e a evidencia e a imagem de A


def test_frame_em_cache_mantem_o_carimbo_da_recepcao_e_nao_o_da_consulta():
    """Imagem recebida em 19,0 s simulados e consultada 0,8 s depois (19,8 s) segue carimbada com 19,0 s."""
    import time as _t

    t = make_real_tools("yolo_only")
    registra_frame(t, _imagem(9), idade_s=0.8, t_wall=1000.0, t_sim=19.0)
    t._pose_hist.add(t._frame_reg.t_mono - 0.1, 1.0, 2.0, 3.0, 0.0)
    t._sim_now, t._sim_recv_wall = 19.8, _t.monotonic()           # a consulta ocorre com o /clock em 19,8 s
    r = t._perceive_person("x")
    assert r["frame_t_sim"] == 19.0 and r["frame_t_wall"] == 1000.0
    assert r["image_age_s"] == pytest.approx(0.8, abs=0.05)


def test_on_image_publica_um_registro_com_os_tres_carimbos():
    import time as _t

    t = make_tools("yolo_only", yolo_found=True, vlm_found=False, frame=False)
    t._sim_now, t._sim_recv_wall = 42.5, _t.monotonic()
    img = _imagem(1)
    antes_m, antes_w = _t.monotonic(), _t.time()
    t._on_image(img)
    reg = t._frame_reg
    assert reg.image is img and t._last_image is img
    assert not hasattr(t, "_image_recv_wall")                      # sem segundo carimbo de recepcao
    assert antes_m <= reg.t_mono <= _t.monotonic() and antes_w <= reg.t_wall <= _t.time() and reg.t_sim == 42.5
    t._sim_recv_wall = _t.monotonic() - 60.0                       # /clock parado: sem carimbo simulado
    t._on_image(_imagem(2))
    assert t._frame_reg.t_sim is None


@pytest.mark.parametrize("hist", ["vazio", "so_posterior"])
def test_sem_amostra_confiavel_a_pose_do_frame_nao_cai_na_mais_recente(hist):
    t = make_real_tools("yolo_only")
    t._have_pose = True
    if hist == "so_posterior":
        t._pose_hist.add(t._frame_reg.t_mono + 0.5, 9.0, 9.0, 9.0, 0.0)
    r = t._perceive_person("x")
    assert r["pose"] is None and r["pose_medida"] is False and r["pose_motivo"]
    assert r["found"] is True                                      # a deteccao segue valendo, so sem pose confiavel


def test_frame_sem_carimbo_de_recepcao_vira_sem_pose_com_motivo():
    t = make_real_tools("yolo_only")
    t._pose_hist.add(1.0, 1.0, 1.0, 1.0, 0.0)
    pose, motivo = t._pose_do_frame(None)
    assert pose is None and "sem carimbo" in motivo


# ---------------------------------------------------------------- #55 C12: erro anterior a inferencia nao atribui backend
@pytest.mark.parametrize("mode", ["hybrid", "yolo_only", "vlm_only"])
@pytest.mark.parametrize("tool,args", [
    ("detect_person_in_frame", {}),
    ("scan_for_people", {"sweeps": 1, "step_deg": 120}),
    ("search_for_target", {"target_description": "x", "sweeps": 1, "step_deg": 120}),
])
def test_execute_sem_frame_nao_atribui_backend_nos_tres_modos(mode, tool, args):
    t = make_real_tools(mode, image=False)
    r = json.loads(t.execute(tool, args))
    itens = [r] if tool == "detect_person_in_frame" else r["observations"]
    assert itens and all(o["ok"] is False and o["backend"] is None and o["erro_percepcao"] == "sem_imagem" for o in itens)
    assert all(o["found"] is False and o["perception_mode"] == mode for o in itens)
    assert t.calls["yolo"] == 0 and t._vlm.chamadas == []          # zero inferencias


@pytest.mark.parametrize("mode", ["hybrid", "vlm_only"])
def test_imagem_invalida_para_o_vlm_nao_atribui_vlm(mode):
    from sensor_msgs.msg import Image

    t = make_real_tools(mode)
    ruim = Image()
    ruim.width, ruim.height, ruim.step, ruim.encoding = 2, 2, 6, "encoding_inexistente"
    ruim.data = bytes(12)
    registra_frame(t, ruim)
    t._pose_hist.add(t._frame_reg.t_mono - 0.1, 1.0, 2.0, 3.0, 0.0)
    r = t._perceive_person("x")
    assert r["ok"] is False and r["found"] is False and r["erro_percepcao"] == "imagem_invalida"
    assert t._vlm.chamadas == []                                   # o VLM nunca foi chamado
    # hibrido: so o YOLO executou (o espiao aceita a imagem); vlm_only: nada executou
    assert r["backend"] == ("yolo" if mode == "hybrid" else None)
    assert t.calls["yolo"] == (1 if mode == "hybrid" else 0)


def test_imagem_invalida_no_yolo_only_nao_atribui_yolo():
    t = make_real_tools("yolo_only")
    t._run_yolo_detection = lambda image=None: {"ok": False, "error": "falha ao converter imagem: x", "erro_percepcao": "imagem_invalida"}
    r = t._perceive_person("x")
    assert r["ok"] is False and r["backend"] is None and r["erro_percepcao"] == "imagem_invalida"


# ---------------------------------------------------------------- #56 C12: falha na inicializacao do detector
@pytest.mark.parametrize("mode", ["hybrid", "yolo_only"])
@pytest.mark.parametrize("tool,args", [
    ("detect_person_in_frame", {}),
    ("scan_for_people", {"sweeps": 1, "step_deg": 120}),
    ("search_for_target", {"target_description": "x", "sweeps": 1, "step_deg": 120}),
])
def test_execute_com_detector_indisponivel_nao_atribui_yolo(monkeypatch, mode, tool, args):
    monkeypatch.setitem(sys.modules, "ultralytics", None)  # construtor REAL: `from ultralytics import YOLO` -> ImportError
    t = make_real_tools(mode)
    del t._run_yolo_detection  # volta ao caminho real: _get_yolo() -> construtor que falha
    t._yolo = None
    t._yolo_model, t._yolo_conf = "yolov8n.pt", 0.5
    r = json.loads(t.execute(tool, args))
    itens = [r] if tool == "detect_person_in_frame" else r["observations"]
    assert itens and all(o["ok"] is False and o["backend"] is None and o["found"] is False for o in itens)
    assert all(o["erro_percepcao"] == "detector_indisponivel" and "ultralytics" in o["error"] for o in itens)
    assert t._vlm.chamadas == []  # hibrido: sem YOLO nao ha candidato para confirmar


def test_falha_apos_iniciar_a_inferencia_mantem_backend_yolo():
    t = make_real_tools("yolo_only")
    del t._run_yolo_detection

    class _Quebra:
        def detect(self, image):
            raise RuntimeError("falha na inferencia")

    t._yolo = _Quebra()
    r = t._perceive_person("x")
    assert r["ok"] is False and r["backend"] == "yolo" and "erro_percepcao" not in r


def test_imagem_invalida_vira_erro_percepcao_pelo_mesmo_helper_do_no_avulso():
    """#75: `ros_tools` e o no avulso traduzem a excecao do detector por `yolo_detector.classificar_falha_detector`."""
    from v2_vlm_drone.yolo_detector import ImagemInvalida, classificar_falha_detector
    t = make_real_tools("yolo_only")
    del t._run_yolo_detection

    class _Invalida:
        def detect(self, image):
            raise ImagemInvalida("encoding xyz")

    t._yolo = _Invalida()
    assert t._run_yolo_detection() == classificar_falha_detector(ImagemInvalida("encoding xyz"))
    assert t._run_yolo_detection()["erro_percepcao"] == "imagem_invalida"

# ---------------------------------------------------------------- #61 item 2: FrameRegistro e o unico estado do frame
def test_last_image_deriva_do_registro_e_nao_ha_segundo_estado():
    t = make_real_tools("yolo_only", image=False)
    assert t._last_image is None and "_last_image" not in vars(t) and "_image_recv_wall" not in vars(t)
    img = _imagem(5)
    registra_frame(t, img)
    assert t._last_image is img and "_last_image" not in vars(t)
    t._on_image(_imagem(6))                                        # o callback grava so o registro
    assert t._last_image is t._frame_reg.image and "_last_image" not in vars(t)
    t._frame_reg = None
    assert t._last_image is None


# ---------------------------------------------------------------- #61 item 3: vocabulario de erro_percepcao em constantes
def test_constantes_de_erro_percepcao_formam_o_vocabulario_fechado():
    assert ERROS_PERCEPCAO == {ERRO_SEM_IMAGEM, ERRO_IMAGEM_INVALIDA, ERRO_IMAGEM_DESATUALIZADA, ERRO_DETECTOR_INDISPONIVEL}
    assert len(ERROS_PERCEPCAO) == 4


def _imagem_ruim():
    from sensor_msgs.msg import Image

    ruim = Image()
    ruim.width, ruim.height, ruim.step, ruim.encoding = 2, 2, 6, "encoding_inexistente"
    ruim.data = bytes(12)
    return ruim


@pytest.mark.parametrize("mode", ["hybrid", "yolo_only"])
def test_detector_real_com_imagem_invalida_levanta_e_o_contrato_mapeia(mode, monkeypatch):
    """O detector (camada propria) levanta `ImagemInvalida`; so `ros_tools` conhece o vocabulario do contrato."""
    from v2_vlm_drone.yolo_detector import ImagemInvalida, YoloPersonDetector

    det = YoloPersonDetector.__new__(YoloPersonDetector)
    with pytest.raises(ImagemInvalida):
        det.detect(_imagem_ruim())
    assert issubclass(ImagemInvalida, ValueError)
    t = make_real_tools(mode)
    del t._run_yolo_detection
    t._yolo = det
    registra_frame(t, _imagem_ruim())
    t._pose_hist.add(t._frame_reg.t_mono - 0.1, 1.0, 2.0, 3.0, 0.0)
    r = json.loads(t.execute("detect_person_in_frame", {}))
    assert r["ok"] is False and r["erro_percepcao"] == ERRO_IMAGEM_INVALIDA and r["erro_percepcao"] in ERROS_PERCEPCAO
    assert r["backend"] is None and t._vlm.chamadas == []


def test_cada_constante_de_erro_aparece_no_resultado_de_percepcao():
    vistos = set()
    t = make_real_tools("yolo_only", image=False)
    vistos.add(json.loads(t.execute("detect_person_in_frame", {}))["erro_percepcao"])           # sem_imagem
    t = make_real_tools("yolo_only")
    registra_frame(t, t._last_image, idade_s=30.0)
    vistos.add(json.loads(t.execute("detect_person_in_frame", {}))["erro_percepcao"])           # imagem_desatualizada
    t = make_real_tools("yolo_only")
    t._run_yolo_detection = lambda image=None: {"ok": False, "error": "x", "erro_percepcao": ERRO_IMAGEM_INVALIDA}
    vistos.add(t._perceive_person("x")["erro_percepcao"])                                        # imagem_invalida
    assert vistos >= {ERRO_SEM_IMAGEM, ERRO_IMAGEM_DESATUALIZADA, ERRO_IMAGEM_INVALIDA}
    assert vistos <= ERROS_PERCEPCAO
    # detector_indisponivel e coberto por test_execute_com_detector_indisponivel_nao_atribui_yolo


# ---------------------------------------------------------------- #61 item 5: idade do frame comparada em valor bruto
@pytest.mark.parametrize("idade_s,recusa", [(2.996, False), (3.004, True), (3.0049, True)])
def test_idade_do_frame_e_comparada_sem_arredondar(idade_s, recusa):
    """3,004 s arredondado vira 3,00 e passava pelo limite de 3,0 s; o bruto recusa. So a saida arredonda."""
    t = make_real_tools("yolo_only")
    registra_frame(t, t._last_image, idade_s=idade_s)
    r = json.loads(t.execute("detect_person_in_frame", {}))
    assert t._image_max_age_s == 3.0
    if recusa:
        assert r["ok"] is False and r["erro_percepcao"] == ERRO_IMAGEM_DESATUALIZADA and t.calls["yolo"] == 0
        assert r["image_age_s"] == round(r["image_age_s"], 2) and r["image_age_s"] >= 3.0
    else:
        assert r["ok"] is True and r["image_age_s"] == round(r["image_age_s"], 2)


# ---------------------------------------------------------------- #61 adendo C12: falhas do detector via execute
def _ultralytics_falso(monkeypatch, *, import_exc=None, predict_exc=None):
    """Modulo `ultralytics` falso: o construtor REAL de YoloPersonDetector roda sobre ele."""
    import types

    if import_exc is not None:
        class _Quebrado(types.ModuleType):
            def __getattr__(self, nome):
                raise import_exc

        monkeypatch.setitem(sys.modules, "ultralytics", _Quebrado("ultralytics"))
        return

    class _Modelo:
        def __init__(self, nome):
            pass

        def predict(self, *a, **k):
            raise predict_exc

    mod = types.ModuleType("ultralytics")
    mod.YOLO = _Modelo
    monkeypatch.setitem(sys.modules, "ultralytics", mod)


def _imagem_valida_rgb():
    from sensor_msgs.msg import Image

    img = Image()
    img.width, img.height, img.step, img.encoding = 2, 2, 6, "rgb8"
    img.data = bytes(range(12))
    return img


def _tools_detector_real(mode):
    t = make_real_tools(mode, image=False)
    del t._run_yolo_detection
    t._yolo = None
    t._yolo_model, t._yolo_conf = "yolov8n.pt", 0.5
    registra_frame(t, _imagem_valida_rgb())
    t._pose_hist.add(t._frame_reg.t_mono - 0.1, 1.0, 2.0, 3.0, 0.0)
    return t


@pytest.mark.parametrize("mode", ["hybrid", "yolo_only"])
def test_excecao_durante_o_import_do_ultralytics_e_detector_indisponivel(monkeypatch, mode):
    _ultralytics_falso(monkeypatch, import_exc=RuntimeError("CUDA quebrada ao importar"))
    t = _tools_detector_real(mode)
    r = json.loads(t.execute("detect_person_in_frame", {}))
    assert r["ok"] is False and r["backend"] is None and r["found"] is False
    assert r["erro_percepcao"] == ERRO_DETECTOR_INDISPONIVEL and "CUDA quebrada" in r["error"]
    assert t._vlm.chamadas == []


@pytest.mark.parametrize("mode", ["hybrid", "yolo_only"])
@pytest.mark.parametrize("exc", [ValueError("tensor com forma invalida"), RuntimeError("OOM na GPU")])
def test_excecao_de_predict_mantem_backend_yolo_sem_erro_de_entrada(monkeypatch, mode, exc):
    _ultralytics_falso(monkeypatch, predict_exc=exc)
    t = _tools_detector_real(mode)
    r = json.loads(t.execute("detect_person_in_frame", {}))
    assert r["ok"] is False and r["backend"] == "yolo" and r["found"] is False
    assert "erro_percepcao" not in r and str(exc) in r["error"]
    assert t._vlm.chamadas == []


# ---------------------------------------------------------------- #68: excecoes terminais, redacao e `land`
@pytest.mark.parametrize("exc", [
    PrazoMissaoExcedido("orcamento de tempo excedido (601s simulacao > 600s)"),
    VlmIndisponivelError("VLM indisponivel (http_503)", "http_503"),
])
def test_execute_propaga_as_excecoes_que_encerram_a_missao(exc):
    """Guardiao 5: nenhuma exceção `VlmEncerraMissao` vira `{"ok": false}` (o drone seguiria voando depois do prazo)."""
    assert isinstance(exc, VlmEncerraMissao)

    class VlmQueEncerra(_VlmEspia):
        def chat(self, messages, **kw):
            raise exc

    t = make_real_tools("hybrid")
    t._vlm = VlmQueEncerra()
    with pytest.raises(type(exc)):
        t.execute("inspect_camera", {"question": "o que ha?"})


def test_excecao_comum_de_tool_vira_ok_false_sem_chave_no_tool_result():
    segredo = "AIzaSyFICTICIA0123456789abcdefghijk"
    t = make_tools("yolo_only", yolo_found=False, vlm_found=False)

    def quebra(args):
        raise RuntimeError(f"servico respondeu 401 para {segredo} e Bearer abc.def-123")

    t._handlers = {"land": quebra}
    r = json.loads(t.execute("land", {}))
    assert r["ok"] is False and segredo not in json.dumps(r) and "Bearer abc" not in json.dumps(r) and "[chave]" in r["error"]
    assert all(segredo not in a for a in t._memory.actions)


def test_land_usa_a_constante_do_modo_e_safe_abort_documenta_o_contrato():
    t = make_tools("yolo_only", yolo_found=False, vlm_found=False)
    pedidos = []
    t._set_mode = lambda mode: (pedidos.append(mode), (True, "mode_sent=True"))[1]
    t._memory.confirm_target()
    t.land({})
    assert pedidos == [MODO_LAND]
    assert "CONFIRMADO" in V2RosTools.safe_abort.__doc__ and "abort_recusado" in V2RosTools.safe_abort.__doc__


def test_prazo_restante_considera_o_teto_de_parede_como_deadline_exceeded():
    import time as _t

    t = make_tools("yolo_only", yolo_found=False, vlm_found=False)
    assert t.deadline_remaining() is None  # antes de start_mission
    t.start_mission(600.0, 3600.0)
    assert 590.0 < t.deadline_remaining() <= 600.0
    t._relogio.t0_mono = _t.monotonic() - 3590.0  # 3590 s de parede; o orcamento (parede, /clock ausente) ja estourou
    t._relogio.deadline_s = 4000.0
    assert t.deadline_remaining() <= 10.0  # manda o teto de parede, nao o orcamento folgado
    t.start_mission(None, 120.0)
    assert 0.0 < t.deadline_remaining() <= 120.0  # sem orcamento: so o teto


def test_prazo_missao_excedido_e_restante_concordam_nos_tres_regimes():
    import time as _t

    t = make_tools("hybrid", yolo_found=False, vlm_found=False)
    prazo = t.prazo_missao
    # sim vivo: o orcamento corre no /clock
    t._sim_now, t._sim_recv_wall = 100.0, _t.monotonic()
    t.start_mission(600.0, 3600.0)
    t._sim_now, t._sim_recv_wall = 100.0 + 610.0, _t.monotonic()
    assert prazo.excedido()[0] is True and prazo.restante() <= -9.0
    t._sim_now = 100.0 + 500.0
    assert prazo.excedido()[0] is False and 99.0 <= prazo.restante() <= 100.0
    # sim parado (/clock sem chegar): cai para a parede
    t._sim_recv_wall = _t.monotonic() - 60.0
    t._relogio.t0_mono = _t.monotonic() - 700.0
    assert prazo.excedido()[0] is True and prazo.restante() < 0.0
    # sem orcamento: so o teto de parede
    t.start_mission(None, 120.0)
    assert prazo.excedido()[0] is False and 0.0 < prazo.restante() <= 120.0
    t._relogio.t0_mono = _t.monotonic() - 130.0
    assert prazo.excedido()[0] is True and prazo.restante() < 0.0


# ---------------------------------------------------------------- #92: confirmacao por instancia, igual nas 4 condicoes
CAIXA_EM_PE = [500.0, 200.0, 540.0, 300.0]     # 40 x 100: razao 0,4 = standing
CAIXA_AMBIGUA = [100.0, 100.0, 150.0, 150.0]   # razao 1,0 = unknown


def _yolo_com(t, caixas):
    """YOLO espiao devolvendo as `caixas` (confianca decrescente)."""
    dets = [{"class_id": 0, "class_name": "person", "confidence": round(0.9 - 0.1 * i, 2), "bbox_xyxy": c}
            for i, c in enumerate(caixas)]

    def yolo(image=None):
        t.calls["yolo"] += 1
        return {"ok": True, "found": bool(dets), "count": len(dets), "best": dets[0] if dets else None, "detections": dets}

    t._run_yolo_detection = yolo


@pytest.mark.parametrize("mode", ["yolo_only", "hybrid", "vlm_only"])
def test_pessoa_em_pe_nao_confirma_em_nenhuma_condicao(mode):
    """A MESMA cena (so pessoa em pe) nao confirma em yolo_only, hybrid nem vlm_only; sem abstencao (negativa clara)."""
    t = make_real_tools(mode, vlm_resposta=resposta_vlm(mode, False))
    _yolo_com(t, [CAIXA_EM_PE])
    r = json.loads(t.execute("detect_person_in_frame", {"confirm_vlm": True}))
    assert r["found"] is False and r["vlm_confirmed"] is False
    c = r["confirmacao"]
    assert c["found"] is False and c["posture"] == "standing" and c["box"] is None and c["abstain"] is False
    assert c["motivo"] == "nao_deitada" and c["box_origem"] == ("vlm" if mode == "vlm_only" else "yolo")


@pytest.mark.parametrize("mode", ["yolo_only", "hybrid", "vlm_only"])
def test_pessoa_deitada_confirma_com_uma_caixa_e_a_origem_depende_so_do_modo(mode):
    t = make_real_tools(mode, vlm_resposta=resposta_vlm(mode, True))
    r = json.loads(t.execute("detect_person_in_frame", {"confirm_vlm": True}))
    c = r["confirmacao"]
    assert r["found"] is True and c["found"] is True and c["posture"] == "lying" and c["abstain"] is False and c["motivo"] == ""
    assert c["box_origem"] == ("vlm" if mode == "vlm_only" else "yolo")
    assert len(c["box"]) == 4 and all(isinstance(v, float) for v in c["box"])
    if mode == "vlm_only":
        assert c["box"] == pytest.approx([240.0, 270.0, 480.0, 324.0]) and c["box_norm"] == [0.25, 0.5, 0.5, 0.6]
        assert t.calls["yolo"] == 0
    else:
        assert c["box"] == CAIXA_DEITADA and c["box_id"] == 1
    # so os modos com VLM chamam o VLM; yolo_only decide pela regra de postura da caixa
    assert (t._vlm.chamadas == []) == (mode == "yolo_only")


def test_yolo_only_escolhe_a_deitada_entre_varias_e_abstem_na_duvida():
    t = make_real_tools("yolo_only")
    _yolo_com(t, [CAIXA_EM_PE, CAIXA_DEITADA])                       # a de pe tem a maior confianca e e ignorada
    c = json.loads(t.execute("detect_person_in_frame", {}))["confirmacao"]
    assert c["found"] and c["box"] == CAIXA_DEITADA and c["box_id"] == 2 and c["n_candidatos"] == 2 and c["box_conf"] == 0.8
    _yolo_com(t, [CAIXA_EM_PE, CAIXA_AMBIGUA])                       # sem deitada e uma caixa indecidivel: abstem
    r = json.loads(t.execute("detect_person_in_frame", {}))
    assert r["found"] is False and r["confirmacao"]["abstain"] is True and r["confirmacao"]["motivo"] == "postura_incerta"
    _yolo_com(t, [])                                                  # nada detectado
    r = json.loads(t.execute("detect_person_in_frame", {}))
    assert r["confirmacao"]["motivo"] == "sem_deteccao" and r["confirmacao"]["abstain"] is False


def test_hibrido_envia_o_quadro_com_as_caixas_numeradas_e_a_pergunta_de_caixa():
    import base64
    import re as _re

    t = make_real_tools("hybrid", vlm_resposta=resposta_vlm("hybrid", True))
    _yolo_com(t, [CAIXA_EM_PE, CAIXA_DEITADA])
    r = json.loads(t.execute("detect_person_in_frame", {"confirm_vlm": True}))
    assert r["confirmacao"]["box_id"] == 1 or r["confirmacao"]["box_id"] == 2   # o VLM falso escolheu a caixa 1
    conteudo = t._vlm.mensagens[-1][0]["content"]
    texto = next(c["text"] for c in conteudo if c["type"] == "text")
    url = next(c["image_url"]["url"] for c in conteudo if c["type"] == "image_url")
    assert "1 a 2" in texto and "box_id" in texto
    png = base64.b64decode(url.split(",", 1)[1])
    assert png.startswith(b"\x89PNG") and len(png) > 0
    # o quadro e todo preto (bytes zerados): se ha cor nele, as caixas foram desenhadas
    import zlib
    idat = _re.search(rb"IDAT(.*?)\x00\x00\x00\x00IEND", png, _re.S)
    bruto = zlib.decompress(idat.group(1)[: -4])
    assert any(b != 0 for b in bruto)
    # vlm_only: quadro SEM caixas (so zeros) e pergunta de caixa normalizada
    t2 = make_real_tools("vlm_only", vlm_resposta=resposta_vlm("vlm_only", True))
    t2.execute("detect_person_in_frame", {})
    cont2 = t2._vlm.mensagens[-1][0]["content"]
    assert "NORMALIZADAS" in next(c["text"] for c in cont2 if c["type"] == "text")
    png2 = base64.b64decode(next(c["image_url"]["url"] for c in cont2 if c["type"] == "image_url").split(",", 1)[1])
    idat2 = _re.search(rb"IDAT(.*?)\x00\x00\x00\x00IEND", png2, _re.S)
    assert all(b == 0 for b in zlib.decompress(idat2.group(1)[: -4]))


def test_hibrido_sem_confirmacao_do_vlm_usa_a_mesma_regra_de_postura():
    t = make_real_tools("hybrid")
    _yolo_com(t, [CAIXA_EM_PE])
    r = json.loads(t.execute("detect_person_in_frame", {"confirm_vlm": False}))
    assert r["found"] is False and r["confirmacao"]["posture"] == "standing" and t._vlm.chamadas == []
    _yolo_com(t, [CAIXA_DEITADA])
    r = json.loads(t.execute("detect_person_in_frame", {"confirm_vlm": False}))
    # deitada pela regra do YOLO, mas sem veredito do VLM: CANDIDATA (found=false), motivo proprio
    assert r["found"] is False and r["candidato_sem_confirmacao"] is True and r["vlm_confirmed"] is False
    assert r["confirmacao"]["posture"] == "lying" and r["confirmacao"]["motivo"] == "sem_veredito_vlm"


def test_hibrido_sem_veredito_vlm_nao_encerra_a_busca():
    """#96 item 3: inspecoes so-YOLO ficam candidatas; target_found continua false em search_for_target e scan."""
    t = make_real_tools("hybrid")
    _yolo_com(t, [CAIXA_DEITADA])
    r = json.loads(t.execute("search_for_target", {"target_description": "x", "sweeps": 1, "step_deg": 120,
                                                   "confirm_vlm": False}))
    assert r["found"] is False and t.target_found is False and t._vlm.chamadas == []
    s = json.loads(t.execute("scan_for_people", {"sweeps": 1, "step_deg": 120, "confirm_vlm": False}))
    assert s["found"] is False


@pytest.mark.parametrize("tool,args", [
    ("scan_for_people", {"sweeps": 1, "step_deg": 120}),
    ("search_for_target", {"target_description": "x", "sweeps": 1, "step_deg": 120}),
])
@pytest.mark.parametrize("mode", ["yolo_only", "hybrid", "vlm_only"])
def test_confirmacao_no_resultado_agregado_e_em_cada_observacao(mode, tool, args):
    from v2_vlm_drone.tool_defs import CONFIRMACAO_CAMPOS

    pos = json.loads(make_real_tools(mode, vlm_resposta=resposta_vlm(mode, True)).execute(tool, args))
    assert pos["found"] is True and set(CONFIRMACAO_CAMPOS) <= set(pos["confirmacao"]) and pos["confirmacao"]["found"] is True
    neg = make_real_tools(mode, vlm_resposta=resposta_vlm(mode, False))
    _yolo_com(neg, [CAIXA_EM_PE])
    r = json.loads(neg.execute(tool, args))
    assert r["found"] is False and r["confirmacao"]["found"] is False and set(CONFIRMACAO_CAMPOS) <= set(r["confirmacao"])
    for o in r["observations"]:
        assert set(CONFIRMACAO_CAMPOS) <= set(o["confirmacao"])


def test_erro_de_percepcao_traz_a_confirmacao_padrao_do_contrato():
    t = make_real_tools("hybrid", image=False)
    t._frame_reg = None
    r = json.loads(t.execute("detect_person_in_frame", {}))
    assert r["ok"] is False and r["confirmacao"]["found"] is False and r["confirmacao"]["motivo"] == "sem_percepcao"
    assert r["confirmacao"]["box"] is None and r["confirmacao"]["abstain"] is False


def test_elegibilidade_yolo_only_usa_a_confianca_da_caixa_escolhida():
    """Em yolo_only a confirmacao e a caixa DEITADA, que pode nao ser a `best`: o limiar vale para ela."""
    from v2_vlm_drone.run_manifest import elegibilidade

    t = make_real_tools("yolo_only")
    _yolo_com(t, [CAIXA_EM_PE, CAIXA_DEITADA])                      # best = em pe (0,9); deitada = 0,8
    r = json.loads(t.execute("detect_person_in_frame", {}))
    assert r["found"] and r["confirmacao"]["box_conf"] == 0.8
    assert elegibilidade(r, "yolo_only", 0.5)[0] is True
    assert elegibilidade(r, "yolo_only", 0.85)[0] is False          # 0,8 < 0,85 mesmo com a best em 0,9


# ---------------------------------------------------------------- #96: politica por modo (falha do VLM, candidato) e carimbos
def _vlm_fora(t):
    t._perguntar_vlm = lambda *a, **k: {"ok": False, "error": "vlm fora do ar"}


@pytest.mark.parametrize("mode,esperado", [
    # (found, abstain, motivo) quando o VLM FALHA com uma caixa YOLO deitada no quadro
    ("yolo_only", (True, False, "")),                      # o VLM nunca participa: a regra do YOLO decide
    ("hybrid", (False, True, "resposta_invalida")),        # falha do VLM = ABSTENCAO
])
def test_falha_do_vlm_por_braco_com_caixa_deitada(mode, esperado):
    t = make_real_tools(mode)
    _vlm_fora(t)
    r = t._perceive_person("x")
    assert r["ok"] is True and (r["confirmacao"]["found"], r["confirmacao"]["abstain"], r["confirmacao"]["motivo"]) == esperado


def test_falha_do_vlm_no_vlm_only_e_erro_da_percepcao_sem_confirmacao():
    t = make_real_tools("vlm_only")
    _vlm_fora(t)
    r = t._perceive_person("x")
    assert r["ok"] is False and r["found"] is False and r["confirmacao"]["found"] is False and r["backend"] == "vlm"


@pytest.mark.parametrize("mode", ["yolo_only", "hybrid", "vlm_only"])
def test_sem_deteccao_nao_confirma_em_nenhum_braco(mode):
    t = make_real_tools(mode, yolo_found=False, vlm_resposta=resposta_vlm(mode, False))
    r = t._perceive_person("x")
    assert r["found"] is False and r["confirmacao"]["found"] is False and r["confirmacao"]["posture"] != "lying"


@pytest.mark.parametrize("mode", ["hybrid", "vlm_only"])
def test_vlm_que_se_abstem_vira_abstencao_declarada(mode):
    t = make_real_tools(mode, vlm_resposta=json.dumps({"posture": "unknown", "abstain": True, "box_id": None, "box": None}))
    r = t._perceive_person("x")
    assert r["found"] is False and r["confirmacao"]["abstain"] is True and r["confirmacao"]["motivo"] == "vlm_absteve"


@pytest.mark.parametrize("mode,fonte", [("yolo_only", "yolo"), ("hybrid", "yolo"), ("vlm_only", "vlm")])
def test_fonte_da_caixa_do_contrato_vem_da_politica(mode, fonte):
    assert make_real_tools(mode)._contrato()["confirmacao"]["box_origem"] == fonte


def _imagem_960():
    from sensor_msgs.msg import Image

    img = Image()
    img.width, img.height, img.step, img.encoding, img.data = 960, 540, 2880, "rgb8", bytes(2880 * 540)
    return img


def test_frame_t_sim_e_o_carimbo_de_origem_quando_em_tempo_simulado_e_nao_o_ultimo_clock():
    """Sondagem do revisor: imagem de carimbo 42 com /clock em 50 (e pose de carimbo 55) nao se mistura."""
    import time as _t

    t = make_real_tools("hybrid")
    t._frame_reg = FrameRegistro(image=_imagem_960(), t_mono=_t.monotonic(), t_wall=_t.time(), t_sim=50.0,
                                 t_origem=42.0, base_origem="simulacao")
    t._pose_hist = PoseBuffer()
    t._pose_hist.add(t._frame_reg.t_mono - 0.1, 7.0, 0.0, 3.0, 0.0, t_origem=41.95)   # origem anterior ao frame
    t._pose_hist.add(t._frame_reg.t_mono - 0.2, 99.0, 0.0, 3.0, 0.0, t_origem=55.0)   # recebida ANTES, origem POSTERIOR
    r = t._perceive_person("x")
    assert r["frame_t_sim"] == 42.0 and r["frame_t_sim_fonte"] == "origem" and r["frame_t_origem_s"] == 42.0
    assert r["pose"]["x"] == 7.0 and r["pose"]["associacao"] == "origem" and r["pose"]["t_origem_s"] == 41.95
    assert r["pose"]["idade_s"] == pytest.approx(0.05) and r["pose"]["t_recepcao_mono_s"] is not None


def test_sem_base_comum_a_pose_cai_na_recepcao_e_o_clock_de_recepcao_fica_declarado():
    import time as _t

    t = make_real_tools("hybrid")
    t._frame_reg = FrameRegistro(image=_imagem_960(), t_mono=_t.monotonic(), t_wall=_t.time(), t_sim=50.0,
                                 t_origem=42.0, base_origem="simulacao")
    t._pose_hist = PoseBuffer()
    t._pose_hist.add(t._frame_reg.t_mono - 0.1, 3.0, 0.0, 3.0, 0.0, t_origem=1.7e9)   # MAVROS em tempo de parede
    pose, motivo = t._pose_do_frame(t._frame_reg.t_mono, (42.0, "simulacao"))
    assert motivo == "" and pose["x"] == 3.0 and pose["associacao"] == "recepcao" and pose["base_origem"] == "parede"
    t._frame_reg = FrameRegistro(image=_imagem_960(), t_mono=_t.monotonic(), t_wall=_t.time(), t_sim=50.0)
    quadro = t._capture_frame()
    assert quadro["t_sim"] == 50.0 and quadro["t_sim_fonte"] == "recepcao"
