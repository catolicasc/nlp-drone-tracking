"""Grade do baseline varredura_fixa (issue #3) — puro, sem ROS."""

from __future__ import annotations

import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2_ws" / "src" / "v2_vlm_drone"))

from v2_vlm_drone.baseline import alturas_validas, grade_varredura  # noqa: E402


def test_grade_padrao_do_protocolo_8x45_em_3_alturas():
    g = grade_varredura([3, 6, 9], 45, min_alt_m=0.5, max_alt_m=10.0)
    assert len(g) == 24
    assert [p.indice for p in g] == list(range(1, 25))
    assert g[0].altura_m == 3 and g[0].yaw_deg == 0 and g[7].yaw_deg == 315
    assert g[8].altura_m == 6 and g[16].altura_m == 9
    assert {p.yaw_deg for p in g} == {0, 45, 90, 135, 180, 225, 270, 315}


def test_alturas_recortadas_aos_limites_e_sem_duplicatas():
    assert alturas_validas([0.1, 3, 3, 12], 0.5, 10.0) == [0.5, 3.0, 10.0]
    g = grade_varredura([12, 15], 90, min_alt_m=0.5, max_alt_m=10.0)
    assert len(g) == 4 and all(p.altura_m == 10.0 for p in g)


def test_parametros_invalidos():
    with pytest.raises(ValueError):
        grade_varredura([3], 0, min_alt_m=0.5, max_alt_m=10)
    with pytest.raises(ValueError):
        grade_varredura([], 45, min_alt_m=0.5, max_alt_m=10)


def test_grade_com_passo_que_nao_divide_360():
    """C13: --yaw-step 110 deve incluir o 330 (round(360/110)=3 perdia o ultimo ponto)."""
    g = grade_varredura([3], 110, min_alt_m=0.5, max_alt_m=10.0)
    assert [p.yaw_deg for p in g] == [0, 110, 220, 330]
    g = grade_varredura([3, 6], 100, min_alt_m=0.5, max_alt_m=10.0)
    assert [p.yaw_deg for p in g] == [0, 100, 200, 300] * 2 and len(g) == 8
    assert [p.yaw_deg for p in grade_varredura([3], 360, min_alt_m=0.5, max_alt_m=10.0)] == [0]
    assert len(grade_varredura([3, 6, 9], 45, min_alt_m=0.5, max_alt_m=10.0)) == 24  # padrao intacto
    assert [p.yaw_deg for p in grade_varredura([3], 30, min_alt_m=0.5, max_alt_m=10.0)][-1] == 330


# ---------------------------------------------------------------- script do baseline (issue #35, C8)
class FakeTools:
    """Tools do baseline com roteiro: `voo` lista (ok, motivo, categoria) por chamada de _safety_status."""

    yolo_conf = 0.5
    setpoints_clamped = 0

    def __init__(self, voo=None, respostas=None):
        self.voo = list(voo or [])
        self.respostas = respostas or {}
        self.chamadas: list[tuple[str, dict]] = []

    def _safety_status(self, _t0):
        return self.voo.pop(0) if self.voo else (True, "", "")

    def execute(self, name, args):
        import json as _j

        self.chamadas.append((name, dict(args)))
        r = self.respostas.get(name, {"ok": True})
        r = r(args) if callable(r) else r
        if name == "complete_task":
            r = {"ok": True, **args, "terminal_tool": "complete_task"}
        return _j.dumps(r)

    def get_drone_status(self):
        return '{"connected": true}'

    def _current_pose(self):
        return (0.0, 0.0, 3.0, 0.0)

    def start_mission(self, *_a, **_k):
        pass

    def mission_elapsed(self):
        return 1.0, "parede"

    def nomes(self):
        return [n for n, _ in self.chamadas]


def _baseline(tools, tmp_path=None, **kw):
    pytest.importorskip("rclpy")
    pytest.importorskip("mavros_msgs")
    import argparse
    import importlib.util

    spec = importlib.util.spec_from_file_location("baseline_varredura", ROOT / "scripts" / "baseline_varredura.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    from v2_vlm_drone.memory import V2Memory

    a = argparse.Namespace(task="t", alturas=[3.0], yaw_step=90.0, settle=0.0, hold_altura=0.0, hover_apos_decolar=0.0,
                           min_alt=0.5, max_alt=10.0, max_radius=15.0, timeout=None, wait_ready=0.0, stop_on_found=True,
                           deadline_s=600.0, wall_cap_s=3600.0, max_falhas_percepcao=3)
    for k, v in kw.items():
        setattr(a, k, v)
    node = mod.BaselineVarredura.__new__(mod.BaselineVarredura)
    node._a, node._mission_id, node._tools, node._memory = a, None, tools, V2Memory()
    node._grade = mod.grade_varredura(a.alturas, a.yaw_step, min_alt_m=a.min_alt, max_alt_m=a.max_alt)
    node.eventos = []
    node._publish = lambda payload: node.eventos.append(
        {**payload, **({"mission_id": node._mission_id} if node._mission_id and "mission_id" not in payload else {})})
    node.get_logger = lambda: type("L", (), {"info": staticmethod(lambda *_: None)})()
    return node, mod


def _manifest(node, gt=None):
    import json as _j
    from v2_vlm_drone import run_manifest as rm

    ev = []
    for i, e in enumerate(node.eventos):
        ev.append({**e, "_t": 1_000_000.0 + i})
    gt = gt or {"seed": 7, "victims": [{"x": 5.0, "y": 4.0, "z": 0.3}], "people_static": [], "people_animated_count": 0}
    return rm.build_manifest(
        campanha="c", run="run_001_7", seed=7, condicao="varredura_fixa", eventos=ev, pose_rows=[], range_rows=[],
        ground_truth=gt, config={}, commit_tracking="x", t0_wall=1_000_000.0, t1_wall=1_000_000.0 + len(ev),
    )


DET_POS = {"ok": True, "found": True, "vlm_confirmed": False, "perception_mode": "yolo_only", "backend": "yolo",
           "pose": {"x": 4.0, "y": 3.0, "z": 3.0}, "pose_medida": True, "yolo": {"found": True, "best": {"confidence": 0.8}}}


def _final(node):
    return next(e for e in reversed(node.eventos) if e["event"] in ("finished", "error"))


def test_baseline_aborta_sem_estado_fresco_ou_pouso_aceito():
    # (a) o estado MAVROS envelhece na espera do 1o ponto: nao ha deteccao em frame de voo perdido
    perda = (False, "estado MAVROS desatualizado (9.0s > 5s)", "infra")
    tools = FakeTools(voo=[(True, "", ""), perda], respostas={"detect_person_in_frame": DET_POS})
    node, _ = _baseline(tools)
    assert node.run() == 2
    assert "detect_person_in_frame" not in tools.nomes() and "complete_task" not in tools.nomes()
    assert tools.nomes()[-1] == "safe_abort" and tools.chamadas[-1][1]["reason"].startswith("estado MAVROS")
    fim = _final(node)
    assert fim["aborted"] and fim["infra"].startswith("estado MAVROS") and fim["success"] is False
    m = _manifest(node)
    assert m["resultado"]["termino"] == "land_seguranca" and m["resultado"]["sucesso"] is False
    assert m["valida"] is False and "infra: estado MAVROS" in m["motivo_invalida"]
    assert all(e.get("mission_id") == node._mission_id for e in node.eventos if e["event"] != "ready")

    # (b) o voo se perde DURANTE a inferencia: a deteccao e descartada (nao marca o alvo, nao pousa como sucesso)
    tools = FakeTools(voo=[(True, "", ""), (True, "", ""), perda], respostas={"detect_person_in_frame": DET_POS})
    node, _ = _baseline(tools)
    assert node.run() == 2
    assert "detect_person_in_frame" in tools.nomes() and "complete_task" not in tools.nomes()
    assert node._memory.target_found is False

    # (c) deteccao valida, mas o pouso e recusado: pouso NORMAL pedido, falha registrada, nada de sucesso
    tools = FakeTools(respostas={"detect_person_in_frame": DET_POS, "land": {"ok": False, "error": "AUTO.LAND recusado"}})
    node, _ = _baseline(tools)
    assert node.run() == 2
    pouso = [a for n, a in tools.chamadas if n == "land"]
    assert pouso == [{}]  # normal (target_found ja marcado), nao force=true
    assert node._memory.target_found is True
    assert "complete_task" not in tools.nomes() and tools.nomes()[-1] == "safe_abort"
    fim = _final(node)
    assert fim["success"] is False and fim["infra"].startswith("pouso recusado")
    m = _manifest(node)
    assert m["resultado"]["sucesso"] is False and m["valida"] is False and "infra: pouso recusado" in m["motivo_invalida"]

    # (d) RTL e LAND tambem recusados: o aborto nao conta como pouso de seguranca
    tools = FakeTools(respostas={"detect_person_in_frame": DET_POS, "land": {"ok": False},
                                 "safe_abort": {"ok": False, "aborted": True, "abort_recusado": True}})
    node, _ = _baseline(tools)
    assert node.run() == 2
    fim = _final(node)
    assert fim["abort_aceito"] is False
    assert _manifest(node)["resultado"]["termino"] == "abort_recusado"


def test_baseline_caminho_feliz_pouso_normal_e_complete_task_ok():
    tools = FakeTools(respostas={"detect_person_in_frame": DET_POS})
    node, _ = _baseline(tools)
    assert node.run() == 0
    assert tools.nomes() == ["takeoff", "set_yaw", "detect_person_in_frame", "land", "complete_task"]
    assert [a for n, a in tools.chamadas if n == "land"] == [{}]
    m = _manifest(node)
    assert m["valida"] is True and m["resultado"]["termino"] == "complete_task" and m["resultado"]["sucesso"] is True
    assert m["deteccao"]["verdadeiras"] == 1


def test_baseline_sem_deteccao_pousa_com_force_e_encerra_sem_sucesso():
    tools = FakeTools(respostas={"detect_person_in_frame": {**DET_POS, "found": False}})
    node, _ = _baseline(tools)
    assert node.run() == 0
    assert [a for n, a in tools.chamadas if n == "land"] == [{"force": True}]
    assert tools.nomes().count("detect_person_in_frame") == 4  # grade 4 yaws (90 graus)
    m = _manifest(node)
    assert m["resultado"]["sucesso"] is False and m["resultado"]["termino"] == "complete_task"


def test_baseline_orcamento_esgotado_pousa_e_vira_timeout_tempo_sem_ser_infra():
    tools = FakeTools(voo=[(True, "", ""), (False, "timeout_tempo: orcamento de tempo excedido (601s simulacao > 600s)", "tempo")])
    node, _ = _baseline(tools)
    assert node.run() == 4
    assert "safe_abort" not in tools.nomes() and [a for n, a in tools.chamadas if n == "land"] == [{"force": True}]
    m = _manifest(node)
    assert m["resultado"]["termino"] == "timeout_tempo" and "infra" not in m["motivo_invalida"]


def test_baseline_move_recusado_e_percepcao_indisponivel_abortam_com_motivo_de_infra():
    tools = FakeTools(respostas={"goto_position": {"ok": False, "error": "drone nao esta armado em OFFBOARD"}})
    node, _ = _baseline(tools, alturas=[3.0, 6.0])
    assert node.run() == 2
    assert _final(node)["infra"].startswith("goto_position recusado")
    # imagem velha em 3 frames seguidos: aborta (nao segue a grade as cegas)
    tools = FakeTools(respostas={"detect_person_in_frame": {"ok": False, "found": False, "error": "imagem desatualizada (9.0s)"}})
    node, _ = _baseline(tools, yaw_step=45.0)
    assert node.run() == 2
    assert tools.nomes().count("detect_person_in_frame") == 3 and "percepcao indisponivel" in _final(node)["infra"]
