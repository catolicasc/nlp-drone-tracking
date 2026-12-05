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
    yolo_model = "yolov8n.pt"
    setpoints_clamped = 0

    @staticmethod
    def descricao_detector():
        from test_detector_info import detector_exemplo

        return detector_exemplo()

    @staticmethod
    def amostragem_associacao():
        return {"pose_dt_max_s": 0.1, "camera_info_dt_max_s": 0.5}

    def __init__(self, voo=None, respostas=None, prazo=None):
        self.voo = list(voo or [])
        self.prazo = list(prazo or [])    # (estourou, motivo) por chamada de `deadline_exceeded`; vazio = o prazo nunca vence (Emenda 2, #130)
        self.respostas = respostas or {}
        self.chamadas: list[tuple[str, dict]] = []

    def _safety_status(self, _t0):
        return self.voo.pop(0) if self.voo else (True, "", "")

    def deadline_exceeded(self):
        return self.prazo.pop(0) if self.prazo else (False, "")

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

    def _wait(self, _sec):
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
                           deadline_s=600.0, wall_cap_s=3600.0, max_falhas_percepcao=3,
                           espera_assinante_s=mod.ESPERA_ASSINANTE_S_PADRAO)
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


def _manifest(node, gt=None, t1_sim=None):
    import json as _j
    from v2_vlm_drone import run_manifest as rm

    ev = []
    for i, e in enumerate(node.eventos):
        ev.append({**e, "_t": 1_000_000.0 + i})
    gt = gt or {"seed": 7, "victims": [{"x": 5.0, "y": 4.0, "z": 0.3}], "people_static": [], "people_animated_count": 0}
    return rm.build_manifest(
        campanha="c", run="run_001_7", seed=7, condicao="varredura_fixa", eventos=ev, pose_rows=[], range_rows=[],
        ground_truth=gt, config={}, commit_tracking="x", t0_wall=1_000_000.0, t1_wall=1_000_000.0 + len(ev),
        t0_sim=0.0, t1_sim=float(len(ev)) if t1_sim is None else float(t1_sim), clock={"mensagens": 50, "regressoes": 0, "congelado_s": 0.0, "pausa_max_s": 0.1},
    )


GT_RECORDER = {"schema": 2, "session_id": "s1", "completo": True, "seed": 7, "terrain": "", "spawn": {"incompleto": False},
               "victims": [{"x": 5.0, "y": 4.0, "z": 0.3}], "people_static": [], "people_animated_count": 0}


def _gravar_pelo_recorder(camp, node, *, seed=7, config=None, gt=None, gt_path=None, inicio=1_000_000.0, finished=True):
    """O manifest que o GRAVADOR REAL escreve para os eventos que o baseline publicou: `RunRecorderCore` -> disco -> `manifest.json` lido de volta.

    `_manifest` acima chama `build_manifest` direto, com tudo montado a mao; serve para ver o que o construtor faz com um evento, nao para afirmar o que uma
    run vale (valida? termino? o validador aceita?): isso passa por aqui (#130, rodada 5: a rodada 4 afirmou `valida=false` na falha de decolagem sem passar
    pelo gravador, e ele gravava `valida=true`). `finished=False` e a queda (kill, `timeout 1800`, crash): os eventos de fechamento nao chegam e o gravador e
    encerrado por `shutdown()`. Devolve (diretorio da run, manifest)."""
    import json as _j

    from v2_vlm_drone.run_recorder_core import RunRecorderCore

    gt = gt or GT_RECORDER
    gt_path = gt_path or (camp / "gt.json")
    core = RunRecorderCore(campanha_dir=camp, campanha=camp.name, seed=seed, condicao="varredura_fixa", config=config or {"terrain": ""}, commit="teste",
                           carregar_gt=lambda: (gt, gt_path, ""))
    antes = {p.name for p in camp.glob("run_*")} if camp.is_dir() else set()
    eventos = [e for e in node.eventos if e["event"] != "ready"]
    if not finished:
        eventos = [e for e in eventos if e["event"] not in ("finished", "error", "mission_stats")]
    for i, ev in enumerate(eventos):
        core.on_clock(sim_s=0.5 * i, t_mono=1000.0 + 0.5 * i)
        core.on_status(ev, t_wall=inicio + 0.5 * i, t_mono=1000.0 + 0.5 * i)
    if not finished:
        core.shutdown()
    novo = sorted({p.name for p in camp.glob("run_*")} - antes)
    assert len(novo) == 1, novo
    return camp / novo[0], _j.loads((camp / novo[0] / "manifest.json").read_text(encoding="utf-8"))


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
    # o corte vem DEPOIS do 1o ponto (3 checagens de voo por ponto): com ZERO pontos o corte e infra (rodada 5 da #130; `test_campanha_caminho_real_130`)
    tools = FakeTools(voo=[(True, "", "")] * 3 + [(False, "timeout_tempo: orcamento de tempo excedido (601s simulacao > 600s)", "tempo")])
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


# ---------------------------------------------------------------- #50 C13: grade < 360 estritamente apos arredondar
@pytest.mark.parametrize("passo", [179.9999999, 119.99999999, 89.9999999999, 45.0, 110.0, 7.3, 359.9999999])
def test_grade_de_yaw_nunca_gera_360_apos_arredondar(passo):
    yaws = [p.yaw_deg for p in grade_varredura([3], passo, min_alt_m=0.5, max_alt_m=10.0)]
    assert yaws[0] == 0 and all(0.0 <= y < 360.0 for y in yaws)
    assert yaws == sorted(set(yaws))                                          # sem duplicata (360 == 0)


def test_grade_com_passo_179_9999999_so_tem_0_e_180():
    """Caso do revisor: o 2o multiplo (359,9999998) arredondava para 360,0, o mesmo ponto do 0."""
    assert [p.yaw_deg for p in grade_varredura([3], 179.9999999, min_alt_m=0.5, max_alt_m=10.0)] == [0.0, 180.0]


@pytest.mark.parametrize("passo", [0.0, -5.0, float("nan"), 0.0001, 361.0])
def test_grade_rejeita_passo_invalido_ou_degenerado(passo):
    with pytest.raises(ValueError):
        grade_varredura([3], passo, min_alt_m=0.5, max_alt_m=10.0)


# ---------------------------------------------------------------- #50 C8: guarda apos goto_position e LAND no timeout
def test_baseline_perda_de_voo_durante_goto_position_aborta_antes_do_set_yaw():
    """Caso do revisor: o goto_position volta ok, mas o OFFBOARD/estado se perdeu durante o hold; o set_yaw nao pode sair."""
    perda = (False, "saiu de OFFBOARD (modo=AUTO.LOITER)", "infra")
    # alturas 3 e 6 com 1 yaw por altura (360): checagens: ponto1 (pre), ponto1 (pos-espera), ponto1 (pos-deteccao),
    # ponto2 (pre), [NOVA] ponto2 (pos-goto) -> perda
    tools = FakeTools(voo=[(True, "", "")] * 4 + [perda], respostas={"detect_person_in_frame": {**DET_POS, "found": False}})
    node, _ = _baseline(tools, alturas=[3.0, 6.0], yaw_step=360.0)
    assert node.run() == 2
    nomes = tools.nomes()
    assert nomes.count("goto_position") == 1 and nomes.count("set_yaw") == 1            # so o set_yaw do ponto 1
    assert nomes.index("goto_position") > nomes.index("set_yaw") and nomes[-1] == "safe_abort"
    fim = _final(node)
    assert fim["infra"].startswith("saiu de OFFBOARD") and _manifest(node)["valida"] is False


def test_baseline_set_yaw_recusado_aborta_com_motivo_de_infra():
    tools = FakeTools(respostas={"set_yaw": {"ok": False, "error": "yaw fora do envelope"}})
    node, _ = _baseline(tools)
    assert node.run() == 2 and "detect_person_in_frame" not in tools.nomes()
    assert _final(node)["infra"].startswith("set_yaw recusado")


def test_baseline_land_recusado_no_timeout_invalida_a_run_com_motivo():
    """Caso do revisor: o LAND forcado do timeout era recusado e ficava so `land_ok=false` numa run valida."""
    timeout = (False, "timeout_tempo: orcamento de tempo excedido (601s simulacao > 600s)", "tempo")
    apos_o_ponto_1 = [(True, "", "")] * 3          # o corte vem depois do 1o ponto: com ZERO pontos o corte e infra (rodada 5 da #130)
    tools = FakeTools(voo=[*apos_o_ponto_1, timeout], respostas={"land": {"ok": False, "error": "AUTO.LAND recusado"}})
    node, _ = _baseline(tools)
    assert node.run() == 4
    assert [n for n in tools.nomes() if n in ("land", "safe_abort")] == ["land", "safe_abort"]   # tenta o aborto de seguranca
    fim = _final(node)
    assert fim["land_ok"] is False and fim["timeout"] == "tempo" and fim["terminal_tool"] == "safe_abort"
    assert fim["infra"].startswith("pouso recusado no timeout de tempo") and "AUTO.LAND recusado" in fim["infra"]
    m = _manifest(node)
    assert m["valida"] is False and "infra: pouso recusado no timeout" in m["motivo_invalida"]
    assert m["resultado"]["termino"] == "land_seguranca" and m["resultado"]["sucesso"] is False
    # LAND aceito no timeout continua sendo timeout_tempo valido (nao e infraestrutura)
    tools = FakeTools(voo=[*apos_o_ponto_1, timeout])
    node, _ = _baseline(tools)
    assert node.run() == 4 and _manifest(node)["valida"] is True


def test_baseline_usa_a_espera_em_tempo_simulado_das_tools():
    esperas = []
    tools = FakeTools(respostas={"detect_person_in_frame": {**DET_POS, "found": False}})
    tools._wait = lambda s: esperas.append(s)
    node, _ = _baseline(tools, settle=2.5, yaw_step=90.0)
    node.run()
    assert esperas == [2.5] * 4                                                # nunca time.sleep de parede


# ---------------------------------------------------------------- espera do assinante de /v2/status (issue #53)
class FakePub:
    """Publisher cujo get_subscription_count sobe de 0 para 1 apos `k` consultas; registra publish."""

    def __init__(self, k, log):
        self.k, self.n, self.log = k, 0, log

    def get_subscription_count(self):
        self.n += 1
        return 1 if self.n > self.k else 0

    def publish(self, msg):
        self.log.append(("publish", self.n))


class _Log:
    def __init__(self):
        self.avisos = []

    def info(self, *_):
        pass

    def warn(self, m):
        self.avisos.append(m)


def _node_pub(k, espera=15.0):
    node, mod = _baseline(FakeTools(), espera_assinante_s=espera)
    log = []
    node._status_pub = FakePub(k, log)
    node._log = _Log()
    node.get_logger = lambda: node._log
    del node._publish  # usa o _publish real (publica via FakePub)
    node._mission_id = None
    return node, mod, log


def test_ready_so_sai_depois_do_match_do_assinante():
    node, _, log = _node_pub(k=3)
    node._anunciar_ready()
    assert log == [("publish", 4)] and node._sem_assinante is False  # 3 consultas a 0, publica na 4a (count=1)


def test_timeout_sem_assinante_avisa_segue_e_marca_o_started(monkeypatch):
    node, _, log = _node_pub(k=10**9, espera=0.0)
    node._anunciar_ready()
    assert node._sem_assinante is True and len(log) == 1 and "sem assinante" in node._log.avisos[0]
    node._tools.start_mission = lambda *_a, **_k: None
    node.eventos = []
    node._publish = lambda p: node.eventos.append(p)
    node.run()
    started = next(e for e in node.eventos if e["event"] == "started")
    assert started["sem_assinante_status"] is True


def test_ready_e_started_levam_o_config_detector_das_tools(monkeypatch):
    """#114: o baseline publica o MESMO `config.detector` das tools (fonte unica, o mesmo do agente) em ready e started e o
    manifest o grava; `yolo_model` vem da mesma leitura das tools."""
    from test_detector_info import detector_exemplo

    node, _, _ = _node_pub(k=0)
    eventos = []
    node._publish = eventos.append
    node._anunciar_ready()
    assert eventos[0]["event"] == "ready" and eventos[0]["detector"] == detector_exemplo()
    node._tools.start_mission = lambda *_a, **_k: None
    node.eventos = []
    node._publish = lambda p: node.eventos.append(p)
    node.run()
    started = next(e for e in node.eventos if e["event"] == "started")
    assert started["detector"] == detector_exemplo() and started["yolo_model"] == "yolov8n.pt"
    assert _manifest(node)["config"]["detector"] == detector_exemplo()


def test_started_nao_leva_o_campo_quando_ha_assinante():
    node, _ = _baseline(FakeTools())
    node.run()
    assert "sem_assinante_status" not in next(e for e in node.eventos if e["event"] == "started")


def test_baseline_registra_mission_id_nas_tools_a_regra_de_postura_e_a_caixa_confirmada():
    """#92: o baseline usa a MESMA regra de postura (`confirmacao_instancia`) via detect_person_in_frame, registra a regra
    em `started.amostragem` e leva o `mission_id` para a evidencia."""
    det = {**DET_POS, "confirmacao": {"found": True, "posture": "lying", "box": [300.0, 300.0, 420.0, 340.0],
                                      "box_origem": "yolo", "abstain": False, "motivo": ""}}
    tools = FakeTools(respostas={"detect_person_in_frame": det})
    node, _ = _baseline(tools)
    assert node.run() == 0
    assert tools.mission_id == node._mission_id and node._mission_id
    started = next(e for e in node.eventos if e["event"] == "started")
    assert started["amostragem"]["razao_deitada_min"] == 1.2 and started["amostragem"]["razao_em_pe_max"] == 0.8
    m = _manifest(node)
    c = m["deteccao"]["confirmacoes"][0]
    assert (c["posture"], c["box_origem"], c["abstain"]) == ("lying", "yolo", False) and c["box"] == [300.0, 300.0, 420.0, 340.0]
    assert m["config"]["amostragem"]["razao_deitada_min"] == 1.2
