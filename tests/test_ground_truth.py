"""Proveniencia do ground truth (issue #32; achados C1 e C3 do parecer Codex).

Puro (stdlib): o app Isaac e o recorder usam `v2_vlm_drone.ground_truth`; aqui o
simulador e substituido por um double que repete o fluxo de boot do main.py.
"""

from __future__ import annotations

import ast
import json
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2_ws" / "src" / "v2_vlm_drone"))

from v2_vlm_drone import ground_truth as gt  # noqa: E402
from v2_vlm_drone.run_recorder_core import RunRecorderCore  # noqa: E402

TERRENO_B = "cenario_deslizamento"
ZONAS = [{"name": "leque", "x": [0.0, 11.0], "y": [-16.0, 16.0]}]


def cfg_plano(seed=3, count=5):
    return {"count": count, "seed": seed, "animated": False}


def cfg_deslizamento(vseed=7, pseed=3, count=5):
    return {"count": 10, "seed": pseed, "animated": True,
            "victims": {"count": count, "seed": vseed, "zones": ZONAS}}


class SimDouble:
    """Repete o fluxo de `OracleVisionApp._setup_people`/`_write_ground_truth` sem Isaac."""

    def __init__(self, root: Path, people_cfg, terrain, *, vitimas_ok=None, pessoas_ok=None, falha_no_meio=False, env_dir=None):
        self.root, self.people, self.terrain = root, people_cfg, terrain
        self.world = {"terrain": terrain, "ground_truth_dir": ""}
        self.vitimas_ok, self.pessoas_ok, self.falha = vitimas_ok or [], pessoas_ok or [], falha_no_meio
        self.env_dir = env_dir
        self.session = gt.nova_sessao()
        self.vitimas: list = []
        self.pessoas: list = []
        self.v_ped = self.p_ped = 0

    def escrever(self, completo: bool) -> Path:
        seed, _ = gt.seed_efetiva(self.people)
        path = gt.caminho_gt(self.env_dir, self.world["ground_truth_dir"], self.root, self.terrain, seed)
        payload = gt.montar_payload(
            people_cfg=self.people, world_cfg=self.world, drone_spawn=[0, 0, 1], session_id=self.session,
            vitimas=self.vitimas, pessoas_estaticas=self.pessoas, vitimas_pedidas=self.v_ped,
            pessoas_pedidas=self.p_ped, ira_carregado=bool(self.people.get("animated")), completo=completo,
        )
        return gt.escrever_atomico(path, payload)

    def boot(self) -> Path:
        self.escrever(completo=False)  # marcador no inicio do boot
        ok = False
        try:
            if gt.vitimas_configuradas(self.people):
                self.v_ped = int(self.people["victims"]["count"])
                self.vitimas = list(self.vitimas_ok)
            elif not self.people.get("animated"):
                self.p_ped = int(self.people["count"])
                self.pessoas = list(self.pessoas_ok)
            if self.falha:
                raise RuntimeError("spawn quebrou")
            ok = True
        except RuntimeError:
            pass
        finally:
            caminho = self.escrever(completo=ok)
        return caminho


# ------------------------------------------------------------------- C1
def test_main_nao_usa_nome_indefinido():
    """C1: `_PROJECT_ROOT` nao existia em main.py e derrubava o boot com NameError."""
    src = (ROOT / "apps" / "isaac_app" / "standalone" / "main.py").read_text(encoding="utf-8")
    tree = ast.parse(src)
    definidos = {t.id for n in ast.walk(tree) if isinstance(n, (ast.Assign, ast.AnnAssign))
                 for t in (n.targets if isinstance(n, ast.Assign) else [n.target]) if isinstance(t, ast.Name)}
    usados = {n.id for n in ast.walk(tree) if isinstance(n, ast.Name) and isinstance(n.ctx, ast.Load) and n.id == "_PROJECT_ROOT"}
    assert not (usados - definidos), "main.py usa _PROJECT_ROOT sem defini-lo (use self.project_root)"


def test_caminho_padrao_usa_a_raiz_do_projeto_sem_depender_de_global(tmp_path):
    p = gt.caminho_gt(None, "", tmp_path, "", 3)
    assert p == tmp_path / "runs" / "ground_truth" / "ground_truth_plano_3.json"
    # env > sim.yaml > padrao; relativo no yaml e relativo a raiz do projeto
    assert gt.caminho_gt("/dados/gt", "x", tmp_path, "", 3).parent == Path("/dados/gt")
    assert gt.caminho_gt(None, "saida/gt", tmp_path, "", 3).parent == tmp_path / "saida" / "gt"
    assert gt.resolver_dir("  ", "", tmp_path) == tmp_path / "runs" / "ground_truth"


# ------------------------------------------------------------------- C3
def test_ground_truth_vincula_seed_cenario_sessao(tmp_path):
    # plano (cenario A): seed = people.seed, nome com o cenario `plano`
    a = SimDouble(tmp_path, cfg_plano(seed=3), "", pessoas_ok=[(1, 2, 0), (3, 4, 0), (5, 6, 0), (7, 8, 0), (9, 1, 0)])
    pa = a.boot()
    assert pa.name == "ground_truth_plano_3.json"
    jpa = json.loads(pa.read_text(encoding="utf-8"))
    assert jpa["seed"] == 3 and jpa["seed_origem"] == "people.seed" and jpa["terrain"] == ""
    assert jpa["session_id"] == a.session and jpa["completo"] is True and len(jpa["people_static"]) == 5

    # deslizamento (cenario B): seed = victims.seed (7), NAO people.seed (3); animadas so contagem
    vit = [(1, 1, 0.3), (2, 2, 0.3), (3, 3, 0.3), (4, 4, 0.3), (5, 5, 0.3)]
    b = SimDouble(tmp_path, cfg_deslizamento(vseed=7, pseed=3), TERRENO_B, vitimas_ok=vit)
    pb = b.boot()
    assert pb.name == f"ground_truth_{TERRENO_B}_7.json" and pb != pa  # A e B com a mesma seed nao colidem
    jb = json.loads(pb.read_text(encoding="utf-8"))
    assert jb["seed"] == 7 and jb["seed_origem"] == "victims.seed"
    assert jb["people_animated_count"] == 10 and jb["people_static"] == [] and len(jb["victims"]) == 5

    # o leitor valida cada um contra a propria seed/cenario e recusa o cruzamento
    ok, caminho, prob = gt.carregar([pb], seed=7, terrain=TERRENO_B)
    assert ok and caminho == pb and prob == ""
    assert gt.carregar([pb], seed=3, terrain=TERRENO_B)[2].startswith(f"{pb.name}: seed do ground truth (7) difere")
    assert "terreno do ground truth" in gt.carregar([pb], seed=7, terrain="")[2]
    assert "terreno do ground truth" in gt.carregar([pa], seed=3, terrain=TERRENO_B)[2]


def test_seed_omitida_com_vitimas_usa_o_default_do_rng(tmp_path):
    """Com vitimas e sem victims.seed o RNG usa 7: o arquivo nao pode sair rotulado 0."""
    cfg = cfg_deslizamento()
    del cfg["victims"]["seed"]
    assert gt.seed_efetiva(cfg) == (7, "victims.seed(default)")
    assert gt.seed_efetiva({"count": 3}) == (None, "sem_seed")
    assert gt.nome_arquivo("", None) == "ground_truth_plano_semseed.json"


def test_spawn_de_vitima_incompleto_fica_diagnosticado_e_a_seed_nao_migra(tmp_path):
    """victims.seed=7, people.seed=3 e o spawn de vitimas falha: nada de `ground_truth_3.json`."""
    s = SimDouble(tmp_path, cfg_deslizamento(vseed=7, pseed=3), TERRENO_B, vitimas_ok=[(1, 1, 0.3), (2, 2, 0.3)])
    p = s.boot()
    j = json.loads(p.read_text(encoding="utf-8"))
    assert p.name == f"ground_truth_{TERRENO_B}_7.json" and j["seed"] == 7
    assert j["spawn"]["incompleto"] is True
    assert j["spawn"]["vitimas_pedidas"] == 5 and j["spawn"]["vitimas_criadas"] == 2
    assert any("2 criadas de 5" in d for d in j["spawn"]["diagnostico"])
    problema = gt.carregar([p], seed=7, terrain=TERRENO_B)[2]
    assert "spawn incompleto" in problema and "2 criadas de 5" in problema


def test_boot_novo_invalida_o_snapshot_do_boot_anterior(tmp_path):
    vit = [(i, i, 0.3) for i in range(5)]
    boot1 = SimDouble(tmp_path, cfg_deslizamento(), TERRENO_B, vitimas_ok=vit)
    p = boot1.boot()
    assert gt.carregar([p], seed=7, terrain=TERRENO_B)[0] is not None

    # boot 2 comeca: o marcador `completo=false` substitui o arquivo do boot 1 antes do spawn
    boot2 = SimDouble(tmp_path, cfg_deslizamento(), TERRENO_B, vitimas_ok=vit)
    boot2.escrever(completo=False)
    gt_lido, _, problema = gt.carregar([p], seed=7, terrain=TERRENO_B)
    assert gt_lido is None and "incompleto" in problema

    # boot 2 quebra no meio: continua incompleto, nunca volta a valer o snapshot de boot1
    quebrado = SimDouble(tmp_path, cfg_deslizamento(), TERRENO_B, vitimas_ok=vit, falha_no_meio=True)
    quebrado.boot()
    assert gt.carregar([p], seed=7, terrain=TERRENO_B)[0] is None

    # boot 3 completo: sessao nova, snapshot valido de novo
    boot3 = SimDouble(tmp_path, cfg_deslizamento(), TERRENO_B, vitimas_ok=vit)
    boot3.boot()
    lido = gt.carregar([p], seed=7, terrain=TERRENO_B)[0]
    assert lido["session_id"] == boot3.session != boot1.session


def test_leitor_recusa_legado_corrompido_e_nao_cai_em_outro_arquivo(tmp_path):
    legado = tmp_path / "ground_truth_7.json"
    legado.write_text(json.dumps({"schema": 1, "seed": 7, "terrain": TERRENO_B, "victims": [{"x": 1, "y": 1}]}), encoding="utf-8")
    ruim = tmp_path / "ruim.json"
    ruim.write_text("{nao e json", encoding="utf-8")
    lido, caminho, prob = gt.carregar([ruim, legado], seed=7, terrain=TERRENO_B)
    assert lido is None and caminho is None
    assert "ilegivel" in prob and "legado" in prob
    assert "nao encontrado" in gt.carregar([tmp_path / "nada.json"], seed=7, terrain=TERRENO_B)[2]


def test_escrita_atomica_nao_deixa_temporario(tmp_path):
    p = tmp_path / "gt" / "ground_truth_plano_3.json"
    gt.escrever_atomico(p, {"a": 1})
    gt.escrever_atomico(p, {"a": 2})
    assert json.loads(p.read_text(encoding="utf-8")) == {"a": 2}
    assert [x.name for x in p.parent.iterdir()] == [p.name]


# ------------------------------------------------------------------- recorder (nucleo sem ROS)
def _gt_valido(seed=7, terrain=TERRENO_B, session="abc123"):
    return {"schema": 2, "session_id": session, "completo": True, "seed": seed, "seed_origem": "victims.seed",
            "terrain": terrain, "gerado_em": "2026-12-03T10:00:00-03:00",
            "victims": [{"prim": "/World/Victims/victim_1", "x": 5.0, "y": 4.0, "z": 0.3}], "people_static": [],
            "spawn": {"incompleto": False, "diagnostico": []}}


def _eventos_basicos():
    return [
        {"event": "started", "task": "t", "max_steps": 25, "perception_mode": "hybrid", "yolo_conf": 0.5},
        {"event": "tool_result", "tool": "takeoff", "result": json.dumps({"ok": True})},
        {"event": "mission_stats", "vlm_calls": 0, "vlm_latencies_ms": []},
        {"event": "finished", "success": False, "summary": "x"},
    ]


def test_recorder_le_e_valida_o_ground_truth_em_cada_started(tmp_path):
    estado = {"gt": None, "path": None, "problema": "ground truth nao encontrado"}
    core = RunRecorderCore(
        campanha_dir=tmp_path / "c", campanha="c", seed=7, condicao="hibrido", config={"terrain": TERRENO_B},
        commit="abc", carregar_gt=lambda: (estado["gt"], estado["path"], estado["problema"]),
    )
    # run 1: sem GT valido -> run INVALIDA com o motivo, nunca pontuada
    for i, ev in enumerate(_eventos_basicos()):
        core.on_status(ev, 100.0 + i)
    m1 = json.loads((tmp_path / "c" / "run_001_7" / "manifest.json").read_text(encoding="utf-8"))
    assert m1["valida"] is False and "ground_truth: ground truth nao encontrado" in m1["motivo_invalida"]
    assert m1["resultado"]["sucesso"] is False

    # o Isaac "reboota" entre os runs: o recorder precisa ler de novo, nao reter o do construtor
    estado.update(gt=_gt_valido(session="sessao-B"), path=tmp_path / "gt.json", problema="")
    for i, ev in enumerate(_eventos_basicos()):
        core.on_status(ev, 200.0 + i)
    run2 = tmp_path / "c" / "run_002_7"
    m2 = json.loads((run2 / "manifest.json").read_text(encoding="utf-8"))
    assert m2["valida"] is True and m2["config"]["ground_truth"]["session_id"] == "sessao-B"
    assert m2["deteccao"]["pessoas_reais"] == 1 and "ground_truth.json" in m2["arquivos"]
    assert json.loads((run2 / "ground_truth.json").read_text(encoding="utf-8"))["session_id"] == "sessao-B"


def test_recorder_core_shutdown_marca_o_proprio_run_e_nao_o_ultimo_por_ordem_de_string(tmp_path):
    camp = tmp_path / "c"
    (camp / "run_999_7").mkdir(parents=True)
    (camp / "run_999_7" / "manifest.json").write_text(json.dumps({"valida": True}), encoding="utf-8")
    core = RunRecorderCore(
        campanha_dir=camp, campanha="c", seed=7, condicao="hibrido", config={}, commit="abc",
        carregar_gt=lambda: (_gt_valido(), tmp_path / "gt.json", ""),
    )
    core.on_status({"event": "started", "task": "t", "perception_mode": "hybrid", "yolo_conf": 0.5}, 10.0)
    assert core.run_dir.name == "run_1000_7"
    core.shutdown()
    novo = json.loads((camp / "run_1000_7" / "manifest.json").read_text(encoding="utf-8"))
    assert novo["valida"] is False and "recorder encerrado" in novo["motivo_invalida"]
    assert json.loads((camp / "run_999_7" / "manifest.json").read_text(encoding="utf-8")) == {"valida": True}


@pytest.mark.parametrize("seed,terrain,esperado", [
    (7, TERRENO_B, ""), (8, TERRENO_B, "difere da execucao"), (7, "", "terreno do ground truth"),
])
def test_validar_cobre_seed_e_terreno(seed, terrain, esperado):
    motivo = gt.validar(_gt_valido(), seed=seed, terrain=terrain)
    assert (esperado in motivo) if esperado else motivo == ""
