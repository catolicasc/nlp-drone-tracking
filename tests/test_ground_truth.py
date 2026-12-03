"""Proveniencia do ground truth (issue #32; achados C1 e C3 do parecer Codex; #47: sessao corrente).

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
    """Repete o fluxo de boot do main.py (sessao publicada primeiro; `_setup_people`) sem Isaac."""

    def __init__(self, root: Path, people_cfg, terrain, *, vitimas_ok=None, pessoas_ok=None, falha_no_meio=False, env_dir=None,
                 ira_carregado=None, pedestres_efetivos=None):
        self.root, self.people, self.terrain = root, people_cfg, terrain
        self.world = {"terrain": terrain, "ground_truth_dir": ""}
        self.vitimas_ok, self.pessoas_ok, self.falha = vitimas_ok or [], pessoas_ok or [], falha_no_meio
        self.env_dir = env_dir
        self.session = gt.nova_sessao()
        self.vitimas: list = []
        self.pessoas: list = []
        self.v_ped = self.p_ped = 0
        self.ira = bool(people_cfg.get("animated")) if ira_carregado is None else ira_carregado
        self.cena_hash = gt.cena_hash(people_cfg, None)
        self.efetivos = pedestres_efetivos

    @property
    def sessao_path(self) -> Path:
        return gt.caminho_sessao(self.env_dir, self.world["ground_truth_dir"], self.root)

    def publicar_sessao(self, completo: bool) -> None:
        gt.publicar_sessao(self.sessao_path, self.session, completo=completo)

    def escrever(self, completo: bool) -> Path:
        seed, _ = gt.seed_efetiva(self.people)
        path = gt.caminho_gt(self.env_dir, self.world["ground_truth_dir"], self.root, self.terrain, seed)
        payload = gt.montar_payload(
            people_cfg=self.people, world_cfg=self.world, drone_spawn=[0, 0, 1], session_id=self.session,
            vitimas=self.vitimas, pessoas_estaticas=self.pessoas, vitimas_pedidas=self.v_ped,
            pessoas_pedidas=self.p_ped, ira_carregado=self.ira, pedestres_efetivos=self.efetivos, completo=completo,
            cena_hash=self.cena_hash,
        )
        return gt.escrever_atomico(path, payload)

    def carregar(self, extra: list[Path] | None = None):
        seed, _ = gt.seed_efetiva(self.people)
        path = gt.caminho_gt(self.env_dir, self.world["ground_truth_dir"], self.root, self.terrain, seed)
        return gt.carregar([*(extra or []), path], seed=seed, terrain=self.terrain, sessao_path=self.sessao_path,
                           cena_hash=self.cena_hash)

    def boot(self) -> Path:
        self.publicar_sessao(False)  # primeiro instante do processo, antes do IRA/_setup_world
        self.escrever(completo=False)  # marcador no inicio do _setup_people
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
        if ok:
            self.publicar_sessao(True)  # so apos o snapshot final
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

    # o leitor valida cada um contra a propria seed/cenario e recusa o cruzamento (a sessao ativa e a do
    # ultimo boot, B: o GT de A e de outra sessao, mas seed/terreno sao testados antes de tudo no B)
    sp_ = b.sessao_path
    ok, caminho, prob = gt.carregar([pb], seed=7, terrain=TERRENO_B, sessao_path=sp_, cena_hash=b.cena_hash)
    assert ok and caminho == pb and prob == ""
    assert gt.carregar([pb], seed=3, terrain=TERRENO_B, sessao_path=sp_, cena_hash=b.cena_hash)[2].startswith(f"{pb.name}: seed do ground truth (7) difere")
    assert "terreno do ground truth" in gt.carregar([pb], seed=7, terrain="", sessao_path=sp_, cena_hash=b.cena_hash)[2]
    assert "terreno do ground truth" in gt.carregar([pa], seed=3, terrain=TERRENO_B, sessao_path=sp_, cena_hash=b.cena_hash)[2] or \
        "outra sessao" in gt.carregar([pa], seed=3, terrain=TERRENO_B, sessao_path=sp_, cena_hash=b.cena_hash)[2]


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
    problema = s.carregar()[2]
    # spawn incompleto: o boot nao fecha `completo` e o recorder recusa por qualquer dos dois motivos
    assert "andamento" in problema or ("spawn incompleto" in problema and "2 criadas de 5" in problema)
    s.publicar_sessao(True)  # sessao completa mesmo assim (ex.: escrita manual): o spawn continua recusado
    problema = s.carregar()[2]
    assert "spawn incompleto" in problema and "2 criadas de 5" in problema


def test_boot_novo_invalida_o_snapshot_do_boot_anterior(tmp_path):
    vit = [(i, i, 0.3) for i in range(5)]
    boot1 = SimDouble(tmp_path, cfg_deslizamento(), TERRENO_B, vitimas_ok=vit)
    p = boot1.boot()
    assert boot1.carregar()[0] is not None

    # boot 2 comeca: o marcador `completo=false` substitui o arquivo do boot 1 antes do spawn
    boot2 = SimDouble(tmp_path, cfg_deslizamento(), TERRENO_B, vitimas_ok=vit)
    boot2.publicar_sessao(False)
    boot2.escrever(completo=False)
    gt_lido, _, problema = boot2.carregar()
    assert gt_lido is None and "andamento" in problema

    # boot 2 quebra no meio: continua incompleto, nunca volta a valer o snapshot de boot1
    quebrado = SimDouble(tmp_path, cfg_deslizamento(), TERRENO_B, vitimas_ok=vit, falha_no_meio=True)
    quebrado.boot()
    assert quebrado.carregar()[0] is None

    # boot 3 completo: sessao nova, snapshot valido de novo
    boot3 = SimDouble(tmp_path, cfg_deslizamento(), TERRENO_B, vitimas_ok=vit)
    boot3.boot()
    lido = boot3.carregar()[0]
    assert lido["session_id"] == boot3.session != boot1.session


def test_leitor_recusa_legado_corrompido_e_nao_cai_em_outro_arquivo(tmp_path):
    legado = tmp_path / "ground_truth_7.json"
    legado.write_text(json.dumps({"schema": 1, "seed": 7, "terrain": TERRENO_B, "victims": [{"x": 1, "y": 1}]}), encoding="utf-8")
    ruim = tmp_path / "ruim.json"
    ruim.write_text("{nao e json", encoding="utf-8")
    sessao = tmp_path / "sessao_atual.json"
    gt.publicar_sessao(sessao, "abc123", completo=True)
    lido, caminho, prob = gt.carregar([ruim, legado], seed=7, terrain=TERRENO_B, sessao_path=sessao, cena_hash=HASH)
    assert lido is None and caminho is None
    assert "ilegivel" in prob and "legado" in prob
    assert "nao encontrado" in gt.carregar([tmp_path / "nada.json"], seed=7, terrain=TERRENO_B, sessao_path=sessao, cena_hash=HASH)[2]


def test_escrita_atomica_nao_deixa_temporario(tmp_path):
    p = tmp_path / "gt" / "ground_truth_plano_3.json"
    gt.escrever_atomico(p, {"a": 1})
    gt.escrever_atomico(p, {"a": 2})
    assert json.loads(p.read_text(encoding="utf-8")) == {"a": 2}
    assert [x.name for x in p.parent.iterdir()] == [p.name]


# ------------------------------------------------------------------- recorder (nucleo sem ROS)
HASH = "h" * 64


def _sessao(session="abc123", completo=True):
    return {"schema": 2, "session_id": session, "completo": completo}


def _gt_valido(seed=7, terrain=TERRENO_B, session="abc123"):
    return {"schema": 2, "session_id": session, "completo": True, "seed": seed, "seed_origem": "victims.seed",
            "cena_hash": HASH, "seeds": {"people_seed_configurada": 3, "vitimas": seed},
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
    motivo = gt.validar(_gt_valido(), seed=seed, terrain=terrain, sessao=_sessao(), cena_hash=HASH)
    assert (esperado in motivo) if esperado else motivo == ""


# ------------------------------------------------------------------- #47 achado 1: sessao corrente
VIT5 = [(i, i, 0.3) for i in range(5)]


def test_snapshot_de_boot_anterior_nunca_serve_mesmo_em_dois_candidatos(tmp_path):
    """Caso do revisor: marcador novo + snapshot antigo (mesma seed e terreno) em dois caminhos candidatos."""
    antigo = SimDouble(tmp_path / "boot1", cfg_deslizamento(), TERRENO_B, vitimas_ok=VIT5)
    p_antigo = antigo.boot()
    copia_campanha = tmp_path / "campanha" / p_antigo.name
    copia_campanha.parent.mkdir(parents=True)
    copia_campanha.write_bytes(p_antigo.read_bytes())

    # boot novo no diretorio configurado: publica a sessao ANTES de qualquer spawn (pendente)
    novo = SimDouble(tmp_path / "boot1", cfg_deslizamento(), TERRENO_B, vitimas_ok=VIT5)
    novo.publicar_sessao(False)
    lido, _, prob = novo.carregar(extra=[copia_campanha])
    assert lido is None and "andamento" in prob                                  # pendente: nenhum candidato vale

    # sessao completa mas o GT em disco continua o do boot anterior (ex.: escrita do snapshot final falhou)
    novo.publicar_sessao(True)
    lido, caminho, prob = novo.carregar(extra=[copia_campanha])
    assert lido is None and caminho is None
    assert prob.count("outra sessao") == 2 and copia_campanha.name in prob       # AMBOS os candidatos recusados

    # GT final da sessao nova: o configurado vale; a copia antiga da campanha continua recusada
    novo.vitimas, novo.v_ped = list(VIT5), 5
    novo.escrever(completo=True)
    lido, caminho, prob = novo.carregar(extra=[copia_campanha])
    assert prob == "" and lido["session_id"] == novo.session and caminho == p_antigo
    assert gt.carregar([copia_campanha], seed=7, terrain=TERRENO_B, sessao_path=novo.sessao_path, cena_hash=novo.cena_hash)[0] is None


def test_sessao_ausente_ou_ilegivel_e_gt_indisponivel(tmp_path):
    s = SimDouble(tmp_path, cfg_deslizamento(), TERRENO_B, vitimas_ok=VIT5)
    s.boot()
    s.sessao_path.unlink()
    assert "nao publicada" in s.carregar()[2]
    s.sessao_path.write_text("{quebrado", encoding="utf-8")
    assert "ilegivel" in s.carregar()[2]
    s.sessao_path.write_text(json.dumps({"completo": True}), encoding="utf-8")
    assert "sem session_id" in s.carregar()[2]


def test_falha_ao_publicar_a_sessao_remove_o_marcador_antigo(tmp_path, monkeypatch):
    """Falha de escrita do marcador novo nao pode deixar o marcador (e o GT) do boot anterior valendo."""
    antigo = SimDouble(tmp_path, cfg_deslizamento(), TERRENO_B, vitimas_ok=VIT5)
    antigo.boot()
    assert antigo.carregar()[0] is not None

    def quebra(*_a, **_k):
        raise OSError("disco somente leitura")

    monkeypatch.setattr(gt, "escrever_atomico", quebra)
    ok, aviso = gt.publicar_sessao_ou_invalidar(antigo.sessao_path, "nova", completo=False)
    assert ok is False and "disco somente leitura" in aviso and "GT indisponivel" in aviso
    monkeypatch.undo()
    lido, _, prob = antigo.carregar()
    assert lido is None and "nao publicada" in prob                               # GT antigo deixa de valer


def test_sessao_so_fica_completa_depois_do_gt_final(tmp_path):
    """Boot que quebra no meio deixa `sessao_atual.json` pendente; o GT do boot anterior nao volta a valer."""
    boot1 = SimDouble(tmp_path, cfg_deslizamento(), TERRENO_B, vitimas_ok=VIT5)
    boot1.boot()
    quebrado = SimDouble(tmp_path, cfg_deslizamento(), TERRENO_B, vitimas_ok=VIT5, falha_no_meio=True)
    quebrado.boot()
    sessao = json.loads(quebrado.sessao_path.read_text(encoding="utf-8"))
    assert sessao["session_id"] == quebrado.session and sessao["completo"] is False
    assert quebrado.carregar()[0] is None


def test_validar_exige_sessao_e_recusa_gt_de_outra_sessao():
    assert "nao publicada" in gt.validar(_gt_valido(), seed=7, terrain=TERRENO_B, sessao=None, cena_hash=HASH)
    assert "andamento" in gt.validar(_gt_valido(), seed=7, terrain=TERRENO_B, sessao=_sessao(completo=False), cena_hash=HASH)
    assert "outra sessao" in gt.validar(_gt_valido(session="velha"), seed=7, terrain=TERRENO_B, sessao=_sessao("nova"), cena_hash=HASH)
    assert gt.validar(_gt_valido(session="nova"), seed=7, terrain=TERRENO_B, sessao=_sessao("nova"), cena_hash=HASH) == ""


def test_main_publica_a_sessao_antes_do_bootstrap_do_ira():
    """A ordem em main.py e parte do contrato: a sessao sai antes de SimulationApp/IRA/_setup_world."""
    src = (ROOT / "apps" / "isaac_app" / "standalone" / "main.py").read_text(encoding="utf-8")
    i_pub = src.index("_publicar_sessao(False)")
    assert i_pub < src.index("simulation_app = SimulationApp(")
    assert i_pub < src.index("_setup_ira_people(_bootstrap_config")
    assert i_pub < src.index("self._setup_world()")
    assert "_publicar_sessao(True)" in src and "self._gt_session = _GT_SESSION" in src


# ------------------------------------------------------------------- #47 achado 3: fallback degradado
def test_ira_que_falha_em_b_marca_o_spawn_degradado_e_o_leitor_recusa(tmp_path):
    """Fallback estatico completa as pessoas, mas B exige o IRA: GT degradado, substitutos nao sao alvo."""
    cfg = cfg_deslizamento(count=3)
    cfg["count"] = 2                                                             # 2 pedestres pedidos ao IRA
    s = SimDouble(tmp_path, cfg, TERRENO_B, vitimas_ok=VIT5[:3], ira_carregado=False)
    s.boot()
    s.pessoas, s.p_ped = [(30.0, 30.0, 0.0), (31.0, 30.0, 0.0)], 2              # pessoas substitutas do fallback
    s.escrever(completo=True)
    j = json.loads(gt.caminho_gt(None, "", tmp_path, TERRENO_B, 7).read_text(encoding="utf-8"))
    assert j["spawn"]["degradado"] is True and "IRA" in j["spawn"]["degradado_motivo"]
    assert {p["classe"] for p in j["people_static"]} == {"pedestre_substituto"}
    assert {p["classe"] for p in j["victims"]} == {"vitima"}
    assert j["people_animated_count"] == 0
    assert "spawn degradado no cenario B" in gt.problema_de_spawn(j)
    assert "spawn degradado no cenario B" in s.carregar()[2]


def test_alvos_so_vitimas_em_b_e_vitimas_mais_estaticas_em_a():
    b = {"terrain": TERRENO_B, "victims": [{"x": 1, "y": 1}], "people_static": [{"x": 50, "y": 50, "classe": "pedestre_substituto"}]}
    a = {"terrain": "", "victims": [], "people_static": [{"x": 5, "y": 6}, {"x": 7, "y": 8}]}
    assert gt.pessoas_alvo(b) == [(1.0, 1.0, 0.0)]
    assert gt.pessoas_alvo(a) == [(5.0, 6.0, 0.0), (7.0, 8.0, 0.0)]
    assert gt.pessoas_alvo(None) == []
    assert gt.eh_cenario_b(TERRENO_B) and not gt.eh_cenario_b("") and not gt.eh_cenario_b(None)


def test_pedestres_spawn_le_so_posicoes_validas():
    j = {"pedestrians_spawn": [{"x": 1, "y": 2, "z": 3}, {"x": 4, "y": 5}, {"x": "nan?"}, {"y": 1}, "lixo"]}
    assert gt.pedestres_spawn(j) == [(1.0, 2.0, 3.0), (4.0, 5.0, 0.0)]
    assert gt.pedestres_spawn({}) == [] and gt.pedestres_spawn(None) == []


def test_ira_carregado_ou_animated_false_nao_e_degradado():
    for animated, ira in ((True, True), (False, False)):
        p = gt.montar_payload(people_cfg={"count": 3, "seed": 3, "animated": animated}, world_cfg={}, drone_spawn=None,
                              session_id="s", vitimas=[], pessoas_estaticas=[(1, 1, 0)] * 3, pessoas_pedidas=3,
                              ira_carregado=ira, completo=True)
        assert p["spawn"]["degradado"] is False and p["spawn"]["degradado_motivo"] == ""
        assert {x["classe"] for x in p["people_static"]} == {"pessoa_estatica"}


# ------------------------------------------------------------------- #49 achado 5: seeds efetivas e cena_hash
REAL_HM = ROOT / "apps" / "isaac_app" / "standalone" / "assets" / "terrains" / TERRENO_B / "heightmap.json"


def test_seeds_efetivas_cobrem_vitimas_plano_ira_e_estaticas():
    s = gt.seeds_efetivas({"count": 10, "seed": 30, "animated": True, "victims": {"count": 4, "seed": 7, "zones": ZONAS}})
    assert s == {"vitimas": 7, "pedestres_plano": 30, "ira": 30, "estaticas": None, "people_seed_configurada": 30}
    # sem people.seed: o plano usa 7 mas o IRA sorteia pelo relogio (ira=None = irreprodutivel)
    s = gt.seeds_efetivas({"count": 10, "animated": True, "victims": {"count": 4, "zones": ZONAS}})
    assert s["pedestres_plano"] == 7 and s["ira"] is None and s["vitimas"] == 7 and s["people_seed_configurada"] is None
    s = gt.seeds_efetivas({"count": 5, "seed": 3, "animated": False})
    assert s == {"vitimas": None, "pedestres_plano": None, "ira": None, "estaticas": 3, "people_seed_configurada": 3}
    assert gt.seeds_efetivas({"seed": 2 ** 33 + 5, "animated": True})["ira"] == 5      # mascarada em 32 bits (como o app)


def test_payload_grava_seeds_e_cena_hash():
    cfg = cfg_deslizamento()
    p = gt.montar_payload(people_cfg=cfg, world_cfg={"terrain": TERRENO_B}, drone_spawn=None, session_id="s", vitimas=[],
                          pessoas_estaticas=[], cena_hash="abc", completo=True)
    assert p["cena_hash"] == "abc" and p["seeds"]["ira"] == 3 and p["seeds"]["vitimas"] == 7


def test_cena_hash_muda_com_people_ou_heightmap_e_ignora_ordem_das_chaves():
    people = {"count": 10, "seed": 7, "animated": True, "victims": {"count": 4, "seed": 7, "zones": ZONAS}}
    hm = {"x0": 0, "y0": 0, "step": 1.0, "nx": 2, "ny": 2, "z": [0.0, 0.0, 0.0, 1.0]}
    h = gt.cena_hash(people, hm)
    assert len(h) == 64 and h == gt.cena_hash(dict(reversed(list(people.items()))), dict(reversed(list(hm.items()))))
    assert gt.cena_hash({**people, "seed": 30}, hm) != h                               # so people.seed mudou
    assert gt.cena_hash({**people, "victims": {**people["victims"], "count": 5}}, hm) != h
    assert gt.cena_hash(people, {**hm, "z": [0.0, 0.0, 0.0, 2.0]}) != h
    assert gt.cena_hash(people, None) != h


@pytest.mark.skipif(not REAL_HM.exists(), reason="terreno nao gerado")
def test_mesma_seed_com_cena_diferente_e_recusada_com_o_yaml_e_o_heightmap_reais():
    """Caso do revisor: people.seed 7 -> 30 mudava o plano de vitimas mantendo victims.seed=7 e o nome do arquivo."""
    yaml = pytest.importorskip("yaml")
    sys.path.insert(0, str(ROOT / "apps" / "isaac_app" / "standalone"))
    import scenario_people as sp

    cfg = yaml.safe_load((ROOT / "config" / "sim.yaml").read_text(encoding="utf-8"))
    people, terreno = cfg["people"], cfg["world"]["terrain"]
    hm = gt.carregar_heightmap(ROOT, terreno)
    assert hm is not None and gt.cena_hash(people, hm) == gt.cena_hash(people, sp.load_heightmap(REAL_HM))  # escritor == leitor
    outra = {**people, "seed": 30}
    assert gt.nome_arquivo(terreno, gt.seed_efetiva(people)[0]) == gt.nome_arquivo(terreno, gt.seed_efetiva(outra)[0])
    v1 = [(v.x, v.y) for v in sp.plan_victims(people, hm, avoid=[(s.x, s.y, s.z) for s in sp.plan_pedestrians(people, hm).spawns])]
    v2 = [(v.x, v.y) for v in sp.plan_victims(outra, hm, avoid=[(s.x, s.y, s.z) for s in sp.plan_pedestrians(outra, hm).spawns])]
    assert v1 != v2                                                                    # cena realmente diferente
    gt_a = gt.montar_payload(people_cfg=people, world_cfg={"terrain": terreno}, drone_spawn=None, session_id="s", vitimas=[(1, 1, 0)],
                             pessoas_estaticas=[], vitimas_pedidas=1, ira_carregado=True,
                             cena_hash=gt.cena_hash(people, hm), completo=True)
    sessao = {"session_id": "s", "completo": True}
    seed = gt.seed_efetiva(people)[0]
    assert gt.validar(gt_a, seed=seed, terrain=terreno, sessao=sessao, cena_hash=gt.cena_hash(people, hm)) == ""
    motivo = gt.validar(gt_a, seed=seed, terrain=terreno, sessao=sessao, cena_hash=gt.cena_hash(outra, hm))
    assert "cena do ground truth difere" in motivo


def test_validar_exige_cena_hash_e_people_seed_no_b():
    ok = _gt_valido(session="s")
    sess = _sessao("s")
    assert gt.validar(ok, seed=7, terrain=TERRENO_B, sessao=sess, cena_hash=HASH) == ""
    assert "cena nao verificavel" in gt.validar(ok, seed=7, terrain=TERRENO_B, sessao=sess, cena_hash=None)
    sem_hash = {k: v for k, v in ok.items() if k != "cena_hash"}
    assert "sem cena_hash" in gt.validar(sem_hash, seed=7, terrain=TERRENO_B, sessao=sess, cena_hash=HASH)
    assert "cena do ground truth difere" in gt.validar(ok, seed=7, terrain=TERRENO_B, sessao=sess, cena_hash="outro")
    sem_seed = {**ok, "seeds": {"people_seed_configurada": None, "ira": None}}
    assert "sem people.seed" in gt.validar(sem_seed, seed=7, terrain=TERRENO_B, sessao=sess, cena_hash=HASH)


def test_people_seed_ausente_no_cenario_b_e_erro_de_configuracao():
    b_sem = {"count": 10, "animated": True, "victims": {"count": 4, "zones": ZONAS}}
    assert "people.seed ausente no cenario B" in gt.erro_de_configuracao(b_sem, {"terrain": TERRENO_B})
    assert gt.erro_de_configuracao({**b_sem, "seed": 7}, {"terrain": TERRENO_B}) == ""
    assert gt.erro_de_configuracao({"count": 3}, {"terrain": ""}) == ""               # cenario A: seed opcional (GT recusa depois)
    p = gt.montar_payload(people_cfg=b_sem, world_cfg={"terrain": TERRENO_B}, drone_spawn=None, session_id="s",
                          vitimas=[], pessoas_estaticas=[], completo=True)
    assert any("configuracao:" in d for d in p["spawn"]["diagnostico"])
    src = (ROOT / "apps" / "isaac_app" / "standalone" / "main.py").read_text(encoding="utf-8")
    assert src.index("_gt.erro_de_configuracao(") < src.index("simulation_app = SimulationApp(")


# ------------------------------------------------------------------- #54 item 1: sessao canonica obrigatoria
def test_falha_ao_publicar_ou_remover_o_marcador_aborta_o_boot(tmp_path, monkeypatch):
    """Diretorio somente leitura: publicar e remover falham -> `SessaoGtErro` (o app sai com codigo 2)."""
    antigo = SimDouble(tmp_path, cfg_deslizamento(), TERRENO_B, vitimas_ok=VIT5)
    antigo.boot()

    def quebra(*_a, **_k):
        raise PermissionError("diretorio somente leitura")

    monkeypatch.setattr(gt, "escrever_atomico", quebra)
    monkeypatch.setattr(gt, "invalidar_sessao", lambda _p: False)                     # unlink tambem falhou
    with pytest.raises(gt.SessaoGtErro, match="boot do Isaac foi abortado") as exc:
        gt.publicar_sessao_obrigatoria(antigo.sessao_path, "nova", completo=False)
    assert "somente leitura" in str(exc.value) and "NAO pode ser removido" in str(exc.value)
    monkeypatch.undo()
    gt.publicar_sessao_obrigatoria(antigo.sessao_path, "nova", completo=False)        # diretorio gravavel: normal
    assert json.loads(antigo.sessao_path.read_text(encoding="utf-8"))["session_id"] == "nova"


def test_marcador_que_nao_publica_aborta_o_boot_via_boot_markers_fatal(tmp_path):
    """Efeito, em processo real: `SessaoGtErro` real (diretorio da sessao e um ARQUIVO) -> `boot_markers.fatal`
    -> codigo 2 e linha `[boot] FATAL` com a causa. Mesma sequencia do preambulo de main.py (sem grep no fonte)."""
    import subprocess
    app = ROOT / "apps" / "isaac_app" / "standalone"
    bloqueio = tmp_path / "gt_arquivo"
    bloqueio.write_text("nao e diretorio", encoding="utf-8")
    codigo = "\n".join([
        "import sys",
        f"sys.path.insert(0, {str(ROOT / 'ros2_ws' / 'src' / 'v2_vlm_drone')!r})",
        f"sys.path.insert(0, {str(app)!r})",
        "from pathlib import Path",
        "from v2_vlm_drone import ground_truth as g",
        "from boot_markers import fatal",
        "p = g.caminho_sessao_ativa(None, Path('.'), environ={g.ENV_GT_DIR: sys.argv[1] + '/sub'})",
        "try:",
        "    g.publicar_sessao_obrigatoria(p, 's', completo=False)",
        "except g.SessaoGtErro as e:",
        "    fatal(f'[ground_truth] {e}')",
    ])
    r = subprocess.run([sys.executable, "-c", codigo, str(bloqueio)], capture_output=True, text=True, timeout=60)
    assert r.returncode == 2
    assert r.stdout.startswith("[boot] FATAL: [ground_truth]") and "boot do Isaac foi abortado" in r.stdout


def test_gt_explicito_com_par_antigo_ao_lado_nao_vale_com_marcador_canonico_pendente(tmp_path):
    """Caso do revisor: `ground_truth` explicito + marcador/snapshot antigos no MESMO diretorio dele."""
    explicito = SimDouble(tmp_path / "outro", cfg_deslizamento(), TERRENO_B, vitimas_ok=VIT5)
    p_antigo = explicito.boot()                                    # par antigo completo ao lado do arquivo explicito
    assert explicito.carregar()[0] is not None                     # (a sessao ao lado o aceitaria)
    canonico = SimDouble(tmp_path / "canon", cfg_deslizamento(), TERRENO_B, vitimas_ok=VIT5)
    canon_sessao = gt.caminho_sessao(None, "", tmp_path / "canon")
    assert canon_sessao == canonico.sessao_path
    seed, _ = gt.seed_efetiva(canonico.people)
    args = dict(seed=seed, terrain=TERRENO_B, cena_hash=canonico.cena_hash)
    assert "nao publicada" in gt.carregar([p_antigo], sessao_path=canon_sessao, **args)[2]       # marcador canonico ausente
    canonico.publicar_sessao(False)                                                              # boot novo pendente
    lido, _, prob = gt.carregar([p_antigo], sessao_path=canon_sessao, **args)
    assert lido is None and "andamento" in prob


def test_caminho_sessao_ativa_e_sempre_o_canonico(tmp_path, monkeypatch):
    """Efeito da regra unica do GT ativo: env > sim.yaml > runs/ground_truth; nada a ver com o GT explicito."""
    monkeypatch.delenv(gt.ENV_GT_DIR, raising=False)
    assert gt.caminho_sessao_ativa(None, tmp_path) == tmp_path / "runs" / "ground_truth" / gt.SESSAO_ARQUIVO
    assert gt.caminho_sessao_ativa("gtcfg", tmp_path) == tmp_path / "gtcfg" / gt.SESSAO_ARQUIVO
    assert gt.caminho_sessao_ativa("gtcfg", tmp_path, environ={gt.ENV_GT_DIR: "amb"}) == tmp_path / "amb" / gt.SESSAO_ARQUIVO
    monkeypatch.setenv(gt.ENV_GT_DIR, "viaenv")
    assert gt.caminho_sessao_ativa("gtcfg", tmp_path) == tmp_path / "viaenv" / gt.SESSAO_ARQUIVO
    assert gt.caminho_sessao_ativa(None, tmp_path) == gt.caminho_sessao("viaenv", None, tmp_path)


def test_dir_gt_ativo_e_a_fonte_unica_do_escritor_e_do_leitor(tmp_path):
    """Escritor (sessao + snapshot do Isaac) e leitor (candidato do recorder) caem no MESMO diretorio, com ou sem env."""
    for env in ({}, {gt.ENV_GT_DIR: "viaenv"}, {gt.ENV_GT_DIR: "  "}):
        d = gt.dir_gt_ativo("gtcfg", tmp_path, environ=env)
        assert d == gt.resolver_dir(env.get(gt.ENV_GT_DIR), "gtcfg", tmp_path)
        assert gt.caminho_sessao_ativa("gtcfg", tmp_path, environ=env) == d / gt.SESSAO_ARQUIVO
        assert gt.caminho_gt_ativo("gtcfg", tmp_path, TERRENO_B, 7, environ=env) == d / gt.nome_arquivo(TERRENO_B, 7)
    assert gt.dir_gt_ativo("gtcfg", tmp_path, environ={}) == tmp_path / "gtcfg"
    assert gt.dir_gt_ativo("gtcfg", tmp_path, environ={gt.ENV_GT_DIR: "viaenv"}) == tmp_path / "viaenv"
    assert gt.dir_gt_ativo(None, tmp_path, environ={}) == tmp_path / "runs" / "ground_truth"
