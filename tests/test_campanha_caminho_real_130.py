"""Emenda 2 (#130), rodada 5: o que o GRAVADOR REAL escreve nos caminhos de falha, e se o validador e o driver aceitam isso.

Regra desta suite: quando o que se afirma e "a run e valida?", "qual e o termino?" ou "o validador aceita?", o dado passa por
`BaselineVarredura.run()` -> `RunRecorderCore` -> disco (`manifest.json`) -> `agregar_runs.py` (CLI) e `campanha.sh --retomar`, nunca por um manifest montado a
mao. Fixture forjada so serve para o validador contra entrada hostil (suite do agregador). A rodada 4 afirmou `valida=false` na falha de decolagem com um
manifest forjado e o gravador real gravava `valida=true`: a seed era pulada no `--retomar` e a exportacao era bloqueada.

Os 74 manifests reais da c02 (`runs/c02_deslizamento`) entram como contexto: a campanha onde a run de falha cai e a real.
"""

from __future__ import annotations

import csv
import json
import shutil
import subprocess
import sys
from datetime import datetime
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2_ws" / "src" / "v2_vlm_drone"))
sys.path.insert(0, str(ROOT / "tests"))

from test_baseline import DET_POS, FakeTools, _baseline, _gravar_pelo_recorder  # noqa: E402
from test_campanha_infra import AMBIENTE_E2, _arvore_driver, _driver, _pendentes, pytestmark_driver  # noqa: E402


AGREGADOR = ROOT.parent / ".zcode" / "skills" / "analise-resultados" / "scripts" / "agregar_runs.py"
RUNS_C02 = ROOT / "runs" / "c02_deslizamento"
GRADE_PROTOCOLO = dict(alturas=[3.0, 6.0, 9.0], yaw_step=45.0, stop_on_found=False)   # a grade da c02 (24 pontos)
INICIO_POS_EMENDA = datetime.fromisoformat("2026-12-05T12:00:00-03:00").timestamp()   # depois da vigencia da Emenda 2 (2026-12-05T00:00-03:00)

pytestmark = pytest.mark.skipif(
    not AGREGADOR.is_file() or len(list(RUNS_C02.glob("run_*/manifest.json"))) < 74,
    reason="agregador do repositorio pai ou os 74 manifests reais da c02 ausentes neste checkout")


# ---------------------------------------------------------------- o caminho real: baseline -> gravador -> disco
def _campanha_real(destino: Path) -> Path:
    """Copia os manifests reais da c02 (so `manifest.json` por run: e o que o agregador le) para um diretorio de campanha de teste."""
    camp = destino / "c02_deslizamento"
    for m in sorted(RUNS_C02.glob("run_*/manifest.json")):
        (camp / m.parent.name).mkdir(parents=True, exist_ok=True)
        shutil.copy(m, camp / m.parent.name / "manifest.json")
    return camp


def _config_do_recorder() -> dict:
    """O `config` que o `v2_run_recorder` entrega ao gravador: o de uma run real da c02 (sem o que o gravador mesmo preenche)."""
    cfg = json.loads((RUNS_C02 / "run_001_1" / "manifest.json").read_text(encoding="utf-8"))["config"]
    for k in ("ground_truth", "reconstrucao", "clock", "projecao_alvo"):
        cfg.pop(k, None)
    cfg["amostragem"] = {k: v for k, v in cfg["amostragem"].items() if k != "espera_gt_s"}
    return cfg


def _gravar(camp: Path, node, *, seed: int = 1, finished: bool = True) -> tuple[Path, dict]:
    """Entrega os eventos que o baseline PUBLICOU ao `RunRecorderCore` real, no ritmo de 0,5 s de parede e de simulacao. `finished=False` e a queda (kill,
    `timeout 1800`, crash): os eventos chegam e o gravador e encerrado SEM `finished` (`shutdown`), como o no faz. Devolve (diretorio, manifest lido do disco)."""
    gt_path = RUNS_C02 / "run_001_1" / "ground_truth.json"
    return _gravar_pelo_recorder(camp, node, seed=seed, config=_config_do_recorder(), gt=json.loads(gt_path.read_text(encoding="utf-8")), gt_path=gt_path,
                                 inicio=INICIO_POS_EMENDA, finished=finished)


def _agregar(camp: Path, *args: str) -> subprocess.CompletedProcess:
    return subprocess.run([sys.executable, "-I", "-X", "utf8", str(AGREGADOR), str(camp), *args], capture_output=True, text=True, encoding="utf-8", timeout=300)


def _validar_c02(camp: Path) -> subprocess.CompletedProcess:
    return _agregar(camp, "--validar", "--protocolo", "c02")


def _exportar_c02(camp: Path, saida: Path) -> subprocess.CompletedProcess:
    return _agregar(camp, "--protocolo", "c02", "--csv", "--saida", str(saida))


def _varredura_completa(seed: int = 1, **kw):
    tools = FakeTools(respostas={"detect_person_in_frame": {**DET_POS, "found": False}}, **kw)
    node, _ = _baseline(tools, **GRADE_PROTOCOLO)
    return tools, node


def _retomar(tmp_path: Path, manifest: dict, run: str, seed: int = 1) -> list[str]:
    """O `campanha.sh --retomar` REAL (so wsl/powershell falsos) sobre uma campanha que tem apenas esse manifest, tal como o gravador o escreveu: as
    condicoes pendentes da seed. `varredura_fixa` fora da lista = o driver considerou a run valida e a PULOU."""
    raiz, env = _arvore_driver(tmp_path, [])
    camp = raiz / "runs" / "cX_teste"
    (camp / "ambiente.env").write_text(AMBIENTE_E2, encoding="utf-8")
    (camp / run).mkdir(parents=True)
    (camp / run / "manifest.json").write_text(json.dumps(manifest), encoding="utf-8")
    r = _driver(raiz, env, "--seeds", str(seed), "--condicoes", "varredura_fixa", "--retomar", "--dry")
    assert r.returncode == 0, r.stdout + r.stderr
    return _pendentes(camp, seed)


# ---------------------------------------------------------------- referencia: o caminho nominal e coerente (o que a rodada 4 ja provava)
def test_varredura_completa_pelo_gravador_real_e_valida_exportavel_e_pulada_no_retomar(tmp_path):
    tools, node = _varredura_completa()
    assert node.run() == 0
    camp = _campanha_real(tmp_path)
    _, m = _gravar(camp, node)
    assert m["valida"] is True and m["resultado"]["termino"] == "complete_task"
    assert m["config"]["amostragem"]["baseline_grade"]["pontos_percorridos"] == 24
    v = _validar_c02(camp)
    assert v.returncode == 0 and "validacao: OK" in v.stdout, v.stdout
    assert "grade da baseline pos-Emenda 2" in _exportar_c02(camp, tmp_path / "saida").stdout


@pytestmark_driver
def test_varredura_completa_pelo_gravador_real_o_retomar_a_pula(tmp_path):
    tools, node = _varredura_completa()
    node.run()
    _, m = _gravar(_campanha_real(tmp_path / "campanha"), node)
    assert m["valida"] is True
    assert _retomar(tmp_path / "retomar", m, "run_075_1") == []              # run valida: o driver a pula (nao duplica)


# ---------------------------------------------------------------- GRAVE 1: falha ANTES do primeiro ponto e INFRA (valida=false), nao uma run valida de 0 pontos
def _falha_de_decolagem():
    return _baseline_com(FakeTools(respostas={"takeoff": {"ok": False, "error": "sem OFFBOARD"}}))


def _timeout_antes_do_ponto_1():
    return _baseline_com(FakeTools(voo=[(False, "timeout_tempo: orcamento de tempo excedido (601s simulacao > 600s)", "tempo")]))


def _bateria_antes_do_ponto_1():
    return _baseline_com(FakeTools(voo=[(False, "bateria baixa (12%)", "bateria")]))


def _abort_antes_do_ponto_1():
    return _baseline_com(FakeTools(voo=[(False, "abort solicitado", "abort")]))


def _baseline_com(tools):
    tools.respostas.setdefault("detect_person_in_frame", {**DET_POS, "found": False})
    node, _ = _baseline(tools, **GRADE_PROTOCOLO)
    return tools, node


CORTES_ANTES_DO_PONTO_1 = {
    "falha_de_decolagem": (_falha_de_decolagem, "decolagem falhou"),
    "timeout_de_tempo": (_timeout_antes_do_ponto_1, "nenhum ponto da grade percorrido antes do corte"),
    "bateria": (_bateria_antes_do_ponto_1, "nenhum ponto da grade percorrido antes do corte"),
    "abort": (_abort_antes_do_ponto_1, "nenhum ponto da grade percorrido antes do corte"),
}


@pytest.mark.parametrize("corte", sorted(CORTES_ANTES_DO_PONTO_1))
def test_falha_antes_do_primeiro_ponto_pelo_caminho_real_e_invalida_e_a_exportacao_nao_e_bloqueada(corte, tmp_path):
    """O DEFEITO da rodada 4, medido no disco: o gravador real escrevia `valida=true` com `pontos_percorridos=0` e o validador bloqueava a campanha."""
    fabrica, motivo = CORTES_ANTES_DO_PONTO_1[corte]
    tools, node = fabrica()
    node.run()
    camp = _campanha_real(tmp_path / "campanha")
    _, m = _gravar(camp, node)
    assert m["valida"] is False and "infra: " in m["motivo_invalida"] and motivo in m["motivo_invalida"], m["motivo_invalida"]
    assert m["config"]["amostragem"]["baseline_grade"]["pontos_percorridos"] == 0          # o zero e o que aconteceu; o que o torna aceitavel e valida=false
    assert m["config"]["amostragem"]["baseline_regra_parada"] == "grade_completa"
    # o validador (estrito) aceita: a run invalida nao entra na analise e nao bloqueia a campanha
    v = _validar_c02(camp)
    assert v.returncode == 0 and "validacao: OK" in v.stdout and "numa run valida" not in v.stdout, v.stdout
    saida = tmp_path / "saida"
    e = _exportar_c02(camp, saida)
    assert e.returncode == 0 and "BLOQUEADA" not in e.stdout, e.stdout
    assert (saida / "plano_c02.csv").is_file() and (saida / "runs.csv").is_file()


@pytestmark_driver
@pytest.mark.parametrize("corte", sorted(CORTES_ANTES_DO_PONTO_1))
def test_falha_antes_do_primeiro_ponto_pelo_caminho_real_o_retomar_refaz_a_seed(corte, tmp_path):
    fabrica, _ = CORTES_ANTES_DO_PONTO_1[corte]
    tools, node = fabrica()
    node.run()
    _, m = _gravar(_campanha_real(tmp_path / "campanha"), node)
    assert m["valida"] is False
    assert _retomar(tmp_path / "retomar", m, "run_075_1") == ["varredura_fixa"]            # NAO e pulada: a seed volta a ser executada


def test_falha_de_decolagem_chama_o_aborto_de_seguranca_e_o_manifest_diz_infra_nao_so_zero():
    """Pelo mesmo caminho dos outros abortos de infraestrutura (`_abortar(..., "infra")`): `safe_abort` chamado (o drone pode ter armado), `finished` com `infra`
    e `aborted`, sem pouso nem `complete_task` e sem nenhum ponto da grade com o detector."""
    tools, node = _falha_de_decolagem()
    assert node.run() == 2
    assert tools.nomes() == ["takeoff", "safe_abort"] and "detect_person_in_frame" not in tools.nomes()
    fim = next(e for e in reversed(node.eventos) if e["event"] == "finished")
    assert fim["aborted"] is True and fim["success"] is False and fim["infra"].startswith("decolagem falhou: sem OFFBOARD")
    assert (fim["grade_pontos"], fim["grade_pontos_percorridos"], fim["grade_confirmacoes"]) == (24, 0, 0)


def test_corte_depois_do_primeiro_ponto_continua_valido_nao_e_infra(tmp_path):
    """Contraprova: o `infra` por corte so vale com ZERO pontos. Com >= 1 ponto o corte por tempo e o desfecho esperado da Emenda 2 (run valida, k pontos)."""
    timeout = (False, "timeout_tempo: orcamento de tempo excedido (601s simulacao > 600s)", "tempo")
    tools = FakeTools(voo=[(True, "", "")] * 3 + [timeout], respostas={"detect_person_in_frame": {**DET_POS, "found": False}})
    node, _ = _baseline(tools, **GRADE_PROTOCOLO)
    assert node.run() == 4
    fim = next(e for e in reversed(node.eventos) if e["event"] == "finished")
    assert fim["grade_pontos_percorridos"] == 1 and "infra" not in fim
    camp = _campanha_real(tmp_path)
    _, m = _gravar(camp, node)
    assert m["valida"] is True and m["resultado"]["termino"] == "timeout_tempo" and m["config"]["amostragem"]["baseline_grade"]["pontos_percorridos"] == 1
    assert _validar_c02(camp).returncode == 0


# ---------------------------------------------------------------- GRAVE 2: queda SEM `finished` (kill, crash, `timeout 1800`) nao bloqueia a exportacao da campanha
def test_queda_sem_finished_pelo_gravador_real_e_invalida_sem_telemetria_e_nao_bloqueia_a_exportacao(tmp_path):
    tools, node = _varredura_completa()
    node.run()
    camp = _campanha_real(tmp_path / "campanha")
    _, m = _gravar(camp, node, finished=False)
    # o gravador diz a verdade: nada de 0 inventado, telemetria do VLM ausente (nao zero), run invalida
    assert m["valida"] is False and "recorder encerrado antes de finished" in m["motivo_invalida"]
    assert "pontos_percorridos" not in m["config"]["amostragem"]["baseline_grade"]
    assert m["vlm"]["telemetria_ausente"] is True and m["vlm"]["chamadas"] is None
    v = _validar_c02(camp)
    assert v.returncode == 0 and "validacao: OK" in v.stdout, v.stdout
    saida = tmp_path / "saida"
    e = _exportar_c02(camp, saida)
    assert e.returncode == 0 and "BLOQUEADA" not in e.stdout, e.stdout
    assert (saida / "plano_c02.csv").is_file()


@pytestmark_driver
def test_queda_sem_finished_pelo_gravador_real_o_retomar_refaz_a_seed(tmp_path):
    tools, node = _varredura_completa()
    node.run()
    _, m = _gravar(_campanha_real(tmp_path / "campanha"), node, finished=False)
    assert m["valida"] is False
    assert _retomar(tmp_path / "retomar", m, "run_075_1") == ["varredura_fixa"]


def test_queda_com_valor_incoerente_no_vlm_continua_reprovando_mesmo_em_run_invalida(tmp_path):
    """O outro lado do principio: run invalida e isenta de AUSENCIA de telemetria, nunca de valor incoerente ou de evidencia de uso do VLM."""
    tools, node = _varredura_completa()
    node.run()
    camp = _campanha_real(tmp_path / "campanha")
    run_dir, m = _gravar(camp, node, finished=False)
    original = json.dumps(m)
    casos = {
        "contador_textual": lambda j: j["vlm"].update(chamadas="0"),
        "contador_booleano": lambda j: j["vlm"].update(chamadas_planejamento=True),
        "uso_do_vlm": lambda j: j["vlm"].update(chamadas_visao=3),
        "telemetria_ausente_textual": lambda j: j["vlm"].update(telemetria_ausente="sim"),
        "vlm_malformado": lambda j: j.update(vlm=[0]),
    }
    for nome, adulterar in casos.items():
        j = json.loads(original)
        adulterar(j)
        (run_dir / "manifest.json").write_text(json.dumps(j), encoding="utf-8")
        v = _validar_c02(camp)
        assert v.returncode == 1 and "validacao: FALHOU" in v.stdout, (nome, v.stdout)
        e = _exportar_c02(camp, tmp_path / f"saida_{nome}")
        assert e.returncode == 1 and "BLOQUEADA" in e.stdout, (nome, e.stdout)
    (run_dir / "manifest.json").write_text(original, encoding="utf-8")
    assert _validar_c02(camp).returncode == 0                                              # restaurado: volta a passar


# ---------------------------------------------------------------- a campanha de 12 missoes com uma falha de decolagem, refeita pelo `--retomar`
def test_campanha_de_12_seeds_com_falha_de_decolagem_refeita_exporta_o_plano_completo(tmp_path):
    """O cenario que motivou a rodada 5, de ponta a ponta: 12 missoes pos-emenda; a decolagem da seed 4 falha (run invalida), a seed e refeita e a campanha
    exporta o plano inteiro (H3e2 com os 12 pares) sem que a run descartada entre em conta alguma. Cada run passa por `RunRecorderCore` e o validador e o CLI."""
    ref = tmp_path / "ref"
    camp_ref = _campanha_real(ref)
    saida_ref = tmp_path / "saida_ref"
    assert _exportar_c02(camp_ref, saida_ref).returncode == 0
    camp = _campanha_real(tmp_path / "campanha")
    for seed in range(1, 13):
        if seed == 4:                                            # a decolagem falha: a run fica `valida=false` e a seed e refeita logo depois
            tools, node = _falha_de_decolagem()
            node.run()
            _, falha = _gravar(camp, node, seed=seed)
            assert falha["valida"] is False and falha["seed"] == 4
        tools, node = _varredura_completa()
        assert node.run() == 0
        _, m = _gravar(camp, node, seed=seed)
        assert m["valida"] is True and m["seed"] == seed
    v = _validar_c02(camp)
    assert v.returncode == 0 and "validacao: OK" in v.stdout, v.stdout
    assert "86 execucoes validas" in v.stdout or "execucoes validas, 0 problemas" in v.stdout, v.stdout
    saida = tmp_path / "saida"
    e = _exportar_c02(camp, saida)
    assert e.returncode == 0 and "BLOQUEADA" not in e.stdout, e.stdout
    plano = (saida / "plano_c02.csv").read_text(encoding="utf-8").splitlines()
    plano_ref = (saida_ref / "plano_c02.csv").read_text(encoding="utf-8").splitlines()
    assert [l for l in plano if not l.startswith("H3e2")] == plano_ref                        # as 11 linhas da analise pre-registrada: identicas
    assert len([l for l in plano if l.startswith("H3e2")]) == 1 and ",12," in next(l for l in plano if l.startswith("H3e2"))   # a familia da Emenda 2: 12 pares
    with (saida / "runs.csv").open(newline="", encoding="utf-8") as f:
        pos = [l for l in csv.DictReader(f) if l["condicao"] == "varredura_fixa[emenda2]"]
    assert sorted(l["seed"] for l in pos if l["valida"] == "True") == sorted(str(s) for s in range(1, 13))      # as 12 validas, uma por seed (a 4 e a refeita)
    assert [l["seed"] for l in pos if l["valida"] == "False"] == ["4"]                                          # a descartada aparece no runs.csv, como invalida
