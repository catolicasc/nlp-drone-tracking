"""Emenda 2 do protocolo c02 (#130): a `varredura_fixa` NAO encerra na primeira confirmacao; percorre a grade inteira.

Diagnostico (#130): as 12 runs pre-emenda pararam em 3 m, nos passos 1-7, todas confirmando um pedestre (politica (a)
`qualquer_pessoa`), enquanto os bracos com agente seguiam apos uma confirmacao falsa. Aqui: a regra de parada, que a grade e
as alturas nao mudam, o que a run registra e a prosa do `resumo_agente` (#127), que sai da politica efetiva.
"""

from __future__ import annotations

import importlib.util
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2_ws" / "src" / "v2_vlm_drone"))
sys.path.insert(0, str(ROOT / "tests"))

from test_baseline import DET_POS, FakeTools, _baseline, _final, _gravar_pelo_recorder, _manifest  # noqa: E402

from v2_vlm_drone import baseline as bl  # noqa: E402
from v2_vlm_drone import confirmacao_instancia as ci  # noqa: E402
from v2_vlm_drone.tool_defs import POLITICAS_POSTURA_SEM_VLM  # noqa: E402

SCRIPT = ROOT / "scripts" / "baseline_varredura.py"
GRADE_PROTOCOLO = dict(alturas=[3.0, 6.0, 9.0], yaw_step=45.0)   # 24 pontos: o valor do §2 do protocolo, que a emenda NAO muda


def _detects(tools) -> int:
    return tools.nomes().count("detect_person_in_frame")


# ---------------------------------------------------------------- a regra de parada (o coracao da emenda)
def test_baseline_nao_encerra_na_primeira_confirmacao():
    """Todos os 24 pontos recebem o detector mesmo com confirmacao desde o ponto 1 (antes: parava no ponto 1)."""
    tools = FakeTools(respostas={"detect_person_in_frame": DET_POS})
    node, _ = _baseline(tools, stop_on_found=False, **GRADE_PROTOCOLO)
    assert node.run() == 0
    assert _detects(tools) == 24
    m = _manifest(node)
    assert m["deteccao"]["confirmadas"] == 24                       # cada confirmacao e registrada, como nos bracos com agente
    assert tools.nomes().count("land") == 1 and tools.nomes().count("complete_task") == 1


def test_com_os_padroes_da_cli_a_varredura_nao_para_na_primeira_confirmacao():
    """Ponta a ponta com os argumentos que `v2_baseline.sh` (sem flag) entrega ao script: e isto que a campanha roda."""
    args = vars(_carregar_script().criar_parser().parse_args([]))
    args.update(settle=0.0, hold_altura=0.0, hover_apos_decolar=0.0, wait_ready=0.0, timeout=None)   # so o relogio de parede
    tools = FakeTools(respostas={"detect_person_in_frame": DET_POS})
    node, _ = _baseline(tools, **args)
    assert node.run() == 0
    assert _detects(tools) == 24 and _manifest(node)["deteccao"]["confirmadas"] == 24


def test_a_regra_pre_emenda_continua_disponivel_so_por_opcao():
    tools = FakeTools(respostas={"detect_person_in_frame": DET_POS})
    node, _ = _baseline(tools, stop_on_found=True, **GRADE_PROTOCOLO)
    assert node.run() == 0
    assert _detects(tools) == 1                                     # a regra das 12 runs pre-emenda: para na primeira
    started = next(e for e in node.eventos if e["event"] == "started")
    assert started["amostragem"]["baseline_regra_parada"] == bl.REGRA_PARADA_PRIMEIRA_DETECCAO


def test_grade_percorre_3_6_e_9_m_e_enquadra_os_5_m_dos_agentes():
    """A emenda NAO mexe na lista de alturas: varrer a grade toda ja passa por 3, 6 e 9 m (a altura dos agentes, 5 m, fica entre)."""
    tools = FakeTools(respostas={"detect_person_in_frame": {**DET_POS, "found": False}})
    node, _ = _baseline(tools, stop_on_found=False, **GRADE_PROTOCOLO)
    assert node.run() == 0
    assert [a["z"] for n, a in tools.chamadas if n == "takeoff"] == [3.0]
    assert [a["z"] for n, a in tools.chamadas if n == "goto_position"] == [6.0, 9.0]
    assert [a["yaw_deg"] for n, a in tools.chamadas if n == "set_yaw"] == [float(y) for y in range(0, 360, 45)] * 3
    started = next(e for e in node.eventos if e["event"] == "started")
    assert started["grade"]["alturas_m"] == [3.0, 6.0, 9.0] and started["grade"]["pontos"] == 24
    assert [p.altura_m for p in node._grade][::8] == [3.0, 6.0, 9.0]


def _roteiro(*respostas):
    """Respostas do detector na ordem das chamadas; depois do roteiro, nada encontrado."""
    fila = list(respostas)
    return lambda _args: fila.pop(0) if fila else {**DET_POS, "found": False}


def test_confirmacao_falsa_nao_impede_a_confirmacao_verdadeira_depois():
    """A assimetria real (#130): o agente segue apos uma confirmacao falsa; a baseline antiga terminava nela e nunca tinha segunda chance."""
    longe = {**DET_POS, "pose": {"x": 40.0, "y": 40.0, "z": 3.0}}   # a ~50 m da vitima (5, 4): falso positivo
    perto = DET_POS                                                 # a ~1,4 m da vitima: verdadeira

    tools = FakeTools(respostas={"detect_person_in_frame": _roteiro(longe, longe, perto)})
    node, _ = _baseline(tools, stop_on_found=False, alturas=[3.0], yaw_step=45.0)
    assert node.run() == 0
    m = _manifest(node)
    assert m["deteccao"]["confirmadas"] == 3
    assert (m["deteccao"]["falsos_positivos"], m["deteccao"]["verdadeiras"]) == (2, 1)
    assert m["resultado"]["termino"] == "complete_task" and m["resultado"]["sucesso"] is True

    # a regra pre-emenda parava na primeira confirmacao (falsa): nunca chegava a verdadeira
    tools = FakeTools(respostas={"detect_person_in_frame": _roteiro(longe, longe, perto)})
    node, _ = _baseline(tools, stop_on_found=True, alturas=[3.0], yaw_step=45.0)
    assert node.run() == 0
    m = _manifest(node)
    assert (m["deteccao"]["confirmadas"], m["deteccao"]["falsos_positivos"], m["deteccao"]["verdadeiras"]) == (1, 1, 0)
    assert m["resultado"]["sucesso"] is False


def test_pouso_normal_apos_confirmacao_e_forcado_sem_nenhuma():
    tools = FakeTools(respostas={"detect_person_in_frame": DET_POS})
    node, _ = _baseline(tools, stop_on_found=False, alturas=[3.0], yaw_step=90.0)
    node.run()
    assert [a for n, a in tools.chamadas if n == "land"] == [{}]
    tools = FakeTools(respostas={"detect_person_in_frame": {**DET_POS, "found": False}})
    node, _ = _baseline(tools, stop_on_found=False, alturas=[3.0], yaw_step=90.0)
    node.run()
    assert [a for n, a in tools.chamadas if n == "land"] == [{"force": True}]
    assert [a["success"] for n, a in tools.chamadas if n == "complete_task"] == [False]


# ---------------------------------------------------------------- o orcamento de 600 s continua valendo (nao e estendido)
def test_grade_que_nao_cabe_no_orcamento_termina_por_tempo_e_registra_quantos_pontos_couberam():
    timeout = (False, "timeout_tempo: orcamento de tempo excedido (601s simulacao > 600s)", "tempo")
    # 3 checagens de voo por ponto; os 2 primeiros pontos completam (6 checagens ok); a 7a e o corte do orcamento
    tools = FakeTools(voo=[(True, "", "")] * 6 + [timeout], respostas={"detect_person_in_frame": DET_POS})
    node, _ = _baseline(tools, stop_on_found=False, **GRADE_PROTOCOLO)
    assert node.run() == 4
    assert _detects(tools) == 2
    fim = _final(node)
    assert fim["timeout"] == "tempo" and fim["grade_pontos"] == 24 and fim["grade_pontos_percorridos"] == 2
    assert [a for n, a in tools.chamadas if n == "land"] == [{"force": True}] and "complete_task" not in tools.nomes()
    m = _manifest(node)
    assert m["resultado"]["termino"] == "timeout_tempo" and m["resultado"]["sucesso"] is False and m["valida"] is True


def test_corte_no_laco_registra_tambem_as_confirmacoes_aceitas_ate_ali():
    """O diario promete as confirmacoes no `finished` do corte: o payload de `_abortar` ganhou `grade_confirmacoes` (rodada 2 da #130)."""
    timeout = (False, "timeout_tempo: orcamento de tempo excedido (601s simulacao > 600s)", "tempo")
    tools = FakeTools(voo=[(True, "", "")] * 6 + [timeout], respostas={"detect_person_in_frame": DET_POS})
    node, _ = _baseline(tools, stop_on_found=False, **GRADE_PROTOCOLO)
    assert node.run() == 4
    assert (_final(node)["grade_pontos_percorridos"], _final(node)["grade_confirmacoes"]) == (2, 2)


def test_prazo_vencendo_durante_o_pouso_final_termina_por_tempo_nao_por_complete_task():
    """Borda do item (iii) (rodada 2 da #130, Codex): a ultima consulta ao prazo fica logo apos a ultima inferencia e o `land` espera o modo e mais 1 s. Com o
    prazo vencendo DURANTE o pouso a missao publicava `complete_task` e o manifest saia `termino=complete_task` com `criterio_tempo=fora_do_orcamento`."""
    estourou = (True, "orcamento de tempo excedido (601s simulacao > 600s)")
    tools = FakeTools(respostas={"detect_person_in_frame": DET_POS}, prazo=[estourou])   # so a consulta pos-pouso encontra o prazo vencido
    node, _ = _baseline(tools, stop_on_found=False, **GRADE_PROTOCOLO)
    assert node.run() == 4
    assert _detects(tools) == 24                                              # a grade inteira coube; o prazo venceu so no pouso
    assert [a for n, a in tools.chamadas if n == "land"] == [{}] and "complete_task" not in tools.nomes()
    fim = _final(node)
    assert fim["event"] == "finished" and fim["timeout"] == "tempo" and fim["land_ok"] is True and fim["success"] is False
    assert (fim["grade_pontos"], fim["grade_pontos_percorridos"], fim["grade_confirmacoes"]) == (24, 24, 24)
    m = _manifest(node, t1_sim=601.0)                                         # 601 s simulados: a duracao confirma o corte
    assert m["resultado"]["termino"] == "timeout_tempo"
    assert m["resultado"]["criterio_tempo"] == "fora_do_orcamento" and m["resultado"]["sucesso"] is False and m["valida"] is True


def test_prazo_que_nao_venceu_no_pouso_segue_com_complete_task():
    """Contraprova: sem prazo vencido o desfecho nao muda (pouso normal e `complete_task`, rc 0)."""
    tools = FakeTools(respostas={"detect_person_in_frame": DET_POS}, prazo=[(False, "")])
    node, _ = _baseline(tools, stop_on_found=False, **GRADE_PROTOCOLO)
    assert node.run() == 0
    assert tools.nomes().count("complete_task") == 1
    assert _manifest(node)["resultado"]["termino"] == "complete_task"


def test_o_orcamento_e_os_valores_do_protocolo_nao_mudam():
    """A emenda nao estende o orcamento nem mexe na grade: os padroes da CLI sao os do protocolo."""
    a = _carregar_script().criar_parser().parse_args([])
    assert a.deadline_s == 600.0 and a.alturas == [3.0, 6.0, 9.0] and a.yaw_step == 45.0
    assert len(bl.grade_varredura(a.alturas, a.yaw_step, min_alt_m=a.min_alt, max_alt_m=a.max_alt)) == 24


# ---------------------------------------------------------------- o que a run registra
def test_started_registra_a_regra_de_parada_no_manifest():
    tools = FakeTools(respostas={"detect_person_in_frame": {**DET_POS, "found": False}})
    node, _ = _baseline(tools, stop_on_found=False, alturas=[3.0], yaw_step=90.0)
    node.run()
    started = next(e for e in node.eventos if e["event"] == "started")
    assert started["amostragem"]["baseline_regra_parada"] == bl.REGRA_PARADA_GRADE_COMPLETA
    assert started["grade"]["regra_parada"] == bl.REGRA_PARADA_GRADE_COMPLETA
    assert _manifest(node)["config"]["amostragem"]["baseline_regra_parada"] == "grade_completa"


def test_cli_o_padrao_e_a_grade_completa_e_a_regra_antiga_so_por_opcao():
    parser = _carregar_script().criar_parser()
    assert parser.parse_args([]).stop_on_found is False
    assert parser.parse_args(["--stop-on-found"]).stop_on_found is True
    assert parser.parse_args(["--no-stop-on-found"]).stop_on_found is False      # aceito: nao quebra chamadas antigas
    assert bl.regra_parada(False) == "grade_completa" and bl.regra_parada(True) == "primeira_deteccao"


def _carregar_script():
    pytest.importorskip("rclpy")
    pytest.importorskip("mavros_msgs")
    spec = importlib.util.spec_from_file_location("baseline_varredura", SCRIPT)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


# ---------------------------------------------------------------- rodada 4 da #130: a grade e os pontos percorridos chegam ao MANIFEST
# O `finished` ja levava `grade_pontos_percorridos`, mas o manifest nao: o agregador nao tinha de onde tirar "quantos dos 24 pontos couberam no
# orcamento de 600 s" (a medida que substitui a estimativa de ~78 s do item (iii)) e um manifest forjado nao tinha como ser contrastado com a grade.
GRADE_24 = {"alturas_m": [3.0, 6.0, 9.0], "yaw_step_deg": 45.0, "pontos": 24}


def _grade_do_manifest(node, **kw):
    return _manifest(node, **kw)["config"]["amostragem"].get("baseline_grade")


def test_started_registra_a_grade_efetiva():
    tools = FakeTools(respostas={"detect_person_in_frame": DET_POS})
    node, _ = _baseline(tools, stop_on_found=False, **GRADE_PROTOCOLO)
    node.run()
    started = next(e for e in node.eventos if e["event"] == "started")
    assert started["amostragem"]["baseline_grade"] == GRADE_24            # alturas na ordem da grade, passo de yaw, total de pontos
    assert "pontos_percorridos" not in started["amostragem"]["baseline_grade"]   # so existe no `finished`


def test_manifest_da_grade_completa_registra_a_grade_e_24_de_24():
    tools = FakeTools(respostas={"detect_person_in_frame": DET_POS})
    node, _ = _baseline(tools, stop_on_found=False, **GRADE_PROTOCOLO)
    assert node.run() == 0
    assert _grade_do_manifest(node) == {**GRADE_24, "pontos_percorridos": 24}


def test_manifest_do_corte_por_tempo_registra_quantos_pontos_couberam():
    timeout = (False, "timeout_tempo: orcamento de tempo excedido (601s simulacao > 600s)", "tempo")
    tools = FakeTools(voo=[(True, "", "")] * 6 + [timeout], respostas={"detect_person_in_frame": DET_POS})
    node, _ = _baseline(tools, stop_on_found=False, **GRADE_PROTOCOLO)
    assert node.run() == 4
    assert _grade_do_manifest(node) == {**GRADE_24, "pontos_percorridos": 2}


def test_manifest_do_corte_no_pouso_registra_a_grade_inteira():
    tools = FakeTools(respostas={"detect_person_in_frame": DET_POS}, prazo=[(True, "orcamento de tempo excedido (601s simulacao > 600s)")])
    node, _ = _baseline(tools, stop_on_found=False, **GRADE_PROTOCOLO)
    assert node.run() == 4
    assert _grade_do_manifest(node, t1_sim=601.0) == {**GRADE_24, "pontos_percorridos": 24}


def test_manifest_da_regra_pre_emenda_registra_um_ponto_de_24():
    tools = FakeTools(respostas={"detect_person_in_frame": DET_POS})
    node, _ = _baseline(tools, stop_on_found=True, **GRADE_PROTOCOLO)
    assert node.run() == 0
    assert _grade_do_manifest(node) == {**GRADE_24, "pontos_percorridos": 1}


def test_manifest_da_falha_de_decolagem_registra_zero_pontos_e_e_invalida_por_infra(tmp_path):
    """A decolagem que falha fecha a missao com o `finished` da grade (0 de 24) E com `infra`: `ausente` nao e `zero` para o validador, e `zero` so e aceito em run
    INVALIDA. Pelo GRAVADOR REAL (`RunRecorderCore` -> disco): a rodada 4 afirmava `valida=false` aqui com um manifest montado a mao e o gravador escrevia
    `valida=true` (a seed era pulada no `--retomar` e a exportacao, bloqueada). O cruzamento com o validador e o `--retomar` esta em `test_campanha_caminho_real_130`."""
    tools = FakeTools(respostas={"takeoff": {"ok": False, "error": "sem OFFBOARD"}})
    node, _ = _baseline(tools, stop_on_found=False, **GRADE_PROTOCOLO)
    assert node.run() == 2                                                    # o mesmo caminho dos outros abortos de infraestrutura (`_abortar(..., "infra")`)
    assert _final(node)["grade_pontos"] == 24 and _final(node)["grade_pontos_percorridos"] == 0
    assert _final(node)["infra"].startswith("decolagem falhou: sem OFFBOARD") and tools.nomes() == ["takeoff", "safe_abort"]
    _, m = _gravar_pelo_recorder(tmp_path / "campanha", node)
    assert m["config"]["amostragem"]["baseline_grade"] == {**GRADE_24, "pontos_percorridos": 0}
    assert m["valida"] is False and m["motivo_invalida"].startswith("infra: decolagem falhou: sem OFFBOARD")
    assert m["resultado"]["sucesso"] is False


def test_gravador_nao_inventa_pontos_percorridos_sem_finished_e_preserva_a_reconstrucao():
    from v2_vlm_drone import run_manifest as rm

    started = {"amostragem": {"baseline_grade": dict(GRADE_24)}}
    # sem `grade_pontos_percorridos` no `finished` (ou sem `finished`): o campo nao aparece (nada de 0 por omissao)
    assert rm._campo_amostragem({}, started, {"event": "finished"})["amostragem"]["baseline_grade"] == GRADE_24
    assert rm._campo_amostragem({}, started)["amostragem"]["baseline_grade"] == GRADE_24
    # o valor do `finished` entra como veio (o validador e quem julga o tipo); o `started` nao e alterado
    assert rm._campo_amostragem({}, started, {"grade_pontos_percorridos": "24"})["amostragem"]["baseline_grade"]["pontos_percorridos"] == "24"
    assert "pontos_percorridos" not in started["amostragem"]["baseline_grade"]
    # reconstrucao sem o `finished` preserva o que o manifest anterior ja tinha
    anterior = {"amostragem": {"baseline_grade": {**GRADE_24, "pontos_percorridos": 17}}}
    assert rm._campo_amostragem(anterior, started)["amostragem"]["baseline_grade"] == {**GRADE_24, "pontos_percorridos": 17}
    # e o `finished` da reconstrucao vence o manifest anterior
    assert rm._campo_amostragem(anterior, started, {"grade_pontos_percorridos": 24})["amostragem"]["baseline_grade"]["pontos_percorridos"] == 24


def test_os_padroes_da_cli_sao_a_grade_do_protocolo_que_o_agregador_exige():
    """#130, rodada 5 (menor 3): os DEFAULTS de `baseline_varredura.py` (o que `v2_baseline.sh` entrega sem flag) descrevem exatamente `GRADE_PROTOCOLO_C02`, a grade que o
    validador exige de toda run pos-emenda. Um default que mudasse sem a constante (ou o contrario) reprovaria a campanha inteira so depois de 3 h de GPU."""
    from test_run_manifest import _agregador

    ar = _agregador()
    a = _carregar_script().criar_parser().parse_args([])
    grade = bl.grade_varredura(a.alturas, a.yaw_step, min_alt_m=a.min_alt, max_alt_m=a.max_alt)
    assert bl.descricao_grade(grade, a.yaw_step) == ar.GRADE_PROTOCOLO_C02 == GRADE_24
    assert a.stop_on_found is False and bl.regra_parada(a.stop_on_found) == ar.REGRA_PARADA_GRADE_COMPLETA


def test_condicao_com_agente_nao_ganha_baseline_grade():
    """So a varredura declara a grade: um `started` de agente (sem `baseline_grade`) nao a ganha so porque o `finished` traz o campo."""
    from v2_vlm_drone import run_manifest as rm

    am = rm._campo_amostragem({}, {"amostragem": {"yolo_model": "m.pt"}}, {"grade_pontos_percorridos": 5})
    assert am == {"amostragem": {"yolo_model": "m.pt"}}


# ---------------------------------------------------------------- #127: a prosa sai da politica efetiva
def test_toda_politica_de_postura_tem_descricao_na_prosa():
    """Politica nova sem descricao quebra aqui, em vez de a prosa do manifest dizer o que a run nao fez."""
    assert set(bl.DESCRICAO_POLITICA_POSTURA) == set(POLITICAS_POSTURA_SEM_VLM)
    with pytest.raises(ValueError):
        bl.descricao_politica_postura("politica_que_nao_existe")


@pytest.mark.parametrize("politica", sorted(POLITICAS_POSTURA_SEM_VLM))
def test_resumo_agente_descreve_a_politica_efetiva_e_so_ela(politica, monkeypatch):
    monkeypatch.setattr(ci, "POLITICA_POSTURA_SEM_VLM", politica)
    tools = FakeTools(respostas={"detect_person_in_frame": DET_POS})
    node, _ = _baseline(tools, stop_on_found=False, alturas=[3.0], yaw_step=90.0)
    assert node.run() == 0
    resumo = next(a["summary"] for n, a in tools.chamadas if n == "complete_task")
    assert f"politica de postura {politica}" in resumo
    assert bl.DESCRICAO_POLITICA_POSTURA[politica] in resumo
    assert _manifest(node)["resultado"]["resumo_agente"] == resumo
    outras = set(POLITICAS_POSTURA_SEM_VLM) - {politica}
    for o in outras:                                    # nada da descricao de OUTRA politica
        assert bl.DESCRICAO_POLITICA_POSTURA[o] not in resumo
    if politica == "qualquer_pessoa":                   # a #127: afirmava a politica (b), que nunca rodou
        assert "razao largura/altura" not in resumo and "DEITADA" not in resumo and "deitada" not in resumo


def test_a_prosa_nao_diz_o_que_a_politica_efetiva_nao_faz():
    """Com a politica vigente (a) o texto nunca pode alegar classificacao de postura; falha se alguem reescrever a prosa a mao."""
    assert ci.politica_postura_sem_vlm() == "qualquer_pessoa"
    resumo = bl.resumo_varredura(politica=ci.politica_postura_sem_vlm(), regra=bl.REGRA_PARADA_GRADE_COMPLETA, pontos_total=24,
                                 pontos_percorridos=24, confirmacoes=[{"passo": 7, "altura_m": 3.0, "yaw_deg": 270.0}])
    assert "postura nao avaliada" in resumo and "razao largura/altura" not in resumo
    assert "24/24 pontos" in resumo and "1 confirmacao(oes), a primeira no passo 7 (z=3.0 m, yaw=270.0 graus)" in resumo


def test_o_script_nao_traz_prosa_de_politica_escrita_a_mao():
    """O texto falso da #127 estava escrito literalmente no script. A prosa so pode sair de `baseline.resumo_varredura`."""
    fonte = SCRIPT.read_text(encoding="utf-8")
    for proibido in ("razao largura/altura", "pessoa DEITADA", "postura pela razao"):
        assert proibido not in fonte, f"prosa de politica escrita a mao no script: {proibido!r}"
    assert "resumo_varredura(" in fonte and "politica_postura_sem_vlm()" in fonte
