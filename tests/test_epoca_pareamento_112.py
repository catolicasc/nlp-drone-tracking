"""A missao e a epoca do pareamento quadro <-> GT (issue #112, achado 18 da rodada 4 da #93). Puro, sem ROS.

Sondagem do Codex: no MESMO gravador, a primeira missao alimenta o pareador com `GT(K, vitima)`, o fluxo avanca ate
`K + recuo`, o `/clock` recua entre as missoes e o quadro da segunda usa `GT(K, [])`. Com recuo de 11 s (> `REGRESSAO_RELOGIO_S`)
o reinicio era julgado contra o fluxo anterior; com 5 s o GT novo era tratado como duplicata do antigo. Nos dois casos a
posicao do status mudava classe, `resultado.sucesso` e `t_primeira_verdadeira_s`. Agora `started` de missao nova descarta o
buffer: a segunda missao tem o MESMO desfecho que em um gravador novo, em todas as posicoes do status.

Tambem cobre o recuo do `/clock` DENTRO da missao (`anomalias.recuo_clock`) e o cruzamento com o agregador.
"""

from __future__ import annotations

import json
import sys

import pytest

from test_gt_pareado_gravador import K, NS, PERIODO, POS_TOOL, com_chave, novo
from test_manifest_confirmacao import VITIMA, obs_c02
from test_run_manifest import _agregador, _com_deteccao
from v2_vlm_drone import pareamento_gt as pg
from v2_vlm_drone import status_events as se

import reconstruir_manifest as rec  # noqa: E402  (`scripts/` entra no sys.path ao importar test_gt_pareado_gravador)

RECUOS_S = (5, 11)                          # abaixo e acima de `REGRESSAO_RELOGIO_S` (10 s)


# ------------------------------------------------------------------ o pareador
def test_reiniciar_epoca_descarta_buffer_pendentes_e_desfechos_e_conta():
    p = pg.PareadorGt(espera_s=2.0)
    p.on_instancias(K, [VITIMA])
    p.on_instancias(K + 11 * NS, [])
    p.registrar_quadro(K + 10 * NS)                   # pendente (a janela dele, ate K + 12 s, ainda esta aberta)
    assert p.registrar_quadro(K).estado == se.GT_ESTADO_CASADO and p.pendentes == 1
    p.reiniciar_epoca()
    assert p.pendentes == 0 and p.fechar_run() == []   # nada da epoca anterior sobrou
    p.iniciar_run()
    assert p.registrar_quadro(K) is None               # K nao esta mais no buffer: pendente, nao `casado` pelo GT antigo
    p.on_instancias(K, [])
    assert p.fechar_run()[0].instancias == []          # so vale o GT da epoca nova
    assert p.retirar_reinicios() == 1 and p.retirar_reinicios() == 0   # a leitura zera


def test_recuo_de_carimbo_maior_que_o_limiar_tambem_conta_como_reinicio():
    p = pg.PareadorGt()
    p.on_instancias(K + 11 * NS, [])
    p.on_instancias(K, [VITIMA])                       # recuo de 11 s: o buffer zera
    p.on_instancias(K + PERIODO, [])
    assert p.retirar_reinicios() == 1


def test_recuo_pequeno_de_carimbo_nao_e_reinicio():
    p = pg.PareadorGt()
    p.on_instancias(K + 5 * NS, [])
    p.on_instancias(K, [VITIMA])
    assert p.retirar_reinicios() == 0


def test_contagem_gt_por_frame_so_traz_reinicios_quando_o_gravador_o_mediu():
    assert pg.contagem_gt_por_frame([]) == {"analisados": 0, "casados": 0, "perdidos": 0, "expirados": 0}
    assert pg.contagem_gt_por_frame([], 2) == {"analisados": 0, "casados": 0, "perdidos": 0, "expirados": 0, "reinicios": 2}
    assert set(se.GT_POR_FRAME_CAMPOS) | set(se.GT_POR_FRAME_CAMPOS_ADITIVOS) == set(pg.contagem_gt_por_frame([], 0))


# ------------------------------------------------------------------ o gravador real, duas missoes
def _eventos(mission_id: str, chave=K, **kw) -> list[dict]:
    """Eventos de UMA missao com um `search_for_target` cujo quadro tem carimbo `chave` (todos com `mission_id`: o gravador
    recusa terminal sem identidade com o run identificado aberto)."""
    obs = com_chave(obs_c02(x=-25.0, y=-20.0, t_sim=1007.07), chave)
    ev = _com_deteccao([obs], mission_id=mission_id, **kw)
    for e in ev:
        e.setdefault("mission_id", mission_id)
    return ev


def _rodar_missao(core, mission_id, gt, pos, clock0, *, t_wall0=100.0):
    """Uma missao pelo gravador: `gt[:pos]` entram antes do `tool_result` de percepcao e `gt[pos:]` depois (dentro do run).
    O `/clock` sobe 1 s por evento a partir de `clock0`."""
    for i, ev in enumerate(_eventos(mission_id)):
        core.on_clock(clock0 + i, t_wall0 + i)
        if i == POS_TOOL:
            for g in gt[:pos]:
                core.on_instancias(*g)
        core.on_status({k: v for k, v in ev.items() if not k.startswith("_")}, t_wall0 + i, t_wall0 + i)
        if i == POS_TOOL:
            for g in gt[pos:]:
                core.on_instancias(*g)


def _manifest_n(tmp_path, n):
    (m,) = sorted((tmp_path / "c").glob(f"run_{n:03d}_*"))
    return json.loads((m / "manifest.json").read_text(encoding="utf-8"))


def _desfecho(m):
    """O que a sondagem do Codex comparava: classe, sucesso e TTD (+ criterio e cobertura do GT, sem `reinicios`)."""
    c = m["deteccao"]["confirmacoes"][0]
    gt = {k: v for k, v in m["deteccao"]["gt_por_frame"].items() if k != "reinicios"}
    return (c["classe"], c["classe_instancia"], c["criterio_classe"], m["resultado"]["sucesso"],
            m["resultado"]["t_primeira_verdadeira_s"], gt)


GT_B = [(K, []), (K + PERIODO, [])]                          # missao B: GT vazio no quadro K (ninguem visivel): `falso_positivo`


def _duas_missoes(tmp_path, recuo_s, pos, gt_b=GT_B):
    """Gravador UNICO: missao A (`GT(K, vitima)`, fluxo ate `K + recuo`) e missao B depois do recuo do `/clock`."""
    core = novo(tmp_path)
    core.on_clock(999.0 + recuo_s - 9, 99.0)
    _rodar_missao(core, "A", [(K, [VITIMA])], 0, 1000.0 + recuo_s - 9)
    core.on_instancias(K + recuo_s * NS, [])                 # o fluxo de GT segue ate K + recuo, entre as missoes
    core.on_clock(999.0, 99.0)                               # /clock recua `recuo_s` s entre as missoes
    _rodar_missao(core, "B", gt_b, pos, 1000.0, t_wall0=200.0)
    return _manifest_n(tmp_path, 1), _manifest_n(tmp_path, 2)


def _gravador_novo(tmp_path, pos, gt_b=GT_B):
    """A missao B sozinha, num gravador novo (a referencia)."""
    core = novo(tmp_path)
    core.on_clock(999.0, 99.0)
    _rodar_missao(core, "B", gt_b, pos, 1000.0, t_wall0=200.0)
    return _manifest_n(tmp_path, 1)


@pytest.mark.parametrize("recuo_s", RECUOS_S)
def test_a_segunda_missao_tem_o_mesmo_desfecho_que_em_gravador_novo_em_todas_as_posicoes_do_status(tmp_path, recuo_s):
    ref = {pos: _desfecho(_gravador_novo(tmp_path / f"n{pos}", pos)) for pos in range(len(GT_B) + 1)}
    assert len(set(map(repr, ref.values()))) == 1, ref          # a propria referencia nao depende da posicao
    esperado = ref[0]
    assert esperado[:5] == ("falso_positivo", "nenhuma", "instancia", False, None), esperado   # o GT novo vale, nao o antigo
    for pos in range(len(GT_B) + 1):
        a, b = _duas_missoes(tmp_path / f"r{pos}", recuo_s, pos)
        assert _desfecho(a)[:4] == ("verdadeira", "vitima", "instancia", True) and a["resultado"]["t_primeira_verdadeira_s"] is not None, pos
        assert _desfecho(b) == esperado, (recuo_s, pos, _desfecho(b))
        assert (a["deteccao"]["gt_por_frame"]["reinicios"], b["deteccao"]["gt_por_frame"]["reinicios"]) == (0, 1)


@pytest.mark.parametrize("recuo_s", RECUOS_S)
def test_a_segunda_missao_com_gt_novo_correto_tambem_nao_usa_o_antigo(tmp_path, recuo_s):
    """O inverso: A viu o quadro vazio e B tem a vitima; B nao pode herdar o `[]` de A (nem como 'duplicata')."""
    gt_a_vazio = [(K, [])]
    gt_b = [(K, [VITIMA]), (K + PERIODO, [])]
    for pos in range(len(gt_b) + 1):
        core = novo(tmp_path / f"p{pos}")
        core.on_clock(999.0 + recuo_s - 9, 99.0)
        _rodar_missao(core, "A", gt_a_vazio, 0, 1000.0 + recuo_s - 9)
        core.on_instancias(K + recuo_s * NS, [])
        core.on_clock(999.0, 99.0)
        _rodar_missao(core, "B", gt_b, pos, 1000.0, t_wall0=200.0)
        assert _desfecho(_manifest_n(tmp_path / f"p{pos}", 2)) == _desfecho(_gravador_novo(tmp_path / f"n{pos}", pos, gt_b)), pos


@pytest.mark.parametrize("recuo_s", RECUOS_S)
def test_controle_sem_o_reinicio_a_posicao_do_status_volta_a_mudar_o_desfecho(tmp_path, monkeypatch, recuo_s):
    """Prova de sensibilidade: sem `_reiniciar_epoca_se_missao_nova` (o comportamento anterior) a sondagem do Codex diverge."""
    from v2_vlm_drone.run_recorder_core import RunRecorderCore

    monkeypatch.setattr(RunRecorderCore, "_reiniciar_epoca_se_missao_nova", lambda self, mission_id: None)
    desfechos = {pos: _desfecho(_duas_missoes(tmp_path / f"r{pos}", recuo_s, pos)[1]) for pos in range(len(GT_B) + 1)}
    ref = _desfecho(_gravador_novo(tmp_path / "n", 0))
    assert any(d != ref for d in desfechos.values()), "o teste nao reproduz a divergencia: nao protege nada"


def test_missao_nova_descarta_o_gt_recebido_antes_do_started_e_o_pendente_da_anterior(tmp_path):
    core = novo(tmp_path)
    core.on_clock(999.0, 99.0)
    _rodar_missao(core, "A", [(K, [VITIMA])], 0, 1000.0)
    core.on_instancias(K + PERIODO, [VITIMA])                # GT da epoca de A recebido ANTES do `started` de B
    core.on_clock(999.0, 99.0)
    _rodar_missao(core, "B", [], 0, 1000.0, t_wall0=200.0)  # B nao recebe GT: o de A nao pode casar o quadro K
    b = _manifest_n(tmp_path, 2)
    assert b["deteccao"]["gt_por_frame"] == {"analisados": 1, "casados": 0, "perdidos": 0, "expirados": 1, "reinicios": 1}


def test_started_sem_terminal_da_anterior_tambem_reinicia_a_epoca(tmp_path):
    """A missao A fica aberta (sem `finished`): o `started` de B a encerra de forma sintetica e abre a epoca de B."""
    core = novo(tmp_path)
    core.on_clock(999.0, 99.0)
    for i, ev in enumerate(_eventos("A")[:POS_TOOL + 1]):    # ate o tool_result de percepcao de A, sem terminal
        core.on_clock(1000.0 + i, 100.0 + i)
        core.on_status({k: v for k, v in ev.items() if not k.startswith("_")}, 100.0 + i, 100.0 + i)
    core.on_instancias(K, [VITIMA])
    core.on_clock(999.0, 99.0)
    _rodar_missao(core, "B", [(K, [])], 1, 1000.0, t_wall0=200.0)
    a, b = _manifest_n(tmp_path, 1), _manifest_n(tmp_path, 2)
    assert a["valida"] is False and b["deteccao"]["gt_por_frame"]["reinicios"] == 1
    assert _desfecho(b)[:5] == ("falso_positivo", "nenhuma", "instancia", False, None)


def test_mesma_missao_e_mesmo_agente_nao_reiniciam_a_epoca(tmp_path):
    """Mesmo `mission_id` e nenhum `ready`: o buffer atravessa (o GT logo antes do `started` ainda vale)."""
    core = novo(tmp_path)
    core.on_clock(999.0, 99.0)
    _rodar_missao(core, "A", [], 0, 1000.0)
    core.on_instancias(K, [VITIMA])                          # entre as runs
    _rodar_missao(core, "A", [], 0, 1000.0, t_wall0=200.0)
    assert _manifest_n(tmp_path, 2)["deteccao"]["gt_por_frame"] == {
        "analisados": 1, "casados": 1, "perdidos": 0, "expirados": 0, "reinicios": 0}


def test_ready_de_agente_novo_reinicia_mesmo_com_o_mesmo_mission_id(tmp_path):
    core = novo(tmp_path)
    core.on_clock(999.0, 99.0)
    _rodar_missao(core, "A", [], 0, 1000.0)
    core.on_instancias(K, [VITIMA])
    core.on_status({"event": "ready", "model": "x", "api_base": "", "perception_mode": "hybrid"}, 150.0, 150.0)   # sem run aberto
    _rodar_missao(core, "A", [], 0, 1000.0, t_wall0=200.0)
    assert _manifest_n(tmp_path, 2)["deteccao"]["gt_por_frame"] == {
        "analisados": 1, "casados": 0, "perdidos": 0, "expirados": 1, "reinicios": 1}


def test_primeira_run_do_gravador_nao_descarta_o_gt_recebido_antes_do_started(tmp_path):
    core = novo(tmp_path)
    core.on_clock(999.0, 99.0)
    core.on_status({"event": "ready", "model": "x", "api_base": "", "perception_mode": "hybrid"}, 90.0, 90.0)
    core.on_instancias(K, [VITIMA])
    _rodar_missao(core, "A", [], 0, 1000.0)
    assert _manifest_n(tmp_path, 1)["deteccao"]["gt_por_frame"] == {
        "analisados": 1, "casados": 1, "perdidos": 0, "expirados": 0, "reinicios": 0}


def test_started_sem_mission_id_e_identidade_ambigua_e_reinicia(tmp_path):
    core = novo(tmp_path)
    core.on_clock(999.0, 99.0)
    for n, t_wall0 in enumerate((100.0, 200.0)):
        for i, ev in enumerate(_com_deteccao([com_chave(obs_c02(x=-25.0, y=-20.0, t_sim=1007.07))])):
            core.on_clock(1000.0 + i, t_wall0 + i)
            core.on_status({k: v for k, v in ev.items() if not k.startswith("_")}, t_wall0 + i, t_wall0 + i)
            if n == 0 and i == POS_TOOL:
                core.on_instancias(K, [VITIMA])
    assert _manifest_n(tmp_path, 2)["deteccao"]["gt_por_frame"]["reinicios"] == 1


def test_o_aviso_vai_para_o_log(tmp_path):
    avisos: list[str] = []
    core = novo(tmp_path, log=avisos.append)
    core.on_clock(999.0, 99.0)
    _rodar_missao(core, "A", [], 0, 1000.0)
    _rodar_missao(core, "B", [], 0, 1000.0, t_wall0=200.0)
    assert any("AVISO" in a and "epoca do pareamento GT reiniciada" in a and "'A' -> 'B'" in a for a in avisos), avisos


# ------------------------------------------------------------------ recuo do /clock DENTRO da missao
def _missao_com_clock(tmp_path, clocks):
    """Uma missao; `clocks[i]` = leitura do /clock antes do evento i (None = nao envia)."""
    core = novo(tmp_path)
    core.on_clock(999.0, 99.0)
    for i, ev in enumerate(_eventos("A")):
        if clocks[i] is not None:
            core.on_clock(clocks[i], 100.0 + i)
        core.on_status({k: v for k, v in ev.items() if not k.startswith("_")}, 100.0 + i, 100.0 + i)
    return _manifest_n(tmp_path, 1)


def test_recuo_do_clock_na_mesma_missao_vai_para_anomalias_e_marca_o_clock_regressivo(tmp_path):
    m = _missao_com_clock(tmp_path, [1000.0, 1001.0, 1002.0, 1003.0, 1004.0, 1005.0, 1000.5, 1001.5, 1002.5])
    assert m["anomalias"] == {"recuo_clock": [{"t_antes_s": 1005.0, "t_depois_s": 1000.5}]}
    assert m["config"]["clock"]["regressoes"] == 1 and m["config"]["clock"]["problema"] == "regressivo"
    assert m["valida"] is False and "clock_sim: regressivo" in m["motivo_invalida"]     # a invalidez vem do clock, nao do campo


def test_dois_recuos_ficam_na_ordem_e_run_sem_recuo_traz_lista_vazia(tmp_path):
    m = _missao_com_clock(tmp_path / "a", [1000.0, 1001.0, 998.0, 999.0, 1000.0, 990.0, 991.0, 992.0, 993.0])
    assert m["anomalias"]["recuo_clock"] == [{"t_antes_s": 1001.0, "t_depois_s": 998.0}, {"t_antes_s": 1000.0, "t_depois_s": 990.0}]
    assert m["config"]["clock"]["regressoes"] == 2
    limpa = _missao_com_clock(tmp_path / "b", [1000.0 + i for i in range(9)])
    assert limpa["anomalias"] == {"recuo_clock": []} and limpa["config"]["clock"]["regressoes"] == 0


def test_recuo_entre_missoes_nao_entra_nas_anomalias_da_run(tmp_path):
    a, b = _duas_missoes(tmp_path, 5, 0)
    assert a["anomalias"] == {"recuo_clock": []} and b["anomalias"] == {"recuo_clock": []}
    assert b["config"]["clock"]["regressoes"] == 0 and b["valida"] is True


def test_a_lista_de_recuos_tem_teto_mas_a_contagem_total_nao(tmp_path):
    core = novo(tmp_path)
    core.on_clock(999.0, 99.0)
    eventos = _eventos("A")
    core.on_status({k: v for k, v in eventos[0].items() if not k.startswith("_")}, 100.0, 100.0)
    t = 2000.0
    for n in range(se.RECUO_CLOCK_MAX_REGISTROS + 5):
        core.on_clock(t, 101.0 + n)
        core.on_clock(t - 1.0, 101.5 + n)                     # cada par = um recuo
        t += 0.1
    for ev in eventos[1:]:
        core.on_status({k: v for k, v in ev.items() if not k.startswith("_")}, 300.0, 300.0)
    m = _manifest_n(tmp_path, 1)
    assert len(m["anomalias"]["recuo_clock"]) == se.RECUO_CLOCK_MAX_REGISTROS
    assert m["config"]["clock"]["regressoes"] == se.RECUO_CLOCK_MAX_REGISTROS + 5


# ------------------------------------------------------------------ teste cruzado com o agregador
def test_agregador_espelha_os_nomes_do_escritor():
    ar = _agregador()
    assert ar.GT_POR_FRAME_CAMPOS == se.GT_POR_FRAME_CAMPOS and ar.GT_POR_FRAME_CAMPOS_ADITIVOS == se.GT_POR_FRAME_CAMPOS_ADITIVOS
    assert ar.RECUO_CLOCK_CAMPOS == se.RECUO_CLOCK_CAMPOS


def test_agregador_valida_o_manifest_do_gravador_e_marca_a_run_com_recuo_como_suspeita(tmp_path):
    ar = _agregador()
    _, b = _duas_missoes(tmp_path / "duas", 11, 1)
    assert b["deteccao"]["gt_por_frame"]["reinicios"] == 1
    prob, avisos = ar.validar_aditivos(b)
    assert prob == [] and not any("SUSPEITA" in a for a in avisos), (prob, avisos)    # reinicio por missao nova nao e suspeita
    com_recuo = _missao_com_clock(tmp_path / "recuo", [1000.0, 1001.0, 1002.0, 1003.0, 1004.0, 1005.0, 1000.5, 1001.5, 1002.5])
    prob, avisos = ar.validar_aditivos(com_recuo)
    assert prob == [] and any("SUSPEITA" in a and "1005 -> 1000.5" in a for a in avisos), avisos


def test_agregador_valida_via_cli_e_o_recuo_nao_reprova(tmp_path):
    """`--validar` na campanha: a run com recuo aparece nos avisos (nao reprova o conjunto)."""
    import shutil
    import subprocess

    script = _agregador().__file__
    camp = tmp_path / "camp"
    _missao_com_clock(camp / "x", [1000.0, 1001.0, 1002.0, 1003.0, 1004.0, 1005.0, 1000.5, 1001.5, 1002.5])
    shutil.copytree(camp / "x" / "c", camp / "ok")
    saida = subprocess.run([sys.executable, script, str(camp / "ok"), "--validar"], capture_output=True, text=True)
    assert "SUSPEITA" in saida.stdout and "validacao: OK" in saida.stdout, saida.stdout + saida.stderr


@pytest.mark.parametrize("ruim, trecho", [
    ({"anomalias": []}, "anomalias: nao e objeto"),
    ({"anomalias": {"recuo_clock": {}}}, "esperado lista"),
    ({"anomalias": {"recuo_clock": [{"t_antes_s": 5.0, "t_depois_s": 6.0}]}}, "t_depois_s < t_antes_s"),
    ({"anomalias": {"recuo_clock": [{"t_antes_s": "5", "t_depois_s": 1.0}]}}, "numericos"),
    ({"anomalias": {"recuo_clock": [{"t_antes_s": 5.0}]}}, "numericos"),
])
def test_agregador_reprova_anomalias_malformadas_e_aceita_a_ausencia(ruim, trecho):
    from test_associacao_quadro_102 import _manifesto
    from test_manifest_confirmacao import assoc_quadro

    ar = _agregador()
    m = _manifesto(assoc_quadro())
    assert ar.validar_aditivos(m)[0] == []                       # sem `anomalias` (run anterior a #112): aceito
    prob, _ = ar.validar_aditivos({**m, **ruim})
    assert any(trecho in p for p in prob), prob


def test_agregador_reprova_reinicios_invalido_e_aceita_a_ausencia():
    from test_associacao_quadro_102 import _manifesto
    from test_manifest_confirmacao import assoc_quadro

    ar = _agregador()
    m = _manifesto(assoc_quadro())
    g = dict(m["deteccao"].get("gt_por_frame") or {"analisados": 0, "casados": 0, "perdidos": 0, "expirados": 0})
    for valido in (None, 0, 3):
        mm = json.loads(json.dumps(m))
        mm["deteccao"]["gt_por_frame"] = {**g, **({} if valido is None else {"reinicios": valido})}
        assert ar.validar_aditivos(mm)[0] == [], valido
    for ruim in (-1, 1.5, "1", True):
        mm = json.loads(json.dumps(m))
        mm["deteccao"]["gt_por_frame"] = {**g, "reinicios": ruim}
        assert any("reinicios" in p for p in ar.validar_aditivos(mm)[0]), ruim


# ------------------------------------------------------------------ reconstrucao preserva a telemetria do gravador
def test_reconstrucao_preserva_reinicios_e_recuos_do_manifest_anterior(tmp_path):
    core = novo(tmp_path)
    core.on_clock(999.0, 99.0)
    _rodar_missao(core, "A", [(K, [VITIMA])], 0, 1000.0)
    _rodar_missao(core, "B", [(K, [])], 0, 1000.0, t_wall0=200.0)
    run_b = next((tmp_path / "c").glob("run_002_*"))
    antes = json.loads((run_b / "manifest.json").read_text(encoding="utf-8"))
    depois = rec.reconstruir(run_b)
    assert antes["deteccao"]["gt_por_frame"] == depois["deteccao"]["gt_por_frame"]
    assert depois["deteccao"]["gt_por_frame"]["reinicios"] == 1 and depois["anomalias"] == antes["anomalias"]
    (run_b / "manifest.json").unlink()                           # sem manifest anterior: nao inventa o que so o gravador mede
    sem = rec.reconstruir(run_b, condicao="hibrido")
    assert "reinicios" not in sem["deteccao"]["gt_por_frame"] and "anomalias" not in sem
