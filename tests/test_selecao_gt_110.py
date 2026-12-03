"""Selecao DETERMINISTICA do GT no pareamento (issue #110, achado 13 da rodada 3 da #93). Puro, sem ROS.

Sondagens do Codex: com a MESMA sequencia de GT, so a posicao do `tool_result` mudava o desfecho — duplicata identica
depois da janela (`GT(K) -> GT(K+2 s) -> GT(K)`: `verdadeira` virava `nao_verificavel` e `resultado.sucesso` true -> false),
disputa entre chave aproximada e exata (`GT(K-1 ns, vitima) -> GT(K, [])`), recuo de carimbo > 10 s
(`GT(K+11 s) -> GT(K)`) e retencao estourada. A elegibilidade era unica (#109); agora a SELECAO tambem:
`pareamento_gt.selecionar_gt` (exata > aproximada recebida primeiro; mensagem repetida nao substitui a primeira),
aplicada na chegada do GT (quadro pendente) e na consulta ao buffer (quadro registrado depois).

Cada sequencia e rodada com o `tool_result` em TODAS as posicoes, no pareador e no `RunRecorderCore` real ate o
`build_manifest` (classe, `resultado.sucesso` e `t_primeira_verdadeira_s` incluidos).
"""

from __future__ import annotations

import json

import pytest

from test_gt_pareado_gravador import K, NS, PERIODO, POS_TOOL, com_chave, novo
from test_manifest_confirmacao import VITIMA, obs_c02
from test_run_manifest import _com_deteccao
from v2_vlm_drone import pareamento_gt as pg
from v2_vlm_drone import status_events as se

PED = {"prim": "/World/People/p3", "classe": "pedestre", "bbox": [310.0, 300.0, 415.0, 338.0]}
CASADO, EXPIRADO, PERDIDO = se.GT_ESTADO_CASADO, se.GT_ESTADO_EXPIRADO, se.GT_ESTADO_PERDIDO


# ------------------------------------------------------------------ a funcao pura de selecao
def msg(chave, ordem, visto=None, inst=None):
    return pg.MensagemGt(chave, ordem, visto, [VITIMA] if inst is None else inst)


def test_selecionar_gt_exata_vence_aproximada_qualquer_que_seja_a_ordem_de_recepcao():
    esp = 2 * NS
    for ordem in ((msg(K - 1, 0), msg(K, 1)), (msg(K, 0), msg(K - 1, 1))):
        assert pg.selecionar_gt(K, ordem, esp).chave == K


def test_selecionar_gt_entre_aproximadas_vence_a_recebida_primeiro():
    esp = 2 * NS
    a, b = msg(K + 1, 0), msg(K - 2, 1)
    assert pg.selecionar_gt(K, [a, b], esp) is a and pg.selecionar_gt(K, [b, a], esp) is a      # a ordem do iteravel nao importa
    assert pg.selecionar_gt(K, [msg(K + 1, 5), msg(K - 1, 4)], esp).chave == K - 1


def test_selecionar_gt_ignora_inelegiveis_e_devolve_none_sem_nenhuma():
    esp = 2 * NS
    tarde = msg(K, 0, visto=K + esp)                       # a janela ja estava fechada quando ela chegou
    assert pg.selecionar_gt(K, [tarde], esp) is None
    assert pg.selecionar_gt(K, [tarde, msg(K + 2, 1, visto=K + esp - 1)], esp).chave == K + 2   # a elegivel vence a inelegivel exata
    assert pg.selecionar_gt(K, [msg(K + 3, 0)], esp) is None                                    # fora das chaves candidatas
    assert pg.selecionar_gt(K, [], esp) is None


# ------------------------------------------------------------------ o pareador, todas as posicoes do tool_result
def _rodar(gt, pos, chave=K, espera_s=2.0, retencao=pg.RETENCAO_QUADROS_PADRAO):
    """Sequencia de GT fixa; o `tool_result` de `chave` entra na posicao `pos` (0 = antes de todo GT)."""
    p = pg.PareadorGt(espera_s=espera_s, retencao_quadros=retencao)
    for i in range(len(gt) + 1):
        if i == pos:
            p.registrar_quadro(chave)
        if i < len(gt):
            p.on_instancias(*gt[i])
    (q,) = p.fechar_run()
    return q.estado, q.instancias


def _todas(gt, **kw):
    return {pos: _rodar(gt, pos, **kw) for pos in range(len(gt) + 1)}


# nome: (sequencia de GT, espera_s, desfecho esperado em TODAS as posicoes do status)
SEQUENCIAS = {
    # (a) duplicata identica DEPOIS da janela: nao substitui nem invalida o par (sondagem do Codex, espera 2 s)
    "duplicata_apos_o_limite": ([(K, [VITIMA]), (K + 2 * NS, []), (K, [VITIMA])], 2.0, (CASADO, [VITIMA])),
    "duplicata_com_espera_zero": ([(K, [VITIMA]), (K, [VITIMA])], 0.0, (CASADO, [VITIMA])),
    "duplicata_com_conteudo_diferente_vale_a_primeira": ([(K, [VITIMA]), (K, [])], 2.0, (CASADO, [VITIMA])),
    "duplicata_vazia_primeiro": ([(K, []), (K, [VITIMA])], 2.0, (CASADO, [])),
    "duplicata_de_aproximada": ([(K + 1, [VITIMA]), (K + 2 * NS, []), (K + 1, [])], 2.0, (CASADO, [VITIMA])),
    # (b) aproximada x exata: a exata vence em qualquer ordem de chegada (sondagem do Codex)
    "aproximada_antes_da_exata": ([(K - 1, [VITIMA]), (K, [])], 2.0, (CASADO, [])),
    "exata_antes_da_aproximada": ([(K, []), (K - 1, [VITIMA])], 2.0, (CASADO, [])),
    "exatas_conflitantes_vale_a_primeira": ([(K, [VITIMA]), (K, [])], 2.0, (CASADO, [VITIMA])),
    "aproximada_e_exata_com_espera_zero": ([(K - 1, [VITIMA]), (K, [])], 0.0, (CASADO, [])),
    "duas_aproximadas_vale_a_primeira": ([(K + 1, [VITIMA]), (K - 2, [PED])], 2.0, (CASADO, [VITIMA])),
    "so_aproximada_casa_ao_fechar": ([(K + 2, [VITIMA])], 2.0, (CASADO, [VITIMA])),
    "so_aproximada_com_espera_zero": ([(K + 1, [VITIMA])], 0.0, (CASADO, [VITIMA])),
    "aproximada_depois_da_janela_nao_vale": ([(K + 2 * NS, []), (K + 2, [VITIMA])], 2.0, (EXPIRADO, None)),
    # (c) recuo de carimbo > 10 s = reinicio de epoca (o par chega com o fluxo anterior ja alem da janela)
    "reinicio_de_epoca_janela_fechada": ([(K + 11 * NS, []), (K, [VITIMA])], 2.0, (EXPIRADO, None)),
    "reinicio_de_epoca_duplicado": ([(K + 11 * NS, []), (K, [VITIMA]), (K, [VITIMA])], 2.0, (EXPIRADO, None)),
    "reinicio_de_epoca_com_janela_aberta": ([(K + 11 * NS, []), (K, [VITIMA])], 20.0, (CASADO, [VITIMA])),
    "reinicio_de_epoca_seguido_do_fluxo_novo": ([(K + 11 * NS, []), (K, [VITIMA]), (K + PERIODO, [])], 2.0, (EXPIRADO, None)),
    # (e) espera zero
    "espera_zero_so_o_gt_exato": ([(K, [VITIMA])], 0.0, (CASADO, [VITIMA])),
    "espera_zero_gt_depois_do_avanco": ([(K + PERIODO, []), (K, [VITIMA])], 0.0, (EXPIRADO, None)),
    "espera_zero_sem_gt_algum": ([], 0.0, (EXPIRADO, None)),
}


@pytest.mark.parametrize("nome", list(SEQUENCIAS))
def test_o_desfecho_do_pareador_nao_depende_da_posicao_do_tool_result(nome):
    gt, espera_s, esperado = SEQUENCIAS[nome]
    assert _todas(gt, espera_s=espera_s) == dict.fromkeys(range(len(gt) + 1), esperado), nome


def test_duplicata_nao_substitui_o_conteudo_nem_a_elegibilidade_da_primeira():
    p = pg.PareadorGt(espera_s=2.0)
    p.on_instancias(K, [VITIMA])
    p.on_instancias(K + 2 * NS, [])                              # a janela de K fecha
    p.on_instancias(K, [PED])                                    # reenvio tardio, conteudo diferente
    assert p.mensagens == 3
    assert (q := p.registrar_quadro(K)).estado == CASADO and q.instancias == [VITIMA]


def test_resolucao_ao_fechar_a_janela_nao_antecipa_a_aproximada():
    """Com so a aproximada recebida o quadro espera: a exata que chega depois dentro da janela ainda vence."""
    p = pg.PareadorGt(espera_s=2.0)
    p.on_instancias(K + 1, [PED])
    assert p.registrar_quadro(K) is None and p.pendentes == 1
    p.on_instancias(K + PERIODO, [])
    assert p.pendentes == 1                                      # fluxo andou, janela ainda aberta
    p.on_instancias(K, [VITIMA])                                 # a exata chegou
    assert p.pendentes == 0 and p.fechar_run()[0].instancias == [VITIMA]


def test_varios_quadros_pendentes_resolvem_cada_um_pela_propria_janela():
    gt = [(K + 1, [PED]), (K + PERIODO, [VITIMA]), (K, [VITIMA]), (K + 3 * NS, [])]
    esperado = None
    for pos_a in range(len(gt) + 1):
        for pos_b in range(len(gt) + 1):
            p = pg.PareadorGt(espera_s=2.0)
            for i in range(len(gt) + 1):
                if i == pos_a:
                    p.registrar_quadro(K)
                if i == pos_b:
                    p.registrar_quadro(K + PERIODO)
                if i < len(gt):
                    p.on_instancias(*gt[i])
            r = {q.chave_ns: (q.estado, q.instancias) for q in p.fechar_run()}
            esperado = esperado or r
            assert r == esperado, (pos_a, pos_b)
    assert esperado == {K: (CASADO, [VITIMA]), K + PERIODO: (CASADO, [VITIMA])}


# ------------------------------------------------------------------ (d) retencao: fora do buffer = perdido nos dois caminhos
def _seq_retencao(n_depois):
    return [(K, [VITIMA])] + [(K + i * PERIODO, []) for i in range(1, n_depois + 1)]


def test_retencao_estourada_status_dentro_casa_e_status_fora_e_perdido():
    ret = 8
    gt = _seq_retencao(ret)                                     # K + 8 posteriores = 9 carimbos: o 9o expulsa K
    res = _todas(gt, retencao=ret)
    dentro = {pos for pos in res if pos <= ret}                 # ate 8 mensagens recebidas: K ainda retido
    assert all(res[pos] == (CASADO, [VITIMA]) for pos in dentro), res
    assert res[ret + 1] == (PERDIDO, None)                      # depois: o carimbo saiu do buffer
    assert set(res) == dentro | {ret + 1}


def test_retencao_quadro_pendente_cujas_candidatas_saem_do_buffer_vira_perdido_igual_ao_registrado_depois():
    """Janela longa (o quadro ainda esperava), carimbo NUNCA publicado: perdido tanto pendente quanto consultado depois."""
    ret = 4
    ausente = K + PERIODO // 2 + PERIODO                        # entre dois carimbos publicados; ninguem o publica
    gt = [(K + i * PERIODO, []) for i in range(0, 12)]
    res = _todas(gt, chave=ausente, espera_s=1000.0, retencao=ret)
    assert all(v == (PERDIDO, None) for v in res.values()), res


def test_retencao_nao_muda_o_desfecho_enquanto_a_candidata_esta_retida():
    gt = [(K + i * PERIODO, [VITIMA] if i == 3 else []) for i in range(0, 6)]
    res = _todas(gt, chave=K + 3 * PERIODO, retencao=6)
    assert all(v == (CASADO, [VITIMA]) for v in res.values()), res


def test_retencao_default_de_4096_carimbos():
    gt = _seq_retencao(pg.RETENCAO_QUADROS_PADRAO)             # 4097 carimbos distintos
    assert [_rodar(gt, pos)[0] for pos in (0, 1, 2048, 4096)] == [CASADO] * 4
    assert _rodar(gt, 4097) == (PERDIDO, None)


def test_retencao_duplicata_nao_conta_como_carimbo_novo_nem_adianta_o_descarte():
    ret = 3
    gt = [(K, [VITIMA])] + [(K, [VITIMA])] * 10 + [(K + PERIODO, []), (K + 2 * PERIODO, [])]   # so 3 carimbos distintos
    assert all(v == (CASADO, [VITIMA]) for v in _todas(gt, retencao=ret).values())


# ------------------------------------------------------------------ o RunRecorderCore real ate o build_manifest
def _manifest(tmp_path, gt, pos, **kw):
    """Missao pelo gravador real: `gt[:pos]` entram antes do `tool_result` de percepcao e `gt[pos:]` depois (dentro do run)."""
    core = novo(tmp_path, **kw)
    core.on_clock(999.0, 99.0)                                   # /clock sintetico e continuo: so a base `simulacao(/clock)` pontua o tempo
    for i, ev in enumerate(_com_deteccao([com_chave(obs_c02(x=-25.0, y=-20.0, t_sim=1007.07))])):
        core.on_clock(1000.0 + i, 100.0 + i)
        if i == POS_TOOL:
            for g in gt[:pos]:
                core.on_instancias(*g)
        core.on_status({k: v for k, v in ev.items() if not k.startswith("_")}, 100.0 + i, 100.0 + i)
        if i == POS_TOOL:
            for g in gt[pos:]:
                core.on_instancias(*g)
    return json.loads((tmp_path / "c" / "run_001_7" / "manifest.json").read_text(encoding="utf-8"))


def _resumo(m):
    c = m["deteccao"]["confirmacoes"][0]
    return (m["deteccao"]["gt_por_frame"], c["classe"], c["classe_instancia"], c["criterio_classe"], c.get("instancia_prim"),
            m["deteccao"]["verdadeiras"], m["resultado"]["sucesso"], m["resultado"]["t_primeira_verdadeira_s"])


def _contagem(estado, reinicios=0):
    return {"analisados": 1, "casados": estado == CASADO, "perdidos": estado == PERDIDO, "expirados": estado == EXPIRADO,
            "reinicios": reinicios}


def _esperado_no_manifest(estado, instancias, reinicios=0):
    """O que o manifest deve registrar para o desfecho `(estado, instancias)` do pareador (quadro com a caixa da vitima);
    `reinicios` = descartes de epoca por recuo de carimbo na sequencia (#112)."""
    n = {k: int(v) for k, v in _contagem(estado, reinicios).items()}
    if estado == CASADO and instancias == [VITIMA]:
        return (n, "verdadeira", "vitima", "instancia", VITIMA["prim"], 1, True)
    if estado == CASADO and instancias == [PED]:                 # a caixa da vitima sobre um pedestre do GT
        return (n, "falso_positivo", "pedestre", "instancia", PED["prim"], 0, False)
    if estado == CASADO:
        return (n, "falso_positivo", "nenhuma", "instancia", None, 0, False)
    return (n, "nao_verificavel", "sem_gt_por_frame", "projecao", None, 0, False)     # expirado/perdido: projecao (sem contexto)


@pytest.mark.parametrize("nome", list(SEQUENCIAS))
def test_o_manifest_do_gravador_real_nao_depende_da_posicao_do_status(tmp_path, nome):
    gt, espera_s, (estado, instancias) = SEQUENCIAS[nome]
    resumos = {pos: _resumo(_manifest(tmp_path / f"p{pos}", gt, pos, espera_gt_s=espera_s)) for pos in range(len(gt) + 1)}
    assert len(set(map(repr, resumos.values()))) == 1, (nome, resumos)
    r = resumos[0]
    assert r[:7] == _esperado_no_manifest(estado, instancias, int(nome.startswith("reinicio_de_epoca"))), (nome, r)
    assert (r[7] is not None) == (r[1] == "verdadeira")                       # `t_primeira_verdadeira_s` so com verdadeira


def test_sondagem_do_codex_duplicata_apos_o_limite_no_gravador_real(tmp_path):
    """A divergencia reproduzida: `verdadeira`/true/`t_primeira_verdadeira_s` 7,07 contra `nao_verificavel`/false/null."""
    gt = [(K, [VITIMA]), (K + 2 * NS, []), (K, [VITIMA])]
    ms = [_manifest(tmp_path / f"p{pos}", gt, pos) for pos in range(len(gt) + 1)]
    assert {json.dumps(_resumo(m)) for m in ms} == {json.dumps(_resumo(ms[0]))}
    c = ms[-1]["deteccao"]["confirmacoes"][0]                                  # o status por ULTIMO: o caso que expirava
    assert (c["classe"], c["classe_instancia"]) == ("verdadeira", "vitima") and ms[-1]["resultado"]["sucesso"] is True
    assert ms[-1]["resultado"]["t_primeira_verdadeira_s"] is not None


def test_retencao_estourada_no_gravador_real_com_a_retencao_padrao(tmp_path):
    gt = _seq_retencao(pg.RETENCAO_QUADROS_PADRAO)
    por_pos = {pos: _resumo(_manifest(tmp_path / f"p{pos}", gt, pos)) for pos in (0, 1, 2048, 4096, 4097)}
    for pos in (0, 1, 2048, 4096):
        assert por_pos[pos][:7] == _esperado_no_manifest(CASADO, [VITIMA]), pos
    assert por_pos[4097][:7] == _esperado_no_manifest(PERDIDO, None)
    assert por_pos[4097][7] is None and por_pos[0][7] is not None


def test_pareador_e_gravador_concordam_nas_sequencias_embaralhadas(tmp_path):
    """Qualquer permutacao de 3 mensagens (incluindo duplicata, aproximada e avanco) com o status em todas as posicoes:
    o mesmo desfecho no pareador e no manifest do gravador."""
    import itertools

    base = [(K, [VITIMA]), (K - 1, [PED]), (K + 2 * NS, [])]
    for n, gt in enumerate(itertools.permutations(base)):
        gt = list(gt)
        esperado = _rodar(gt, 0)
        for pos in range(len(gt) + 1):
            assert _rodar(gt, pos) == esperado, (gt, pos)
        m = _manifest(tmp_path / f"s{n}", gt, len(gt))                          # status por ultimo (o buffer decide)
        assert _resumo(m)[:7] == _esperado_no_manifest(*esperado), (gt, esperado)
