"""Elegibilidade UNICA do GT no pareamento (issue #109, achado 6 da rodada 2 da #93). Puro, sem ROS.

Sondagem do Codex: com a MESMA sequencia de GT (avanco do fluxo para `K + 2 s`, depois o par `K + 2 ns`), a posicao do
`tool_result` mudava o desfecho: `tool_result -> avanco -> par` = `expirado/nao_verificavel` e `avanco -> par -> tool_result` =
`casado/verdadeira`. A regra agora e uma so (`pareamento_gt.gt_elegivel`), aplicada na entrada do GT e na consulta ao
buffer: o desfecho (e a classe no manifest) depende da sequencia de GT, nunca da posicao do evento de status.
"""

from __future__ import annotations

import itertools
import json

import pytest

from test_gt_pareado_gravador import K, NS, POS_TOOL, com_chave, novo
from test_manifest_confirmacao import VITIMA, obs_c02
from test_run_manifest import _com_deteccao
from v2_vlm_drone import pareamento_gt as pg
from v2_vlm_drone import status_events as se

ESPERA_NS = 2 * NS


# ------------------------------------------------------------------ a regra, isolada
def test_gt_elegivel_exige_chave_candidata_e_janela_aberta_na_chegada():
    q = 10 * NS
    assert pg.gt_elegivel(q, q, None, ESPERA_NS)                                # primeiro GT do fluxo
    assert pg.gt_elegivel(q, q + 2, q + ESPERA_NS - 1, ESPERA_NS)               # fluxo 1 ns antes de fechar a janela
    assert not pg.gt_elegivel(q, q + 2, q + ESPERA_NS, ESPERA_NS)               # fluxo JA alcancou K + espera: janela fechada
    assert not pg.gt_elegivel(q, q + 2, q + 5 * NS, ESPERA_NS)
    assert not pg.gt_elegivel(q, q + 3, None, ESPERA_NS)                        # fora das chaves candidatas (+-2 ns)
    assert pg.gt_elegivel(q, q - 2, q - 1, ESPERA_NS)


# ------------------------------------------------------------------ o pareador: todas as posicoes do tool_result
def _desfecho(gt, pos_tool, chave=K, espera_s=2.0):
    """Sequencia de GT fixa; o `tool_result` do quadro `chave` entra na posicao `pos_tool` (0 = antes de todo GT)."""
    p = pg.PareadorGt(espera_s=espera_s)
    for i in range(len(gt) + 1):
        if i == pos_tool:
            p.registrar_quadro(chave)
        if i < len(gt):
            p.on_instancias(*gt[i])
    (q,) = p.fechar_run()
    return q.estado, q.instancias


def test_sondagem_do_codex_avanco_depois_par_mesmo_desfecho_em_qualquer_posicao_do_tool_result():
    gt = [(K + 2 * NS, []), (K + 2, [VITIMA])]               # avanco do fluxo para K+2 s; GT de K+2 ns chega DEPOIS
    desfechos = {pos: _desfecho(gt, pos) for pos in range(len(gt) + 1)}
    assert desfechos == dict.fromkeys(range(3), (se.GT_ESTADO_EXPIRADO, None)), desfechos


def test_par_dentro_da_janela_casa_em_qualquer_posicao_do_tool_result():
    gt = [(K + 2, [VITIMA]), (K + 2 * NS, [])]               # o par chega ANTES do avanco: a janela estava aberta
    desfechos = {pos: _desfecho(gt, pos) for pos in range(len(gt) + 1)}
    assert desfechos == dict.fromkeys(range(3), (se.GT_ESTADO_CASADO, [VITIMA])), desfechos


@pytest.mark.parametrize("deltas", [(-2, 2 * NS), (0, 2 * NS), (2, 2 * NS), (1, 2 * NS - 1), (1, 3 * NS)])
def test_o_desfecho_so_depende_da_sequencia_de_gt(deltas):
    """Para varias sequencias (par antes/depois do avanco, janela 1 ns antes de fechar, fluxo muito alem) o resultado e o
    mesmo nas tres posicoes do tool_result — e nas duas ordens relativas das duas mensagens, cada uma com o seu."""
    d_par, d_avanco = deltas
    for gt in itertools.permutations([(K + d_par, [VITIMA]), (K + d_avanco, [])]):
        resultados = [_desfecho(list(gt), pos) for pos in range(3)]
        assert resultados[0] == resultados[1] == resultados[2], (gt, resultados)


def test_janela_fecha_no_limite_exato_do_fluxo_medido_no_carimbo_do_gt():
    # o par chega com o fluxo 1 ns ANTES de K+espera: elegivel; com o fluxo exatamente em K+espera: nao.
    dentro = [(K + ESPERA_NS - 1, []), (K + 2, [VITIMA])]
    fora = [(K + ESPERA_NS, []), (K + 2, [VITIMA])]
    assert {_desfecho(dentro, pos)[0] for pos in range(3)} == {se.GT_ESTADO_CASADO}
    assert {_desfecho(fora, pos)[0] for pos in range(3)} == {se.GT_ESTADO_EXPIRADO}


# ------------------------------------------------------------------ o RunRecorderCore real e o build_manifest
def _missao(tmp_path, gt, pos_tool):
    """Roda os eventos de uma missao pelo gravador; os GT entram antes (`gt[:pos_tool]`) e depois (`gt[pos_tool:]`) do
    `tool_result` de percepcao. Devolve o manifest."""
    core = novo(tmp_path)
    eventos = _com_deteccao([com_chave(obs_c02(x=-25.0, y=-20.0))])
    for i, ev in enumerate(eventos):
        if i == POS_TOOL:
            for g in gt[:pos_tool]:
                core.on_instancias(*g)
        core.on_status({k: v for k, v in ev.items() if not k.startswith("_")}, 100.0 + i, 100.0 + i)
        if i == POS_TOOL:
            for g in gt[pos_tool:]:
                core.on_instancias(*g)
    return json.loads((tmp_path / "c" / "run_001_7" / "manifest.json").read_text(encoding="utf-8"))


def _resumo(m):
    c = m["deteccao"]["confirmacoes"][0]
    return (m["deteccao"]["gt_por_frame"], c["classe"], c["classe_instancia"], c["criterio_classe"],
            m["deteccao"]["verdadeiras"], m["resultado"]["sucesso"])


def test_sondagem_do_codex_no_gravador_real_a_classe_do_manifest_nao_depende_da_posicao_do_status(tmp_path):
    gt = [(K + 2 * NS, []), (K + 2, [VITIMA])]
    resumos = [_resumo(_missao(tmp_path / f"p{pos}", gt, pos)) for pos in range(3)]
    assert resumos[0] == resumos[1] == resumos[2], resumos
    gt_por_frame, classe, classe_instancia, criterio, *_ = resumos[0]
    assert gt_por_frame == {"analisados": 1, "casados": 0, "perdidos": 0, "expirados": 1, "reinicios": 0}
    assert (classe_instancia, criterio) == ("sem_gt_por_frame", "projecao") and classe != "verdadeira"


def test_par_dentro_da_janela_pontua_pela_instancia_no_gravador_real_em_qualquer_posicao(tmp_path):
    gt = [(K + 2, [VITIMA]), (K + 2 * NS, [])]
    resumos = [_resumo(_missao(tmp_path / f"p{pos}", gt, pos)) for pos in range(3)]
    assert resumos[0] == resumos[1] == resumos[2], resumos
    assert resumos[0][:4] == ({"analisados": 1, "casados": 1, "perdidos": 0, "expirados": 0, "reinicios": 0}, "verdadeira", "vitima", "instancia")
