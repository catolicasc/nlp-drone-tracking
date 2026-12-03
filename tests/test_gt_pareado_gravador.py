"""GT por instancia casado NO GRAVADOR (issue #104): `RunRecorderCore` + `pareamento_gt` + `build_manifest`, pelo
efeito observavel (manifest e `gt_frames.jsonl`). Puro, sem ROS.

Cobre o achado 1 da revisao da #93: a ordem de chegada (GT antes ou depois do `tool_result`) nao muda a pontuacao do
quadro; GT que nao chega vira `expirado` (projecao, declarado); a cobertura sai em `deteccao.gt_por_frame`.
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))

import reconstruir_manifest as rec  # noqa: E402
from test_manifest_confirmacao import CAIXA, FUNDO_FORA, VITIMA, obs_c02  # noqa: E402
from test_run_manifest import GT, _agregador, _com_deteccao, eventos_sucesso  # noqa: E402
from v2_vlm_drone import cena_dinamica as cd  # noqa: E402
from v2_vlm_drone import status_events as se  # noqa: E402
from v2_vlm_drone.run_recorder_core import (  # noqa: E402
    GT_FRAMES_ARQUIVO, FormatoRunErro, RunRecorderCore, ler_gt_frames,
)

NS = 1_000_000_000
K = 7 * NS + 66_666_667                      # carimbo do quadro analisado
POS_TOOL = 4                                 # indice do tool_result de percepcao em `_com_deteccao`
PERIODO = 66_666_667


def novo(tmp_path, **kw) -> RunRecorderCore:
    config = kw.pop("config", {"terrain": ""})
    return RunRecorderCore(
        campanha_dir=tmp_path / "c", campanha="c", seed=7, condicao="hibrido", config=config, commit="abc",
        carregar_gt=lambda: (GT, tmp_path / "gt.json", ""), **kw,
    )


def com_chave(o: dict, chave: int | None = K) -> dict:
    if chave is not None:
        o[se.INSTANCIAS_CHAVE_NS_CAMPO] = chave
    return o


def missao(tmp_path, observacoes, *, gt=(), quando="depois", **kw):
    """Roda os eventos de uma missao pelo gravador. `gt` = [(carimbo, instancias)]; `quando` = `antes` (GT chega antes do
    `started`), `depois` (logo depois do tool_result de percepcao, ainda dentro do run) ou `nunca`."""
    core = novo(tmp_path, **kw)
    eventos = _com_deteccao(observacoes)
    for i, ev in enumerate(eventos):
        if i == 0 and quando == "antes":
            for chave, inst in gt:
                core.on_instancias(chave, inst)
        core.on_status({k: v for k, v in ev.items() if not k.startswith("_")}, 100.0 + i, 100.0 + i)
        if i == POS_TOOL and quando == "depois":
            for chave, inst in gt:
                core.on_instancias(chave, inst)
    run = tmp_path / "c" / "run_001_7"
    return core, run, json.loads((run / "manifest.json").read_text(encoding="utf-8"))


def conf0(m: dict) -> dict:
    return m["deteccao"]["confirmacoes"][0]


# ------------------------------------------------------------------ achado 1: a ordem de chegada nao muda o criterio
@pytest.mark.parametrize("quando", ["antes", "depois"])
def test_gt_antes_ou_depois_do_tool_result_pontua_o_quadro_pela_instancia(tmp_path, quando):
    _, run, m = missao(tmp_path, [com_chave(obs_c02(x=-25.0, y=-20.0))], gt=[(K, [VITIMA, FUNDO_FORA])], quando=quando)
    c = conf0(m)
    assert (c["classe"], c["classe_instancia"], c["criterio_classe"]) == ("verdadeira", "vitima", "instancia")
    assert c["instancia_prim"] == VITIMA["prim"] and m["deteccao"]["gt_por_frame"] == {
        "analisados": 1, "casados": 1, "perdidos": 0, "expirados": 0, "reinicios": 0}
    assert GT_FRAMES_ARQUIVO in m["arquivos"] and (run / GT_FRAMES_ARQUIVO).is_file()
    assert ler_gt_frames(run / GT_FRAMES_ARQUIVO) == [{"chave_ns": K, "estado": "casado", "instancias": [VITIMA, FUNDO_FORA]}]


def test_as_duas_ordens_dao_o_mesmo_manifest_de_deteccao(tmp_path):
    ms = []
    for quando in ("antes", "depois"):
        _, _, m = missao(tmp_path / quando, [com_chave(obs_c02())], gt=[(K, [VITIMA])], quando=quando)
        ms.append({k: m["deteccao"][k] for k in ("confirmacoes", "verdadeiras", "falsos_positivos", "gt_por_frame")})
    assert ms[0] == ms[1]


def test_gt_que_nao_chega_expira_e_a_confirmacao_e_pontuada_pela_projecao_declarada(tmp_path):
    _, run, m = missao(tmp_path, [com_chave(obs_c02())], quando="nunca")
    c = conf0(m)
    assert (c["classe_instancia"], c["criterio_classe"]) == ("sem_gt_por_frame", "projecao")
    assert m["deteccao"]["gt_por_frame"] == {"analisados": 1, "casados": 0, "perdidos": 0, "expirados": 1, "reinicios": 0}
    assert ler_gt_frames(run / GT_FRAMES_ARQUIVO) == [{"chave_ns": K, "estado": "expirado", "instancias": None}]


def test_gt_vazio_do_quadro_e_valido_caixa_sobre_fundo_nao_vira_sem_gt(tmp_path):
    _, _, m = missao(tmp_path, [com_chave(obs_c02())], gt=[(K, [])])
    c = conf0(m)
    assert (c["classe"], c["classe_instancia"], c["criterio_classe"]) == ("falso_positivo", "nenhuma", "instancia")
    assert m["deteccao"]["gt_por_frame"]["casados"] == 1


def test_expira_pelo_proprio_fluxo_de_gt_com_a_espera_configuravel(tmp_path):
    """GT dos quadros vizinhos chega (o fluxo anda), mas o do quadro analisado nao: expira apos `espera_gt_s` de simulacao."""
    vizinhos = [(K + i * PERIODO, []) for i in range(1, 40)]            # ~2,6 s depois do quadro
    _, _, m = missao(tmp_path / "a", [com_chave(obs_c02())], gt=vizinhos, espera_gt_s=2.0)
    assert m["deteccao"]["gt_por_frame"] == {"analisados": 1, "casados": 0, "perdidos": 0, "expirados": 1, "reinicios": 0}
    # com espera maior que o fluxo recebido, o quadro ainda esperava: expira so no fechamento do run (mesmo desfecho)
    _, _, m2 = missao(tmp_path / "b", [com_chave(obs_c02())], gt=vizinhos, espera_gt_s=30.0)
    assert m2["deteccao"]["gt_por_frame"]["expirados"] == 1


def test_instancias_embutidas_no_tool_result_sao_ignoradas_quando_o_gravador_casou(tmp_path):
    """O manifest le o casamento do gravador, nunca o campo do resultado (um agente antigo/contaminado nao decide)."""
    o = com_chave(obs_c02(instancias=[FUNDO_FORA]))                                  # caixa do GT que NAO cobre a vitima
    _, _, m = missao(tmp_path, [o], gt=[(K, [VITIMA])])
    assert conf0(m)["classe_instancia"] == "vitima" and conf0(m)["instancia_prim"] == VITIMA["prim"]
    _, _, m2 = missao(tmp_path / "sem", [o], quando="nunca")                         # sem casamento: nao herda o embutido
    assert conf0(m2)["classe_instancia"] == "sem_gt_por_frame"


# ------------------------------------------------------------------ cobertura nos quadros realmente analisados
def test_gt_por_frame_conta_casados_expirados_e_sem_carimbo_em_uma_varredura(tmp_path):
    k2, k3 = K + 10 * PERIODO, K + 20 * PERIODO
    obs3 = [com_chave(obs_c02(step=3)), com_chave(obs_c02(step=4), k2), com_chave(obs_c02(step=5), k3), obs_c02(step=6)]
    gt = [(K, [VITIMA]), (k3, [])] + [(k3 + i * PERIODO, []) for i in range(1, 40)]    # k2 nunca publicado; fluxo passa de k2+2 s
    _, run, m = missao(tmp_path, obs3, gt=gt)
    n = m["deteccao"]["gt_por_frame"]
    assert n == {"analisados": 4, "casados": 2, "perdidos": 1, "expirados": 1, "reinicios": 0}
    assert n["analisados"] == n["casados"] + n["perdidos"] + n["expirados"]
    estados = [(q["chave_ns"], q["estado"]) for q in ler_gt_frames(run / GT_FRAMES_ARQUIVO)]
    assert sorted(estados, key=str) == sorted([(K, "casado"), (k2, "expirado"), (k3, "casado"), (None, "perdido")], key=str)


def test_run_sem_percepcao_tem_gt_por_frame_zerado_e_arquivo_vazio(tmp_path):
    core = novo(tmp_path)
    for i, ev in enumerate(eventos_sucesso()):
        if ev["event"] == "tool_result" and ev["tool"] == "search_for_target":
            continue
        core.on_status({k: v for k, v in ev.items() if not k.startswith("_")}, 100.0 + i, 100.0 + i)
    run = tmp_path / "c" / "run_001_7"
    m = json.loads((run / "manifest.json").read_text(encoding="utf-8"))
    assert m["deteccao"]["gt_por_frame"] == dict.fromkeys((*se.GT_POR_FRAME_CAMPOS, *se.GT_POR_FRAME_CAMPOS_ADITIVOS), 0)
    assert (run / GT_FRAMES_ARQUIVO).read_text(encoding="utf-8") == ""


def test_resultado_ok_falso_nao_conta_como_quadro_analisado(tmp_path):
    ev = _com_deteccao([com_chave(obs_c02())])
    ev[POS_TOOL]["result"] = json.dumps({"ok": False, "error": "sem imagem"})
    core = novo(tmp_path)
    for i, e in enumerate(ev):
        core.on_status({k: v for k, v in e.items() if not k.startswith("_")}, 100.0 + i, 100.0 + i)
    m = json.loads((tmp_path / "c" / "run_001_7" / "manifest.json").read_text(encoding="utf-8"))
    assert m["deteccao"]["gt_por_frame"]["analisados"] == 0


def test_gt_que_chega_antes_do_started_vale_para_o_quadro_analisado_logo_depois(tmp_path):
    _, _, m = missao(tmp_path, [com_chave(obs_c02())], gt=[(K, [VITIMA])], quando="antes")
    assert m["deteccao"]["gt_por_frame"]["casados"] == 1


def test_o_run_seguinte_nao_herda_desfechos_do_anterior(tmp_path):
    core = novo(tmp_path)
    for rodada in range(2):
        core.on_instancias(K, [VITIMA])
        for i, ev in enumerate(_com_deteccao([com_chave(obs_c02())])):
            core.on_status({k: v for k, v in ev.items() if not k.startswith("_")}, 100.0 + 50 * rodada + i, 100.0 + 50 * rodada + i)
    for n in (1, 2):
        m = json.loads((tmp_path / "c" / f"run_00{n}_7" / "manifest.json").read_text(encoding="utf-8"))
        assert m["deteccao"]["gt_por_frame"]["analisados"] == 1, n


# ------------------------------------------------------------------ reconstrucao e formato do arquivo
def test_reconstruir_manifest_reproduz_o_casamento_do_gravador(tmp_path):
    _, run, m = missao(tmp_path, [com_chave(obs_c02(x=-25.0, y=-20.0))], gt=[(K, [VITIMA])])
    r = rec.reconstruir(run)
    assert r["deteccao"] == m["deteccao"] and m["deteccao"]["verdadeiras"] == 1            # o mesmo casamento, sem ROS
    assert r["resultado"]["sucesso"] == m["resultado"]["sucesso"]
    assert GT_FRAMES_ARQUIVO in r["arquivos"]


def test_run_anterior_a_104_sem_arquivo_cai_no_instancias_do_tool_result_e_sem_gt_por_frame(tmp_path):
    _, run, _ = missao(tmp_path, [com_chave(obs_c02(instancias=[VITIMA]))], gt=[(K, [FUNDO_FORA])])
    (run / GT_FRAMES_ARQUIVO).unlink()
    m = json.loads((run / "manifest.json").read_text(encoding="utf-8"))
    m["arquivos"] = [a for a in m["arquivos"] if a != GT_FRAMES_ARQUIVO]
    (run / "manifest.json").write_text(json.dumps(m), encoding="utf-8")
    r = rec.reconstruir(run)
    assert "gt_por_frame" not in r["deteccao"] and conf0(r)["classe_instancia"] == "vitima"        # legado: o campo do resultado


@pytest.mark.parametrize("linha,msg", [
    ("nao e json", "JSON invalido"),
    (json.dumps({"chave_ns": 1, "estado": "casado"}), "faltam os campos"),
    (json.dumps({"chave_ns": 1, "estado": "quase", "instancias": None}), "estado/chave invalidos"),
    (json.dumps({"chave_ns": "1", "estado": "expirado", "instancias": None}), "estado/chave invalidos"),
    (json.dumps({"chave_ns": None, "estado": "casado", "instancias": []}), "casado exige"),
    (json.dumps({"chave_ns": 1, "estado": "casado", "instancias": None}), "casado exige"),
])
def test_ler_gt_frames_recusa_linha_fora_do_formato_com_arquivo_e_linha(tmp_path, linha, msg):
    p = tmp_path / GT_FRAMES_ARQUIVO
    p.write_text(json.dumps({"chave_ns": 0, "estado": "expirado", "instancias": None}) + "\n" + linha + "\n", encoding="utf-8")
    with pytest.raises(FormatoRunErro, match=rf"{GT_FRAMES_ARQUIVO}:2: .*{msg}"):
        ler_gt_frames(p)
    assert ler_gt_frames(tmp_path / "nao_existe.jsonl") is None


def test_caixa_valida_e_confirmacao_do_c01_nao_ganham_campos_extras_alem_de_gt_por_frame(tmp_path):
    """Run c01 (confirmacao sem `confirmacao` estruturada, anotador desligado): so ganha o bloco de cobertura."""
    core = novo(tmp_path)
    for i, ev in enumerate(eventos_sucesso()):
        core.on_status({k: v for k, v in ev.items() if not k.startswith("_")}, 100.0 + i, 100.0 + i)
    m = json.loads((tmp_path / "c" / "run_001_7" / "manifest.json").read_text(encoding="utf-8"))
    assert "classe_instancia" not in conf0(m) and m["deteccao"]["gt_por_frame"]["analisados"] == 1
    assert m["deteccao"]["gt_por_frame"]["perdidos"] == 1                               # observacao sem carimbo (agente da c01)


# ------------------------------------------------------------------ agregador (repo pai)
def test_agregador_valida_o_gt_por_frame_do_manifest_gerado(tmp_path):
    ar = _agregador()
    _, _, m = missao(tmp_path, [com_chave(obs_c02())], gt=[(K, [VITIMA])])
    assert ar.validar_aditivos(m)[0] == []
    assert ar.GT_POR_FRAME_CAMPOS == se.GT_POR_FRAME_CAMPOS
    ruim = json.loads(json.dumps(m))
    ruim["deteccao"]["gt_por_frame"]["casados"] = 5            # analisados != soma
    assert any("gt_por_frame" in p for p in ar.validar_aditivos(ruim)[0])
    ruim2 = json.loads(json.dumps(m))
    ruim2["deteccao"]["gt_por_frame"].pop("expirados")
    assert any("gt_por_frame" in p for p in ar.validar_aditivos(ruim2)[0])
    ruim3 = json.loads(json.dumps(m))
    ruim3["deteccao"]["gt_por_frame"]["perdidos"] = -1
    assert any("gt_por_frame" in p for p in ar.validar_aditivos(ruim3)[0])
    ruim4 = json.loads(json.dumps(m))
    ruim4["deteccao"]["gt_por_frame"] = [1, 2]
    assert any("gt_por_frame" in p for p in ar.validar_aditivos(ruim4)[0])


# ------------------------------------------------------------------ parametros do GT por frame no manifest (#107)
def test_manifest_registra_a_espera_do_gt_e_o_topico_assinado_de_fato(tmp_path):
    """`espera_gt_s` decide casado x expirado (instancia x projecao) e o topico pode diferir do `sim.yaml`: ambos no manifest."""
    sim = {"terrain": "", "topico_instancias": "/drone/camera/instances", "amostragem": {"camera_hz": 15, "render_hz": 30}}
    core = novo(tmp_path / "a", espera_gt_s=0.5, topico_instancias="/outro/topico", config=sim)
    for i, ev in enumerate(_com_deteccao([obs_c02()])):
        core.on_status({k: v for k, v in ev.items() if not k.startswith("_")}, 100.0 + i, 100.0 + i)
    m = json.loads((tmp_path / "a" / "c" / "run_001_7" / "manifest.json").read_text(encoding="utf-8"))
    assert m["config"]["amostragem"] == {"camera_hz": 15, "render_hz": 30, "espera_gt_s": 0.5}     # soma, nao substitui o do sim.yaml
    assert m["config"]["topico_instancias"] == "/outro/topico"                                       # o assinado, nao o do sim.yaml
    assert sim["amostragem"] == {"camera_hz": 15, "render_hz": 30}                                   # a config do chamador intacta


def test_manifest_registra_a_espera_padrao_e_mantem_o_topico_do_sim_yaml_sem_override(tmp_path):
    from v2_vlm_drone.pareamento_gt import ESPERA_S_PADRAO

    _, _, m = missao(tmp_path, [obs_c02()], quando="nunca")
    assert m["config"]["amostragem"]["espera_gt_s"] == ESPERA_S_PADRAO == 2.0
    assert "topico_instancias" not in m["config"]          # chamador que nao assina (teste puro) nao inventa topico


@pytest.mark.parametrize("sobreposto,do_sim_yaml,esperado", [
    ("/x/gt", "/drone/camera/instances", "/x/gt"),          # `-p instances_topic:=` vence o sim.yaml
    ("", "/drone/camera/gt", "/drone/camera/gt"),           # sem override: o do sim.yaml efetivo
    ("", None, cd.TOPICO_INSTANCIAS),                       # sim.yaml ilegivel: o padrao (o no avisa no log)
    (None, "", cd.TOPICO_INSTANCIAS),
])
def test_topico_assinado_parametro_vence_sim_yaml_vence_padrao(sobreposto, do_sim_yaml, esperado):
    assert cd.topico_assinado(sobreposto, do_sim_yaml) == esperado


def test_agregador_valida_a_espera_e_o_topico_do_manifest_gerado(tmp_path):
    ar = _agregador()
    assert "espera_gt_s" in ar.AMOSTRAGEM_NUMEROS
    _, _, m = missao(tmp_path, [obs_c02()], quando="nunca", espera_gt_s=1.5, topico_instancias="/drone/camera/instances")
    assert ar.validar_aditivos(m)[0] == []
    for caminho, valor, trecho in (("amostragem", {"espera_gt_s": "2 s"}, "config.amostragem.espera_gt_s"),
                                   ("topico_instancias", 7, "config.topico_instancias"),
                                   ("topico_instancias", "drone/sem_barra", "config.topico_instancias")):
        ruim = json.loads(json.dumps(m))
        ruim["config"][caminho] = valor
        assert any(trecho in p for p in ar.validar_aditivos(ruim)[0]), (caminho, valor)
    antigo = json.loads(json.dumps(m))                     # run anterior a #107: sem os dois campos e aceita
    antigo["config"].pop("topico_instancias")
    antigo["config"]["amostragem"].pop("espera_gt_s")
    assert ar.validar_aditivos(antigo)[0] == []
