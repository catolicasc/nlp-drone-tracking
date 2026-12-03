"""scripts/validar_postura.py (issue #111): metricas, regra do §0, fontes do conjunto, relatorio. O conjunto da c01 que esta em
`runs/` e dado de leitura; o relatorio de `docs/` e a medicao que sustenta a politica efetiva (nao pode ficar velho)."""

from __future__ import annotations

import json
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
sys.path.insert(0, str(ROOT / "ros2_ws" / "src" / "v2_vlm_drone"))

pytest.importorskip("yaml")

import validar_postura as vp  # noqa: E402
from test_postura_caixa import FRAME, INTR, MONTAGEM, caixa_de, pose, prisma  # noqa: E402
from v2_vlm_drone import postura_caixa as pc  # noqa: E402
from v2_vlm_drone.tool_defs import (  # noqa: E402
    POLITICA_POSTURA_CLASSIFICADOR, POLITICA_POSTURA_QUALQUER_PESSOA, POSTURA_LYING, POSTURA_STANDING, POSTURA_UNKNOWN,
)

L, S, U = POSTURA_LYING, POSTURA_STANDING, POSTURA_UNKNOWN
C01 = ROOT / "runs" / "c01_deslizamento"


def met(rotulos, preds):
    return vp.metricas(rotulos, preds)


# ---------------------------------------------------------------- metricas
def test_metricas_acuracia_matriz_recall_e_abstencao():
    m = met([L, L, L, L, S, S, S, S, S, S], [L, L, S, U, S, S, S, S, L, U])
    assert m.n == 10 and m.n_por_classe == {L: 4, S: 6}
    assert m.confusao[L] == {L: 2, S: 1, U: 1} and m.confusao[S] == {L: 1, S: 4, U: 1}
    assert m.acuracia == pytest.approx(0.6) and m.recall == {L: 0.5, S: pytest.approx(4 / 6)}
    assert m.taxa_abstencao == pytest.approx(0.2) and m.acuracia_decidida == pytest.approx(6 / 8)
    assert m.ic[0] < m.acuracia < m.ic[1]


def test_unknown_conta_como_erro_e_classe_vazia_nao_tem_recall():
    m = met([S, S], [U, U])
    assert m.acuracia == 0.0 and m.acuracia_decidida is None and m.recall[L] is None
    vazio = met([], [])
    assert vazio.n == 0 and vazio.taxa_abstencao is None


# ---------------------------------------------------------------- regra do §0
def conjunto(n_l, n_s, erros_l=0, erros_s=0, abst=0):
    rot = [L] * n_l + [S] * n_s
    pred = [L] * (n_l - erros_l) + [S] * erros_l + [S] * (n_s - erros_s - abst) + [L] * erros_s + [U] * abst
    return met(rot, pred)


def test_validada_com_amostras_suficientes_e_90_por_cento_nas_duas_classes():
    d = vp.decidir_politica(conjunto(30, 30, erros_l=3, erros_s=3))        # exatamente 90 % em cada classe e no total
    assert (d.status, d.politica) == (vp.STATUS_VALIDADA, POLITICA_POSTURA_CLASSIFICADOR)


def test_reprovada_abaixo_de_90_cai_na_opcao_a():
    d = vp.decidir_politica(conjunto(30, 30, erros_l=4))                   # recall lying 86,7 %
    assert (d.status, d.politica) == (vp.STATUS_REPROVADA, POLITICA_POSTURA_QUALQUER_PESSOA) and "recall(lying)" in d.motivo
    d = vp.decidir_politica(conjunto(30, 30, abst=4))                      # abstencao conta como erro
    assert d.status == vp.STATUS_REPROVADA and "recall(standing)" in d.motivo


def test_acuracia_agregada_alta_nao_valida_uma_classe_sem_acerto():
    m = conjunto(30, 300, erros_l=30)                                      # 91 % de acuracia total, lying 0 %
    assert m.acuracia > 0.9
    assert vp.decidir_politica(m).status == vp.STATUS_REPROVADA


def test_inconclusiva_sem_amostras_suficientes_vale_a_e_nao_afirma_b():
    d = vp.decidir_politica(conjunto(0, 49, abst=3))                       # a c01: so pedestres
    assert (d.status, d.politica) == (vp.STATUS_INCONCLUSIVA, POLITICA_POSTURA_QUALQUER_PESSOA) and "lying: 0/30" in d.motivo
    assert vp.decidir_politica(conjunto(29, 100)).status == vp.STATUS_INCONCLUSIVA
    assert vp.decidir_politica(conjunto(30, 30)).status == vp.STATUS_VALIDADA


def test_limiar_e_n_minimo_sao_parametros_explicitos():
    assert (vp.LIMIAR_ACURACIA, vp.N_MIN_POR_CLASSE) == (0.90, 30)
    assert vp.decidir_politica(conjunto(30, 30, erros_l=3), limiar=0.95).status == vp.STATUS_REPROVADA
    assert vp.decidir_politica(conjunto(10, 10), n_min=10).status == vp.STATUS_VALIDADA


# ---------------------------------------------------------------- fontes
def test_rotulos_manuais_csv(tmp_path):
    p = tmp_path / "r.csv"
    p.write_text("run,idx_caixa,rotulo,observacao\nrun_1,0,standing,x\nrun_2,3,lying,y\n", encoding="utf-8")
    assert vp.ler_rotulos_manuais(p) == {("run_1", 0): (S, "x"), ("run_2", 3): (L, "y")}
    assert vp.ler_rotulos_manuais(tmp_path / "nao_existe.csv") == {} and vp.ler_rotulos_manuais(None) == {}
    p.write_text("run,idx_caixa,rotulo,observacao\nrun_1,0,sentado,x\n", encoding="utf-8")
    with pytest.raises(ValueError):
        vp.ler_rotulos_manuais(p)


def _linha(rotulo, caixa, run="isaac_1", **extra):
    return json.dumps({"run": run, "condicao": "yolo_only", "caixa": list(caixa), "frame_wh": [960, 540],
                       "pose_6dof": pose(3.0), "intrinsecos": INTR, "rotulo": rotulo, **extra})


def _jsonl_sintetico(tmp_path, n_por_classe=40):
    """Frames sinteticos consistentes (o JSONL que o Isaac produziria): deitadas em 6 azimutes e em pe, varias distancias."""
    linhas = []
    for i in range(400):
        dist, lateral = 6.0 + (i % 5) * 3.0, ((i // 5) % 3 - 1) * 3.0
        comp, larg, alt, az = ((1.8, 0.5, 0.25, (i % 6) * 30.0) if i % 2 == 0 else (0.5, 0.3, 1.75, 0.0))
        caixa = caixa_de(prisma((dist, lateral), comp, larg, alt, az), pose(3.0), MONTAGEM)
        if caixa is None:
            continue
        linhas.append(_linha("vitima" if i % 2 == 0 else "pedestre", caixa, dist_camera_m=dist))
    p = tmp_path / "conjunto.jsonl"
    p.write_text("\n".join(linhas) + "\n", encoding="utf-8")
    return p


def test_conjunto_externo_mapeia_a_classe_da_instancia_e_valida_a_linha(tmp_path):
    p = tmp_path / "c.jsonl"
    p.write_text(_linha("vitima", [300, 300, 420, 340]) + "\n\n" + _linha("pedestre", [500, 200, 540, 300]) + "\n", encoding="utf-8")
    a = vp.carregar_conjunto(p)
    assert [x.rotulo for x in a] == [L, S] and all(x.rotulo_origem == vp.ROTULO_INSTANCIA for x in a)
    for ruim in (_linha("sentado", [1, 2, 30, 40]), _linha("vitima", [1, 2, 3]), _linha("vitima", [10, 10, 5, 20]),
                 json.dumps({"run": "x", "rotulo": "vitima"})):
        p.write_text(ruim + "\n", encoding="utf-8")
        with pytest.raises(ValueError):
            vp.carregar_conjunto(p)


def test_o_script_valida_b_quando_o_conjunto_externo_tem_amostras_e_acerta(tmp_path):
    ctx = vp.executar(C01, ROOT, ROOT / "config" / "sim.yaml", None, _jsonl_sintetico(tmp_path), 3.0, vp.comando_de(Path("c.jsonl")))
    m = ctx["resultado"][vp.VARIANTE_DECISORIA]["metricas"]
    assert m.n_por_classe[L] >= 30 and m.n_por_classe[S] >= 30
    assert ctx["decisao"].status == vp.STATUS_VALIDADA and ctx["decisao"].politica == POLITICA_POSTURA_CLASSIFICADOR
    # a razao pura, na mesma amostra, deixa lying sem decidir/confirmar: a geometria e o que sustenta (b)
    assert ctx["resultado"][vp.VARIANTE_RAZAO]["metricas"].recall[L] < m.recall[L]
    assert vp.montar_relatorio(ctx).startswith("# Validação do classificador de postura")


def test_cobertura_do_detector_conta_vitimas_no_campo_dentro_de_caixa():
    cam, _ = vp.rp.carregar_camera(ROOT / "config" / "sim.yaml")
    montagem = pc.MontagemCamera(cam.pitch_down_deg, cam.offset_corpo)
    p = {"x": 0.0, "y": 0.0, "z": 5.0, "yaw_deg": 0.0}
    intr = vp._intrinsecos(cam)
    px = pc.pixel_do_ponto((10.0, 0.0, vp.ALTURA_CORPO_DEITADO_M), p, intr, montagem)
    dentro = (px[0] - 20, px[1] - 20, px[0] + 20, px[1] + 20)
    quadros = [{"pose": p, "pose_medida": True, "caixas": [dentro], "vitimas": [(10.0, 0.0, 0.0)]},      # coberta
               {"pose": p, "pose_medida": True, "caixas": [], "vitimas": [(10.0, 0.0, 0.0)]},            # no campo, sem caixa
               {"pose": p, "pose_medida": True, "caixas": [dentro], "vitimas": [(-30.0, 0.0, 0.0)]},     # atras da camera
               {"pose": None, "pose_medida": False, "caixas": [], "vitimas": [(10.0, 0.0, 0.0)]}]       # sem pose: nao conta
    assert vp.cobertura_detector(quadros, cam, montagem) == {
        "quadros_analisados": 4, "quadros_com_vitima_no_campo": 2, "vitimas_no_campo": 2, "vitimas_dentro_de_caixa_yolo": 1}


def test_varredura_sintetica_nao_troca_classes_e_a_razao_perde_lying_que_a_geometria_acerta():
    cam, _ = vp.rp.carregar_camera(ROOT / "config" / "sim.yaml")
    r = vp.varredura_sintetica(cam, pc.MontagemCamera(cam.pitch_down_deg, cam.offset_corpo))
    geo, razao = r[vp.VARIANTE_GEO_PLANO], r[vp.VARIANTE_RAZAO]
    assert geo[L][S] == 0 and geo[S][L] == 0 and razao[S][L] == 0
    assert geo[L][L] > razao[L][L] and razao[L][S] > 0          # a razao troca lying -> standing; a geometria nao
    assert geo[S][S] == sum(geo[S].values())


# ---------------------------------------------------------------- a c01 e a medicao que sustenta a politica
@pytest.mark.skipif(not (C01 / "evidencias" / "indice.csv").is_file(), reason="runs/c01_deslizamento sem evidencias")
def test_c01_o_conjunto_nao_tem_lying_confiavel_e_o_detector_quase_nao_cobre_as_vitimas():
    ctx = vp.executar(C01, ROOT, ROOT / "config" / "sim.yaml", ROOT / vp.ARQ_ROTULOS, None, 3.0, vp.comando_de(None))
    m = ctx["resultado"][vp.VARIANTE_DECISORIA]["metricas"]
    assert m.n == 49 and m.n_por_classe == {L: 0, S: 49}                    # as 4 caixas "lying" por projecao eram pedestres
    assert ctx["decisao"].status == vp.STATUS_INCONCLUSIVA and ctx["decisao"].politica == POLITICA_POSTURA_QUALQUER_PESSOA
    cob = ctx["cobertura"]
    assert cob["vitimas_dentro_de_caixa_yolo"] <= 2 < cob["vitimas_no_campo"] and cob["vitimas_no_campo"] >= 20
    sem = vp.executar(C01, ROOT, ROOT / "config" / "sim.yaml", None, None, 3.0, vp.comando_de(None))   # sem as correcoes manuais
    assert sem["resultado"][vp.VARIANTE_DECISORIA]["metricas"].n_por_classe[L] == 4


@pytest.mark.skipif(not (C01 / "evidencias" / "indice.csv").is_file(), reason="runs/c01_deslizamento sem evidencias")
def test_os_docs_gravados_sao_exatamente_o_que_o_script_produz_hoje():
    """`docs/validacao_postura.{md,json}` nao ficam velhos: mudou o classificador, os dados ou o script = regravar
    (`python3 scripts/validar_postura.py`) e commitar; a constante da politica depende disso."""
    ctx = vp.executar(C01, ROOT, ROOT / "config" / "sim.yaml", ROOT / vp.ARQ_ROTULOS, None, 3.0, vp.comando_de(None))
    assert json.loads((ROOT / vp.ARQ_JSON).read_text(encoding="utf-8")) == json.loads(json.dumps(vp.para_json(ctx)))
    assert (ROOT / vp.ARQ_MD).read_text(encoding="utf-8") == vp.montar_relatorio(ctx)


def test_estratos_por_condicao_borda_e_distancia():
    a = [vp.Amostra("t", "r", "yolo_only", 0, (100.0, 100.0, 140.0, 200.0), FRAME, pose(), INTR, S, "t", None, {"dist_camera_m": 4.0}),
         vp.Amostra("t", "r", "hibrido", 1, (0.0, 100.0, 40.0, 200.0), FRAME, pose(), INTR, S, "t", None, {"dist_camera_m": 20.0})]
    est = vp.estratos(a, [S, U])
    assert est["condicao"]["yolo_only"] == {"n": 1, "acertos": 1, "unknown": 0}
    assert est["condicao"]["hibrido"] == {"n": 1, "acertos": 0, "unknown": 1}
    assert est["borda"] == {"cortada": {"n": 1, "acertos": 0, "unknown": 1}, "inteira": {"n": 1, "acertos": 1, "unknown": 0}}
    assert est["distancia_camera"]["0-6 m"]["n"] == 1 and est["distancia_camera"][">= 12 m"]["n"] == 1


def test_predizer_usa_a_razao_ou_a_geometria_conforme_a_variante():
    caixa = caixa_de(prisma((6.0, 0.0), 1.8, 0.5, 0.25, 0.0), pose(3.0), pc.MontagemCamera(25.0))
    a = vp.Amostra("t", "r", "c", 0, caixa, FRAME, pose(3.0), INTR, L, "t")
    assert vp.predizer(a, vp.VARIANTE_RAZAO, pc.MontagemCamera(25.0))[0] == S              # a razao erra a deitada na visada
    assert vp.predizer(a, vp.VARIANTE_GEO_PLANO, pc.MontagemCamera(25.0))[0] == L
    assert vp.predizer(a, vp.VARIANTE_GEO_TERRENO, pc.MontagemCamera(25.0))[0] == L        # sem heightmap: plano
    assert MONTAGEM  # (importado para o mesmo modelo de camera dos outros testes)
