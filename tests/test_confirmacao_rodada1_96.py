"""Rodada 1 do Codex em #92 (issue #96): parser conservador, politica por modo, caixas numeradas, carimbos do frame.
As sondagens do revisor viram testes (cada uma falhava antes das correcoes). Puro, sem ROS, exceto onde indicado."""

from __future__ import annotations

import json

import numpy as np
import pytest

from v2_vlm_drone import anotacao_caixas as ac
from v2_vlm_drone import confirmacao_instancia as ci
from v2_vlm_drone import evidence as ev
from test_manifest_confirmacao import assoc_quadro
from v2_vlm_drone import frame_pose as fp
from v2_vlm_drone.postura_caixa import classificar_postura
from v2_vlm_drone.tool_defs import (
    BOX_ORIGEM_VLM, BOX_ORIGEM_YOLO, MOTIVO_BOX_ID_INVALIDO, MOTIVO_CAIXA_INVALIDA, MOTIVO_RESPOSTA_INVALIDA,
    MOTIVO_SEM_VEREDITO_VLM, MOTIVO_VLM_ABSTEVE, MOTIVOS_CONFIRMACAO, POSTURA_LYING,
)

pytestmark = pytest.mark.usefixtures("politica_classificador")    # mecanica do classificador (b); o default (a): test_postura_politica.py

FRAME = (960.0, 540.0)
DEITADA = [300.0, 300.0, 420.0, 340.0]


def det(box, conf=0.8):
    return {"confidence": conf, "bbox_xyxy": list(box)}


def resp(**campos) -> str:
    base = {"posture": "lying", "abstain": False, "box_id": 1}
    return json.dumps({**base, **campos})


def nao_confirma(c, motivo=None):
    assert c.found is False and c.box is None
    if motivo is not None:
        assert c.motivo == motivo, c.motivo


# ================================================================ achado 2: parser conservador
def test_chave_duplicada_abstain_nao_confirma():
    bruto = '{"posture":"lying","box":[0.1,0.2,0.3,0.4],"abstain":true,"abstain":false}'     # sondagem do revisor
    assert ci.extrair_objeto_json(bruto) is None
    c = ci.por_vlm_caixa(bruto, FRAME)
    nao_confirma(c, MOTIVO_RESPOSTA_INVALIDA)
    assert c.abstain is True


def test_abstain_ausente_nao_confirma_nos_dois_adaptadores():
    sem = '{"posture":"lying","box":[0.1,0.2,0.3,0.4]}'                                       # sondagem do revisor
    nao_confirma(ci.por_vlm_caixa(sem, FRAME), MOTIVO_RESPOSTA_INVALIDA)
    nao_confirma(ci.por_vlm_hibrido('{"posture":"lying","box_id":1}', [det(DEITADA)], FRAME), MOTIVO_RESPOSTA_INVALIDA)
    for ruim in ('"false"', "0", "1", "null", "[]"):
        nao_confirma(ci.por_vlm_caixa(f'{{"posture":"lying","box":[0.1,0.2,0.3,0.4],"abstain":{ruim}}}', FRAME),
                     MOTIVO_RESPOSTA_INVALIDA)


@pytest.mark.parametrize("texto", [
    '[{"posture":"lying","abstain":false,"box":[0.1,0.2,0.3,0.4]}]',                         # array de topo (recorte entre chaves)
    'Resposta: [{"posture":"lying","abstain":false,"box":[0.1,0.2,0.3,0.4]}]',
    '{"posture":"lying","abstain":false,"box":[0.1,0.2,0.3,0.4]} {"posture":"standing","abstain":false}',   # dois objetos
    '{"posture":"lying","abstain":false,"box":[0.1,0.2,NaN,0.4]}',                           # constante nao finita
    '{"posture":"lying","abstain":false,"box":[0.1,0.2,Infinity,0.4]}',
    '{"posture":"lying","abstain":false,"box":[0.1,0.2,0.3,0.4]',                            # truncado
    "", "sem json", "null", "[]", "42",
])
def test_formatos_ambiguos_ou_ilegiveis_abstem(texto):
    assert ci.extrair_objeto_json(texto) is None
    c = ci.por_vlm_caixa(texto, FRAME)
    nao_confirma(c, MOTIVO_RESPOSTA_INVALIDA)
    assert c.abstain is True


def test_um_unico_objeto_com_cerca_ou_texto_em_volta_continua_valido():
    objeto = '{"posture":"lying","abstain":false,"box":[0.25,0.5,0.5,0.6]}'
    for texto in (objeto, f"```json\n{objeto}\n```", f"Aqui esta: {objeto} Espero ter ajudado."):
        assert ci.por_vlm_caixa(texto, FRAME).found is True, texto


def test_inteiro_gigante_nao_levanta_overflow_e_abstem():
    gigante = "9" * 310                                                                      # sondagem do revisor (OverflowError)
    c = ci.por_vlm_caixa(f'{{"posture":"lying","abstain":false,"box":[0.1,0.2,{gigante},0.4]}}', FRAME)
    nao_confirma(c, MOTIVO_CAIXA_INVALIDA)
    h = ci.por_vlm_hibrido(resp(), [det([100, 100, 10 ** 310, 200])], FRAME)
    nao_confirma(h, MOTIVO_CAIXA_INVALIDA)
    assert ci.caixa_px_valida([0, 0, 10 ** 310, 5]) is None
    assert classificar_postura([100, 100, 10 ** 310, 200], FRAME)[0] == "unknown"


@pytest.mark.parametrize("caixa", [
    [100, 110, 100, 200],        # largura zero (sondagem do revisor: o ID inteiro confirmava)
    [100, 110, 150, 110],        # altura zero
    [200, 110, 100, 200],        # invertida
    [100, 110, float("nan"), 200],
    [-50, 10, 40, 80],           # fora do quadro (esquerda)
    [900, 10, 1100, 80],         # fora do quadro (direita)
    [100, 500, 150, 700],        # fora do quadro (embaixo)
])
def test_hibrido_valida_a_caixa_do_yolo_selecionada(caixa):
    nao_confirma(ci.por_vlm_hibrido(resp(), [det(caixa)], FRAME), MOTIVO_CAIXA_INVALIDA)


def test_hibrido_valido_e_tolerancia_de_1_px_no_limite():
    assert ci.por_vlm_hibrido(resp(), [det([100, 110, 150, 200])], FRAME).found is True
    assert ci.por_vlm_hibrido(resp(), [det([-0.5, 110, 150, 540.5])], FRAME).found is True      # arredondamento do detector


@pytest.mark.parametrize("box_id", ['"1"', "1.0", "[1]", "true", "0", "2", "-1", "null"])
def test_box_id_so_inteiro_de_1_a_n(box_id):
    c = ci.por_vlm_hibrido(f'{{"posture":"lying","abstain":false,"box_id":{box_id}}}', [det(DEITADA)], FRAME)
    nao_confirma(c)
    assert c.motivo in {MOTIVO_BOX_ID_INVALIDO, "sem_caixa"}


@pytest.mark.parametrize("box", [
    [[0.1, 0.2], [0.3, 0.4]],                 # aninhada
    [240, 270, 480, 324],                     # pixels
    [100, 200, 300, 400],                     # escala 0-1000 sem declaracao: nao converte
    [0.1, 0.2, 1000, 400],
    [0.1, 0.2, 0.3, 1.0001],
])
def test_vlm_only_nao_converte_escala_nem_aceita_formato_ambiguo(box):
    nao_confirma(ci.por_vlm_caixa(json.dumps({"posture": "lying", "abstain": False, "box": box}), FRAME), MOTIVO_CAIXA_INVALIDA)


def test_postura_caixa_fora_do_quadro_nao_decide():
    assert classificar_postura([900, 100, 1100, 140], FRAME)[0] == "unknown"
    assert ci.por_yolo([det([900, 100, 1100, 140])], FRAME).found is False


# ================================================================ achado 6: empate de IoU (funcao pura)
def _inst(prim, classe, bbox):
    return {"prim": prim, "classe": classe, "bbox": bbox}


def test_instancia_da_caixa_empate_entre_classes_nas_duas_permutacoes():
    v, p = _inst("/v", "vitima", DEITADA), _inst("/p", "pedestre", DEITADA)
    for ordem in ([v, p], [p, v]):
        assert ci.instancia_da_caixa(DEITADA, ordem) == ("empate_iou", None, 1.0)
    from v2_vlm_drone.status_events import CLASSES_INSTANCIA
    assert "empate_iou" in CLASSES_INSTANCIA


def test_instancia_da_caixa_empate_abaixo_do_limiar_e_nenhuma_nao_empate():
    meio = [300.0, 300.0, 420.0, 320.0]                                                      # IoU 0,5 com a DEITADA
    abaixo = [300.0, 300.0, 420.0, 319.0]                                                    # IoU < 0,5
    assert ci.instancia_da_caixa(DEITADA, [_inst("/a", "vitima", abaixo), _inst("/b", "pedestre", abaixo)])[0] == "nenhuma"
    assert ci.instancia_da_caixa(DEITADA, [_inst("/a", "vitima", meio), _inst("/b", "pedestre", meio)])[0] == "empate_iou"


@pytest.mark.parametrize("caixa", [None, [], [0, 0, 5, 5, 6], [10, 10, 10, 20], [10, 10, 20, 10], [20, 20, 10, 10],
                                   [0, 0, float("inf"), 5]])
def test_instancia_da_caixa_sem_caixa_valida(caixa):
    assert ci.instancia_da_caixa(caixa, [_inst("/v", "vitima", DEITADA)])[0] == "sem_caixa"


# ================================================================ UNICA regra "confirmacao conta" (adendo do guardiao)
CASOS_CONTA = [
    (dict(found=True, posture="lying", abstain=False, box=DEITADA), True),
    (dict(found=True, posture="lying", abstain=False, box=None), False),                     # o caso do parecer
    (dict(found=True, posture="lying", abstain=False, box=[300, 300, 300, 340]), False),
    (dict(found=True, posture="lying", abstain=False, box=[420, 340, 300, 300]), False),
    (dict(found=True, posture="lying", abstain=False, box=[1, 2, float("nan"), 4]), False),
    (dict(found=True, posture="lying", abstain=False, box=[1, 2, 3]), False),
    (dict(found=True, posture="lying", abstain=False, box=[True, 2, 3, 4]), False),
    (dict(found=True, posture="lying", abstain=False, box=[0, 0, 10 ** 400, 4]), False),
    (dict(found=True, posture="lying", abstain=True, box=DEITADA), False),
    (dict(found=True, posture="lying", box=DEITADA), False),                                  # abstain ausente
    (dict(found=True, posture="lying", abstain="false", box=DEITADA), False),
    (dict(found=True, posture="standing", abstain=False, box=DEITADA), False),
    (dict(found=True, posture="unknown", abstain=False, box=DEITADA), False),
    (dict(found=False, posture="lying", abstain=False, box=DEITADA), False),
    (dict(posture="lying", abstain=False, box=DEITADA), False),                               # found ausente
    (None, False),
    ("lying", False),
]


@pytest.mark.parametrize("conf,conta", CASOS_CONTA)
def test_confirmacao_conta_e_a_mesma_no_nucleo_na_repontuacao_e_no_manifest(conf, conta):
    from v2_vlm_drone import projecao_alvo as pa
    from v2_vlm_drone import run_manifest as rm

    assert ci.confirmacao_conta(conf)[0] is conta
    assert (pa.caixa_escolhida(conf) is not None) is conta
    item = {"confirmacao": conf, "vlm_confirmed": True, "yolo": {"best": {"confidence": 0.9}}}
    if conf is not None and not isinstance(conf, str):
        assert rm.elegibilidade(item, "hybrid", 0.5)[0] is conta


def test_confirmacao_conta_diz_o_motivo():
    assert ci.confirmacao_conta(dict(found=True, posture="lying", abstain=False, box=None)) == (False, ci.NAO_CONTA_SEM_CAIXA)
    assert ci.confirmacao_conta(dict(found=True, posture="standing", abstain=False, box=DEITADA))[1] == ci.NAO_CONTA_POSTURA
    assert ci.confirmacao_conta(dict(found=True, posture="lying", abstain=True, box=DEITADA))[1] == ci.NAO_CONTA_ABSTENCAO
    assert ci.confirmacao_conta(dict(found=False, posture="lying", abstain=False, box=DEITADA))[1] == ci.NAO_CONTA_NAO_ENCONTRADA
    assert ci.confirmacao_conta(dict(found=True, posture="lying", abstain=False, box=DEITADA)) == (True, "")


def test_caixa_px_valida_com_limites_do_quadro():
    assert ci.caixa_px_valida([0, 0, 960, 540], 960, 540) == (0.0, 0.0, 960.0, 540.0)
    assert ci.caixa_px_valida([0, 0, 962, 540], 960, 540) is None
    assert ci.caixa_px_valida([-2, 0, 10, 10], 960, 540) is None
    assert ci.caixa_px_valida([0, 0, 962, 540]) is not None            # sem quadro, so ordem/area/finitude


# ================================================================ politica por perception_mode (adendo do guardiao)
def test_politica_por_modo_declara_fonte_vlm_e_efeito_da_falha():
    y = ci.politica_confirmacao("yolo_only")
    assert (y.fonte_caixa, y.usa_yolo, y.vlm_decide, y.falha_vlm) == (BOX_ORIGEM_YOLO, True, False, None)
    assert ci.politica_confirmacao("yolo_only", vlm_confirma=True).vlm_decide is False        # yolo_only nunca usa o VLM
    h = ci.politica_confirmacao("hybrid")
    assert (h.fonte_caixa, h.usa_yolo, h.vlm_decide, h.falha_vlm) == (BOX_ORIGEM_YOLO, True, True, ci.FALHA_VLM_ABSTENCAO)
    assert ci.politica_confirmacao("hybrid", vlm_confirma=False).vlm_decide is False          # candidata (c02: nao encerra)
    v = ci.politica_confirmacao("vlm_only", vlm_confirma=False)
    assert (v.fonte_caixa, v.usa_yolo, v.vlm_decide, v.falha_vlm) == (BOX_ORIGEM_VLM, False, True, ci.FALHA_VLM_ERRO)
    with pytest.raises(ValueError):
        ci.politica_confirmacao("varredura")


def test_falha_do_vlm_e_abstencao_no_hibrido_e_erro_no_vlm_only():
    a = ci.por_falha_vlm(ci.politica_confirmacao("hybrid"), 2)
    assert (a.found, a.abstain, a.motivo, a.box_origem, a.n_candidatos) == (False, True, MOTIVO_RESPOSTA_INVALIDA, BOX_ORIGEM_YOLO, 2)
    assert ci.por_falha_vlm(ci.politica_confirmacao("vlm_only"), None) is None                # o chamador devolve ok=false
    assert ci.por_falha_vlm(ci.politica_confirmacao("yolo_only"), 1) is None


def test_candidato_sem_veredito_vlm_nao_confirma_e_tem_motivo_proprio():
    c = ci.candidato_sem_veredito_vlm(ci.por_yolo([det(DEITADA)], FRAME))
    assert c.found is False and c.abstain is False and c.motivo == MOTIVO_SEM_VEREDITO_VLM and c.posture == POSTURA_LYING
    assert MOTIVO_SEM_VEREDITO_VLM in MOTIVOS_CONFIRMACAO


# ================================================================ achado 7: rotulos das caixas inteiros e sem colisao
def _glifos_pretos(escala, i):
    return sum(linha.count("1") for ch in str(i) for linha in ac._FONTE[ch]) * escala * escala


def _checa_rotulos(caixas, w=960, h=540, escala=3):
    cinza = np.full((h, w, 3), 128, dtype=np.uint8)
    out = ac.desenhar_caixas_numeradas(cinza, caixas, escala=escala)
    inteiras = [tuple(int(round(float(v))) for v in c) for c in caixas]
    pos = ac.posicoes_dos_rotulos(inteiras, w, h, escala)
    for i, r in enumerate(pos, start=1):
        x, y, larg, alt = r
        assert 0 <= x and 0 <= y and x + larg <= w and y + alt <= h, (i, r)                  # inteiro no quadro
        for j, s in enumerate(pos[:i - 1], start=1):
            assert x + larg <= s[0] or s[0] + s[2] <= x or y + alt <= s[1] or s[1] + s[3] <= y, (i, j)   # sem colisao
        regiao = out[y: y + alt, x: x + larg]
        pretos = int(np.all(regiao == 0, axis=2).sum())
        assert pretos == _glifos_pretos(escala, i), (i, pretos)                                # o digito de CADA caixa esta visivel
    return pos


def test_rotulo_na_borda_direita_fica_inteiro_no_quadro():
    pos = _checa_rotulos([[959, 200, 959 + 1, 260]])                                          # ancorado em x=959 (sondagem do revisor)
    assert pos[0][0] + pos[0][2] <= 960


def test_dois_candidatos_com_a_mesma_ancora_nao_apagam_o_primeiro_id():
    _checa_rotulos([[400, 200, 460, 300], [400, 200, 470, 310]])                              # sondagem do revisor


def test_muitos_candidatos_na_mesma_ancora_e_no_canto_do_quadro():
    _checa_rotulos([[400, 200, 460, 300]] * 12)
    _checa_rotulos([[0, 0, 30, 40], [0, 0, 31, 41], [940, 520, 959, 539], [955, 530, 959, 539], [930, 0, 959, 30]])


def test_numero_de_dois_digitos_cabe_e_nao_colide():
    _checa_rotulos([[100 + 7 * k, 100 + 5 * k, 160 + 7 * k, 200 + 5 * k] for k in range(12)])


def test_caixa_com_coordenada_nao_finita_e_ignorada_sem_deslocar_a_numeracao():
    cinza = np.full((100, 200, 3), 128, dtype=np.uint8)
    out = ac.desenhar_caixas_numeradas(cinza, [[10, 10, 50, 50], [0, 0, float("nan"), 5], [100, 20, 150, 60]])
    assert out.shape == cinza.shape and not np.array_equal(out, cinza)


# ================================================================ achado 5: carimbos de origem, pose e camera do frame
def test_base_do_carimbo():
    assert fp.base_do_carimbo(42.0) == fp.BASE_SIM
    assert fp.base_do_carimbo(1.7e9) == fp.BASE_PAREDE
    for ruim in (None, 0.0, -1.0, float("nan"), float("inf")):
        assert fp.base_do_carimbo(ruim) == fp.BASE_DESCONHECIDA


def test_pose_casada_pelo_carimbo_de_origem_e_nao_pela_ordem_de_recepcao():
    """Sondagem do revisor: pose com carimbo de origem 55 anexada a imagem de carimbo 42."""
    b = fp.PoseBuffer()
    b.add(10.0, 1.0, 0.0, 3.0, 0.0, t_origem=40.0)
    b.add(11.0, 2.0, 0.0, 3.0, 0.0, t_origem=55.0)          # RECEBIDA antes da imagem, mas de origem POSTERIOR ao frame
    amostra, motivo = b.no_frame_origem(42_000_000_000, fp.BASE_SIM, 5_000_000_000)
    assert amostra.x == 1.0 and motivo == ""                 # a de origem 40, nunca a de 55
    amostra, motivo = b.no_frame_origem(30_000_000_000, fp.BASE_SIM, 5_000_000_000)
    assert amostra is None and "anterior ao frame" in motivo
    amostra, motivo = b.no_frame_origem(47_000_000_000, fp.BASE_SIM, 10_000_000_000)
    assert amostra.x == 1.0                                  # a de 55 e posterior ao frame mesmo a 47 s


def test_pose_de_origem_velha_demais_ou_de_outra_base_nao_associa():
    b = fp.PoseBuffer()
    b.add(10.0, 1.0, 0.0, 3.0, 0.0, t_origem=1.7e9)          # MAVROS em tempo de parede
    assert not b.ha_base(fp.BASE_SIM) and b.ha_base(fp.BASE_PAREDE)
    amostra, motivo = b.no_frame_origem(42_000_000_000, fp.BASE_SIM, 1_000_000_000)
    assert amostra is None and "base" in motivo
    b.add(11.0, 2.0, 0.0, 3.0, 0.0, t_origem=40.0)
    amostra, motivo = b.no_frame_origem(42_000_000_000, fp.BASE_SIM, 1_000_000_000)
    assert amostra is None and "2.00s" in motivo


def test_intrinsecos_so_servem_se_casam_com_a_imagem_do_frame():
    intr = {"fonte": "camera_info", "frame_id": "cam", "width": 960, "height": 540, "fx": 824.0, "fy": 824.0, "cx": 480.0, "cy": 270.0}
    assert ev.motivo_intrinsecos_invalidos(intr, 960, 540) == ""
    assert "difere" in ev.motivo_intrinsecos_invalidos(intr, 4, 2)                            # CameraInfo 960x540 x imagem 4x2
    assert "camera_info" in ev.motivo_intrinsecos_invalidos(None, 960, 540)
    assert "desconhecidas" in ev.motivo_intrinsecos_invalidos(intr, None, None)
    assert "focal" in ev.motivo_intrinsecos_invalidos({**intr, "fx": 0.0}, 960, 540)          # CameraInfo() zerado
    assert "focal" in ev.motivo_intrinsecos_invalidos({**intr, "fy": -1.0}, 960, 540)
    assert "nao finitos" in ev.motivo_intrinsecos_invalidos({**intr, "cx": float("nan")}, 960, 540)
    assert "frame_id" in ev.motivo_intrinsecos_invalidos({**intr, "frame_id": " "}, 960, 540)


def test_evidencia_descarta_intrinsecos_de_outro_tamanho_e_diz_o_motivo():
    intr = {"fonte": "camera_info", "frame_id": "cam", "width": 960, "height": 540, "fx": 824.0, "fy": 824.0, "cx": 480.0, "cy": 270.0}
    meta = {"pose": {"x": 0.0, "y": 0.0, "z": 3.0, "quat_xyzw": [0.0, 0.0, 0.0, 1.0]}, "associacao_quadro": assoc_quadro()}
    ok = ev.montar_metadados_evidencia(meta, mission_id="m", intrinsecos=intr, image_wh=(960, 540))
    assert ok["intrinsecos"] == intr and "intrinsecos_motivo" not in ok
    ruim = ev.montar_metadados_evidencia(meta, mission_id="m", intrinsecos=intr, image_wh=(4, 2))
    assert ruim["intrinsecos"] is None and "difere" in ruim["intrinsecos_motivo"]


@pytest.mark.parametrize("q", [[0.0, 0.0, 0.0, 0.0], [0.0, 0.0, 0.0, 2.0], [0.5, 0.5, 0.5, 0.0]])
def test_quaternion_nao_unitario_nao_vira_pose_6dof(q):
    assert ev.pose_6dof_do_frame({"x": 0.0, "y": 0.0, "z": 1.0, "quat_xyzw": q}) is None     # [0,0,0,0] saia preenchido
    assert ev.pose_6dof_do_frame({"x": 0.0, "y": 0.0, "z": 1.0, "quat_xyzw": [0.0, 0.0, 0.0, 1.0]}) is not None


def test_pose_6dof_preserva_associacao_e_carimbos():
    pose = {"x": 0.0, "y": 0.0, "z": 1.0, "quat_xyzw": [0.0, 0.0, 0.0, 1.0], "associacao": "origem", "t_origem_s": 40.0,
            "base_origem": "simulacao", "t_recepcao_mono_s": 10.0, "idade_s": 2.0}
    p6 = ev.pose_6dof_do_frame(pose)
    assert (p6["associacao"], p6["t_origem_s"], p6["base_origem"], p6["t_recepcao_mono_s"]) == ("origem", 40.0, "simulacao", 10.0)
