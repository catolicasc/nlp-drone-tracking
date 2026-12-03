"""postura_caixa (issue #111): classificador de postura da caixa — razao largura/altura sem pose, geometria com pose 6-DoF e
intrinsecos do quadro. Puro, sem ROS. Os casos geometricos sao SINTETICOS: pessoas (prismas) projetadas pelo proprio modelo
de camera (`pixel_do_ponto`), entao provam consistencia do classificador com o modelo e os limites dele (nao validade: isso e
`scripts/validar_postura.py`)."""

from __future__ import annotations

import ast
import inspect
import math
from pathlib import Path

import pytest

from v2_vlm_drone import confirmacao_instancia as ci
from v2_vlm_drone import frame_pose as fp
from v2_vlm_drone import postura_caixa as pc
from v2_vlm_drone import projecao_alvo as pa
from v2_vlm_drone.tool_defs import (
    POSTURA_GEO_INTRINSECOS_INVALIDOS, POSTURA_GEO_POSE_INVALIDA, POSTURA_GEO_POSE_NAO_ASSOCIADA, POSTURA_GEO_SEM_INTERSECAO,
    POSTURA_GEO_SEM_INTRINSECOS, POSTURA_GEO_SEM_MONTAGEM, POSTURA_GEO_SEM_POSE, POSTURA_LYING, POSTURA_MOTIVO_CAIXA_CORTADA,
    POSTURA_MOTIVO_CAIXA_INVALIDA, POSTURA_MOTIVO_GEOMETRIA, POSTURA_MOTIVO_GEOMETRIA_AMBIGUA, POSTURA_MOTIVO_RAZAO,
    POSTURA_MOTIVO_RAZAO_AMBIGUA, POSTURA_STANDING, POSTURA_UNKNOWN, POSTURAS,
)

ROOT = Path(__file__).resolve().parents[1]
FRAME = (960.0, 540.0)
INTR = {"width": 960, "height": 540, "fx": 824.6242, "fy": 824.7773, "cx": 480.0, "cy": 270.0}
MONTAGEM = pc.MontagemCamera(25.0, (0.18, 0.0, -0.01))
MONTAGEM_SIMPLES = pc.MontagemCamera(25.0)


def pose(z=5.0, yaw=0.0, **extra):
    return {"x": 0.0, "y": 0.0, "z": z, "yaw_deg": yaw, **extra}


def prisma(centro, comprimento, largura, altura, azimute_deg):
    """Os 8 cantos de um prisma sobre o solo (z de 0 a `altura`), comprimento a `azimute_deg` do eixo x do mundo."""
    a = math.radians(azimute_deg)
    ex, ey = math.cos(a), math.sin(a)
    return [(centro[0] + sc * comprimento * ex - sl * largura * ey, centro[1] + sc * comprimento * ey + sl * largura * ex, z)
            for sc in (-0.5, 0.5) for sl in (-0.5, 0.5) for z in (0.0, altura)]


def caixa_de(cantos, p, montagem=MONTAGEM):
    """bbox dos cantos projetados (None se algum fica atras da camera ou o quadro corta a caixa)."""
    pxs = [pc.pixel_do_ponto(c, p, INTR, montagem) for c in cantos]
    if any(x is None for x in pxs):
        return None
    b = (min(x[0] for x in pxs), min(x[1] for x in pxs), max(x[0] for x in pxs), max(x[1] for x in pxs))
    return b if b[0] > 2 and b[1] > 2 and b[2] < FRAME[0] - 2 and b[3] < FRAME[1] - 2 else None


def em_pe(dist, lateral=0.0, p=None):
    return caixa_de(prisma((dist, lateral), 0.5, 0.3, 1.75, 0.0), p or pose())


def deitada(dist, azimute, lateral=0.0, p=None):
    return caixa_de(prisma((dist, lateral), 1.8, 0.5, 0.25, azimute), p or pose())


def classifica(box, p=None, **kw):
    return pc.classificar_postura(box, FRAME, p or pose(), INTR, montagem=kw.pop("montagem", MONTAGEM), **kw)


# ---------------------------------------------------------------- razao (sem pose): a regra de antes, com limiares nomeados
DEITADA_R = [300.0, 300.0, 420.0, 340.0]    # 120 x 40: r = 3,0
EM_PE_R = [500.0, 200.0, 540.0, 300.0]      # 40 x 100: r = 0,4
AMBIGUA_R = [100.0, 100.0, 150.0, 150.0]    # 50 x 50: r = 1,0


def test_razao_classifica_e_devolve_postura_confianca_e_motivo():
    assert pc.classificar_postura(DEITADA_R, FRAME)[::2] == (POSTURA_LYING, POSTURA_MOTIVO_RAZAO)
    assert pc.classificar_postura(EM_PE_R, FRAME)[::2] == (POSTURA_STANDING, POSTURA_MOTIVO_RAZAO)
    assert pc.classificar_postura(AMBIGUA_R, FRAME) == (POSTURA_UNKNOWN, 0.0, POSTURA_MOTIVO_RAZAO_AMBIGUA)
    for box in (DEITADA_R, EM_PE_R, AMBIGUA_R):
        postura, conf, _ = pc.classificar_postura(box, FRAME)
        assert postura in POSTURAS and 0.0 <= conf <= 1.0


def test_razao_limiares_nomeados_e_inclusivos():
    assert (pc.RAZAO_DEITADA_MIN, pc.RAZAO_EM_PE_MAX) == (1.2, 0.8)
    assert pc.classificar_postura([100, 100, 220, 200], FRAME)[0] == POSTURA_LYING        # r = 1,2 exato
    assert pc.classificar_postura([100, 100, 180, 200], FRAME)[0] == POSTURA_STANDING     # r = 0,8 exato
    assert pc.classificar_postura([100, 100, 219, 200], FRAME)[0] == POSTURA_UNKNOWN      # r = 1,19
    assert pc.classificar_postura([100, 100, 181, 200], FRAME)[0] == POSTURA_UNKNOWN      # r = 0,81


def test_razao_confianca_cresce_com_a_margem_e_satura():
    c = [pc.classificar_postura([100, 100, 100 + 10 * r, 110], FRAME)[1] for r in (1.2, 1.5, 2.4, 9.0)]
    assert c[0] == pytest.approx(0.5) and c == sorted(c) and c[-1] == 1.0
    e = [pc.classificar_postura([100, 100, 100 + 10 * r, 110], FRAME)[1] for r in (0.8, 0.6, 0.4, 0.1)]
    assert e[0] == pytest.approx(0.5) and e == sorted(e) and e[-1] > 0.9


def test_razao_caixa_cortada_pela_borda_nao_decide():
    assert pc.classificar_postura([300, 480, 480, 540], FRAME) == (POSTURA_UNKNOWN, 0.0, POSTURA_MOTIVO_CAIXA_CORTADA)
    assert pc.classificar_postura([0, 200, 40, 300], FRAME) == (POSTURA_UNKNOWN, 0.0, POSTURA_MOTIVO_CAIXA_CORTADA)
    assert pc.classificar_postura([300, 480, 480, 540], None)[0] == POSTURA_LYING         # sem o quadro, razao pura


@pytest.mark.parametrize("box", [[0, 0, 0, 0], [10, 10, 5, 20], [1, 2, 3], [1, 2, float("nan"), 4], None, "x",
                                 [900, 100, 1100, 140], [100, 100, 10 ** 310, 200], [True, 1, 5, 9]])
def test_caixa_invalida_ou_fora_do_quadro_e_unknown_sem_excecao(box):
    assert pc.classificar_postura(box, FRAME) == (POSTURA_UNKNOWN, 0.0, POSTURA_MOTIVO_CAIXA_INVALIDA)
    assert classifica(box)[::2] == (POSTURA_UNKNOWN, POSTURA_MOTIVO_CAIXA_INVALIDA)


# ---------------------------------------------------------------- geometria: ida e volta com o modelo de camera
def test_pixel_do_ponto_e_o_inverso_do_raio_e_confere_com_a_projecao_alvo():
    cam = pa.camera_de_sim_cfg({"width": 960, "height": 540, "focal_length_mm": 18.0, "horizontal_aperture_mm": 20.955,
                                "vertical_aperture_mm": 11.785, "position": [0.18, 0.0, -0.01], "pitch_down_deg": 25.0})
    for yaw in (0.0, 37.0, -120.0):
        p = pose(4.2, yaw)
        for u, v in ((100.0, 80.0), (480.0, 270.0), (850.0, 500.0)):
            origem, direcao = pa.raio_do_pixel(cam, p, u, v)
            ponto = tuple(origem[i] + 7.3 * direcao[i] for i in range(3))
            intr = {"width": cam.width, "height": cam.height, "fx": cam.fx, "fy": cam.fy, "cx": cam.cx, "cy": cam.cy}
            ud, vd, zc = pc.pixel_do_ponto(ponto, p, intr, MONTAGEM)
            assert (ud, vd) == pytest.approx((u, v), abs=1e-6) and zc > 0
    assert pc.pixel_do_ponto((-5.0, 0.0, 1.0), pose(), INTR, MONTAGEM) is None          # atras da camera


def test_quaternion_de_yaw_equivale_ao_yaw_e_a_orientacao_6dof_muda_a_geometria():
    yaw = 40.0
    q_yaw = [0.0, 0.0, math.sin(math.radians(yaw) / 2), math.cos(math.radians(yaw) / 2)]
    ponto = (6.0, 3.0, 0.0)
    por_yaw = pc.pixel_do_ponto(ponto, pose(yaw=yaw), INTR, MONTAGEM)
    por_quat = pc.pixel_do_ponto(ponto, {"x": 0.0, "y": 0.0, "z": 5.0, "quat_xyzw": q_yaw}, INTR, MONTAGEM)
    assert por_yaw == pytest.approx(por_quat, abs=1e-9)
    # arfagem de 10 graus (nariz para baixo) desloca o ponto no quadro: a pose 6-DoF NAO e so yaw
    a = math.radians(10.0) / 2
    q_arfagem = [0.0, math.sin(a), 0.0, math.cos(a)]
    inclinado = pc.pixel_do_ponto((10.0, 0.0, 0.0), {"x": 0.0, "y": 0.0, "z": 5.0, "quat_xyzw": q_arfagem}, INTR, MONTAGEM)
    nivelado = pc.pixel_do_ponto((10.0, 0.0, 0.0), pose(), INTR, MONTAGEM)
    assert inclinado[1] < nivelado[1] - 100.0


def test_pessoa_em_pe_e_deitada_em_varias_vistas_sao_classificadas_pela_geometria():
    # em pe, de varias distancias e posicoes laterais
    n = 0
    for dist in (8.0, 12.0, 20.0, 30.0):
        for lateral in (-4.0, 0.0, 4.0):
            box = em_pe(dist, lateral)
            if box is None:         # fora do quadro nesta posicao
                continue
            n += 1
            assert classifica(box)[0] == POSTURA_STANDING, (dist, lateral)
    assert n >= 8
    # deitada: radial (cabeca no sentido da visada), diagonal e lateral
    for dist in (6.0, 12.0, 20.0):
        for azimute in (0.0, 45.0, 90.0, 135.0):
            box = deitada(dist, azimute, p=pose(3.0))
            assert box is not None and classifica(box, pose(3.0))[0] == POSTURA_LYING, (dist, azimute)


def test_a_razao_erra_onde_a_geometria_acerta_deitada_na_direcao_da_visada():
    # o achado 4 do Codex em #92: com a camera inclinada, uma pessoa deitada ALONGADA NA VISADA vira uma caixa estreita
    box = deitada(6.0, 0.0, p=pose(3.0))
    r = box[2] - box[0], box[3] - box[1]
    assert r[0] / r[1] < pc.RAZAO_EM_PE_MAX                                    # a razao diz "em pe"
    assert pc.classificar_postura(box, FRAME)[0] == POSTURA_STANDING
    postura, conf, motivo = classifica(box, pose(3.0))
    assert (postura, motivo) == (POSTURA_LYING, POSTURA_MOTIVO_GEOMETRIA) and conf > 0.5


def test_varredura_sintetica_nao_troca_as_classes_e_acerta_o_que_decide():
    trocas, lying_ok, lying_n, em_pe_ok, em_pe_n = [], 0, 0, 0, 0
    for z in (3.0, 5.0, 8.0):
        p = pose(z)
        for dist in (6.0, 9.0, 12.0, 16.0, 20.0, 30.0):
            for lateral in (-4.0, 0.0, 4.0):
                b = em_pe(dist, lateral, p)
                if b is not None:
                    em_pe_n += 1
                    r = classifica(b, p)[0]
                    em_pe_ok += r == POSTURA_STANDING
                    if r == POSTURA_LYING:
                        trocas.append(("em_pe", z, dist, lateral))
                for az in (0.0, 30.0, 60.0, 90.0, 120.0, 150.0):
                    b = deitada(dist, az, lateral, p)
                    if b is not None:
                        lying_n += 1
                        r = classifica(b, p)[0]
                        lying_ok += r == POSTURA_LYING
                        if r == POSTURA_STANDING:
                            trocas.append(("deitada", z, dist, lateral, az))
    assert trocas == []                       # nunca troca lying <-> standing dentro do modelo
    assert em_pe_n > 30 and em_pe_ok / em_pe_n > 0.95
    assert lying_n > 100 and lying_ok / lying_n > 0.8      # o resto e abstencao (vista rasante/ingreme ambigua), nunca troca


def test_o_que_a_geometria_nao_distingue_vira_unknown_nao_chute():
    # ingreme e perto (camera alta, pessoa em pe a 6 m): um corpo deitado radial tem a mesma caixa -> abstem-se
    p = pose(8.0)
    box = em_pe(6.0, 0.0, p)
    if box is not None:
        assert classifica(box, p)[0] in (POSTURA_UNKNOWN, POSTURA_STANDING)
    # crianca/pessoa agachada (h entre 0,8 e 1,2 m, extensao pequena) nao e confirmada como deitada
    pequena = caixa_de(prisma((9.0, 0.0), 0.4, 0.3, 1.0, 0.0), pose(4.0))
    assert classifica(pequena, pose(4.0))[0] != POSTURA_LYING


def test_caixa_cortada_embaixo_ou_em_cima_nunca_vira_lying_pela_geometria():
    # o pe (ou a cabeca) fora do quadro falsifica h e s: uma pessoa em pe cortada em cima parece curta e rasa
    box = pc.classificar_postura([440.0, 0.0, 520.0, 150.0], FRAME, pose(3.0), INTR, montagem=MONTAGEM)
    assert box[0] != POSTURA_LYING
    for caixa in ([440.0, 400.0, 520.0, 540.0], [440.0, 0.0, 520.0, 120.0]):
        assert classifica(caixa, pose(3.0))[0] != POSTURA_LYING


def test_caixa_cortada_em_cima_so_e_standing_se_nao_cabe_um_corpo_deitado_e_a_razao_e_de_pe():
    p = pose(5.0)
    # a cabeca sai pelo topo, longe: h subestimada, mas s grande demais para um corpo deitado e razao <= 0,8
    box = [470.0, 0.5, 495.0, 60.0]
    assert classifica(box, p)[0] == POSTURA_STANDING
    # caixa larga demais para UMA pessoa em pe (largura lateral > LARGURA_PE_MAX_M) -> unknown
    medidas = pc.medidas_geometricas([440.0, 0.5, 540.0, 60.0], FRAME, p, INTR, montagem=MONTAGEM)
    assert medidas[2] > pc.LARGURA_PE_MAX_M
    assert classifica([440.0, 0.5, 540.0, 60.0], p)[0] == POSTURA_UNKNOWN


# ---------------------------------------------------------------- reserva: geometria pedida e inutilizavel -> razao com detalhe
@pytest.mark.parametrize("kwargs,detalhe", [
    ({"p": None}, POSTURA_GEO_SEM_POSE),
    ({"pose_6dof": pose(), "intrinsecos": None}, POSTURA_GEO_SEM_INTRINSECOS),
    ({"pose_6dof": pose(), "intrinsecos": INTR, "montagem": None}, POSTURA_GEO_SEM_MONTAGEM),
    ({"pose_6dof": {"x": float("nan"), "y": 0.0, "z": 5.0, "yaw_deg": 0.0}, "intrinsecos": INTR}, POSTURA_GEO_POSE_INVALIDA),
    ({"pose_6dof": {"x": 0.0, "y": 0.0, "z": 5.0}, "intrinsecos": INTR}, POSTURA_GEO_POSE_INVALIDA),    # sem quaternion nem yaw
    ({"pose_6dof": pose(quat_xyzw=[0.0, 0.0, 0.0, 0.0]), "intrinsecos": INTR}, POSTURA_GEO_POSE_INVALIDA),  # nao unitario
    ({"pose_6dof": pose(associacao=fp.ASSOCIACAO_RECEPCAO), "intrinsecos": INTR}, POSTURA_GEO_POSE_NAO_ASSOCIADA),
    ({"pose_6dof": pose(), "intrinsecos": {**INTR, "width": 640}}, POSTURA_GEO_INTRINSECOS_INVALIDOS),   # outra imagem
    ({"pose_6dof": pose(), "intrinsecos": {**INTR, "fx": 0.0}}, POSTURA_GEO_INTRINSECOS_INVALIDOS),
    ({"pose_6dof": pose(), "intrinsecos": {**INTR, "cx": float("inf")}}, POSTURA_GEO_INTRINSECOS_INVALIDOS),
    ({"pose_6dof": pose(), "intrinsecos": {"fx": 800.0}}, POSTURA_GEO_INTRINSECOS_INVALIDOS),
])
def test_geometria_inutilizavel_cai_na_razao_e_diz_por_que(kwargs, detalhe):
    kw = {"pose_6dof": pose(), "intrinsecos": INTR, "montagem": MONTAGEM, **kwargs}
    if "p" in kw:
        kw.pop("p")
        kw["pose_6dof"] = None
    postura, conf, motivo = pc.classificar_postura(EM_PE_R, FRAME, kw["pose_6dof"], kw["intrinsecos"], montagem=kw["montagem"])
    assert (postura, motivo) == (POSTURA_STANDING, f"{POSTURA_MOTIVO_RAZAO}|{detalhe}") and conf > 0.5


def test_pe_que_nao_cai_no_solo_cai_na_razao_com_o_motivo():
    # camera quase horizontal e caixa acima do horizonte: o raio do pe nao encontra o solo
    p = pose(5.0)
    quase_horizontal = pc.MontagemCamera(-30.0)       # apontada para CIMA
    postura, _, motivo = pc.classificar_postura(EM_PE_R, FRAME, p, INTR, montagem=quase_horizontal)
    assert motivo == f"{POSTURA_MOTIVO_RAZAO}|{POSTURA_GEO_SEM_INTERSECAO}" and postura == POSTURA_STANDING


def test_quadro_desconhecido_usa_o_tamanho_dos_intrinsecos():
    box = em_pe(12.0)
    assert pc.classificar_postura(box, None, pose(), INTR, montagem=MONTAGEM)[0] == POSTURA_STANDING


# ---------------------------------------------------------------- solo: plano deslocado e terreno injetado
def test_a_referencia_do_solo_importa_e_a_resposta_acompanha_a_pose():
    box = em_pe(12.0)
    # o mesmo mundo deslocado 100 m em z (pose e solo): mesma resposta
    deslocada = pose(105.0)
    assert pc.classificar_postura(box, FRAME, deslocada, INTR, montagem=MONTAGEM, z_solo_m=100.0)[0] == POSTURA_STANDING
    assert pc.medidas_geometricas(box, FRAME, deslocada, INTR, montagem=MONTAGEM, z_solo_m=100.0) == pytest.approx(
        pc.medidas_geometricas(box, FRAME, pose(), INTR, montagem=MONTAGEM))
    # solo errado (drone "enterrado"): sem intersecao -> razao
    assert "sem_intersecao_solo" in pc.classificar_postura(box, FRAME, pose(), INTR, montagem=MONTAGEM, z_solo_m=9.0)[2]


def test_intersecta_solo_injetado_equivale_ao_plano_e_acompanha_a_rampa():
    box = em_pe(12.0)
    plano = lambda o, d: None if d[2] >= 0 else tuple(o[i] + d[i] * (-o[2] / d[2]) for i in range(3))   # noqa: E731
    assert pc.medidas_geometricas(box, FRAME, pose(), INTR, montagem=MONTAGEM, intersecta_solo=plano) == pytest.approx(
        pc.medidas_geometricas(box, FRAME, pose(), INTR, montagem=MONTAGEM))

    def rampa(o, d, subida=0.0):           # solo z = 0,1 * x (terreno inclinado) por bisseccao
        t0, t1 = 0.0, 200.0
        f = lambda t: o[2] + d[2] * t - 0.1 * (o[0] + d[0] * t)   # noqa: E731
        if f(t0) <= 0 or f(t1) > 0:
            return None
        for _ in range(60):
            m = (t0 + t1) / 2
            t0, t1 = (m, t1) if f(m) > 0 else (t0, m)
        return tuple(o[i] + d[i] * t1 for i in range(3))

    # a rampa muda a altura equivalente de uma MESMA caixa: o classificador usa o solo informado
    assert pc.medidas_geometricas(box, FRAME, pose(), INTR, montagem=MONTAGEM, intersecta_solo=rampa)[0] != pytest.approx(
        pc.medidas_geometricas(box, FRAME, pose(), INTR, montagem=MONTAGEM)[0], abs=0.05)


# ---------------------------------------------------------------- constantes e paridades
def test_constantes_paridade_com_os_modulos_irmaos():
    assert pc.ALTURA_PE_MIN_M == pa.ALTURA_EM_PE_MIN_M
    assert pc.FRACAO_BORDA == pa.FRACAO_BORDA
    assert pc.ASSOCIACAO_ORIGEM == fp.ASSOCIACAO_ORIGEM
    assert pc.ALCANCE_PLANO_M == pa.ALCANCE_MAX_M
    assert pc.EXTENSAO_DEITADA_MIN_M < pc.EXTENSAO_DEITADA_MAX_M and pc.ESPESSURA_DEITADA_M > 0


def test_quat_norma_tol_igual_ao_da_evidencia():
    pytest.importorskip("sensor_msgs")
    from v2_vlm_drone import evidence

    assert pc.QUAT_NORMA_TOL == evidence.QUAT_NORMA_TOL


def test_o_pitch_padrao_e_o_do_sim_yaml():
    yaml = pytest.importorskip("yaml")
    cfg = yaml.safe_load((ROOT / "config" / "sim.yaml").read_text(encoding="utf-8"))
    assert pc.CAMERA_PITCH_DOWN_DEG_PADRAO == cfg["sensors"]["camera"]["pitch_down_deg"]


def test_caixa_px_valida_e_unica_e_reexportada_por_confirmacao_instancia():
    assert ci.caixa_px_valida is pc.caixa_px_valida
    assert pc.caixa_px_valida([1, 2, 30, 40], 960, 540) == (1.0, 2.0, 30.0, 40.0)
    assert pc.caixa_px_valida([-5, 2, 30, 40], 960, 540) is None                  # fora do quadro (> 1 px)
    assert pc.caixa_px_valida([1, 2, 30, 40.0], 960, 30) is None


# ---------------------------------------------------------------- isolamento do GT por instancia (R8)
NOMES_PROIBIDOS = ("instancias", "instancias_chave_ns", "INSTANCIAS_CAMPO", "INSTANCIAS_CHAVE_NS_CAMPO", "CAMPOS_SO_GRAVADOR",
                   "gt_frames", "ground_truth", "cena_dinamica", "status_events", "pareamento_gt", "instancia")


def _nomes(arvore: ast.AST) -> set[str]:
    out: set[str] = set()
    for n in ast.walk(arvore):
        if isinstance(n, ast.Name):
            out.add(n.id)
        elif isinstance(n, ast.Attribute):
            out.add(n.attr)
        elif isinstance(n, ast.arg):
            out.add(n.arg)
        elif isinstance(n, (ast.Import, ast.ImportFrom)):
            out.update(a.name.split(".")[-1] for a in n.names)
            out.add((getattr(n, "module", None) or "").split(".")[-1])
    return out


def test_postura_caixa_nao_importa_nem_recebe_o_gt_por_instancia():
    arvore = ast.parse((ROOT / "ros2_ws" / "src" / "v2_vlm_drone" / "v2_vlm_drone" / "postura_caixa.py").read_text(encoding="utf-8"))
    assert _nomes(arvore) & set(NOMES_PROIBIDOS) == set()
    # so o vocabulario de postura entra de tool_defs (nada de contratos do GT)
    importados = {n.module for n in ast.walk(arvore) if isinstance(n, ast.ImportFrom)}
    assert importados <= {"__future__", "math", "dataclasses", "typing", "tool_defs"}


def test_assinaturas_do_classificador_e_do_por_yolo_nao_tem_instancias():
    for fn in (pc.classificar_postura, pc.medidas_geometricas, ci.por_yolo):
        params = set(inspect.signature(fn).parameters)
        assert not any("instancia" in p or "gt" == p or p.startswith("gt_") for p in params), (fn.__name__, params)


def test_por_yolo_nao_le_instancias_pelo_corpo():
    fonte = (ROOT / "ros2_ws" / "src" / "v2_vlm_drone" / "v2_vlm_drone" / "confirmacao_instancia.py").read_text(encoding="utf-8")
    por_yolo = next(n for n in ast.walk(ast.parse(fonte)) if isinstance(n, ast.FunctionDef) and n.name == "por_yolo")
    assert _nomes(por_yolo) & set(NOMES_PROIBIDOS) == set()


def test_postura_caixa_e_nucleo_puro_sem_ros_nem_detector():
    arvore = ast.parse((ROOT / "ros2_ws" / "src" / "v2_vlm_drone" / "v2_vlm_drone" / "postura_caixa.py").read_text(encoding="utf-8"))
    raizes = {n.module.split(".")[0] for n in ast.walk(arvore) if isinstance(n, ast.ImportFrom) and n.module}
    raizes |= {a.name.split(".")[0] for n in ast.walk(arvore) if isinstance(n, ast.Import) for a in n.names}
    assert raizes.isdisjoint({"rclpy", "cv2", "ultralytics", "sensor_msgs", "numpy", "omni", "pxr"})
