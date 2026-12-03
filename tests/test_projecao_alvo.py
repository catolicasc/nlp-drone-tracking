"""projecao_alvo (issue #84): pinhole + raio pelo pe da caixa + interseccao com o heightmap. Puro, sem ROS."""

from __future__ import annotations

import math
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2_ws" / "src" / "v2_vlm_drone"))
sys.path.insert(0, str(ROOT / "apps" / "isaac_app" / "standalone"))

from v2_vlm_drone import projecao_alvo as pa  # noqa: E402

CAMERA_SIM = {"width": 960, "height": 540, "focal_length_mm": 18.0, "horizontal_aperture_mm": 20.955,
              "vertical_aperture_mm": 11.785, "position": [0.18, 0.0, -0.01], "pitch_down_deg": 25.0}


def _plano(z: float = 0.0, nx: int = 41, ny: int = 41, x0: float = -20.0, y0: float = -20.0, step: float = 1.0) -> dict:
    return {"x0": x0, "y0": y0, "step": step, "nx": nx, "ny": ny, "z": [z] * (nx * ny)}


@pytest.fixture()
def cam() -> pa.CameraPinhole:
    return pa.camera_de_sim_cfg(CAMERA_SIM)


def _pose(x=0.0, y=0.0, z=3.0, yaw=0.0) -> dict:
    return {"x": x, "y": y, "z": z, "yaw_deg": yaw}


# ------------------------------------------------------------------ intrinsecos
def test_intrinsecos_do_sim_yaml(cam):
    assert (cam.width, cam.height) == (960, 540)
    assert cam.fx == pytest.approx(18.0 / 20.955 * 960)      # ~824,7 px
    assert cam.fy == pytest.approx(18.0 / 11.785 * 540)      # ~824,8 px: pixel quadrado
    assert (cam.cx, cam.cy) == (480.0, 270.0)
    assert cam.offset_corpo == (0.18, 0.0, -0.01) and cam.pitch_down_deg == 25.0


@pytest.mark.parametrize("chave", ["width", "focal_length_mm", "position", "pitch_down_deg"])
def test_camera_sem_chave_falha_explicita(chave):
    cfg = {k: v for k, v in CAMERA_SIM.items() if k != chave}
    with pytest.raises(ValueError, match=chave):
        pa.camera_de_sim_cfg(cfg)


def test_camera_com_valor_invalido_falha():
    with pytest.raises(ValueError):
        pa.camera_de_sim_cfg({**CAMERA_SIM, "focal_length_mm": 0})
    with pytest.raises(ValueError):
        pa.camera_de_sim_cfg({**CAMERA_SIM, "position": [0.0, 0.0]})


# ----------------------------------------------------------------------- raio
def test_centro_do_quadro_aponta_na_direcao_do_pitch(cam):
    origem, d = pa.raio_do_pixel(cam, _pose(), cam.cx, cam.cy)
    p = math.radians(25.0)
    assert d == pytest.approx((math.cos(p), 0.0, -math.sin(p)))
    assert origem == pytest.approx((0.18, 0.0, 2.99))          # drone + deslocamento da lente no corpo


def test_yaw_gira_direcao_e_deslocamento_da_lente(cam):
    origem, d = pa.raio_do_pixel(cam, _pose(yaw=90.0), cam.cx, cam.cy)
    p = math.radians(25.0)
    assert d == pytest.approx((0.0, math.cos(p), -math.sin(p)), abs=1e-9)      # frente = +y
    assert origem == pytest.approx((0.0, 0.18, 2.99), abs=1e-9)


def test_direita_da_imagem_e_a_direita_do_drone(cam):
    _, d = pa.raio_do_pixel(cam, _pose(yaw=0.0), cam.cx + 200, cam.cy)
    assert d[1] < 0        # yaw 0 olha +x; a direita do drone e -y (ENU)
    _, e = pa.raio_do_pixel(cam, _pose(yaw=0.0), cam.cx - 200, cam.cy)
    assert e[1] > 0


def test_pixel_mais_baixo_olha_mais_para_baixo(cam):
    _, alto = pa.raio_do_pixel(cam, _pose(), cam.cx, 100)
    _, baixo = pa.raio_do_pixel(cam, _pose(), cam.cx, 500)
    assert baixo[2] < alto[2]


def test_direcao_e_unitaria(cam):
    _, d = pa.raio_do_pixel(cam, _pose(yaw=37.0), 123.0, 456.0)
    assert math.sqrt(sum(c * c for c in d)) == pytest.approx(1.0)


# ------------------------------------------------------------------ interseccao
def test_terreno_plano_centro_da_caixa_cai_na_vertical_do_pitch(cam):
    # centro do quadro, drone a 3 m, lente a 2,99 m: alcance horizontal = 2,99 / tan(25 graus) a partir da lente
    pt = pa.projetar_pixel(cam, _pose(z=3.0), cam.cx, cam.cy, _plano(0.0))
    esperado_x = 0.18 + 2.99 / math.tan(math.radians(25.0))
    assert pt == pytest.approx((esperado_x, 0.0, 0.0), abs=2e-3)


def test_caixa_usa_o_pe_centro_inferior(cam):
    caixa = [cam.cx - 40, 100.0, cam.cx + 40, cam.cy]       # pe = (cx, cy)
    assert pa.pe_da_caixa(caixa) == (cam.cx, cam.cy)
    a = pa.projetar_caixa(cam, _pose(), caixa, _plano())
    b = pa.projetar_pixel(cam, _pose(), cam.cx, cam.cy, _plano())
    assert a == pytest.approx(b)


def test_caixa_na_borda_direita_desvia_para_o_lado_direito_do_drone(cam):
    pt = pa.projetar_pixel(cam, _pose(yaw=0.0), cam.width - 1, cam.cy, _plano())
    assert pt is not None and pt[1] < -1.0 and pt[0] > 0.0
    esq = pa.projetar_pixel(cam, _pose(yaw=0.0), 0.0, cam.cy, _plano())
    assert esq[1] == pytest.approx(-pt[1], abs=0.2)           # simetrico (ponto principal no centro)


def test_yaw_leva_o_ponto_junto(cam):
    a = pa.projetar_pixel(cam, _pose(yaw=0.0), cam.cx, cam.cy, _plano())
    b = pa.projetar_pixel(cam, _pose(yaw=90.0), cam.cx, cam.cy, _plano())
    assert b[0] == pytest.approx(0.0, abs=2e-3) and b[1] == pytest.approx(a[0], abs=2e-3)


def test_translacao_do_drone_translada_o_ponto(cam):
    a = pa.projetar_pixel(cam, _pose(), cam.cx, cam.cy, _plano(0.0, nx=81, ny=81, x0=-40, y0=-40))
    b = pa.projetar_pixel(cam, _pose(x=5.0, y=-2.0), cam.cx, cam.cy, _plano(0.0, nx=81, ny=81, x0=-40, y0=-40))
    assert (b[0] - a[0], b[1] - a[1]) == pytest.approx((5.0, -2.0), abs=2e-3)


def test_raio_para_o_ceu_nao_intersecta():
    # pitch 5 graus com semi-FOV vertical ~18 graus: a borda superior do quadro olha ~13 graus ACIMA do horizonte
    cam = pa.camera_de_sim_cfg({**CAMERA_SIM, "pitch_down_deg": 5.0})
    assert pa.projetar_pixel(cam, _pose(), cam.cx, 0.0, _plano()) is None
    assert pa.projetar_pixel(cam, _pose(), cam.cx, cam.height - 1.0, _plano()) is not None


def test_raio_alem_do_alcance_nao_intersecta(cam):
    # a borda superior com pitch 25 desce 6,9 graus: de 30 m de altura toca o solo a ~248 m, alem dos 200 m da camera
    assert pa.projetar_pixel(cam, _pose(z=30.0), cam.cx, 0.0, _plano(nx=801, ny=801, x0=-400.0, y0=-400.0)) is None


def test_raio_que_sai_da_grade_nao_intersecta(cam):
    pequeno = _plano(0.0, nx=5, ny=5, x0=-2.0, y0=-2.0)       # o ponto cairia em x ~ 6,4, fora do mapa
    assert pa.projetar_pixel(cam, _pose(), cam.cx, cam.cy, pequeno) is None


def test_origem_abaixo_do_solo_nao_projeta(cam):
    assert pa.projetar_pixel(cam, _pose(z=-1.0), cam.cx, cam.cy, _plano(0.0)) is None


def test_terreno_inclinado_intersecta_antes_que_o_plano(cam):
    nx = ny = 41
    z = [0.05 * (-20.0 + i) for j in range(ny) for i in range(nx)]     # sobe 5 cm por metro em +x
    rampa = {"x0": -20.0, "y0": -20.0, "step": 1.0, "nx": nx, "ny": ny, "z": z}
    pt = pa.projetar_pixel(cam, _pose(), cam.cx, cam.cy, rampa)
    plano = pa.projetar_pixel(cam, _pose(), cam.cx, cam.cy, _plano())
    assert pt[0] < plano[0]
    assert pt[2] == pytest.approx(0.05 * pt[0], abs=2e-3)              # o ponto esta SOBRE o terreno


def test_buraco_no_mapa_nao_decide_a_travessia(cam):
    hm = _plano(0.0)
    hm["z"][20 * 41 + 25] = None            # celula invalida perto da interseccao nao vira "abaixo do solo"
    pt = pa.projetar_pixel(cam, _pose(), cam.cx, cam.cy, hm)
    assert pt is not None and pt[2] == pytest.approx(0.0, abs=2e-3)


# ---------------------------------------- lacunas do heightmap e primeira interseccao (#85 item 3)
def _mapa_lacuna() -> dict:
    # duas linhas iguais [0, 0, None, 3, 3, 3], passo 1 m, origem da grade (0, 0): celulas x em [1, 3) sao buraco
    linha = [0.0, 0.0, None, 3.0, 3.0, 3.0]
    return {"x0": 0.0, "y0": 0.0, "step": 1.0, "nx": 6, "ny": 2, "z": linha + linha}


def test_raio_que_reaparece_abaixo_da_superficie_apos_lacuna_nao_cria_ponto_na_lacuna():
    # horizontal a 2 m: acima do trecho [0, 1], lacuna [1, 3], reaparece em x = 3 com o terreno a 3 m (acima do raio)
    assert pa.intersecta_heightmap((0.25, 0.25, 2.0), (1.0, 0.0, 0.0), _mapa_lacuna(), alcance_m=10.0) is None


def test_raio_que_toca_o_solo_antes_da_lacuna_devolve_esse_ponto():
    d = (0.7071068, 0.0, -0.7071068)         # desce 1:1 a partir de 0,5 m: toca z = 0 em x = 0,75, antes do buraco
    ponto = pa.intersecta_heightmap((0.25, 0.25, 0.5), d, _mapa_lacuna(), alcance_m=20.0)
    assert ponto is not None and ponto[0] == pytest.approx(0.75, abs=2e-3) and ponto[2] == pytest.approx(0.0, abs=2e-3)


def test_apos_lacuna_o_raio_que_chega_acima_continua_a_busca():
    hm = _mapa_lacuna()
    hm["z"] = [0.0, 0.0, None, 1.0, 1.0, 1.0] * 2          # segundo trecho a 1 m
    d = (0.7071068, 0.0, -0.7071068)
    ponto = pa.intersecta_heightmap((0.25, 0.25, 2.2), d, hm, alcance_m=10.0)
    # z = 2,2 - (x - 0,25): em x = 3 o raio esta a -0,55 m, abaixo do terreno (1 m) que reaparece -> sem ponto
    assert ponto is None
    ponto = pa.intersecta_heightmap((0.25, 0.25, 4.2), d, hm, alcance_m=10.0)
    assert ponto is not None and ponto[0] == pytest.approx(0.25 + 4.2 - 1.0, abs=2e-3) and ponto[2] == pytest.approx(1.0, abs=2e-3)


# ---------------------------------------- regra do limite de celula (#86 item 3)
def test_raiz_exatamente_na_aresta_com_lacuna_a_direita_nao_devolve_ponto():
    # mapa de #85 [0, 0, None, 3, 3, 3]: a celula [0, 1) e plana a 0 m e a seguinte e buraco. O raio desce 1:1 de
    # (0,25 / 0,25 / 0,75) e toca z = 0 EXATAMENTE em x = 1, aresta que `altura_terreno` entrega a celula do buraco
    # (devolver o ponto seria um ponto sem terreno segundo a propria regra do mapa)
    d = (1.0, 0.0, -1.0)
    assert pa.altura_terreno(_mapa_lacuna(), 1.0, 0.25) is None
    assert pa.intersecta_heightmap((0.25, 0.25, 0.75), d, _mapa_lacuna(), alcance_m=10.0) is None


def test_raiz_exatamente_na_aresta_entre_celulas_validas_e_ponto_do_terreno():
    hm = {"x0": 0.0, "y0": 0.0, "step": 1.0, "nx": 6, "ny": 2, "z": [0.0] * 12}
    ponto = pa.intersecta_heightmap((0.25, 0.25, 0.75), (1.0, 0.0, -1.0), hm, alcance_m=10.0)
    assert ponto == pytest.approx((1.0, 0.25, 0.0))
    assert pa.altura_terreno(hm, ponto[0], ponto[1]) == pytest.approx(ponto[2], abs=1e-9)


def test_raiz_na_aresta_com_lacuna_a_esquerda_pertence_a_celula_da_direita():
    # raio andando em -x: toca z = 3 exatamente em x = 3, aresta que pertence a celula [3, 4) (da direita, valida a
    # 3 m) e nao ao buraco [2, 3): o ponto e valido e a altura de `altura_terreno` coincide
    hm = _mapa_lacuna()
    ponto = pa.intersecta_heightmap((3.5, 0.25, 3.5), (-1.0, 0.0, -1.0), hm, alcance_m=10.0)
    assert ponto == pytest.approx((3.0, 0.25, 3.0))
    assert pa.altura_terreno(hm, 3.0, 0.25) == pytest.approx(3.0)


# ---------------------------------------- busca por celula: raiz dentro da celula e contato na entrada (#87 item 3)
def test_raiz_dentro_da_celula_valida_a_menos_de_tolerancia_da_aresta_e_devolvida():
    # mapa de #85, desce 1:1 de (0,25 / 0,25 / 0,7499): toca z = 0 em x = 0,9999, DENTRO da celula [0, 1) (valida);
    # a bisseccao nao pode terminar no extremo x = 1 (celula do buraco) e descartar a raiz
    ponto = pa.intersecta_heightmap((0.25, 0.25, 0.7499), (1.0, 0.0, -1.0), _mapa_lacuna(), alcance_m=10.0)
    assert ponto == pytest.approx((0.9999, 0.25, 0.0), abs=1e-6)
    assert pa.altura_terreno(_mapa_lacuna(), ponto[0], ponto[1]) == pytest.approx(ponto[2], abs=1e-6)


def test_contato_exato_na_entrada_apos_lacuna_e_aceito():
    # desce 1:1 de (0,25 / 0,25 / 5,75): em x = 3 esta a 3,0 m, exatamente sobre a superficie que reaparece
    ponto = pa.intersecta_heightmap((0.25, 0.25, 5.75), (1.0, 0.0, -1.0), _mapa_lacuna(), alcance_m=10.0)
    assert ponto == pytest.approx((3.0, 0.25, 3.0))
    assert pa.altura_terreno(_mapa_lacuna(), 3.0, 0.25) == pytest.approx(3.0)


def test_raio_um_pouco_abaixo_da_superficie_na_entrada_apos_lacuna_continua_sem_ponto():
    assert pa.intersecta_heightmap((0.25, 0.25, 5.74), (1.0, 0.0, -1.0), _mapa_lacuna(), alcance_m=10.0) is None


def test_todo_ponto_devolvido_tem_altura_terreno_valida_e_igual():
    # invariante: o ponto do terreno e consistente com `altura_terreno` em mapa com buracos e relevo
    z = [(0.3 * i + 0.2 * j) % 1.5 for j in range(6) for i in range(6)]
    for k in (7, 8, 14, 15, 21):
        z[k] = None
    hm = {"x0": 0.0, "y0": 0.0, "step": 1.0, "nx": 6, "ny": 6, "z": z}
    achou = 0
    for ox in (0.25, 0.5, 1.0, 2.5):
        for oy in (0.25, 1.0, 2.0, 3.5):
            for dx, dy in ((1.0, 0.0), (0.0, 1.0), (1.0, 1.0), (-1.0, 0.5), (0.5, -1.0)):
                ponto = pa.intersecta_heightmap((ox, oy, 4.0), (dx, dy, -1.0), hm, alcance_m=30.0)
                if ponto is None:
                    continue
                achou += 1
                assert pa.altura_terreno(hm, ponto[0], ponto[1]) == pytest.approx(ponto[2], abs=2e-3)
    assert achou > 10


def test_primeira_de_duas_interseccoes_dentro_da_mesma_celula():
    # sela: dentro da celula a diagonal sobe a 1 m e volta; o raio horizontal a 0,9 m cruza o terreno em s = 0,1838
    hm = {"x0": 0.0, "y0": 0.0, "step": 1.0, "nx": 3, "ny": 3, "z": [0.0, 2.0, 0.0, 2.0, 0.0, 0.0, 0.0, 0.0, 0.0]}
    d = (math.sqrt(0.5), math.sqrt(0.5), 0.0)
    ponto = pa.intersecta_heightmap((0.0, 0.0, 0.9), d, hm, alcance_m=2.0)
    assert ponto is not None and ponto[0] == pytest.approx((1 - math.sqrt(1 - 0.9)) / 2, abs=2e-3)
    assert ponto[2] == pytest.approx(0.9)


def test_pe_truncado_so_na_borda_inferior(cam):
    assert pa.caixa_truncada_embaixo(cam, [10, 100, 50, 539.0])
    assert not pa.caixa_truncada_embaixo(cam, [10, 100, 50, 400.0])


# ------------------------------------------- truncamento auditavel e vies do pe (#85 item 6)
def test_truncamento_por_tolerancia_em_pixels_pega_o_caso_real_da_run_001_1(cam):
    # caixa real de run_001_1: y2 = 536,2 < 538 (regra antiga de 2 px) mas >= 0,99 * 540 = 534,6
    assert pa.caixa_truncada_embaixo(cam, [674.7, 187.5, 828.3, 536.2])
    assert not pa.caixa_truncada_embaixo(cam, [674.7, 187.5, 828.3, 534.0])


def test_bordas_tocadas_lista_cada_borda(cam):
    assert pa.bordas_tocadas(cam, [100, 100, 200, 300]) == ()
    assert pa.bordas_tocadas(cam, [493.6, 1.4, 529.4, 93.4]) == ("superior",)            # run_015_4: cabeca cortada
    assert pa.bordas_tocadas(cam, [0.0, 0.0, 960.0, 540.0]) == ("superior", "inferior", "esquerda", "direita")
    assert pa.bordas_tocadas(cam, [955.0, 200, 960.0, 300]) == ("direita",)


def test_deslocamento_por_altura_residual_bate_com_a_geometria_em_terreno_plano(cam):
    # pe no centro do quadro: o raio desce 25 graus; 0,40 m de altura residual = 0,40 / tan(25) = 0,858 m
    d = pa.deslocamento_por_altura_residual(cam, _pose(), [cam.cx - 10, 100.0, cam.cx + 10, cam.cy], _plano())
    assert d == pytest.approx(0.40 / math.tan(math.radians(25.0)), abs=3e-3)


def test_deslocamento_cresce_em_raio_rasante(cam):
    plano = _plano(0.0, nx=161, ny=161, x0=-80.0, y0=-80.0)
    perto = pa.deslocamento_por_altura_residual(cam, _pose(z=3.0), [cam.cx - 10, 100.0, cam.cx + 10, cam.cy], plano)
    longe = pa.deslocamento_por_altura_residual(cam, _pose(z=3.0), [cam.cx - 10, 2.0, cam.cx + 10, 30.0], plano)
    assert longe > 2.5 * perto and pa.deslocamento_por_altura_residual(cam, _pose(z=3.0), [1, 1, 2, 2], _plano(nx=3, ny=3)) is None


# ----------------------------------------------- camera: montagem e alcance validados (#85 item 7)
def test_orientacao_nao_suportada_e_rejeitada():
    with pytest.raises(ValueError, match="orientation_mode"):
        pa.camera_de_sim_cfg({**CAMERA_SIM, "orientation_mode": "gimbal_stabilized"})
    assert pa.camera_de_sim_cfg({**CAMERA_SIM, "orientation_mode": "Forward_Down"}).orientation_mode == "forward_down"
    assert pa.camera_de_sim_cfg(CAMERA_SIM).orientation_mode == "forward_down"      # ausente = padrao do Isaac


def test_alcance_vem_do_clipping_range_do_yaml(cam):
    assert cam.alcance_m == pa.ALCANCE_MAX_M
    curta = pa.camera_de_sim_cfg({**CAMERA_SIM, "clipping_range_m": [0.05, 5.0]})
    assert curta.alcance_m == 5.0
    assert pa.projetar_pixel(curta, _pose(), curta.cx, curta.cy, _plano()) is None       # cai a ~7 m: alem de 5 m
    with pytest.raises(ValueError, match="clipping"):
        pa.camera_de_sim_cfg({**CAMERA_SIM, "clipping_range_m": [0.05, 0.0]})


# ------------------------------------------------------- paridade com o app Isaac
def test_altura_terreno_igual_a_terrain_z_do_app():
    sp = pytest.importorskip("scenario_people")
    hm = {"x0": -3.0, "y0": -2.0, "step": 0.5, "nx": 7, "ny": 6,
          "z": [0.1 * i + 0.07 * (i % 7) - 0.3 * (i // 7) for i in range(42)]}
    hm["z"][10] = None
    for x, y in [(-3.0, -2.0), (-1.3, 0.4), (0.0, 0.0), (-2.9, -1.9), (0.1, 0.2), (-0.2, -0.3), (5.0, 5.0), (-4.0, 0.0)]:
        assert pa.altura_terreno(hm, x, y) == sp.terrain_z(hm, x, y)


def test_heightmap_real_do_cenario_projeta_perto_do_solo_do_app():
    sp = pytest.importorskip("scenario_people")
    p = ROOT / "apps" / "isaac_app" / "standalone" / "assets" / "terrains" / "cenario_deslizamento" / "heightmap.json"
    hm = sp.load_heightmap(p)
    assert hm is not None
    pt = pa.projetar_pixel(pa.camera_de_sim_cfg(CAMERA_SIM), _pose(z=3.0), 480.0, 400.0, hm)
    assert pt is not None and pt[2] == pytest.approx(sp.terrain_z(hm, pt[0], pt[1]), abs=2e-3)


# --------------------------------------------------------- caixa e classificacao
def _det(conf, box=(0, 0, 10, 10)):
    return {"confidence": conf, "bbox_xyxy": list(box)}


def test_yolo_pontua_yolo_best_e_nunca_e_ambiguo_por_varias_caixas():
    caixa, motivo, alvo = pa.selecionar_caixa([_det(0.6), _det(0.9), _det(0.7)], pa.BACKEND_YOLO, best=_det(0.9))
    assert caixa["confidence"] == 0.9 and motivo == "" and alvo == pa.ALVO_YOLO_BEST
    # `best` informado manda (e o que o scorer original pontua), mesmo que nao seja a de maior confianca na lista
    caixa, _, _ = pa.selecionar_caixa([_det(0.6, (1, 1, 2, 2)), _det(0.9)], pa.BACKEND_YOLO, best=_det(0.6, (1, 1, 2, 2)))
    assert caixa["bbox_xyxy"] == [1, 1, 2, 2]
    caixa, _, _ = pa.selecionar_caixa([_det(0.6), _det(0.9)], pa.BACKEND_YOLO)           # sem best: a de maior confianca
    assert caixa["confidence"] == 0.9


def test_hibrido_caixa_unica_e_pontuavel_e_varias_sao_hipotese_ambigua():
    caixa, motivo, alvo = pa.selecionar_caixa([_det(0.6)], pa.BACKEND_HIBRIDO)
    assert caixa["confidence"] == 0.6 and motivo == "" and alvo == pa.ALVO_CAIXA_UNICA
    caixa, motivo, alvo = pa.selecionar_caixa([_det(0.6), _det(0.9), _det(0.7)], pa.BACKEND_HIBRIDO)
    assert caixa["confidence"] == 0.9 and motivo == pa.AMBIGUO_CAIXAS_MULTIPLAS and alvo == pa.ALVO_HIPOTESE


def test_vlm_e_sem_caixa_nao_tem_caixa_mesmo_com_deteccoes():
    assert pa.selecionar_caixa([_det(0.9)], pa.BACKEND_VLM) == (None, pa.AMBIGUO_SEM_CAIXA, "")
    assert pa.selecionar_caixa([], pa.BACKEND_YOLO) == (None, pa.AMBIGUO_SEM_CAIXA, "")


def test_backend_sem_regra_falha_explicita():
    with pytest.raises(ValueError, match="sem regra de associacao"):
        pa.selecionar_caixa([_det(0.9)], "")
    assert set(pa.REGRAS_ASSOCIACAO) == {pa.BACKEND_YOLO, pa.BACKEND_HIBRIDO, pa.BACKEND_VLM}


@pytest.mark.parametrize("texto, esperado", [
    ("Pessoa deitada no chão à esquerda com roupas claras.", True),
    ("Person lying on the ground, possibly injured.", True),
    ("Uma vítima caída ao lado da pedra", True),
    ("Pessoa de camisa branca caminhando.", False),
    ("", False),
])
def test_menciona_deitada(texto, esperado):
    assert pa.menciona_deitada(texto) is esperado


@pytest.mark.parametrize("texto, n", [
    ("Pessoa deitada no chão.", 1),
    ("Pessoa deitada no chão à esquerda (camisa rosa), além de outra pessoa parcialmente submersa na lama.", 2),
    ("Duas pessoas deitadas na lama.", 2),
    ("Two people lying near the rocks", 2),
    ("Pessoas ao fundo", 2),
    ("Terreno com lama e pedras", 0),
])
def test_n_pessoas_descritas(texto, n):
    assert pa.n_pessoas_descritas(texto) == n


def test_conflito_veredito_caixa_pessoa_em_pe_com_descricao_deitada():
    assert pa.conflito_veredito_caixa("Pessoa deitada no chão.", 1, 1.7) == "descricao_deitada_caixa_em_pe"
    assert pa.conflito_veredito_caixa("Pessoa deitada no chão.", 1, 0.4) == ""           # caixa baixa: compativel
    assert pa.conflito_veredito_caixa("Pessoa deitada no chão.", 1, None) == ""         # sem altura, sem regra de altura
    assert pa.conflito_veredito_caixa("Pessoa em pe.", 1, 1.7) == ""                    # nao cita deitada


def test_conflito_veredito_caixa_mais_pessoas_que_caixas():
    assert pa.conflito_veredito_caixa("Pessoa na lama e outra pessoa ao lado.", 1, 0.5) == "mais_pessoas_descritas_que_caixas"
    assert pa.conflito_veredito_caixa("Duas pessoas na lama.", 2, 0.5) == ""


def test_altura_estimada_de_pessoa_em_pe_e_deitada(cam):
    plano = _plano(0.0, nx=161, ny=161, x0=-80.0, y0=-80.0)
    # pessoa em pe de 1,7 m a 8 m a frente, de yaw 0: pe e topo projetados pelo pinhole inverso (round trip)
    pe = (8.0, 0.0, 0.0)
    topo_z = 1.7
    origem, _ = pa.raio_do_pixel(cam, _pose(), cam.cx, cam.cy)
    p = math.radians(cam.pitch_down_deg)

    def pixel(ponto):
        rx, ry, rz = ponto[0] - origem[0], ponto[1] - origem[1], ponto[2] - origem[2]
        frente, baixo = rx * math.cos(p) - rz * math.sin(p), -rx * math.sin(p) - rz * math.cos(p)
        return cam.cx + cam.fx * (-ry) / frente, cam.cy + cam.fy * baixo / frente

    (u_pe, v_pe), (u_topo, v_topo) = pixel(pe), pixel((8.0, 0.0, topo_z))
    caixa = [u_pe - 20, v_topo, u_pe + 20, v_pe]
    ponto = pa.projetar_caixa(cam, _pose(), caixa, plano)
    assert ponto == pytest.approx(pe, abs=5e-3)
    assert pa.altura_estimada_m(cam, _pose(), caixa, ponto) == pytest.approx(topo_z, abs=2e-2)
    deitada = [u_pe - 60, v_pe - 18, u_pe + 60, v_pe]
    assert pa.altura_estimada_m(cam, _pose(), deitada, ponto) < pa.ALTURA_EM_PE_MIN_M


VIT = [(10.0, 0.0, 0.0), (0.0, 10.0, 0.0)]
PED = [(-5.0, -5.0, 0.0)]


def test_classifica_verdadeira_dentro_do_raio_horizontal():
    c = pa.classificar_ponto((10.0, 2.9, 5.0), VIT, PED)
    assert c.classe == pa.VERDADEIRA_PROJETADA and c.vitima_idx == 0 and c.dist_vitima_m == pytest.approx(2.9)


def test_classifica_falso_positivo_fora_do_raio():
    c = pa.classificar_ponto((10.0, 3.1, 0.0), VIT, PED)
    assert c.classe == pa.FALSO_POSITIVO_PROJETADO and c.dist_vitima_m == pytest.approx(3.1)


def test_classifica_pedestre_provavel_perto_do_spawn():
    c = pa.classificar_ponto((-5.0, -3.5, 0.0), VIT, PED)
    assert c.classe == pa.PEDESTRE_PROVAVEL and c.dist_pedestre_m == pytest.approx(1.5)


def test_vitima_prevalece_sobre_pedestre():
    c = pa.classificar_ponto((10.0, 0.0, 0.0), VIT, [(10.0, 1.0, 0.0)])
    assert c.classe == pa.VERDADEIRA_PROJETADA


def test_sem_ponto_e_sem_projecao_e_sem_vitimas_nao_quebra():
    assert pa.classificar_ponto(None, VIT, PED).classe == pa.SEM_PROJECAO
    c = pa.classificar_ponto((0.0, 0.0, 0.0), [], [])
    assert c.classe == pa.FALSO_POSITIVO_PROJETADO and c.dist_vitima_m is None and c.dist_pedestre_m is None


def test_raio_e_parametro():
    assert pa.classificar_ponto((10.0, 4.0, 0.0), VIT, PED, raio_alvo_m=5.0).classe == pa.VERDADEIRA_PROJETADA
