"""Metricas do detector contra o anotador (#113): casamento, ignorar, recall por faixa, Wilson, e recortes do HERIDAL."""
from __future__ import annotations

import random
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts" / "lib"))

import heridal_recortes as hr  # noqa: E402
import metricas_detector as md  # noqa: E402


def _i(classe, caixa, rotulo=True, dist=None):
    return {"classe": classe, "caixa": caixa, "rotulo": rotulo, "dist_camera_m": dist, "prim": "/x", "visibilidade": 1.0}


def _d(caixa, conf=0.9):
    return {"caixa": caixa, "confianca": conf}


def test_casamento_exige_iou_e_usa_cada_instancia_uma_vez():
    insts = [_i("vitima", [0, 0, 100, 20])]
    r = md.casar_quadro([_d([0, 0, 100, 20], 0.9), _d([2, 0, 100, 20], 0.8)], insts)
    assert (r["tp"], r["fp"]) == (1, 1) and r["achadas"] == [0]                  # a duplicata vira falso positivo
    assert md.casar_quadro([_d([0, 0, 40, 20])], insts)["fp"] == 1               # IoU 0,4 < 0,5


def test_deteccao_de_pessoa_qualquer_classe_casa_e_regiao_a_ignorar_nao_pune():
    insts = [_i("pedestre", [0, 0, 20, 60]), _i("vitima", [200, 0, 220, 10], rotulo=False)]
    r = md.casar_quadro([_d([0, 0, 20, 60]), _d([200, 0, 220, 10])], insts)
    assert (r["tp"], r["fp"], r["ignoradas"]) == (1, 0, 1)


def test_agregar_recall_por_classe_faixa_precisao_e_fp_por_quadro():
    q1 = ([_d([0, 0, 100, 20]), _d([500, 500, 520, 540])], [_i("vitima", [0, 0, 100, 20], dist=8.0), _i("vitima", [300, 0, 340, 10], dist=25.0)])
    q2 = ([_d([0, 0, 20, 60])], [_i("pedestre", [0, 0, 20, 60])])
    m = md.agregar([q1, q2])
    assert m["recall_vitima"]["k"] == 1 and m["recall_vitima"]["n"] == 2 and m["recall_vitima"]["taxa"] == 0.5
    assert m["recall_vitima_por_faixa"]["0-12 m"]["taxa"] == 1.0 and m["recall_vitima_por_faixa"]["20-35 m"]["taxa"] == 0.0
    assert m["recall_pedestre"]["taxa"] == 1.0 and m["recall_pessoa"]["n"] == 3
    assert m["precisao"]["k"] == 2 and m["precisao"]["n"] == 3 and m["fp_por_quadro"] == 0.5
    assert m["quadros_com_vitima"] == {"quadros": 1, "com_ao_menos_uma_achada": 1, "taxa": 1.0}


def test_wilson_e_faixas():
    assert md.wilson(0, 0) == (None, None)
    lo, hi = md.wilson(5, 10)
    assert 0.23 < lo < 0.24 and 0.76 < hi < 0.77
    assert [md.faixa_de_distancia(x) for x in (None, 5, 12, 30, 80)] == ["sem_distancia", "0-12 m", "12-20 m", "20-35 m", ">=35 m"]


# ---------------------------------------------------------------- HERIDAL
XML = """<annotation><object><name>person</name><bndbox><xmin>2795</xmin><xmax>2843</xmax><ymin>122</ymin><ymax>191</ymax></bndbox></object>
<object><name>person</name><bndbox><xmin>2029</xmin><xmax>2064</xmax><ymin>1850</ymin><ymax>1882</ymax></bndbox></object></annotation>"""


def test_xml_voc_e_janelas_na_escala_nativa():
    caixas = hr.caixas_voc(XML)
    assert caixas == [(2795.0, 122.0, 2843.0, 191.0), (2029.0, 1850.0, 2064.0, 1882.0)]
    js = hr.janelas_da_imagem(caixas, 4000, 3000, 960, 540, 2, random.Random(1))
    com = [j for j in js if j[2]]
    assert len(com) == 2 and any(not j[2] for j in js)                            # 2 com pessoa + 1 de fundo
    for x0, y0, linhas in js:
        assert 0 <= x0 <= 4000 - 960 and 0 <= y0 <= 3000 - 540
        for ln in linhas:
            c, cx, cy, w, h = ln.split()
            assert c == "0" and 0 < float(cx) < 1 and 0 < float(cy) < 1 and float(w) > 0
    assert hr.janelas_da_imagem(caixas, 800, 600, 960, 540, 2, random.Random(1)) == []


def test_caixa_cortada_pela_janela_so_e_rotulo_se_resta_metade():
    assert hr.rotulos_da_janela([(90.0, 0.0, 130.0, 20.0)], 0, 0, 100, 100) == []                   # 25 % dentro
    assert len(hr.rotulos_da_janela([(70.0, 0.0, 110.0, 20.0)], 0, 0, 100, 100)) == 1                # 75 % dentro
