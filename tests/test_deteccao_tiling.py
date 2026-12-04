"""Tiling do detector (#113): grade de recortes, fusao com NMS global (`deteccao_tiling`, nucleo puro) e o detector real sobre
um modelo falso (o `predict` recebe os recortes; `config.detector.tiling` reflete o que foi usado)."""
from __future__ import annotations

import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2_ws" / "src" / "v2_vlm_drone"))

from v2_vlm_drone import deteccao_tiling as dt  # noqa: E402


def test_tiling_de_texto_aceita_o_formato_e_recusa_o_resto():
    assert dt.tiling_de_texto("") is None and dt.tiling_de_texto(None) is None and dt.tiling_de_texto("off") is None
    assert dt.tiling_de_texto("1x1") is None
    assert dt.tiling_de_texto("2x2") == {"linhas": 2, "colunas": 2, "sobreposicao": dt.SOBREPOSICAO_PADRAO}
    assert dt.tiling_de_texto(" 2X3@0.25 ") == {"linhas": 2, "colunas": 3, "sobreposicao": 0.25}
    for ruim in ("2", "dois", "2x2@1.0", "0x2", "2x2@-0.1"):
        with pytest.raises(ValueError, match="YOLO_TILING"):
            dt.tiling_de_texto(ruim)


def test_grade_2x2_cobre_o_quadro_com_a_sobreposicao_pedida():
    g = dt.grade_recortes(960, 540, {"linhas": 2, "colunas": 2, "sobreposicao": 0.2})
    assert len(g) == 4
    assert min(r[0] for r in g) == 0 and max(r[2] for r in g) == 960 and min(r[1] for r in g) == 0 and max(r[3] for r in g) == 540
    (a, b, c, d) = g
    assert a[0] == c[0] == 0 and b[2] == d[2] == 960 and a[1] == b[1] == 0 and c[3] == d[3] == 540
    lado = a[2] - a[0]
    assert abs((a[2] - b[0]) - 0.2 * lado) <= 1.5           # emenda vertical: 20 % do lado do recorte
    assert b[0] < a[2] and c[1] < a[3]


def test_grade_sem_sobreposicao_e_exata():
    g = dt.grade_recortes(960, 540, {"linhas": 2, "colunas": 2, "sobreposicao": 0.0})
    assert g == [(0, 0, 480, 270), (480, 0, 960, 270), (0, 270, 480, 540), (480, 270, 960, 540)]


def _det(x0, y0, x1, y1, conf):
    return {"bbox_xyxy": [x0, y0, x1, y1], "confidence": conf, "class_id": 0, "class_name": "person"}


def test_fusao_passa_as_caixas_para_coordenadas_do_quadro():
    r = (480, 270, 960, 540)
    out = dt.fundir_recortes([(r, [_det(10, 20, 50, 60, 0.9)])], 960, 540, 0.7)
    assert [d["bbox_xyxy"] for d in out] == [[490, 290, 530, 330]]


def test_nms_global_remove_a_duplicata_da_sobreposicao_e_fica_com_a_de_maior_confianca():
    g = dt.grade_recortes(960, 540, {"linhas": 2, "colunas": 2, "sobreposicao": 0.2})
    # a mesma pessoa inteira na zona de sobreposicao dos recortes 0 e 1, vista nos dois
    x0 = g[1][0]
    a, b = g[0], g[1]
    pessoa = (x0 + 20, 100, x0 + 80, 160)                                       # coordenadas do quadro
    d0 = _det(pessoa[0] - a[0], pessoa[1], pessoa[2] - a[0], pessoa[3], 0.55)
    d1 = _det(pessoa[0] - b[0], pessoa[1], pessoa[2] - b[0], pessoa[3], 0.80)
    out = dt.fundir_recortes([(a, [d0]), (b, [d1])], 960, 540, 0.7)
    assert len(out) == 1 and out[0]["confidence"] == 0.80 and out[0]["bbox_xyxy"] == list(map(float, pessoa))


def test_caixa_cortada_pela_emenda_cede_a_caixa_inteira_do_outro_recorte():
    """Pessoa na emenda: inteira no recorte 1, cortada na borda direita do recorte 0. A cortada tem IoU baixo com a inteira
    (nao cai no NMS), mas esta toda dentro dela e encosta na emenda: sai."""
    g = dt.grade_recortes(960, 540, {"linhas": 2, "colunas": 2, "sobreposicao": 0.2})
    a, b = g[0], g[1]
    inteira = (a[2] - 30, 100, a[2] + 90, 160)                                  # atravessa a borda direita do recorte 0
    cortada = (inteira[0], 100, a[2], 160)                                      # o recorte 0 so alcanca ate a[2]
    assert dt.iou_xyxy(cortada, inteira) < 0.7                                  # o NMS puro nao a removeria
    d0 = _det(cortada[0] - a[0], 100, cortada[2] - a[0], 160, 0.9)              # a cortada com confianca MAIOR
    d1 = _det(inteira[0] - b[0], 100, inteira[2] - b[0], 160, 0.6)
    out = dt.fundir_recortes([(a, [d0]), (b, [d1])], 960, 540, 0.7)
    assert [d["bbox_xyxy"] for d in out] == [list(map(float, inteira))]


def test_caixa_na_borda_do_quadro_nao_e_tratada_como_cortada_pela_emenda():
    g = dt.grade_recortes(960, 540, {"linhas": 2, "colunas": 2, "sobreposicao": 0.2})
    a = g[0]
    na_borda = _det(0, 0, 40, 30, 0.7)                                          # encosta na borda do quadro (x0 = 0), nao em emenda
    dentro = _det(0, 0, 60, 45, 0.5)                                            # maior, no mesmo recorte: so o NMS decide
    out = dt.fundir_recortes([(a, [na_borda, dentro])], 960, 540, 0.9)
    assert len(out) == 2


def test_pessoas_distintas_nao_se_fundem():
    g = dt.grade_recortes(960, 540, {"linhas": 2, "colunas": 2, "sobreposicao": 0.2})
    out = dt.fundir_recortes([(g[0], [_det(10, 10, 40, 50, 0.9)]), (g[3], [_det(10, 10, 40, 50, 0.8)])], 960, 540, 0.7)
    assert len(out) == 2


# ---------------------------------------------------------------- detector real sobre um modelo falso
def _yd():
    pytest.importorskip("rclpy")
    pytest.importorskip("sensor_msgs")
    from v2_vlm_drone import yolo_detector as yd

    return yd


class _Caixas:
    def __init__(self, dets):
        self._d = dets
        self.cls = None

    def __iter__(self):
        for conf, xyxy in self._d:
            yield _Caixa(conf, xyxy)


class _Caixa:
    def __init__(self, conf, xyxy):
        self.cls, self.conf, self.xyxy = _Escalar(0), _Escalar(conf), [_Lista(xyxy)]


class _Escalar:
    def __init__(self, v):
        self._v = v

    def item(self):
        return self._v


class _Lista:
    def __init__(self, v):
        self._v = v

    def tolist(self):
        return list(self._v)


class _Resultado:
    def __init__(self, dets):
        self.names, self.boxes = {0: "person"}, _Caixas(dets)


def _detector(yd, modelo, tiling, imgsz=1280):
    det = yd.YoloPersonDetector.__new__(yd.YoloPersonDetector)
    det._model, det._conf, det._imgsz, det._iou_nms, det._device = modelo, 0.25, imgsz, 0.7, None
    det._tiling, det._model_name, det._pesos = tiling, "yolov8n.pt", ROOT / "yolov8n.pt"
    return det


def test_detector_recorta_um_predict_por_recorte_e_devolve_caixas_do_quadro():
    yd = _yd()
    chamadas: list[tuple[tuple, dict]] = []
    por_forma = {}

    class _Modelo:
        def predict(self, img, **kw):
            chamadas.append((img.shape, kw))
            # cada recorte "ve" uma pessoa no canto de cima/esquerda dele (coordenadas do recorte)
            return [_Resultado([(0.5 + 0.01 * len(chamadas), (4.0, 6.0, 44.0, 36.0))])]

    det = _detector(yd, _Modelo(), {"linhas": 2, "colunas": 2, "sobreposicao": 0.0})
    quadro = np.zeros((540, 960, 3), dtype=np.uint8)
    out = det.detectar_bgr(quadro)
    assert [c[0] for c in chamadas] == [(270, 480, 3)] * 4                         # 4 recortes de 480x270
    assert all(kw == {"conf": 0.25, "imgsz": 1280, "iou": 0.7, "verbose": False} for _, kw in chamadas)
    caixas = sorted(tuple(d.bbox_xyxy) for d in out)
    assert caixas == [(4.0, 6.0, 44.0, 36.0), (4.0, 276.0, 44.0, 306.0), (484.0, 6.0, 524.0, 36.0), (484.0, 276.0, 524.0, 306.0)]
    del por_forma


def test_detector_sem_tiling_faz_um_so_predict_no_quadro_inteiro():
    yd = _yd()
    formas = []

    class _Modelo:
        def predict(self, img, **kw):
            formas.append(img.shape)
            return [_Resultado([])]

    det = _detector(yd, _Modelo(), None)
    assert det.detectar_bgr(np.zeros((540, 960, 3), dtype=np.uint8)) == [] and formas == [(540, 960, 3)]


def test_config_detector_reflete_o_tiling_da_instancia(monkeypatch):
    yd = _yd()
    monkeypatch.setenv("V2_PROJECT_ROOT", str(ROOT))
    monkeypatch.setenv("YOLO_DEVICE", "cpu")
    tiling = {"linhas": 2, "colunas": 2, "sobreposicao": 0.2}
    det = _detector(yd, object(), tiling, imgsz=1280)
    det._device = "cpu"
    d = det.descricao()
    assert d["tiling"] == tiling and d["imgsz"] == 1280 and d["conf"] == 0.25
    assert yd.descricao_detector("yolov8n.pt", 0.5)["tiling"] is None            # sem tiling, o campo continua null (c01)


def test_ambiente_le_imgsz_e_tiling(monkeypatch):
    yd = _yd()
    monkeypatch.delenv("YOLO_IMGSZ", raising=False)
    monkeypatch.delenv("YOLO_TILING", raising=False)
    assert yd.imgsz_do_ambiente() == 640 and yd.tiling_do_ambiente() is None       # padroes = c01
    monkeypatch.setenv("YOLO_IMGSZ", "1280")
    monkeypatch.setenv("YOLO_TILING", "2x2@0.25")
    assert yd.imgsz_do_ambiente() == 1280 and yd.tiling_do_ambiente() == {"linhas": 2, "colunas": 2, "sobreposicao": 0.25}
    monkeypatch.setenv("YOLO_IMGSZ", "grande")
    with pytest.raises(ValueError, match="YOLO_IMGSZ"):
        yd.imgsz_do_ambiente()
