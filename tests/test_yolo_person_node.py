"""Nó avulso YOLO (#72): falha do detector vira erro publicado e o nó segue.

Precisa de rclpy no ambiente (WSL com ROS 2 Jazzy); sem ROS os testes são pulados.
O nó é instanciado sem rclpy.init (__new__) com detector e publisher stubs.
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2_ws" / "src" / "v2_vlm_drone"))

pytest.importorskip("rclpy")

from v2_vlm_drone.tool_defs import ERRO_DETECTOR_INDISPONIVEL, ERRO_IMAGEM_INVALIDA  # noqa: E402
from v2_vlm_drone.yolo_detector import DetectorIndisponivel, ImagemInvalida, classificar_falha_detector  # noqa: E402
from v2_vlm_drone.yolo_person_node import YoloPersonNode  # noqa: E402


class _Log:
    def warning(self, _m):
        pass


class _Pub:
    def __init__(self):
        self.msgs = []

    def publish(self, m):
        self.msgs.append(json.loads(m.data))


class _Det:
    def __init__(self, passos):
        self.passos = list(passos)

    def detect(self, _msg):
        p = self.passos.pop(0)
        if isinstance(p, Exception):
            raise p
        return p


def _no(passos):
    n = YoloPersonNode.__new__(YoloPersonNode)
    n._detector = _Det(passos)
    n._pub = _Pub()
    n.get_logger = lambda: _Log()
    return n


def test_classificar_imagem_invalida():
    r = classificar_falha_detector(ImagemInvalida("encoding xyz"))
    assert r == {"ok": False, "error": "encoding xyz", "erro_percepcao": ERRO_IMAGEM_INVALIDA}


def test_classificar_detector_indisponivel():
    r = classificar_falha_detector(DetectorIndisponivel("sem ultralytics"))
    assert r["erro_percepcao"] == ERRO_DETECTOR_INDISPONIVEL and r["ok"] is False


def test_classificar_excecao_alheia_nao_e_engolida():
    assert classificar_falha_detector(KeyError("x")) is None


def test_imagem_invalida_publica_erro_e_frame_seguinte_processado():
    ok = {"ok": True, "detections": []}
    n = _no([ImagemInvalida("ruim"), ok])
    n._on_image(object())
    n._on_image(object())
    assert [m.get("erro_percepcao") for m in n._pub.msgs] == [ERRO_IMAGEM_INVALIDA, None]
    assert n._pub.msgs[1] == ok


def test_detector_indisponivel_publica_erro():
    n = _no([DetectorIndisponivel("modelo")])
    n._on_image(object())
    assert n._pub.msgs[0]["erro_percepcao"] == ERRO_DETECTOR_INDISPONIVEL


def test_excecao_alheia_propaga():
    n = _no([KeyError("bug")])
    with pytest.raises(KeyError):
        n._on_image(object())
