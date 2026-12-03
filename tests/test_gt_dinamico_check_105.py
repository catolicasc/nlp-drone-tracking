"""Verificador de GT por quadro do smoke (issue #105): faixa de yaw da pose e o erro relativo pedestre - vitima no mesmo quadro
(`scripts/v2_gt_dinamico_check.py`), sem Isaac nem ROS vivo: um `Escuta` falso com um quadro sintetico."""

from __future__ import annotations

import math
import sys
from collections import Counter
from pathlib import Path
from types import SimpleNamespace

import pytest

pytest.importorskip("rclpy")
pytest.importorskip("vision_msgs")
RAIZ = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RAIZ / "scripts"))
sys.path.insert(0, str(RAIZ / "scripts" / "lib"))

import v2_gt_dinamico_check as chk  # noqa: E402
from v2_vlm_drone import postura_caixa as pc  # noqa: E402

INTR = {"width": 960, "height": 540, "fx": 824.6, "fy": 824.6, "cx": 480.0, "cy": 270.0}
WH = (960.0, 540.0)


def _quat_yaw(yaw_deg: float) -> list[float]:
    h = math.radians(yaw_deg) / 2.0
    return [0.0, 0.0, math.sin(h), math.cos(h)]


@pytest.mark.parametrize("yaw,faixa", [(0.0, 0), (20.0, 0), (25.0, 45), (90.0, 90), (180.0, 180), (-90.0, 270), (350.0, 0)])
def test_faixa_yaw_do_quaternion_e_do_yaw_da_pose_estatica(yaw, faixa):
    assert chk._faixa_yaw({"quat_xyzw": _quat_yaw(yaw)}) == faixa
    assert chk._faixa_yaw({"yaw_deg": yaw}) == faixa        # pose estatica do spawn (sem PX4): nao tem quaternion


def test_erro_relativo_pedestre_menos_vitima_no_mesmo_quadro_sem_px4():
    """Quadro com as duas classes na pose estatica: o relativo (pedestre - vitima) sai, sem KeyError de quaternion."""
    montagem = pc.MontagemCamera(25.0, (0.18, 0.0, -0.01))
    spawn = (0.0, 0.0, 10.0)
    vitimas = {"/World/Victims/victim_1": (20.0, 0.0, 0.0)}
    serie = [(4.5, (15.0, 1.0, 0.0)), (5.5, (15.0, 1.0, 0.0))]
    dets = [{"prim": "/World/Victims/victim_1", "classe": "vitima", "vis": 1.0, "bbox": [440.0, 250.0, 520.0, 262.0]},
            {"prim": "/World/Characters/pedestrians/pedestrians_0", "classe": "pedestre", "vis": 1.0, "bbox": [420.0, 200.0, 440.0, 260.0]}]
    n = SimpleNamespace(dets=[(5_000_000_000, dets)], img_wall=[], mavros=[], mavros_base=Counter(),
                        poses_serie={"/World/Characters/pedestrians/pedestrians_0": serie})
    r = chk._erros_por_alvo(n, "estatica", spawn, vitimas, montagem, INTR, WH)
    assert r["associacao"] == {"estatica": 1}
    assert r["relativo_pedestre_menos_vitima_px"]["quadros"] == 1
    assert r["relativo_pedestre_menos_vitima_px"]["du_mediana_assinada"] is not None
    assert set(r["du_mediana_por_faixa_de_yaw"]) == {"0"}
