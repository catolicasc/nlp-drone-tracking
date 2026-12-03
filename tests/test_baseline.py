"""Grade do baseline varredura_fixa (issue #3) — puro, sem ROS."""

from __future__ import annotations

import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2_ws" / "src" / "v2_vlm_drone"))

from v2_vlm_drone.baseline import alturas_validas, grade_varredura  # noqa: E402


def test_grade_padrao_do_protocolo_8x45_em_3_alturas():
    g = grade_varredura([3, 6, 9], 45, min_alt_m=0.5, max_alt_m=10.0)
    assert len(g) == 24
    assert [p.indice for p in g] == list(range(1, 25))
    assert g[0].altura_m == 3 and g[0].yaw_deg == 0 and g[7].yaw_deg == 315
    assert g[8].altura_m == 6 and g[16].altura_m == 9
    assert {p.yaw_deg for p in g} == {0, 45, 90, 135, 180, 225, 270, 315}


def test_alturas_recortadas_aos_limites_e_sem_duplicatas():
    assert alturas_validas([0.1, 3, 3, 12], 0.5, 10.0) == [0.5, 3.0, 10.0]
    g = grade_varredura([12, 15], 90, min_alt_m=0.5, max_alt_m=10.0)
    assert len(g) == 4 and all(p.altura_m == 10.0 for p in g)


def test_parametros_invalidos():
    with pytest.raises(ValueError):
        grade_varredura([3], 0, min_alt_m=0.5, max_alt_m=10)
    with pytest.raises(ValueError):
        grade_varredura([], 45, min_alt_m=0.5, max_alt_m=10)
