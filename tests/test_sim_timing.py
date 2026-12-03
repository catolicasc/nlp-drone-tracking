"""Passos de tempo do app Isaac (issue #44): funcoes puras."""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "apps" / "isaac_app" / "standalone"))

from sim_timing import MAX_FRAME_PHYSICS_S, plan_frame_timing, resolve_physics_hz  # noqa: E402


def test_render_zero_deixa_padrao():
    assert plan_frame_timing(0, 250) is None
    assert plan_frame_timing(-1, 250) is None


def test_250hz_30fps_vira_8_passos():
    t = plan_frame_timing(30, 250)
    assert t.substeps == 8
    assert math.isclose(t.frame_hz, 31.25)
    # dt acima de 8 passos para o piso do PhysX nao perder um passo, mas < 9 passos
    assert 8 / 250 < t.rendering_dt < 9 / 250


def test_125hz_30fps_vira_4_passos():
    t = plan_frame_timing(30, 125)
    assert t.substeps == 4
    assert math.isclose(t.frame_hz, 31.25)


def test_limite_de_fisica_por_quadro():
    # 10 fps pediria 25 passos (0,1 s), mas o PhysX so executa ~1/30 s por quadro
    t = plan_frame_timing(10, 250)
    assert t.substeps * (1 / 250) <= MAX_FRAME_PHYSICS_S + 1e-9
    assert t.substeps == 8


def test_quadro_mais_rapido_que_fisica():
    t = plan_frame_timing(1000, 250)
    assert t.substeps == 1


def test_resolve_physics_hz():
    assert resolve_physics_hz({}) == 250.0
    assert resolve_physics_hz({"world": {"physics_hz": 125}}) == 125.0
    assert resolve_physics_hz({"world": {"physics_hz": 0}}) == 250.0
