"""Pose do frame (#50, C5) e esperas em tempo simulado (adendo do #45) — puro, sem ROS."""

from __future__ import annotations

import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2_ws" / "src" / "v2_vlm_drone"))

from v2_vlm_drone.frame_pose import PoseBuffer  # noqa: E402
from v2_vlm_drone.waits import esperar  # noqa: E402


# ------------------------------------------------------------------ C5: pose do frame
def test_pose_do_frame_e_a_mais_proxima_nao_posterior():
    b = PoseBuffer()
    for t, x in ((99.0, 1.0), (99.6, 2.0), (100.4, 99.0)):                          # a ultima chegou DEPOIS da imagem
        b.add(t, x, 0.0, 3.0, 0.0)
    pose, motivo = b.no_frame(100.0)
    assert motivo == "" and pose.x == 2.0 and pose.t == 99.6                       # nunca a recebida depois (x=99)
    assert b.no_frame(99.6)[0].x == 2.0                                            # t == t_frame vale (<=)
    assert b.no_frame(99.59)[0].x == 1.0


def test_pose_do_frame_sem_amostra_anterior_ou_velha_demais_nao_inventa_pose():
    b = PoseBuffer()
    assert b.no_frame(10.0) == (None, "sem pose anterior ao frame")
    b.add(10.5, 1.0, 1.0, 1.0, 0.0)
    pose, motivo = b.no_frame(10.0)
    assert pose is None and "sem pose anterior" in motivo                           # so ha pose posterior
    b.add(5.0, 7.0, 7.0, 7.0, 0.0)
    pose, motivo = b.no_frame(10.0, max_atraso_s=1.0)
    assert pose is None and "ha 5.00s" in motivo
    assert b.no_frame(10.0, max_atraso_s=6.0)[0].x == 7.0


def test_historico_de_poses_e_limitado():
    b = PoseBuffer(maxlen=3)
    for i in range(10):
        b.add(float(i), i, 0, 0, 0)
    assert len(b) == 3 and b.no_frame(100.0, max_atraso_s=1000.0)[0].x == 9


# ------------------------------------------------------------------ adendo (a): esperas em tempo simulado
class Relogio:
    """Parede e simulacao simuladas: cada sleep avanca a parede em `dt` e a simulacao em `taxa * dt`."""

    def __init__(self, taxa=0.2, sim0=100.0):
        self.mono, self.sim, self.taxa, self.vivo = 0.0, sim0, taxa, True
        self.dormiu = 0.0

    def sleep(self, s):
        self.mono += s
        self.dormiu += s
        self.sim += s * self.taxa

    def chamar(self, sec):
        return esperar(sec, sim_now=lambda: self.sim, sim_vivo=lambda: self.vivo, sleep=self.sleep, mono=lambda: self.mono)


def test_espera_conta_segundos_simulados_quando_ha_clock():
    r = Relogio(taxa=0.2)
    assert r.chamar(2.0) == "simulacao"
    assert r.sim - 100.0 >= 2.0 - 1e-9 and r.dormiu >= 10.0 - 0.05                    # a 0,2x: ~10 s de parede para 2 s simulados


def test_espera_sem_clock_dorme_em_parede():
    r = Relogio()
    r.vivo = False
    assert r.chamar(1.5) == "parede" and r.dormiu == pytest.approx(1.5)


def test_espera_com_clock_congelado_encerra_pelo_teto_de_parede():
    r = Relogio(taxa=0.0)                                                            # /clock vivo mas parado
    assert r.chamar(2.0) == "teto_parede" and 20.0 <= r.dormiu <= 22.5              # teto = 10 x + 2 s
    assert Relogio().chamar(0.0) == "parede"
