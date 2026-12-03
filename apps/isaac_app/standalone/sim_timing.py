"""Passos de tempo da simulacao (funcoes puras, testaveis sem Isaac Sim).

Medicoes da issue #44 (Isaac Sim 6.2, headless): o custo da simulacao e dominado
pelo QUADRO (render RTX, pedestres IRA, ponte ROS: ~20 ms por `simulation_app.update()`),
nao pelo passo de fisica (~2,5 ms). O padrao do Isaac avanca so 1/60 s de simulacao por
quadro; avancar ~1/31 s por quadro (varios passos de fisica por quadro) dobra a taxa
sim/parede. Dois limites medidos:

* o PhysX nao executa mais que ~1/30 s de fisica por quadro (com `rendering_dt` maior o
  excedente e descartado e o tempo de fisica fica atras da timeline);
* o numero de passos por quadro e o piso de `rendering_dt / physics_dt`: um `rendering_dt` que
  e multiplo EXATO do `physics_dt` pode cair um passo abaixo por arredondamento.
"""
from __future__ import annotations

from dataclasses import dataclass

# Maximo de tempo de fisica por quadro aceito pelo PhysX/Kit (medido: com 100 Hz e quadro de
# 1/25 s foram 3 passos = 0,03 s; com 250 Hz, 8 passos = 0,032 s).
MAX_FRAME_PHYSICS_S = 1.0 / 30.0


@dataclass(frozen=True)
class FrameTiming:
    physics_hz: float
    substeps: int          # passos de fisica por quadro renderizado
    rendering_dt: float    # dt a passar para RenderingManager.set_dt

    @property
    def frame_hz(self) -> float:
        """Quadros por segundo de simulacao."""
        return self.physics_hz / self.substeps


def resolve_physics_hz(config: dict | None) -> float:
    """`world.physics_hz` (default 250: o PX4 em lockstep foi validado a 250 Hz)."""
    world = (config or {}).get("world", {}) or {}
    hz = float(world.get("physics_hz", 0) or 0)
    return hz if hz > 0 else 250.0


def plan_frame_timing(render_hz: float, physics_hz: float) -> FrameTiming | None:
    """Escolhe quantos passos de fisica cabem em cada quadro.

    `render_hz <= 0` -> None (deixa o padrao do Isaac). Caso contrario o numero de passos e o inteiro mais
    proximo de `physics_hz / render_hz`, limitado a `MAX_FRAME_PHYSICS_S`, e o `rendering_dt` fica 0,1 %
    acima de `substeps * physics_dt` para o piso do PhysX nunca cair um passo.
    """
    if render_hz <= 0 or physics_hz <= 0:
        return None
    physics_dt = 1.0 / physics_hz
    substeps = max(1, round(physics_hz / render_hz))
    max_substeps = max(1, int(MAX_FRAME_PHYSICS_S / physics_dt + 1e-9))
    substeps = min(substeps, max_substeps)
    return FrameTiming(
        physics_hz=physics_hz,
        substeps=substeps,
        rendering_dt=(substeps + 1e-3) * physics_dt,
    )
