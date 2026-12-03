"""Relogio da missao: orcamento de tempo (base simulada ou de parede) mais teto de parede (#71).

Modulo puro (sem ROS, sem relogio proprio): quem chama fornece `agora_mono` (monotonico de parede),
`sim_now` (segundos de /clock ou None) e `sim_vivo` (o /clock chegou ha pouco). Assim os tres regimes
- sim vivo, sim parado (cai para parede) e sem orcamento (so o teto de parede) - testam-se sem ROS.
"""
from __future__ import annotations

from dataclasses import dataclass

BASE_SIMULACAO = "simulacao"
BASE_PAREDE = "parede"


@dataclass
class RelogioMissao:
    t0_mono: float | None = None
    t0_sim: float | None = None
    deadline_s: float | None = None
    wall_cap_s: float = 3600.0

    @property
    def iniciado(self) -> bool:
        return self.t0_mono is not None

    def iniciar(self, t0_mono: float, t0_sim: float | None, deadline_s: float | None, wall_cap_s: float = 3600.0) -> None:
        self.t0_mono = float(t0_mono)
        self.t0_sim = None if t0_sim is None else float(t0_sim)
        self.deadline_s = float(deadline_s) if deadline_s else None
        self.wall_cap_s = float(wall_cap_s)

    def _parede(self, agora_mono: float) -> float:
        return agora_mono - float(self.t0_mono)

    def decorrido(self, agora_mono: float, sim_now: float | None, sim_vivo: bool) -> tuple[float, str]:
        """(segundos desde `iniciar`, base): `simulacao` se havia /clock no inicio e ainda esta vivo; senao `parede`."""
        if self.t0_mono is None:
            return 0.0, BASE_PAREDE
        if self.t0_sim is not None and sim_vivo and sim_now is not None:
            return float(sim_now) - self.t0_sim, BASE_SIMULACAO
        return self._parede(agora_mono), BASE_PAREDE

    def excedido(self, agora_mono: float, sim_now: float | None, sim_vivo: bool) -> tuple[bool, str]:
        """(estourou, motivo): orcamento na base do relogio da missao OU teto de parede (clock congelado)."""
        if self.t0_mono is None:
            return False, ""
        decorrido, base = self.decorrido(agora_mono, sim_now, sim_vivo)
        if self.deadline_s is not None and decorrido > self.deadline_s:
            return True, f"orcamento de tempo excedido ({decorrido:.0f}s {base} > {self.deadline_s:.0f}s)"
        parede = self._parede(agora_mono)
        if parede > self.wall_cap_s:
            return True, f"teto de parede excedido ({parede:.0f}s > {self.wall_cap_s:.0f}s; clock de simulacao parado?)"
        return False, ""

    def restante(self, agora_mono: float, sim_now: float | None, sim_vivo: bool) -> float | None:
        """Menor entre o que resta do orcamento (base da missao) e do teto de parede; None antes de `iniciar`."""
        if self.t0_mono is None:
            return None
        restos = [self.wall_cap_s - self._parede(agora_mono)]
        if self.deadline_s is not None:
            restos.append(self.deadline_s - self.decorrido(agora_mono, sim_now, sim_vivo)[0])
        return min(restos)
