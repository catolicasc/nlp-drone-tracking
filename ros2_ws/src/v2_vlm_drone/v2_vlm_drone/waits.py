"""Esperas em tempo de simulacao (issue #50, adendo do #45) — puro, sem ROS.

A taxa sim/parede < 1 faz um `sleep(settle)` de parede valer menos tempo simulado (a 0,2x, 5x menos): o drone
nao assentou quando o YOLO roda. Com `/clock` vivo a espera passa a contar segundos SIMULADOS, com teto de
parede (clock congelado nao trava a missao). Timeouts de servico MAVROS continuam em parede (latencia de RPC,
nao fisica do voo).
"""

from __future__ import annotations

from typing import Callable

TETO_FATOR = 10.0
TETO_FIXO_S = 2.0


def esperar(
    sec: float,
    *,
    sim_now: Callable[[], float | None],
    sim_vivo: Callable[[], bool],
    sleep: Callable[[float], None],
    mono: Callable[[], float],
    passo_s: float = 0.02,
) -> str:
    """Espera `sec`: segundos simulados com `/clock` vivo no inicio, senao parede. Retorna a base usada:
    `simulacao` | `parede` | `teto_parede` (clock vivo que parou de avancar: encerrou pelo teto de parede)."""
    sec = max(float(sec), 0.0)
    if sec == 0.0:
        return "parede"
    t0_sim = sim_now() if sim_vivo() else None
    if t0_sim is None:
        sleep(sec)
        return "parede"
    t0 = mono()
    teto = sec * TETO_FATOR + TETO_FIXO_S
    while True:
        agora = sim_now()
        if agora is not None and agora - t0_sim >= sec:
            return "simulacao"
        if mono() - t0 >= teto:
            return "teto_parede"
        sleep(passo_s)
