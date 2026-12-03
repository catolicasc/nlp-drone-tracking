"""Logica pura do baseline de varredura fixa (condicao `varredura_fixa` do protocolo c01).

Sem ROS: so a grade de pontos (altura, yaw) e o orcamento de passos, para ser
testada com pytest e reutilizada pelo script scripts/baseline_varredura.py.
"""

from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class PontoGrade:
    indice: int
    altura_m: float
    yaw_deg: float


def alturas_validas(alturas: list[float], min_alt_m: float, max_alt_m: float) -> list[float]:
    """Mantem a ordem, remove duplicatas e recorta aos limites de voo do agente."""
    out: list[float] = []
    for a in alturas:
        z = min(max(float(a), float(min_alt_m)), float(max_alt_m))
        if all(abs(z - v) > 1e-6 for v in out):
            out.append(z)
    return out


def grade_varredura(alturas: list[float], yaw_step_deg: float, *, min_alt_m: float, max_alt_m: float) -> list[PontoGrade]:
    """Grade fixa: para cada altura (ordem dada), yaws 0, step, 2*step, ... < 360.

    8 x 45 graus em 3 alturas = 24 pontos (protocolo c01). A primeira altura e
    tambem a de decolagem.
    """
    step = float(yaw_step_deg)
    if not (0.0 < step <= 360.0):
        raise ValueError(f"yaw_step_deg invalido: {yaw_step_deg}")
    # multiplos do passo ESTRITAMENTE menores que 360 (um passo que nao divide o circulo, como 110,
    # gera 0/110/220/330; `round(360/step)` perdia o 330)
    yaws: list[float] = []
    k = 0
    while k * step < 360.0 - 1e-9:
        yaws.append(round(k * step, 6))
        k += 1
    pontos: list[PontoGrade] = []
    for z in alturas_validas(alturas, min_alt_m, max_alt_m):
        for yaw in yaws:
            pontos.append(PontoGrade(indice=len(pontos) + 1, altura_m=z, yaw_deg=yaw))
    if not pontos:
        raise ValueError("grade vazia: verifique alturas e limites")
    return pontos
