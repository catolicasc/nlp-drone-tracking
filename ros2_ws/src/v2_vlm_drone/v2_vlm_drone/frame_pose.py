"""Pose associada ao FRAME (issue #50, achado C5) — puro, sem ROS.

A imagem e a pose chegam em callbacks distintos. A pose de um frame e a MEDIDA mais proxima NAO
POSTERIOR ao instante em que a imagem foi recebida: usar "a pose mais recente" no momento da
captura associava ao frame uma pose recebida depois dele (o drone ja se mexeu).
Todos os tempos sao do MESMO relogio (monotonico de recepcao).
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from typing import Deque


@dataclass(frozen=True)
class PoseAmostra:
    t: float            # instante de recepcao (relogio monotonico)
    x: float
    y: float
    z: float
    yaw: float          # rad


class PoseBuffer:
    """Historico curto de poses medidas (por padrao ~5 s a 50 Hz)."""

    def __init__(self, maxlen: int = 256) -> None:
        self._buf: Deque[PoseAmostra] = deque(maxlen=int(maxlen))

    def add(self, t: float, x: float, y: float, z: float, yaw: float) -> None:
        self._buf.append(PoseAmostra(float(t), float(x), float(y), float(z), float(yaw)))

    def __len__(self) -> int:
        return len(self._buf)

    def no_frame(self, t_frame: float, max_atraso_s: float = 1.0) -> tuple[PoseAmostra | None, str]:
        """(pose, motivo): a amostra de maior `t <= t_frame`. Sem amostra anterior, ou com a anterior mais velha
        que `max_atraso_s` em relacao ao frame, devolve (None, motivo): nao ha pose confiavel DESTE frame."""
        melhor: PoseAmostra | None = None
        for s in self._buf:
            if s.t <= t_frame and (melhor is None or s.t > melhor.t):
                melhor = s
        if melhor is None:
            return None, "sem pose anterior ao frame"
        atraso = t_frame - melhor.t
        if atraso > max_atraso_s:
            return None, f"pose anterior ao frame ha {atraso:.2f}s (> {max_atraso_s:g}s)"
        return melhor, ""
