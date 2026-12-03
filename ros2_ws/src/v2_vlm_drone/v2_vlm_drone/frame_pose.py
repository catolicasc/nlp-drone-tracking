"""Pose associada ao FRAME (issue #50, achado C5) — puro, sem ROS.

A imagem e a pose chegam em callbacks distintos. A pose de um frame e a MEDIDA mais proxima NAO
POSTERIOR ao instante em que a imagem foi recebida: usar "a pose mais recente" no momento da
captura associava ao frame uma pose recebida depois dele (o drone ja se mexeu).
Todos os tempos sao do MESMO relogio (monotonico de recepcao).
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from typing import Any, Deque


@dataclass(frozen=True)
class FrameRegistro:
    """Registro IMUTAVEL publicado pelo callback de imagem (issue #55, C5): imagem + os tres carimbos de recepcao.
    O callback troca a referencia inteira de uma vez; quem le pega a referencia UMA vez e deriva tudo dela
    (pose, relogios, idade), de modo que um frame novo recebido no meio da percepcao nao se mistura com o anterior."""
    image: Any
    t_mono: float           # recepcao, relogio monotonico (o mesmo do PoseBuffer)
    t_wall: float           # recepcao, relogio de parede (time.time)
    t_sim: float | None     # recepcao, tempo simulado (/clock vivo) ou None


@dataclass(frozen=True)
class PoseAmostra:
    t: float            # instante de recepcao (relogio monotonico)
    x: float
    y: float
    z: float
    yaw: float          # rad
    # orientacao completa (quaternion x, y, z, w) de /mavros/local_position/pose (ENU); None em amostras legadas (#92)
    quat: tuple[float, float, float, float] | None = None


class PoseBuffer:
    """Historico curto de poses medidas (por padrao ~5 s a 50 Hz)."""

    def __init__(self, maxlen: int = 256) -> None:
        self._buf: Deque[PoseAmostra] = deque(maxlen=int(maxlen))

    def add(self, t: float, x: float, y: float, z: float, yaw: float,
            quat: tuple[float, float, float, float] | None = None) -> None:
        q = None if quat is None else tuple(float(v) for v in quat)
        self._buf.append(PoseAmostra(float(t), float(x), float(y), float(z), float(yaw), q))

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
