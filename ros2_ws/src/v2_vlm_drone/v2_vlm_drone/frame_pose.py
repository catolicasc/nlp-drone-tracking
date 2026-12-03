"""Pose associada ao FRAME (issue #50, achado C5) — puro, sem ROS.

A imagem e a pose chegam em callbacks distintos. A pose de um frame e a MEDIDA mais proxima NAO
POSTERIOR ao instante em que a imagem foi recebida: usar "a pose mais recente" no momento da
captura associava ao frame uma pose recebida depois dele (o drone ja se mexeu).
Todos os tempos sao do MESMO relogio (monotonico de recepcao).
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass
from typing import Any, Deque

# Base temporal de um carimbo de ORIGEM (`header.stamp`): a imagem do Isaac traz tempo simulado; o MAVROS roda com
# use_sim_time:=false e carimba em tempo de parede (epoch). Carimbos de bases diferentes NAO se comparam (#96).
BASE_SIM = "simulacao"
BASE_PAREDE = "parede"
BASE_DESCONHECIDA = "desconhecida"       # carimbo zerado/ausente/nao finito
EPOCH_MIN_S = 1.0e9                      # >= isto e epoch (parede); abaixo, tempo simulado desde o inicio do sim
ASSOCIACAO_ORIGEM = "origem"             # pose casada pelo carimbo de origem (mesma base temporal do frame)
ASSOCIACAO_RECEPCAO = "recepcao"         # sem base comum: pose casada pela ordem/instante de recepcao (menos rigoroso)


def base_do_carimbo(stamp_s: float | None) -> str:
    """`simulacao` | `parede` | `desconhecida` para um carimbo de origem em segundos (0/None/nao finito = desconhecida)."""
    if stamp_s is None or isinstance(stamp_s, bool) or not math.isfinite(stamp_s) or stamp_s <= 0.0:
        return BASE_DESCONHECIDA
    return BASE_PAREDE if stamp_s >= EPOCH_MIN_S else BASE_SIM


@dataclass(frozen=True)
class FrameRegistro:
    """Registro IMUTAVEL publicado pelo callback de imagem (issue #55, C5): imagem + os tres carimbos de recepcao.
    O callback troca a referencia inteira de uma vez; quem le pega a referencia UMA vez e deriva tudo dela
    (pose, relogios, idade), de modo que um frame novo recebido no meio da percepcao nao se mistura com o anterior."""
    image: Any
    t_mono: float           # recepcao, relogio monotonico (o mesmo do PoseBuffer)
    t_wall: float           # recepcao, relogio de parede (time.time)
    t_sim: float | None     # recepcao, tempo simulado (/clock vivo) ou None
    t_origem: float | None = None            # `header.stamp` da imagem (s), None se zerado
    base_origem: str = BASE_DESCONHECIDA     # base temporal de `t_origem`


@dataclass(frozen=True)
class PoseAmostra:
    t: float            # instante de recepcao (relogio monotonico)
    x: float
    y: float
    z: float
    yaw: float          # rad
    # orientacao completa (quaternion x, y, z, w) de /mavros/local_position/pose (ENU); None em amostras legadas (#92)
    quat: tuple[float, float, float, float] | None = None
    t_origem: float | None = None            # `header.stamp` da pose (s) e sua base (#96); None em amostra legada
    base_origem: str = BASE_DESCONHECIDA


class PoseBuffer:
    """Historico curto de poses medidas (por padrao ~5 s a 50 Hz)."""

    def __init__(self, maxlen: int = 256) -> None:
        self._buf: Deque[PoseAmostra] = deque(maxlen=int(maxlen))

    def add(self, t: float, x: float, y: float, z: float, yaw: float,
            quat: tuple[float, float, float, float] | None = None, t_origem: float | None = None) -> None:
        q = None if quat is None else tuple(float(v) for v in quat)
        base = base_do_carimbo(t_origem)
        self._buf.append(PoseAmostra(float(t), float(x), float(y), float(z), float(yaw), q,
                                     float(t_origem) if base != BASE_DESCONHECIDA else None, base))

    def no_frame_origem(self, t_origem: float, base: str,
                        max_atraso_s: float = 1.0) -> tuple[PoseAmostra | None, str]:
        """(pose, motivo) pelo CARIMBO DE ORIGEM: a amostra de maior `t_origem <= t_origem` do frame, so entre as da
        MESMA `base` temporal. Sem pose na base, sem pose anterior ou mais velha que `max_atraso_s` = (None, motivo):
        nao ha associacao confiavel (nunca cai na ordem de recepcao quando as bases batem)."""
        mesma = [s for s in self._buf if s.base_origem == base and s.t_origem is not None]
        if not mesma:
            return None, f"sem pose com carimbo de origem na base {base}"
        anteriores = [s for s in mesma if s.t_origem <= t_origem]   # type: ignore[operator]
        if not anteriores:
            return None, "sem pose de origem anterior ao frame"
        melhor = max(anteriores, key=lambda s: s.t_origem)          # type: ignore[arg-type,return-value]
        atraso = t_origem - melhor.t_origem                          # type: ignore[operator]
        if atraso > max_atraso_s:
            return None, f"pose de origem anterior ao frame ha {atraso:.2f}s (> {max_atraso_s:g}s)"
        return melhor, ""

    def ha_base(self, base: str) -> bool:
        """Ha ao menos uma amostra com carimbo de origem na `base`."""
        return any(s.base_origem == base and s.t_origem is not None for s in self._buf)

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
