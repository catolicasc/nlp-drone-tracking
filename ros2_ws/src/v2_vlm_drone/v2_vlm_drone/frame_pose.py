"""Pose e calibracao associadas ao FRAME (issues #50, #102) — puro, sem ROS.

A imagem e a pose chegam em callbacks distintos. A pose de um frame e a MEDIDA mais proxima NAO
POSTERIOR ao instante em que a imagem foi recebida: usar "a pose mais recente" no momento da
captura associava ao frame uma pose recebida depois dele (o drone ja se mexeu).
Todos os tempos sao do MESMO relogio (monotonico de recepcao).

Associacao GEOMETRICA (#102): a re-projecao do pe da caixa exige pose e intrinsecos do INSTANTE do quadro. So se
aceita amostra da MESMA base temporal do carimbo de origem da imagem (simulacao x simulacao, parede x parede) com
atraso <= tolerancia (`associar_pose_ao_quadro`, `associar_camera_info_ao_quadro`); base diferente, carimbo ausente ou
atraso maior = `indisponivel` com o motivo. A pose casada so pela recepcao (MAVROS em parede x imagem simulada) fica
no resultado como medida informativa, nunca como pose 6-DoF nem como base de projecao.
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
ASSOCIACAO_INDISPONIVEL = "indisponivel"  # sem associacao confiavel (base distinta, carimbo ausente, atraso > tolerancia)
ASSOCIACOES_QUADRO = (ASSOCIACAO_ORIGEM, ASSOCIACAO_INDISPONIVEL)   # valores de `associacao_quadro.*.associacao`
# Tolerancias PADRAO (s) do atraso entre o carimbo do quadro e o da pose / do CameraInfo (parametros do no do agente,
# `frame_pose_dt_max_s` e `camera_info_dt_max_s`; registrados em `started.amostragem`, #102). Pose: ~3 periodos de
# /mavros/local_position/pose (30-50 Hz): mais velha que isso = fluxo parado, e a 30 deg/s de yaw 0,1 s ja deslocam
# o raio ~3 graus (~2 m a 40 m de distancia). CameraInfo: intrinsecos estaticos, so se exige que seja da mesma camera
# e da mesma epoca; o Isaac o publica com o mesmo carimbo da imagem.
POSE_DT_MAX_S_PADRAO = 0.1
CAMERA_INFO_DT_MAX_S_PADRAO = 0.5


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
    frame_id: str = ""                       # `header.frame_id` da imagem (a CameraInfo precisa ser do mesmo, #102)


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

    def bases(self) -> tuple[str, ...]:
        """Bases temporais (ordenadas) das amostras com carimbo de origem."""
        return tuple(sorted({s.base_origem for s in self._buf if s.t_origem is not None}))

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


@dataclass(frozen=True)
class AssociacaoQuadro:
    """Resultado da associacao de uma fonte (pose ou CameraInfo) ao quadro (#102): `associacao` = `origem` (mesma
    base, atraso <= `tol_s`) ou `indisponivel` com o `motivo`. `dt_s` = atraso medido (None se nao deu para medir)."""
    associacao: str
    base: str                    # base temporal do carimbo do QUADRO
    dt_s: float | None
    tol_s: float
    motivo: str = ""

    @property
    def associada(self) -> bool:
        return self.associacao == ASSOCIACAO_ORIGEM

    def to_dict(self) -> dict[str, Any]:
        return {"associacao": self.associacao, "base": self.base, "dt_s": self.dt_s, "tol_s": self.tol_s,
                "motivo": self.motivo}


def _tolerancia_valida(tol_s: float) -> float:
    t = float(tol_s)
    if not math.isfinite(t) or t < 0.0:
        raise ValueError(f"tolerancia de associacao invalida: {tol_s!r} (esperado numero finito >= 0)")
    return t


def _indisponivel(base: str, tol_s: float, motivo: str, dt_s: float | None = None) -> AssociacaoQuadro:
    return AssociacaoQuadro(ASSOCIACAO_INDISPONIVEL, base, dt_s, tol_s, motivo)


def associar_pose_ao_quadro(historico: PoseBuffer, t_quadro: float | None, base_quadro: str,
                            tol_s: float) -> tuple[PoseAmostra | None, AssociacaoQuadro]:
    """(amostra, associacao): a pose do instante do quadro, so se for da MESMA base temporal do carimbo de origem da
    imagem (`base_quadro`) e anterior-ou-igual a ele com atraso <= `tol_s` (a pose nunca vem do futuro do quadro, #50).
    Quadro sem carimbo valido, historico sem a base do quadro (ex.: imagem em tempo simulado e MAVROS em parede) ou
    atraso maior = (None, `indisponivel` com o motivo): nunca se cai na ordem de recepcao."""
    tol = _tolerancia_valida(tol_s)
    if t_quadro is None or base_quadro == BASE_DESCONHECIDA:
        return None, _indisponivel(base_quadro, tol, "quadro sem carimbo de origem valido (header.stamp zerado)")
    if not historico.ha_base(base_quadro):
        bases = historico.bases()
        onde = f"poses na base {'/'.join(bases)}" if bases else "sem pose com carimbo de origem"
        return None, _indisponivel(base_quadro, tol, f"base temporal distinta: quadro em {base_quadro}, {onde}")
    amostra, motivo = historico.no_frame_origem(float(t_quadro), base_quadro, tol)
    if amostra is None:
        return None, _indisponivel(base_quadro, tol, motivo)
    return amostra, AssociacaoQuadro(ASSOCIACAO_ORIGEM, base_quadro, float(t_quadro) - float(amostra.t_origem), tol)  # type: ignore[arg-type]


def associar_camera_info_ao_quadro(intr: dict[str, Any] | None, frame_id_quadro: str, t_quadro: float | None,
                                   base_quadro: str, tol_s: float) -> AssociacaoQuadro:
    """Os intrinsecos (`intrinsecos_de_camera_info`) so valem para o quadro se `frame_id` for IGUAL ao da imagem e o
    carimbo estiver na MESMA base com |atraso| <= `tol_s` (um CameraInfo de outra camera ou de outra epoca nao e a
    calibracao deste quadro, #102). Sem isso = `indisponivel` com o motivo (a projecao vira `calibracao_indisponivel`)."""
    tol = _tolerancia_valida(tol_s)
    if intr is None:
        return _indisponivel(base_quadro, tol, "sem /drone/camera/camera_info recebido")
    id_ci, id_img = str(intr.get("frame_id") or "").strip(), str(frame_id_quadro or "").strip()
    if not id_img:
        return _indisponivel(base_quadro, tol, "imagem sem frame_id (header.frame_id vazio)")
    if id_ci != id_img:
        return _indisponivel(base_quadro, tol, f"camera_info de outro frame_id ({id_ci!r} != {id_img!r} da imagem)")
    t_ci = intr.get("t_origem_s")
    base_ci = base_do_carimbo(t_ci if isinstance(t_ci, (int, float)) and not isinstance(t_ci, bool) else None)
    if t_quadro is None or base_quadro == BASE_DESCONHECIDA:
        return _indisponivel(base_quadro, tol, "quadro sem carimbo de origem valido (header.stamp zerado)")
    if base_ci == BASE_DESCONHECIDA:
        return _indisponivel(base_quadro, tol, "camera_info sem carimbo de origem valido")
    if base_ci != base_quadro:
        return _indisponivel(base_quadro, tol, f"base temporal distinta: quadro em {base_quadro}, camera_info em {base_ci}")
    dt = abs(float(t_quadro) - float(t_ci))
    if dt > tol:
        return _indisponivel(base_quadro, tol, f"camera_info a {dt:.2f}s do quadro (> {tol:g}s)", dt)
    return AssociacaoQuadro(ASSOCIACAO_ORIGEM, base_quadro, dt, tol)
