"""Pose e calibracao associadas ao FRAME (issues #50, #102) — puro, sem ROS.

A imagem e a pose chegam em callbacks distintos. A pose de um frame e a MEDIDA mais proxima NAO
POSTERIOR ao instante em que a imagem foi recebida: usar "a pose mais recente" no momento da
captura associava ao frame uma pose recebida depois dele (o drone ja se mexeu).
Todos os tempos sao do MESMO relogio (monotonico de recepcao).

CARIMBOS DE ORIGEM EM NS INTEIROS (#109, achado 8): `header.stamp` e guardado e comparado como inteiro em nanossegundos;
a tolerancia (s) e convertida para ns UMA vez (`tolerancia_ns`) e a comparacao `atraso_ns <= tol_ns` e exata (o limite e
INCLUSIVO). Em segundos float, `42.0 - 41.9 = 0.10000000000000142` rejeitava o atraso nominal de 0,1 s e, em tempo de
parede (epoch ~1.7e9 s, resolucao do float ~2,4e-7 s), a ordem de 1 ns se perdia (pose 1 ns POSTERIOR aceita). Os
campos em segundos (`t_origem`, `dt_s`) ficam so para relatorio, derivados dos ns.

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
NS_POR_S = 1_000_000_000
ASSOCIACOES_QUADRO = (ASSOCIACAO_ORIGEM, ASSOCIACAO_INDISPONIVEL)   # valores de `associacao_quadro.*.associacao`
# Tolerancias PADRAO (s) do atraso entre o carimbo do quadro e o da pose / do CameraInfo (parametros do no do agente,
# `frame_pose_dt_max_s` e `camera_info_dt_max_s`; registrados em `started.amostragem`, #102). Pose: ~3 periodos de
# /mavros/local_position/pose (30-50 Hz): mais velha que isso = fluxo parado, e a 30 deg/s de yaw 0,1 s ja deslocam
# o raio ~3 graus (~2 m a 40 m de distancia). CameraInfo: intrinsecos estaticos, so se exige que seja da mesma camera
# e da mesma epoca; o Isaac o publica com o mesmo carimbo da imagem.
POSE_DT_MAX_S_PADRAO = 0.1
CAMERA_INFO_DT_MAX_S_PADRAO = 0.5


def ns_de_segundos(t_s: float | None) -> int | None:
    """Carimbo em segundos (float) -> ns inteiro; None/bool/nao finito -> None. Ponte para entradas em segundos (testes,
    mensagens antigas); o caminho de producao entra com o ns inteiro do `header.stamp` e nao passa por aqui."""
    if t_s is None or isinstance(t_s, bool) or not isinstance(t_s, (int, float)) or not math.isfinite(t_s):
        return None
    return round(float(t_s) * NS_POR_S)


def tolerancia_ns(tol_s: float) -> int:
    """Tolerancia de associacao (s) -> ns inteiro, convertida UMA vez (finita e >= 0, senao ValueError)."""
    t = float(tol_s)
    if not math.isfinite(t) or t < 0.0:
        raise ValueError(f"tolerancia de associacao invalida: {tol_s!r} (esperado numero finito >= 0)")
    return round(t * NS_POR_S)


def base_do_carimbo_ns(stamp_ns: int | None) -> str:
    """`simulacao` | `parede` | `desconhecida` para um carimbo de origem em ns (0/None = desconhecida)."""
    if stamp_ns is None or isinstance(stamp_ns, bool) or stamp_ns <= 0:
        return BASE_DESCONHECIDA
    return BASE_PAREDE if stamp_ns >= round(EPOCH_MIN_S * NS_POR_S) else BASE_SIM


def base_do_carimbo(stamp_s: float | None) -> str:
    """`simulacao` | `parede` | `desconhecida` para um carimbo de origem em segundos (0/None/nao finito = desconhecida)."""
    return base_do_carimbo_ns(ns_de_segundos(stamp_s))


@dataclass(frozen=True)
class FrameRegistro:
    """Registro IMUTAVEL publicado pelo callback de imagem (issue #55, C5): imagem + os tres carimbos de recepcao.
    O callback troca a referencia inteira de uma vez; quem le pega a referencia UMA vez e deriva tudo dela
    (pose, relogios, idade), de modo que um frame novo recebido no meio da percepcao nao se mistura com o anterior."""
    image: Any
    t_mono: float           # recepcao, relogio monotonico (o mesmo do PoseBuffer)
    t_wall: float           # recepcao, relogio de parede (time.time)
    t_sim: float | None     # recepcao, tempo simulado (/clock vivo) ou None
    t_origem: float | None = None            # `header.stamp` da imagem (s, so relatorio), None se zerado
    base_origem: str = BASE_DESCONHECIDA     # base temporal de `t_origem`
    frame_id: str = ""                       # `header.frame_id` da imagem (a CameraInfo precisa ser do mesmo, #102)
    t_origem_ns: int | None = None           # `header.stamp` da imagem em ns INTEIROS: o valor que se compara (#109)

    def __post_init__(self) -> None:
        # um dos dois basta: o ns e a fonte; o float em segundos e derivado (ou, em entrada legada, o ns e arredondado dele)
        if self.t_origem_ns is None and self.t_origem is not None:
            object.__setattr__(self, "t_origem_ns", ns_de_segundos(self.t_origem))
        elif self.t_origem is None and self.t_origem_ns is not None:
            object.__setattr__(self, "t_origem", self.t_origem_ns / NS_POR_S)


@dataclass(frozen=True)
class PoseAmostra:
    t: float            # instante de recepcao (relogio monotonico)
    x: float
    y: float
    z: float
    yaw: float          # rad
    # orientacao completa (quaternion x, y, z, w) de /mavros/local_position/pose (ENU); None em amostras legadas (#92)
    quat: tuple[float, float, float, float] | None = None
    t_origem: float | None = None            # `header.stamp` da pose (s, so relatorio) e sua base (#96); None em amostra legada
    base_origem: str = BASE_DESCONHECIDA
    t_origem_ns: int | None = None           # `header.stamp` da pose em ns INTEIROS: o valor que se compara (#109)


class PoseBuffer:
    """Historico curto de poses medidas (por padrao ~5 s a 50 Hz)."""

    def __init__(self, maxlen: int = 256) -> None:
        self._buf: Deque[PoseAmostra] = deque(maxlen=int(maxlen))

    def add(self, t: float, x: float, y: float, z: float, yaw: float,
            quat: tuple[float, float, float, float] | None = None, t_origem: float | None = None,
            t_origem_ns: int | None = None) -> None:
        """`t_origem_ns` (inteiro, `header.stamp` da pose) e a entrada de producao; `t_origem` (s) e a entrada legada,
        convertida uma vez para ns. Carimbo zerado/ausente = amostra sem origem (base desconhecida)."""
        q = None if quat is None else tuple(float(v) for v in quat)
        ns = t_origem_ns if t_origem_ns is not None else ns_de_segundos(t_origem)
        base = base_do_carimbo_ns(ns)
        if base == BASE_DESCONHECIDA:
            ns = None
        self._buf.append(PoseAmostra(float(t), float(x), float(y), float(z), float(yaw), q,
                                     ns / NS_POR_S if ns is not None else None, base, ns))

    def no_frame_origem(self, t_origem_ns: int, base: str,
                        max_atraso_ns: int = NS_POR_S) -> tuple[PoseAmostra | None, str]:
        """(pose, motivo) pelo CARIMBO DE ORIGEM, em ns INTEIROS: a amostra de maior `t_origem_ns <= t_origem_ns` do
        frame, so entre as da MESMA `base` temporal (pose 1 ns POSTERIOR ao frame e rejeitada, em sim e em parede).
        Sem pose na base, sem pose anterior ou mais velha que `max_atraso_ns` (limite INCLUSIVO: atraso == tolerancia e
        aceito) = (None, motivo): nao ha associacao confiavel (nunca cai na ordem de recepcao quando as bases batem)."""
        mesma = [s for s in self._buf if s.base_origem == base and s.t_origem_ns is not None]
        if not mesma:
            return None, f"sem pose com carimbo de origem na base {base}"
        anteriores = [s for s in mesma if s.t_origem_ns <= t_origem_ns]   # type: ignore[operator]
        if not anteriores:
            return None, "sem pose de origem anterior ao frame"
        melhor = max(anteriores, key=lambda s: s.t_origem_ns)             # type: ignore[arg-type,return-value]
        atraso_ns = t_origem_ns - melhor.t_origem_ns                       # type: ignore[operator]
        if atraso_ns > max_atraso_ns:
            return None, (f"pose de origem anterior ao frame ha {atraso_ns / NS_POR_S:.2f}s "
                          f"(> {max_atraso_ns / NS_POR_S:g}s)")
        return melhor, ""

    def ha_base(self, base: str) -> bool:
        """Ha ao menos uma amostra com carimbo de origem na `base`."""
        return any(s.base_origem == base and s.t_origem_ns is not None for s in self._buf)

    def bases(self) -> tuple[str, ...]:
        """Bases temporais (ordenadas) das amostras com carimbo de origem."""
        return tuple(sorted({s.base_origem for s in self._buf if s.t_origem_ns is not None}))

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
    # so na CameraInfo ASSOCIADA e VALIDADA (`motivo_intrinsecos_invalidos` == ""): os intrinsecos que valeram para o quadro
    # (width, height, fx, fy, cx, cy). O manifest projeta com ESTES, nunca com o modelo do sim.yaml (#110, achado 14)
    intrinsecos: dict[str, Any] | None = None

    @property
    def associada(self) -> bool:
        return self.associacao == ASSOCIACAO_ORIGEM

    def to_dict(self) -> dict[str, Any]:
        out = {"associacao": self.associacao, "base": self.base, "dt_s": self.dt_s, "tol_s": self.tol_s,
               "motivo": self.motivo}
        if self.intrinsecos is not None:
            out["intrinsecos"] = dict(self.intrinsecos)
        return out


CAMPOS_INTRINSECOS_QUADRO = ("width", "height", "fx", "fy", "cx", "cy")   # o subconjunto que a projecao usa


def intrinsecos_do_quadro(intr: dict[str, Any]) -> dict[str, Any]:
    """Recorte dos intrinsecos JA validados (`motivo_intrinsecos_invalidos`) gravado em `associacao_quadro.camera_info`."""
    return {k: intr[k] for k in CAMPOS_INTRINSECOS_QUADRO}


def _indisponivel(base: str, tol_s: float, motivo: str, dt_s: float | None = None) -> AssociacaoQuadro:
    return AssociacaoQuadro(ASSOCIACAO_INDISPONIVEL, base, dt_s, tol_s, motivo)


def associar_pose_ao_quadro(historico: PoseBuffer, t_quadro_ns: int | None, base_quadro: str,
                            tol_s: float) -> tuple[PoseAmostra | None, AssociacaoQuadro]:
    """(amostra, associacao): a pose do instante do quadro, so se for da MESMA base temporal do carimbo de origem da
    imagem (`base_quadro`) e anterior-ou-igual a ele com atraso <= `tol_s` (a pose nunca vem do futuro do quadro, #50).
    Carimbos em ns inteiros; a tolerancia vira ns uma vez e o limite e inclusivo (#109). Quadro sem carimbo valido,
    historico sem a base do quadro (ex.: imagem em tempo simulado e MAVROS em parede) ou atraso maior =
    (None, `indisponivel` com o motivo): nunca se cai na ordem de recepcao."""
    tol_ns = tolerancia_ns(tol_s)
    tol = float(tol_s)
    if t_quadro_ns is None or base_quadro == BASE_DESCONHECIDA:
        return None, _indisponivel(base_quadro, tol, "quadro sem carimbo de origem valido (header.stamp zerado)")
    if not historico.ha_base(base_quadro):
        bases = historico.bases()
        onde = f"poses na base {'/'.join(bases)}" if bases else "sem pose com carimbo de origem"
        return None, _indisponivel(base_quadro, tol, f"base temporal distinta: quadro em {base_quadro}, {onde}")
    amostra, motivo = historico.no_frame_origem(int(t_quadro_ns), base_quadro, tol_ns)
    if amostra is None:
        return None, _indisponivel(base_quadro, tol, motivo)
    dt_ns = int(t_quadro_ns) - amostra.t_origem_ns   # type: ignore[operator]
    return amostra, AssociacaoQuadro(ASSOCIACAO_ORIGEM, base_quadro, dt_ns / NS_POR_S, tol)


def motivo_intrinsecos_invalidos(intr: dict[str, Any] | None, largura: int | None, altura: int | None) -> str:
    """"" se os intrinsecos servem ao frame; senao o motivo. Funcao PURA UNICA da validade da calibracao (#109, achado
    10): a usam a evidencia (`evidence.montar_metadados_evidencia`) e o ponto onde o agente declara a calibracao
    disponivel para a projecao (`associar_camera_info_ao_quadro`). Confere: existencia, dimensoes IGUAIS as da imagem do
    frame, focais e centro finitos com fx, fy > 0, frame_id nao vazio (o nome e gravado para auditoria)."""
    if intr is None:
        return "sem /drone/camera/camera_info recebido"
    if largura is None or altura is None:
        return "dimensoes da imagem do frame desconhecidas"
    if (intr.get("width"), intr.get("height")) != (int(largura), int(altura)):
        return (f"camera_info {intr.get('width')}x{intr.get('height')} difere da imagem do frame "
                f"{int(largura)}x{int(altura)}")
    vals = [intr.get(k) for k in ("fx", "fy", "cx", "cy")]
    if not all(isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) for v in vals):
        return "camera_info com fx/fy/cx/cy nao finitos"
    if intr["fx"] <= 0 or intr["fy"] <= 0:
        return "camera_info com focal nao positiva"
    if not str(intr.get("frame_id") or "").strip():
        return "camera_info sem frame_id"
    return ""


def associar_camera_info_ao_quadro(intr: dict[str, Any] | None, frame_id_quadro: str, t_quadro_ns: int | None,
                                   base_quadro: str, tol_s: float,
                                   imagem_wh: tuple[float, float] | tuple[int, int] | None) -> AssociacaoQuadro:
    """Os intrinsecos (`intrinsecos_de_camera_info`) so valem para o quadro se `frame_id` for IGUAL ao da imagem, o
    carimbo estiver na MESMA base com |atraso| <= `tol_s` (ns inteiros, limite inclusivo; um CameraInfo de outra camera
    ou de outra epoca nao e a calibracao deste quadro, #102) E a propria calibracao for valida para a imagem
    (`motivo_intrinsecos_invalidos`: dimensoes iguais as do quadro, focais > 0; #109). Sem isso = `indisponivel` com o
    motivo (a projecao vira `calibracao_indisponivel`). `imagem_wh` = (largura, altura) do quadro; None = desconhecidas
    (a calibracao nao e validavel e fica indisponivel)."""
    tol_ns = tolerancia_ns(tol_s)
    tol = float(tol_s)
    if intr is None:
        return _indisponivel(base_quadro, tol, "sem /drone/camera/camera_info recebido")
    id_ci, id_img = str(intr.get("frame_id") or "").strip(), str(frame_id_quadro or "").strip()
    if not id_img:
        return _indisponivel(base_quadro, tol, "imagem sem frame_id (header.frame_id vazio)")
    if id_ci != id_img:
        return _indisponivel(base_quadro, tol, f"camera_info de outro frame_id ({id_ci!r} != {id_img!r} da imagem)")
    t_ci_ns = intr.get("t_origem_ns")
    if not isinstance(t_ci_ns, int) or isinstance(t_ci_ns, bool):      # dicionario sem o ns inteiro: deriva dos segundos
        t_ci_ns = ns_de_segundos(intr.get("t_origem_s"))
    base_ci = base_do_carimbo_ns(t_ci_ns)
    if t_quadro_ns is None or base_quadro == BASE_DESCONHECIDA:
        return _indisponivel(base_quadro, tol, "quadro sem carimbo de origem valido (header.stamp zerado)")
    if base_ci == BASE_DESCONHECIDA:
        return _indisponivel(base_quadro, tol, "camera_info sem carimbo de origem valido")
    if base_ci != base_quadro:
        return _indisponivel(base_quadro, tol, f"base temporal distinta: quadro em {base_quadro}, camera_info em {base_ci}")
    dt_ns = abs(int(t_quadro_ns) - t_ci_ns)       # type: ignore[operator]
    if dt_ns > tol_ns:
        return _indisponivel(base_quadro, tol, f"camera_info a {dt_ns / NS_POR_S:.2f}s do quadro (> {tol:g}s)", dt_ns / NS_POR_S)
    largura, altura = imagem_wh if imagem_wh is not None else (None, None)
    invalido = motivo_intrinsecos_invalidos(intr, largura, altura)
    if invalido:
        return _indisponivel(base_quadro, tol, invalido, dt_ns / NS_POR_S)
    return AssociacaoQuadro(ASSOCIACAO_ORIGEM, base_quadro, dt_ns / NS_POR_S, tol, intrinsecos=intrinsecos_do_quadro(intr))
