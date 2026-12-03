"""Confirmacao estruturada POR INSTANCIA (issue #92, c02) — puro, sem ROS.

Um unico criterio nas 4 condicoes (yolo_only, varredura_fixa, hybrid, vlm_only): a percepcao confirma o alvo
"pessoa DEITADA" quando consegue amarrar o veredito a UMA caixa (uma instancia) com `posture == lying`; na duvida
ABSTEM-SE (abstencao = nao confirmacao). `perception_mode` decide so a FONTE da caixa:

* yolo_only / varredura_fixa: caixa do YOLO; postura por `postura_caixa.classificar_postura` (razao largura/altura, ou
  geometria com a pose 6-DoF e os intrinsecos do quadro), sem VLM. A politica (b) `classificador` x (a) `qualquer_pessoa`
  fica em UMA constante (`POLITICA_POSTURA_SEM_VLM`, #111);
* hybrid: caixa do YOLO; o VLM recebe o quadro com as caixas NUMERADAS e escolhe UMA (`box_id`) ou se abstem;
* vlm_only: o VLM aponta a caixa NORMALIZADA (0-1) da instancia deitada ou se abstem.

Aqui ficam a decisao pura (selecao, abstencao, validacao da resposta do VLM) e o texto dos prompts; o vocabulario
(`POSTURA_*`, `BOX_ORIGEM_*`, `MOTIVO_*`, `CONFIRMACAO_CAMPOS`) mora em `tool_defs`. `ros_tools` so chama estas
funcoes e monta o resultado; `tests/test_confirmacao_instancia.py` fixa o contrato.
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass, replace
from typing import Any, Mapping, Sequence

from .postura_caixa import (
    FRACAO_BORDA,
    RAZAO_DEITADA_MIN,
    RAZAO_EM_PE_MAX,
    ALTURA_PE_MIN_M,
    EXTENSAO_DEITADA_MAX_M,
    EXTENSAO_DEITADA_MIN_M,
    FrameWH,
    IntersectaSolo,
    MontagemCamera,
    _caixa4,
    _finito,
    caixa_px_valida,
    classificar_postura,
)
from .status_events import (
    CLASSE_INSTANCIA_EMPATE,
    CLASSE_INSTANCIA_GT_INVALIDO,
    CLASSE_INSTANCIA_NENHUMA,
    CLASSE_INSTANCIA_SEM_CAIXA,
    CLASSE_INSTANCIA_SEM_GT,
    INSTANCIA_BBOX,
    INSTANCIA_CLASSE,
    INSTANCIA_PRIM,
    INSTANCIAS_CLASSES,
    IOU_INSTANCIA_MIN,
)
from .tool_defs import (
    BOX_ORIGEM_VLM,
    BOX_ORIGEM_YOLO,
    MOTIVO_BOX_ID_INVALIDO,
    MOTIVO_CAIXA_INVALIDA,
    MOTIVO_CONFIRMADO,
    MOTIVO_NAO_DEITADA,
    MOTIVO_POSTURA_INCERTA,
    MOTIVO_POSTURA_INVALIDA,
    MOTIVO_POSTURA_NAO_AVALIADA,
    MOTIVO_RESPOSTA_INVALIDA,
    MOTIVO_SEM_CAIXA,
    MOTIVO_SEM_VEREDITO_VLM,
    MOTIVO_SEM_DETECCAO,
    MOTIVO_VLM_ABSTEVE,
    POLITICA_POSTURA_QUALQUER_PESSOA,
    POLITICAS_POSTURA_SEM_VLM,
    POSTURA_CONFIRMADORA,
    POSTURA_LYING,
    POSTURA_STANDING,
    POSTURA_UNKNOWN,
    POSTURAS,
)

# Caixa do VLM em vlm_only (coordenadas normalizadas)
LADO_MIN_NORM = 0.01
AREA_MAX_NORM = 0.9
TOL_EMPATE_IOU = 1e-9       # IoUs a esta distancia sao um empate (independe da ordem da lista de instancias)

# Politica de postura dos bracos SEM VLM (yolo_only, varredura_fixa), decisao do §0 do protocolo c02 (#94): (b)
# `classificador` (so `lying` confirma) valida com acuracia >= 90 % no conjunto de validacao (#111); senao (a)
# `qualquer_pessoa`. A constante vale para o agente E para o baseline (mesma `por_yolo`) e e a UNICA que muda ao trocar
# de politica; `docs/validacao_postura.json` registra a medicao que a justifica (`tests/test_validar_postura.py` confere
# que os dois concordam).
POLITICA_POSTURA_SEM_VLM = POLITICA_POSTURA_QUALQUER_PESSOA


def politica_postura_sem_vlm() -> str:
    """Politica efetiva dos bracos sem VLM (`tool_defs.POLITICA_POSTURA_*`). Funcao, nao so constante: o valor e lido a
    cada chamada, entao um teste (ou um operador, via esta constante) a troca num ponto so."""
    if POLITICA_POSTURA_SEM_VLM not in POLITICAS_POSTURA_SEM_VLM:
        raise ValueError(f"POLITICA_POSTURA_SEM_VLM invalida: {POLITICA_POSTURA_SEM_VLM!r} "
                         f"(use {' | '.join(sorted(POLITICAS_POSTURA_SEM_VLM))})")
    return POLITICA_POSTURA_SEM_VLM


def regra_confirmacao() -> dict[str, Any]:
    """Parametros declarados da confirmacao por instancia, para registrar em `started.amostragem` (-> manifest
    `config.amostragem`): quem le o manifest sabe qual regra de postura e de IoU valeu na run."""
    return {"razao_deitada_min": RAZAO_DEITADA_MIN, "razao_em_pe_max": RAZAO_EM_PE_MAX, "fracao_borda": FRACAO_BORDA,
            "altura_pe_min_m": ALTURA_PE_MIN_M, "extensao_deitada_min_m": EXTENSAO_DEITADA_MIN_M,
            "extensao_deitada_max_m": EXTENSAO_DEITADA_MAX_M,
            "politica_postura_sem_vlm": politica_postura_sem_vlm(),
            "lado_min_norm": LADO_MIN_NORM, "area_max_norm": AREA_MAX_NORM, "iou_instancia_min": IOU_INSTANCIA_MIN}


@dataclass(frozen=True)
class Confirmacao:
    """Resultado de um passo de confirmacao. `box` em pixels do quadro [x1, y1, x2, y2]; None se nao ha instancia."""

    found: bool
    posture: str
    box: tuple[float, float, float, float] | None
    box_origem: str
    abstain: bool
    motivo: str
    box_id: int | None = None
    box_norm: tuple[float, float, float, float] | None = None
    box_conf: float | None = None
    n_candidatos: int | None = None
    confidence: str = "unknown"    # texto do VLM (nao faz parte do contrato `confirmacao`)
    description: str = ""          # idem

    def to_dict(self) -> dict[str, Any]:
        """Os 6 campos de `CONFIRMACAO_CAMPOS` + os opcionais presentes (JSON-serializavel)."""
        d: dict[str, Any] = {
            "found": self.found, "posture": self.posture,
            "box": None if self.box is None else [round(v, 1) for v in self.box],
            "box_origem": self.box_origem, "abstain": self.abstain, "motivo": self.motivo,
        }
        if self.box_id is not None:
            d["box_id"] = self.box_id
        if self.box_norm is not None:
            d["box_norm"] = [round(v, 4) for v in self.box_norm]
        if self.box_conf is not None:
            d["box_conf"] = round(self.box_conf, 4)
        if self.n_candidatos is not None:
            d["n_candidatos"] = self.n_candidatos
        return d


def confirmacao_vazia(box_origem: str, motivo: str, *, abstain: bool = False, n_candidatos: int | None = None) -> Confirmacao:
    """Nao confirmou e nao ha instancia (sem deteccao, percepcao nao executada)."""
    return Confirmacao(False, POSTURA_UNKNOWN, None, box_origem, abstain, motivo, n_candidatos=n_candidatos)


NAO_CONTA_NAO_ENCONTRADA = "found_nao_verdadeiro"
NAO_CONTA_POSTURA = "posture_nao_lying"
NAO_CONTA_ABSTENCAO = "abstencao"
NAO_CONTA_SEM_CAIXA = "sem_caixa_valida"


def confirmacao_conta(conf: Any) -> tuple[bool, str]:
    """UNICA regra "esta confirmacao estruturada conta" (#96; manifest, re-pontuacao `projecao_alvo.caixa_escolhida` e o
    espelho do agregador usam ESTA semantica): `found is True`, `posture == lying`, `abstain is False` (booleano
    explicito) e caixa valida em pixels (`caixa_px_valida`). Devolve (conta, motivo); motivo "" quando conta."""
    if not isinstance(conf, Mapping):
        return False, NAO_CONTA_NAO_ENCONTRADA
    if conf.get("found") is not True:
        return False, NAO_CONTA_NAO_ENCONTRADA
    if conf.get("posture") != POSTURA_CONFIRMADORA:
        return False, NAO_CONTA_POSTURA
    if conf.get("abstain") is not False:
        return False, NAO_CONTA_ABSTENCAO
    if caixa_px_valida(conf.get("box")) is None:
        return False, NAO_CONTA_SEM_CAIXA
    return True, ""


# ------------------------------------------------------------------ politica por perception_mode (UNICA)
FALHA_VLM_ABSTENCAO = "abstencao"   # falha do VLM = abstencao (confirmacao nao ocorre, a busca segue)
FALHA_VLM_ERRO = "erro"             # falha do VLM = erro da percepcao (`ok=False`, sem confirmacao)
MODOS_PERCEPCAO = ("hybrid", "yolo_only", "vlm_only")


@dataclass(frozen=True)
class PoliticaConfirmacao:
    """O que `perception_mode` decide na confirmacao, num lugar so (a casca `ros_tools` nao testa o modo em varios pontos):
    fonte da caixa, se o YOLO roda, se o VLM DECIDE a confirmacao e o efeito de uma falha do VLM."""
    modo: str
    fonte_caixa: str             # `BOX_ORIGEM_*`
    usa_yolo: bool
    vlm_decide: bool             # o veredito do VLM e obrigatorio para confirmar (hybrid com confirmacao VLM; vlm_only)
    falha_vlm: str | None        # FALHA_VLM_* ; None = o VLM nao participa (yolo_only)


def politica_confirmacao(modo: str, *, vlm_confirma: bool = True) -> PoliticaConfirmacao:
    """Politica do `modo`. `vlm_confirma` so vale no hybrid: False = inspecao so com YOLO, que fica CANDIDATA
    (`found=false`, nao encerra a busca: a c02 exige o veredito do VLM no hibrido, #96). yolo_only nunca usa o VLM."""
    if modo == "yolo_only":
        return PoliticaConfirmacao(modo, BOX_ORIGEM_YOLO, True, False, None)
    if modo == "hybrid":
        return PoliticaConfirmacao(modo, BOX_ORIGEM_YOLO, True, bool(vlm_confirma),
                                   FALHA_VLM_ABSTENCAO if vlm_confirma else None)
    if modo == "vlm_only":
        return PoliticaConfirmacao(modo, BOX_ORIGEM_VLM, False, True, FALHA_VLM_ERRO)
    raise ValueError(f"perception_mode invalido: {modo!r} (use {' | '.join(MODOS_PERCEPCAO)})")


def por_falha_vlm(politica: PoliticaConfirmacao, n_candidatos: int | None) -> Confirmacao | None:
    """Efeito de um VLM sem resposta utilizavel: abstencao (`resposta_invalida`, hybrid) ou None (= o chamador devolve
    erro da percepcao, vlm_only). Declarado aqui, nao na casca."""
    if politica.falha_vlm == FALHA_VLM_ABSTENCAO:
        return confirmacao_vazia(politica.fonte_caixa, MOTIVO_RESPOSTA_INVALIDA, abstain=True, n_candidatos=n_candidatos)
    return None


def candidato_sem_veredito_vlm(conf: Confirmacao) -> Confirmacao:
    """Hybrid sem veredito do VLM: o resultado da regra do YOLO vira so CANDIDATO (`found=False`, motivo proprio)."""
    return replace(conf, found=False, abstain=False, motivo=MOTIVO_SEM_VEREDITO_VLM)


def _conf(d: Mapping[str, Any]) -> float:
    c = d.get("confidence", 0.0)
    return float(c) if _finito(c) else 0.0


def por_yolo(
    deteccoes: Sequence[Mapping[str, Any]],
    frame_wh: FrameWH | None,
    pose_6dof: Mapping[str, Any] | None = None,
    intrinsecos: Mapping[str, Any] | None = None,
    *,
    montagem: MontagemCamera | None = None,
    intersecta_solo: IntersectaSolo | None = None,
    z_solo_m: float = 0.0,
    politica: str | None = None,
) -> Confirmacao:
    """Selecao pelas caixas do YOLO (yolo_only, varredura_fixa, hybrid sem confirmacao do VLM), pela politica de postura
    dos bracos sem VLM (`politica_postura_sem_vlm()`, ou `politica` explicita).

    `classificador` (b): a postura de cada caixa vem de `postura_caixa.classificar_postura` (a MESMA funcao do agente e
    do baseline; pose 6-DoF e intrinsecos do quadro quando associados). Confirma a caixa DEITADA de maior confianca. Sem
    nenhuma deitada: abstem-se se alguma caixa tem postura indecidivel (`unknown`); senao (todas em pe) e uma negativa
    clara. `qualquer_pessoa` (a): confirma a caixa valida de maior confianca SEM avaliar a postura (`posture` leva o valor
    confirmador atribuido pela politica; `motivo=postura_nao_avaliada` o declara). Sem caixas: `sem_deteccao`."""
    modo = politica if politica is not None else politica_postura_sem_vlm()
    if modo not in POLITICAS_POSTURA_SEM_VLM:
        raise ValueError(f"politica de postura invalida: {modo!r} (use {' | '.join(sorted(POLITICAS_POSTURA_SEM_VLM))})")
    n = len(deteccoes)
    if n == 0:
        return confirmacao_vazia(BOX_ORIGEM_YOLO, MOTIVO_SEM_DETECCAO, n_candidatos=0)
    limites = frame_wh or (None, None)
    if modo == POLITICA_POSTURA_QUALQUER_PESSOA:
        validas = [i for i, d in enumerate(deteccoes) if caixa_px_valida(d.get("bbox_xyxy") or (), *limites) is not None]
        if not validas:
            return confirmacao_vazia(BOX_ORIGEM_YOLO, MOTIVO_CAIXA_INVALIDA, abstain=True, n_candidatos=n)
        i = max(validas, key=lambda k: _conf(deteccoes[k]))
        return Confirmacao(True, POSTURA_CONFIRMADORA, caixa_px_valida(deteccoes[i]["bbox_xyxy"], *limites), BOX_ORIGEM_YOLO,
                           False, MOTIVO_POSTURA_NAO_AVALIADA, box_id=i + 1, box_conf=_conf(deteccoes[i]), n_candidatos=n)
    posturas = [classificar_postura(d.get("bbox_xyxy") or (), frame_wh, pose_6dof, intrinsecos, montagem=montagem,
                                    intersecta_solo=intersecta_solo, z_solo_m=z_solo_m)[0] for d in deteccoes]
    deitadas = [i for i, p in enumerate(posturas) if p == POSTURA_LYING]
    if deitadas:
        i = max(deitadas, key=lambda k: _conf(deteccoes[k]))
        box = caixa_px_valida(deteccoes[i]["bbox_xyxy"], *limites)
        return Confirmacao(True, POSTURA_LYING, box, BOX_ORIGEM_YOLO, False, MOTIVO_CONFIRMADO,
                           box_id=i + 1, box_conf=_conf(deteccoes[i]), n_candidatos=n)
    if POSTURA_UNKNOWN in posturas:
        return confirmacao_vazia(BOX_ORIGEM_YOLO, MOTIVO_POSTURA_INCERTA, abstain=True, n_candidatos=n)
    return Confirmacao(False, POSTURA_STANDING, None, BOX_ORIGEM_YOLO, False, MOTIVO_NAO_DEITADA, n_candidatos=n)


# ------------------------------------------------------------------ caixa x instancia do GT por frame
def iou_xyxy(a: Sequence[float], b: Sequence[float]) -> float:
    """Intersecao sobre uniao de duas caixas [x1, y1, x2, y2] (0 se degeneradas)."""
    ax1, ay1, ax2, ay2 = (float(v) for v in a)
    bx1, by1, bx2, by2 = (float(v) for v in b)
    iw, ih = min(ax2, bx2) - max(ax1, bx1), min(ay2, by2) - max(ay1, by1)
    if iw <= 0.0 or ih <= 0.0:
        return 0.0
    inter = iw * ih
    uniao = (ax2 - ax1) * (ay2 - ay1) + (bx2 - bx1) * (by2 - by1) - inter
    return inter / uniao if uniao > 0.0 else 0.0


def _instancia_valida(i: Any) -> bool:
    if not isinstance(i, Mapping) or not isinstance(i.get(INSTANCIA_PRIM), str) or not i.get(INSTANCIA_PRIM):
        return False
    if i.get(INSTANCIA_CLASSE) not in INSTANCIAS_CLASSES:
        return False
    b = _caixa4(i.get(INSTANCIA_BBOX))
    return b is not None and b[2] > b[0] and b[3] > b[1]


def instancia_da_caixa(box: Any, instancias: Any, iou_min: float = IOU_INSTANCIA_MIN) -> tuple[str, str | None, float | None]:
    """(classe_instancia, prim, iou) da caixa escolhida contra as instancias do GT do MESMO quadro.

    A instancia de maior IoU decide: IoU >= `iou_min` = a classe dela (`vitima` | `pedestre`); abaixo disso nenhuma
    (`nenhuma`: a caixa esta sobre fundo ou sobre pessoa que o GT nao lista). `instancias` ausente = `sem_gt_por_frame`;
    lista malformada (qualquer entrada invalida) = `gt_invalido`; caixa ausente, nao finita, invertida ou de area
    zero = `sem_caixa`. Lista vazia e valida (nenhuma pessoa no quadro). Comparacao sem arredondar.

    EMPATE (#96): o resultado nao depende da ordem de `instancias`. Se as instancias de maior IoU (dentro de
    `TOL_EMPATE_IOU`) e >= `iou_min` sao de classes DIFERENTES, a vitima NAO prevalece: `empate_iou` (o manifest o
    marca `nao_verificavel`). Empate na MESMA classe devolve a classe e o menor `prim` (determinista)."""
    if instancias is None:
        return CLASSE_INSTANCIA_SEM_GT, None, None
    if not isinstance(instancias, (list, tuple)) or not all(_instancia_valida(i) for i in instancias):
        return CLASSE_INSTANCIA_GT_INVALIDO, None, None
    caixa = caixa_px_valida(box)
    if caixa is None:
        return CLASSE_INSTANCIA_SEM_CAIXA, None, None
    ious = [(iou_xyxy(caixa, i[INSTANCIA_BBOX]), i) for i in instancias]
    iou = max((v for v, _ in ious), default=0.0)
    if not ious or iou < iou_min:
        return CLASSE_INSTANCIA_NENHUMA, None, iou
    topo = [i for v, i in ious if iou - v <= TOL_EMPATE_IOU]
    if len({str(i[INSTANCIA_CLASSE]) for i in topo}) > 1:
        return CLASSE_INSTANCIA_EMPATE, None, iou
    escolhida = min(topo, key=lambda i: str(i[INSTANCIA_PRIM]))
    return str(escolhida[INSTANCIA_CLASSE]), str(escolhida[INSTANCIA_PRIM]), iou


# ------------------------------------------------------------------ resposta do VLM
class _JsonAmbiguo(ValueError):
    """Resposta com chave duplicada ou constante nao finita (NaN/Infinity): ambigua, nunca interpretada."""


def _pares_unicos(pares: list[tuple[str, Any]]) -> dict[str, Any]:
    d: dict[str, Any] = {}
    for k, v in pares:
        if k in d:
            raise _JsonAmbiguo(f"chave duplicada {k!r}")
        d[k] = v
    return d


def _recusa_constante(nome: str) -> Any:
    raise _JsonAmbiguo(f"constante nao finita {nome}")


_DECODER = json.JSONDecoder(object_pairs_hook=_pares_unicos, parse_constant=_recusa_constante)


def extrair_objeto_json(texto: str) -> dict[str, Any] | None:
    """O UNICO objeto JSON da resposta do VLM (aceita cerca de codigo e texto em volta); None se nao ha ou se e ambiguo.

    Conservador (#96): array de topo, mais de um objeto, chave duplicada (`{"abstain": true, "abstain": false}`),
    NaN/Infinity ou JSON ilegivel = None (o chamador se abstem). Nunca recorta um objeto de dentro de uma lista."""
    text = (texto or "").strip()
    if text.startswith("```"):
        text = text.strip("`")
        if text.lower().startswith("json"):
            text = text[4:].strip()
    try:
        return _unico_objeto(text)
    except (ValueError, RecursionError):   # JSONDecodeError e _JsonAmbiguo sao ValueError
        return None


def _unico_objeto(text: str) -> dict[str, Any] | None:
    """Texto inteiro como UM objeto, ou UM objeto cercado de texto sem outras chaves/colchetes; levanta ValueError se ilegivel."""
    try:
        parsed = _DECODER.decode(text)
    except json.JSONDecodeError:
        parsed = None      # nao e so JSON: tenta o objeto cercado de texto abaixo
    else:
        return parsed if isinstance(parsed, dict) else None
    ini = text.find("{")
    if ini < 0 or "[" in text[:ini]:
        return None
    obj, fim = _DECODER.raw_decode(text, ini)
    if "{" in text[fim:] or "[" in text[fim:] or not isinstance(obj, dict):
        return None
    return obj


def _abstencao(box_origem: str, motivo: str, resp: Mapping[str, Any] | None = None, *, posture: str = POSTURA_UNKNOWN,
               n: int | None = None) -> Confirmacao:
    r = resp or {}
    return Confirmacao(False, posture, None, box_origem, True, motivo, n_candidatos=n,
                       confidence=str(r.get("confidence", "unknown")), description=str(r.get("description", ""))[:500])


def _triagem_resposta(resp: dict[str, Any] | None, box_origem: str, n: int | None) -> Confirmacao | None:
    """Valida os campos comuns (`posture`, `abstain`) e decide tudo que nao precisa de caixa. Devolve a
    confirmacao final (nao confirma) ou None quando so falta resolver a caixa de uma pessoa `lying`."""
    if resp is None or not isinstance(resp.get("posture"), str):
        return _abstencao(box_origem, MOTIVO_RESPOSTA_INVALIDA, resp, n=n)
    posture = resp["posture"].strip().lower()
    if posture not in POSTURAS:
        return _abstencao(box_origem, MOTIVO_POSTURA_INVALIDA, resp, n=n)
    abstem = resp.get("abstain")           # explicito: ausente (None) ou nao booleano = resposta invalida (#96)
    if not isinstance(abstem, bool):
        return _abstencao(box_origem, MOTIVO_RESPOSTA_INVALIDA, resp, n=n)
    if abstem:
        return _abstencao(box_origem, MOTIVO_VLM_ABSTEVE, resp, posture=posture, n=n)
    if posture == POSTURA_UNKNOWN:
        return _abstencao(box_origem, MOTIVO_POSTURA_INCERTA, resp, posture=posture, n=n)
    if posture != POSTURA_CONFIRMADORA:
        # postura clara e nao deitada: negativa (nao e abstencao)
        return Confirmacao(False, posture, None, box_origem, False, MOTIVO_NAO_DEITADA, n_candidatos=n,
                           confidence=str(resp.get("confidence", "unknown")),
                           description=str(resp.get("description", ""))[:500])
    return None


def por_vlm_hibrido(resposta: str, deteccoes: Sequence[Mapping[str, Any]], frame_wh: FrameWH | None = None) -> Confirmacao:
    """Hibrido: o VLM viu o quadro com as caixas do YOLO numeradas 1..N (ordem de `deteccoes`) e devolve
    `{box_id, posture, abstain, ...}`. Confirma so com `posture=lying` + `box_id` inteiro em 1..N cuja caixa do YOLO
    e valida (finita, ordem x2>x1/y2>y1, area > 0 e, com `frame_wh`, dentro do quadro); qualquer outra coisa (JSON
    ilegivel ou ambiguo, id fora da faixa, abstencao, postura incerta, caixa degenerada) NAO confirma."""
    n = len(deteccoes)
    resp = extrair_objeto_json(resposta)
    final = _triagem_resposta(resp, BOX_ORIGEM_YOLO, n)
    if final is not None or resp is None:
        return final if final is not None else _abstencao(BOX_ORIGEM_YOLO, MOTIVO_RESPOSTA_INVALIDA, n=n)
    bid = resp.get("box_id")
    if bid is None:
        return _abstencao(BOX_ORIGEM_YOLO, MOTIVO_SEM_CAIXA, resp, posture=POSTURA_LYING, n=n)
    if isinstance(bid, bool) or not isinstance(bid, int) or not (1 <= bid <= n):
        return _abstencao(BOX_ORIGEM_YOLO, MOTIVO_BOX_ID_INVALIDO, resp, posture=POSTURA_LYING, n=n)
    box = caixa_px_valida(deteccoes[bid - 1].get("bbox_xyxy"), *(frame_wh or (None, None)))
    if box is None:
        return _abstencao(BOX_ORIGEM_YOLO, MOTIVO_CAIXA_INVALIDA, resp, posture=POSTURA_LYING, n=n)
    return Confirmacao(True, POSTURA_LYING, box, BOX_ORIGEM_YOLO, False, MOTIVO_CONFIRMADO, box_id=bid,
                       box_conf=_conf(deteccoes[bid - 1]), n_candidatos=n,
                       confidence=str(resp.get("confidence", "unknown")), description=str(resp.get("description", ""))[:500])


def caixa_normalizada_valida(box: Any) -> tuple[float, float, float, float] | None:
    """Caixa do VLM [x1, y1, x2, y2] em 0-1 com x1<x2, y1<y2, lado >= `LADO_MIN_NORM` e area <= `AREA_MAX_NORM`; senao None."""
    b = _caixa4(box)
    if b is None:
        return None
    x1, y1, x2, y2 = b
    if not (0.0 <= x1 < x2 <= 1.0 and 0.0 <= y1 < y2 <= 1.0):
        return None
    if (x2 - x1) < LADO_MIN_NORM or (y2 - y1) < LADO_MIN_NORM or (x2 - x1) * (y2 - y1) > AREA_MAX_NORM:
        return None
    return b


def por_vlm_caixa(resposta: str, frame_wh: FrameWH) -> Confirmacao:
    """vlm_only: o VLM devolve `{posture, box: [x1,y1,x2,y2] (0-1), abstain, ...}` da instancia deitada. Confirma so
    com `posture=lying` + caixa normalizada valida; a caixa vai para pixels (`frame_wh`) em `box` e fica em `box_norm`."""
    resp = extrair_objeto_json(resposta)
    final = _triagem_resposta(resp, BOX_ORIGEM_VLM, None)
    if final is not None or resp is None:
        return final if final is not None else _abstencao(BOX_ORIGEM_VLM, MOTIVO_RESPOSTA_INVALIDA)
    if resp.get("box") is None:
        return _abstencao(BOX_ORIGEM_VLM, MOTIVO_SEM_CAIXA, resp, posture=POSTURA_LYING)
    norm = caixa_normalizada_valida(resp.get("box"))
    if norm is None:
        return _abstencao(BOX_ORIGEM_VLM, MOTIVO_CAIXA_INVALIDA, resp, posture=POSTURA_LYING)
    w, h = frame_wh
    px = (norm[0] * w, norm[1] * h, norm[2] * w, norm[3] * h)
    return Confirmacao(True, POSTURA_LYING, px, BOX_ORIGEM_VLM, False, MOTIVO_CONFIRMADO, box_norm=norm,
                       confidence=str(resp.get("confidence", "unknown")), description=str(resp.get("description", ""))[:500])


# ------------------------------------------------------------------ prompts
_ALVO_FRASE = 'A pessoa deve também corresponder a esta descrição: "{d}". '

_REGRAS_COMUNS = (
    "Marque posture=lying APENAS para pessoa DEITADA ou caída no chão (possível vítima). Pessoa em pé ou andando "
    "é posture=standing. Se não conseguir decidir a postura, ou houver dúvida sobre qual instância, "
    "responda abstain=true: abster-se é preferível a errar. "
)


def prompt_hibrido(descricao: str, n_caixas: int) -> str:
    """Pergunta do hibrido: o quadro traz `n_caixas` caixas coloridas numeradas 1..N (numero no canto superior esquerdo)."""
    alvo = _ALVO_FRASE.format(d=descricao) if descricao else ""
    return (
        "Analise esta imagem de câmera de drone em busca e resgate. O detector marcou "
        f"{n_caixas} candidato(s) a pessoa com caixas numeradas de 1 a {n_caixas} (o número fica no canto superior "
        "esquerdo de cada caixa). Escolha UMA caixa: a da pessoa DEITADA mais nítida. " + alvo + _REGRAS_COMUNS +
        "Responda somente JSON válido, sem markdown, no formato "
        '{"box_id": inteiro de 1 a ' + str(n_caixas) + ' ou null, "posture": "lying|standing|unknown", '
        '"abstain": boolean, "confidence": "low|medium|high", "description": "descrição curta em português"}. '
        "Se nenhuma caixa for de pessoa deitada, use box_id=null e posture=standing (ou abstain=true se incerto)."
    )


def prompt_vlm_only(descricao: str) -> str:
    """Pergunta do vlm_only: o VLM aponta a caixa normalizada (0-1, origem no canto superior esquerdo) da instancia deitada."""
    alvo = _ALVO_FRASE.format(d=descricao) if descricao else ""
    return (
        "Analise esta imagem de câmera de drone em busca e resgate. Procure UMA pessoa DEITADA ou caída no chão e "
        "delimite-a com uma caixa. " + alvo + _REGRAS_COMUNS +
        "Responda somente JSON válido, sem markdown, no formato "
        '{"posture": "lying|standing|unknown", "box": [x1, y1, x2, y2] ou null, "abstain": boolean, '
        '"confidence": "low|medium|high", "description": "descrição curta em português"}. '
        "A caixa usa coordenadas NORMALIZADAS entre 0 e 1 (x da esquerda para a direita, y de cima para baixo, "
        "origem no canto superior esquerdo do quadro) e envolve SÓ essa pessoa. Sem pessoa deitada: box=null."
    )
