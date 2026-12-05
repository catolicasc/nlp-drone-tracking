"""Montagem do manifest.json de uma execucao (sem dependencia de ROS).

Entrada: a lista de eventos de /v2/status (dicts JSON com carimbo de tempo),
as amostras de pose e de range e o ground truth das pessoas. Saida: o dict do
manifest no schema de `.zcode/skills/experimentos/references/manifest-schema.md`.

Mantido puro (stdlib) para ser testado com pytest fora do ROS e reutilizado
pelo script de campanha. O no `v2_run_recorder` so coleta e chama `build_manifest`.
"""

from __future__ import annotations

import hashlib
import json
import math
import subprocess
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, NamedTuple

from .confirmacao_instancia import caixa_px_valida, confirmacao_conta, instancia_da_caixa
from .ground_truth import PREFIXO_PROBLEMA_SPAWN, pessoas_alvo, problema_de_spawn
from .pareamento_gt import contagem_gt_por_frame, instancias_por_chave
from .projecao_alvo import (
    RAIO_ALVO_PADRAO_M, ContextoProjecao, contexto_com_intrinsecos_do_quadro, motivo_sem_associacao, projetar_pe,
)
from .status_events import (
    ANOMALIA_RECUO_CLOCK,
    ANOMALIAS_CAMPO,
    ASSOCIACAO_QUADRO_CAMPO,
    CLASSE_INSTANCIA_EMPATE,
    CLASSE_INSTANCIA_GT_INVALIDO,
    CLASSE_INSTANCIA_SEM_CAIXA,
    CLASSE_INSTANCIA_SEM_GT,
    CLASSE_INSTANCIA_VITIMA,
    CRITERIO_CLASSE_INSTANCIA,
    CRITERIO_CLASSE_PROJECAO,
    ERRO_TIPO_INFRA_VLM,
    GT_POR_FRAME_CAMPO,
    INSTANCIAS_CAMPO,
    INSTANCIAS_CHAVE_NS_CAMPO,
    IOU_INSTANCIA_MIN,
    MOTIVO_PROJECAO_CALIBRACAO_INDISPONIVEL,
)
from .tool_defs import ABORT_CAMPOS_ACEITO, CONFIRMACAO_CAMPO, POSTURA_CONFIRMADORA
from .vlm_client import eh_desfecho_indisponivel

SCHEMA = 1
TOOLS_DETECCAO = ("search_for_target", "scan_for_people", "detect_person_in_frame")
# Protocolo c01: YOLO conf >= 0,5 e orcamento de 600 s de simulacao.
CONF_MIN_C01 = 0.5
ORCAMENTO_S_C01 = 600.0
# /clock que nao avanca por mais que isto enquanto a missao corre e considerado congelado.
CLOCK_CONGELADO_S = 10.0
# Falha de infraestrutura do VLM (issue #62): prefixo do `motivo_invalida`; o agregador lista essas runs
# em "re-executar". O sufixo e o desfecho da ultima tentativa (`http_503`, `timeout`, `url_error`).
MOTIVO_INFRA_VLM = "infra: vlm indisponivel"
# Reconstrucao sem a telemetria original do /clock (#63 item 6, #68): havia /clock, mas regressoes/congelamento/pausa nao
# podem ser verificados -> relogio `indeterminado`, problema `sem_telemetria`. A chave (bool, `config.clock.<chave>`) marca
# o dict `clock` do builder e e PRESERVADA ao reconstruir um manifest ja reconstruido. Nao confundir com
# `vlm.telemetria_ausente` (sem `mission_stats`).
# Chaves de `config.clock` (qualidade do /clock): o recorder as escreve, `avaliar_clock` as le e a reconstrucao as repassa.
CLOCK_MENSAGENS = "mensagens"
CLOCK_REGRESSOES = "regressoes"
CLOCK_CONGELADO = "congelado_s"
CLOCK_PAUSA_MAX = "pausa_max_s"
CLOCK_CAMPOS = (CLOCK_MENSAGENS, CLOCK_REGRESSOES, CLOCK_CONGELADO, CLOCK_PAUSA_MAX)
CLOCK_SEM_MENSAGENS = {CLOCK_MENSAGENS: 0, CLOCK_REGRESSOES: 0, CLOCK_CONGELADO: None, CLOCK_PAUSA_MAX: 0.0}
CLOCK_RECONSTRUIDO_SEM_TELEMETRIA = "reconstruido_sem_telemetria"
PROBLEMA_CLOCK_SEM_TELEMETRIA = "sem_telemetria"
# Vocabulario de `config.clock.problema` (`""` = /clock confiavel ou ausente); o agregador espelha (teste cruzado).
PROBLEMA_CLOCK_REGRESSIVO = "regressivo"
PROBLEMA_CLOCK_SEM_AVANCO = "sem_avanco"
PROBLEMA_CLOCK_CONGELADO = "congelado"
PROBLEMA_CLOCK_PAUSA = "pausa_no_meio"
PROBLEMAS_CLOCK = frozenset({
    "", PROBLEMA_CLOCK_REGRESSIVO, PROBLEMA_CLOCK_SEM_AVANCO, PROBLEMA_CLOCK_CONGELADO, PROBLEMA_CLOCK_PAUSA,
    PROBLEMA_CLOCK_SEM_TELEMETRIA,
})
# `motivo_invalida` e uma lista de motivos unidos por este separador (o agregador e a reconstrucao espelham). Os motivos
# `ground_truth: ...` (prefixo abaixo) vem do GT: `gt_problema` (decidido pelo recorder) ou recalculados pelo builder.
SEPARADOR_MOTIVOS = "; "
PREFIXO_MOTIVO_GT = "ground_truth: "
# Motivos `ground_truth: ...` que o BUILDER recalcula a partir do GT lido (a reconstrucao nao os repassa do manifest
# anterior): GT ausente, spawn incompleto/degradado (`ground_truth.problema_de_spawn`) e sem pessoas pontuaveis. Os demais
# (ex. `sessao desatualizada`) vem do recorder, que decide ANTES do builder (`gt_problema`), e o disco nao os guarda.
GT_MOTIVO_AUSENTE = "ausente"
GT_MOTIVO_SEM_PESSOAS = "sem pessoas pontuaveis"
GT_MOTIVOS_RECALCULAVEIS = (GT_MOTIVO_AUSENTE, GT_MOTIVO_SEM_PESSOAS, PREFIXO_PROBLEMA_SPAWN)


def gt_motivo_recalculavel(texto: str) -> bool:
    """True se `texto` (o que vem depois de `PREFIXO_MOTIVO_GT`) e um motivo que o builder recalcula."""
    return str(texto).startswith(GT_MOTIVOS_RECALCULAVEIS)

# Vocabulario de `resultado.termino` para o aborto (`safe_abort`; contrato em docs/gravacao_runs.md e manifest-schema.md).
TERMINO_LAND_SEGURANCA = "land_seguranca"          # RTL ou LAND CONFIRMADO em /mavros/state (ok=true)
TERMINO_ABORT_NAO_CONFIRMADO = "abort_nao_confirmado"  # pelo menos um comando ACEITO pelo servico, nenhum modo confirmado
TERMINO_ABORT_RECUSADO = "abort_recusado"          # nenhum aceito (recusado ou excecao do servico) ou resultado ilegivel
# Vocabulario completo de `resultado.termino` (o agregador espelha; teste cruzado). `land_seguranca` passou de "aceito" a
# "confirmado" na #63 (2026-12-03); `abort_nao_confirmado` nasceu na #68.
TERMINO_COMPLETE_TASK = "complete_task"
TERMINO_FALHA_DECOLAGEM = "falha_decolagem"
TERMINO_TIMEOUT_PASSOS = "timeout_passos"
TERMINO_TIMEOUT_TEMPO = "timeout_tempo"
TERMINO_SEM_TOOL_CALL = "sem_tool_call"
TERMINO_ERRO = "erro"
TERMINOS = frozenset({
    TERMINO_COMPLETE_TASK, TERMINO_LAND_SEGURANCA, TERMINO_ABORT_NAO_CONFIRMADO, TERMINO_ABORT_RECUSADO,
    TERMINO_FALHA_DECOLAGEM, TERMINO_TIMEOUT_PASSOS, TERMINO_TIMEOUT_TEMPO, TERMINO_SEM_TOOL_CALL, TERMINO_ERRO,
})


# ---------------------------------------------------------------- utilitarios
def sha256_arquivo(path: Path | None) -> str:
    if not path or not Path(path).is_file():
        return ""
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def commit_curto(repo: Path) -> str:
    try:
        out = subprocess.run(
            ["git", "-C", str(repo), "rev-parse", "--short", "HEAD"],
            capture_output=True, text=True, timeout=10, check=False,
        )
        return out.stdout.strip() if out.returncode == 0 else ""
    except Exception:  # noqa: BLE001
        return ""


def iso_local(ts: float) -> str:
    return datetime.fromtimestamp(ts, tz=timezone.utc).astimezone().isoformat(timespec="seconds")


def proximo_run(campanha_dir: Path, seed: int) -> str:
    """run_NNN_<seed>: NNN = maior existente + 1 (nunca sobrescreve)."""
    n = 0
    if campanha_dir.is_dir():
        for p in campanha_dir.iterdir():
            if p.is_dir() and p.name.startswith("run_"):
                try:
                    n = max(n, int(p.name.split("_")[1]))
                except (IndexError, ValueError):
                    continue
    return f"run_{n + 1:03d}_{seed}"


def seed_do_run(nome: str) -> int:
    """Inverso de `proximo_run`: a seed de `run_NNN_<seed>` (ValueError se o nome nao segue o formato)."""
    partes = str(nome).split("_")
    if len(partes) != 3 or partes[0] != "run" or not partes[1].isdigit() or not partes[2].lstrip("-").isdigit():
        raise ValueError(f"nome de run fora do formato run_NNN_<seed>: {nome!r}")
    return int(partes[2])


def _json_result(ev: dict[str, Any]) -> dict[str, Any]:
    """Resultado decodificado de um evento; `{}` se invalido (use `_decodificar` p/ distinguir)."""
    r = _decodificar(ev)
    return r if r is not None else {}


def _decodificar(ev: dict[str, Any]) -> dict[str, Any] | None:
    """Resultado da tool como dict, ou None quando nao e JSON/objeto (evidencia perdida)."""
    r = ev.get("result")
    if isinstance(r, dict):
        return r
    if isinstance(r, str):
        try:
            parsed = json.loads(r)
        except json.JSONDecodeError:
            return None
        return parsed if isinstance(parsed, dict) else None
    return None


decodificar_resultado = _decodificar   # o gravador decodifica o `tool_result` com o MESMO parser do manifest (#104)


def _tool_ok(ev: dict[str, Any]) -> bool:
    """True so se o resultado decodifica e traz `ok is True` (contagem do nome da tool nao basta)."""
    r = _decodificar(ev)
    return bool(r is not None and r.get("ok") is True)


def distancia_trajetoria(pose_rows: list[dict[str, float]]) -> float:
    d = 0.0
    for a, b in zip(pose_rows, pose_rows[1:]):
        d += math.dist((a["x"], a["y"], a["z"]), (b["x"], b["y"], b["z"]))
    return round(d, 2)


def pessoas_do_ground_truth(gt: dict[str, Any] | None) -> list[tuple[float, float, float]]:
    """Posicoes (x, y, z) que PONTUAM (issue #47, achado 3): no cenario B (terreno configurado) so as
    vitimas; no A (plano) vitimas + pessoas estaticas. Pedestres IRA e substitutos do fallback nao
    entram (nao tem posicao confiavel / nao sao o alvo)."""
    return pessoas_alvo(gt)


def _pose_xy(pose: Any) -> tuple[float, float] | None:
    if not isinstance(pose, dict):
        return None
    try:
        x, y = float(pose["x"]), float(pose["y"])
    except (KeyError, TypeError, ValueError):
        return None
    return (x, y) if math.isfinite(x) and math.isfinite(y) else None


def distancia_pessoa_mais_proxima(pose: dict[str, Any] | None, pessoas: list[tuple[float, float, float]]) -> float | None:
    """Distancia horizontal em PRECISAO INTEGRAL (o arredondamento e so de saida: 15,004 m nao vira 15,00)."""
    xy = _pose_xy(pose)
    if xy is None or not pessoas:
        return None
    return min(math.hypot(xy[0] - px, xy[1] - py) for px, py, _ in pessoas)


def erro_posicao(pose: dict[str, Any] | None, pessoas: list[tuple[float, float, float]]) -> float | None:
    d = distancia_pessoa_mais_proxima(pose, pessoas)
    return None if d is None else round(d, 2)


# ---------------------------------------------------------------- deteccoes
def _confianca_yolo(item: dict[str, Any]) -> float | None:
    """Confianca do YOLO da confirmacao: a da CAIXA ESCOLHIDA (`confirmacao.box_conf`, c02: pode nao ser a `best`);
    sem confirmacao estruturada (c01), a de `yolo.best`."""
    conf = item.get(CONFIRMACAO_CAMPO)
    if isinstance(conf, dict) and conf.get("box_origem") == "yolo" and "box_conf" in conf:
        return _numero_ou_none(conf.get("box_conf"))
    best = (item.get("yolo") or {}).get("best") if isinstance(item.get("yolo"), dict) else None
    try:
        c = float(best["confidence"]) if isinstance(best, dict) else None
    except (KeyError, TypeError, ValueError):
        return None
    return c if c is not None and math.isfinite(c) else None


def elegibilidade(item: dict[str, Any], perception_mode: str, conf_min: float) -> tuple[bool, str]:
    """A confirmacao tem a evidencia que o protocolo c01 exige do backend previsto?

    vlm_only/hybrid: `vlm_confirmed is True` (candidato YOLO sem confirmacao VLM e so candidato);
    yolo_only: caixa do YOLO com confianca numerica >= conf_min (0,5 no c01).
    """
    modo = (perception_mode or "").strip()
    conf = item.get(CONFIRMACAO_CAMPO)
    if isinstance(conf, dict):
        conta, nao_conta = confirmacao_conta(conf)   # semantica unica da c02 (#96), a mesma da re-pontuacao e do agregador
        if not conta:
            return False, f"confirmacao sem posture=lying/caixa valida (ou com abstencao): {nao_conta}"
    if modo in ("vlm_only", "hybrid"):
        if item.get("vlm_confirmed") is True:
            return True, ""
        return False, "candidato sem confirmacao VLM (vlm_confirmed != true)"
    if modo == "yolo_only":
        if item.get("vlm_confirmed") is True:
            return False, "yolo_only com chamada VLM (isolamento violado)"
        c = _confianca_yolo(item)
        if c is None:
            return False, "sem yolo.best.confidence numerica"
        if c < conf_min:
            return False, f"confianca YOLO {c:.3f} < {conf_min:g}"
        return True, ""
    return False, "perception_mode ausente em started"


def _numero_ou_none(v: Any) -> float | None:
    """`v` como float se for numero finito (nao bool); senao `None`."""
    ok = isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)
    return float(v) if ok else None


# `deteccao.confirmacoes[]`: como pose e CameraInfo foram casadas com o quadro (#102; espelhado no agregador)
CAMPOS_ASSOCIACAO = ("associacao", "calibracao", "base_origem", "pose_dt_s", "camera_info_dt_s", "motivo_associacao")
INTRINSECOS_QUADRO_CAMPO = "intrinsecos_quadro"    # chave INTERNA da confirmacao: os intrinsecos validados do quadro (#110)


def _campos_associacao(bloco: Any) -> dict[str, Any]:
    """Campos achatados de `associacao_quadro` do resultado de percepcao (#102) para `deteccao.confirmacoes[]`:
    `associacao` e `pose_dt_s` (pose x quadro), `calibracao` e `camera_info_dt_s` (CameraInfo x quadro), `base_origem`
    (base temporal do quadro) e `motivo_associacao` (so quando alguma falhou). Bloco ausente (resultado anterior a
    #102) = tudo `None`: sem associacao comprovada."""
    bloco = bloco if isinstance(bloco, dict) else {}
    pose, ci = (bloco.get(k) if isinstance(bloco.get(k), dict) else {} for k in ("pose", "camera_info"))
    motivos = [str(f"{nome}: {x['motivo']}") for nome, x in (("pose", pose), ("camera_info", ci)) if x.get("motivo")]
    campos = dict(zip(CAMPOS_ASSOCIACAO, (
        pose.get("associacao"), ci.get("associacao"), pose.get("base") or ci.get("base"),
        _numero_ou_none(pose.get("dt_s")), _numero_ou_none(ci.get("dt_s")), "; ".join(motivos) if bloco else None)))
    campos[INTRINSECOS_QUADRO_CAMPO] = ci.get("intrinsecos")      # interno: a projecao usa; nao vai ao manifest (#110)
    return campos


def extrair_confirmacoes(
    eventos: list[dict[str, Any]],
    t0: float,
    *,
    perception_mode: str = "",
    conf_min: float = CONF_MIN_C01,
    gt_instancias: dict[int, list[dict[str, Any]]] | None = None,
) -> list[dict[str, Any]]:
    """Uma entrada por observacao POSITIVA das tools de deteccao (nao `observations[-1]`).

    Cada item usa a pose MEDIDA e finita do proprio frame, o carimbo do frame (`frame_t_wall`,
    `frame_t_sim`) e a evidencia anexada a ele. Resultados com `ok != true`, observacoes
    negativas/com erro e JSON invalido nunca viram confirmacao. `elegivel` diz se a evidencia
    atinge o criterio do backend previsto; os demais sao `candidatos`, nao pontuados.

    `gt_instancias` ({chave do quadro em ns: instancias}, `pareamento_gt.instancias_por_chave`) e o GT por frame casado
    pelo GRAVADOR (#104): com ele, `instancias` de cada confirmacao vem SO dele, pela `instancias_chave_ns` do item
    (quadro sem par = None = `sem_gt_por_frame`), e o campo `instancias` do `tool_result` e ignorado. Sem ele (`None`:
    run anterior a #104, `status.log` sem `gt_frames.jsonl`) vale o `instancias` do proprio resultado (legado).
    """
    conf: list[dict[str, Any]] = []
    for ev in eventos:
        if ev.get("event") != "tool_result" or ev.get("tool") not in TOOLS_DETECCAO:
            continue
        r = _decodificar(ev)
        if r is None or r.get("ok") is not True:
            continue
        obs = r.get("observations")
        itens: list[tuple[dict[str, Any], bool]] = []  # (item, veio_de_observacao)
        if isinstance(obs, list):
            for o in obs:
                if isinstance(o, dict) and o.get("ok", True) is not False and o.get("found") is True:
                    itens.append((o, True))
            if not itens and (r.get("found") is True):
                itens.append((r, False))  # positivo sem observacao: sem pose confiavel
        elif r.get("found") is True or r.get("person_detected") is True:
            itens.append((r, False))
        for item, de_obs in itens:
            pose = item.get("pose") if item.get("pose_medida", True) is not False else None
            pose = pose if _pose_xy(pose) is not None else None
            evid = item.get("evidence") if isinstance(item.get("evidence"), dict) else r.get("evidence")
            elegivel, motivo = elegibilidade(item, perception_mode, conf_min)
            t_wall = item.get("frame_t_wall")
            t_wall = float(t_wall) if isinstance(t_wall, (int, float)) else float(ev.get("_t", t0))
            # `frame_t_sim` presente (mesmo None) e o carimbo do FRAME: nulo explicito = frame sem /clock
            # confiavel e NAO herda o tick do evento da tool (pode chegar depois da retomada do relogio).
            # Campo ausente = registro legado: cai no tempo simulado na recepcao do evento.
            if "frame_t_sim" in item:
                t_sim = item["frame_t_sim"]
                t_sim = float(t_sim) if isinstance(t_sim, (int, float)) and not isinstance(t_sim, bool) else None
            else:
                t_sim = ev.get("_ts")
            conf.append({
                "t_wall": t_wall,
                "t_sim": t_sim,
                # carimbo do FRAME como veio da tool (sem o fallback do evento): chave de pareamento com a evidencia (#86)
                "frame_t_wall": _numero_ou_none(item.get("frame_t_wall")),
                "frame_t_sim": _numero_ou_none(item.get("frame_t_sim")),
                "mission_id": ev.get("mission_id"),
                "t_s": round(t_wall - t0, 2),
                "tool": ev.get("tool"),
                "pose": pose,
                "confidence": item.get("confidence"),
                "conf_yolo": _confianca_yolo(item),
                CONFIRMACAO_CAMPO: item.get(CONFIRMACAO_CAMPO) if isinstance(item.get(CONFIRMACAO_CAMPO), dict) else None,
                INSTANCIAS_CAMPO: _instancias_do_item(item, gt_instancias),   # GT por frame (#93, casado no gravador #104)
                **_campos_associacao(item.get(ASSOCIACAO_QUADRO_CAMPO)),
                "backend": item.get("backend"),
                "vlm_confirmed": item.get("vlm_confirmed"),
                "evidencia": evid.get("meta_path") if isinstance(evid, dict) else None,
                "elegivel": elegivel,
                "motivo_inelegivel": motivo,
            })
    return conf


def _instancias_do_item(item: dict[str, Any], gt_instancias: dict[int, list[dict[str, Any]]] | None) -> Any:
    """`instancias` de uma observacao: do casamento do gravador pela chave do quadro (`None` = sem par) ou, sem casamento
    (`gt_instancias is None`, run legada), o campo do proprio resultado."""
    if gt_instancias is None:
        return item.get(INSTANCIAS_CAMPO)
    chave = item.get(INSTANCIAS_CHAVE_NS_CAMPO)
    return gt_instancias.get(chave) if isinstance(chave, int) and not isinstance(chave, bool) else None


# ---------------------------------------------------------------- relogios
def relogio_do_manifest(base_t: str) -> str:
    """Relogio da run para o manifest: `sim` (orcamento/TTD em tempo de simulacao via /clock), `parede`
    (nunca houve /clock: fallback declarado) ou `indeterminado` (houve /clock mas nao e confiavel)."""
    if base_t == "simulacao(/clock)":
        return "sim"
    return "indeterminado" if base_t == "indeterminado" else "parede"


def avaliar_clock(
    clock: dict[str, Any] | None, t0_sim: float | None, t1_sim: float | None
) -> tuple[str, str]:
    """(tempo_base, problema). `parede` se nunca houve /clock; `simulacao(/clock)` se avancou sem
    regressao nem congelamento; `indeterminado` (+ problema) se houve /clock mas nao e confiavel."""
    clock = clock or {}
    # `t1_sim` conta como evidencia: /clock iniciado DEPOIS de `started` (t0_sim ausente) nao e "nunca houve /clock" (#68)
    visto = int(clock.get(CLOCK_MENSAGENS, 0) or 0) > 0 or t0_sim is not None or t1_sim is not None
    if not visto:
        return "parede", ""
    if clock.get(CLOCK_RECONSTRUIDO_SEM_TELEMETRIA):
        return "indeterminado", PROBLEMA_CLOCK_SEM_TELEMETRIA
    if int(clock.get(CLOCK_REGRESSOES, 0) or 0) > 0:
        return "indeterminado", PROBLEMA_CLOCK_REGRESSIVO
    if t0_sim is None or t1_sim is None or t1_sim <= t0_sim:
        return "indeterminado", PROBLEMA_CLOCK_SEM_AVANCO
    # limite INCLUSIVO e em valores brutos (#50/#55 C10): 10,000 s e 10,004 s invalidam, 9,996 s nao
    congelado = clock.get(CLOCK_CONGELADO)
    if isinstance(congelado, (int, float)) and congelado >= CLOCK_CONGELADO_S:
        return "indeterminado", PROBLEMA_CLOCK_CONGELADO
    # pausa NO MEIO da run (issue #50, C10): o /clock parou por mais que o limite e depois voltou; o tempo simulado
    # da missao nao e confiavel mesmo que o fim esteja vivo
    pausa = clock.get(CLOCK_PAUSA_MAX)
    if isinstance(pausa, (int, float)) and pausa >= CLOCK_CONGELADO_S:
        return "indeterminado", PROBLEMA_CLOCK_PAUSA
    return "simulacao(/clock)", ""


# Por que `resultado.t_primeira_deteccao_sim_s` e null com /clock confiavel (fonte unica; o agregador espelha
# `MOTIVOS_TTD_SIM_NULO` e um teste cruzado amarra a copia).
MOTIVO_FRAME_SEM_T_SIM = "frame_sem_t_sim"
MOTIVO_T0_SIM_AUSENTE = "t0_sim_ausente"
MOTIVOS_TTD_SIM_NULO = frozenset({MOTIVO_FRAME_SEM_T_SIM, MOTIVO_T0_SIM_AUSENTE})


def motivo_ttd_sim_nulo(primeira: dict[str, Any] | None, usa_sim: bool, t_sim_det: float | None) -> str | None:
    """Motivo do TTD simulado nulo (`None` se ha TTD, nao ha deteccao ou a base nao e a simulacao).

    `t_sim_det` e o tempo simulado da primeira confirmacao desde o inicio da run (`None` se nao calculavel)."""
    if not primeira or not usa_sim or t_sim_det is not None:
        return None
    if not isinstance(primeira.get("t_sim"), (int, float)):
        return MOTIVO_FRAME_SEM_T_SIM
    return MOTIVO_T0_SIM_AUSENTE


def validar_sequencia(eventos: list[dict[str, Any]]) -> list[str]:
    """Completude e consistencia da trilha de eventos de UMA run (motivos de invalidade; vazio = ok).

    Uma run boa tem exatamente um `started`, um terminal (`finished`/`error`), `mission_stats`
    (sem ele a telemetria de VLM/setpoints seria zero falso) e um unico `mission_id`.
    """
    motivos: list[str] = []
    tipos = [e.get("event") for e in eventos]
    if tipos.count("started") != 1:
        motivos.append(f"sequencia: {tipos.count('started')} eventos `started` (esperado 1)")
    terminais = [e for e in eventos if e.get("event") in ("finished", "error")]
    if len(terminais) != 1:
        motivos.append(f"sequencia: {len(terminais)} eventos terminais (esperado 1)")
    if "mission_stats" not in tipos:
        motivos.append("sequencia: sem mission_stats (telemetria de VLM/setpoints ausente)")
    ids = {e.get("mission_id") for e in eventos if e.get("mission_id") is not None}
    if len(ids) > 1:
        motivos.append(f"sequencia: mission_id inconsistente ({sorted(map(str, ids))})")
    return motivos


# Texto do `error` de uma run LEGADA (sem `erro_tipo`, #123) cujo pool de chaves do VLM esgotou a cota: `vlm_client.chat` escreve
# "... (pool esgotado apos N tentativa(s); quarentena: [...])" e, com tudo em quarentena de missao anterior, "todas as chaves ...
# estao em quarentena". So o texto fixo do cliente (nunca o do provedor).
TEXTO_POOL_429 = ("VLM HTTP 429", "pool esgotado apos")   # as DUAS partes: um pool esgotado por 401 e erro de configuracao
TEXTO_QUARENTENA = "estao em quarentena"
TIPO_INFRA_QUARENTENA = "quarentena"


def infra_vlm_tipo(finished: dict[str, Any], stats: dict[str, Any] | None) -> str:
    """Desfecho (`http_503`, `http_429`, `timeout`...) se a missao terminou em `error` porque o VLM ficou indisponivel; senao "".

    Novo (#62, #123): o agente marca `erro_tipo=infra_vlm` (+ `vlm_tipo`), inclusive no esgotamento do pool por 429. Legado
    (runs gravadas antes, ex. c01 run_011_3 e c02 run_016_4...): `error` cuja ULTIMA tentativa ao VLM foi 5xx/timeout/conexao
    ou `http_429` (a excecao que encerrou a missao foi essa falha: se outra chave/backend tivesse respondido, a ultima
    tentativa seria `ok`), ou `error` com o texto de cota esgotada do cliente quando nem houve tentativa (tudo em quarentena).
    """
    if finished.get("event") != "error":
        return ""
    tentativas = (stats or {}).get("vlm_attempts")
    ultimo = str(tentativas[-1].get("outcome", "")) if isinstance(tentativas, list) and tentativas and isinstance(tentativas[-1], dict) else ""
    if finished.get("erro_tipo") == ERRO_TIPO_INFRA_VLM:
        return str(finished.get("vlm_tipo") or ultimo or "indeterminado")
    if eh_desfecho_indisponivel(ultimo):
        return ultimo
    texto = str(finished.get("error") or "")
    if all(t in texto for t in TEXTO_POOL_429):
        return "http_429"
    return TIPO_INFRA_QUARENTENA if TEXTO_QUARENTENA in texto else ""


def _abort_aceito(resultados: list[dict[str, Any]]) -> bool:
    """True se algum `safe_abort` registrou um comando ACEITO pelo servico (`ABORT_CAMPOS_ACEITO` de `tool_defs`
    verdadeiros), mesmo sem o PX4 confirmar o modo. Resultado ilegivel/sem campos = nao."""
    for e in resultados:
        if e.get("tool") != "safe_abort":
            continue
        r = _json_result(e)
        if any(r.get(k) is True for k in ABORT_CAMPOS_ACEITO):
            return True
    return False


def _termino(eventos: list[dict[str, Any]], finished: dict[str, Any], passos: int, max_steps: int) -> str:
    """Como a missao terminou, olhando o RESULTADO das tools (ok), nao so o nome delas."""
    resultados = [e for e in eventos if e.get("event") == "tool_result"]
    takeoffs = [e for e in resultados if e.get("tool") == "takeoff"]
    decolou = any(_tool_ok(e) for e in takeoffs)
    terminal = finished.get("terminal_tool")  # ausente em logs antigos: nao exige
    abort_ok = any(e.get("tool") == "safe_abort" and _tool_ok(e) for e in resultados) and terminal in (None, "safe_abort")
    complete_ok = any(e.get("tool") == "complete_task" and _tool_ok(e) for e in resultados) and terminal in (None, "complete_task")
    if finished.get("event") == "error":
        return TERMINO_ERRO
    if abort_ok:
        return TERMINO_LAND_SEGURANCA
    if finished.get("aborted") or finished.get("abort_recusado") or any(e.get("tool") == "safe_abort" for e in resultados):
        # safe_abort chamado/declarado, mas nenhum modo confirmado: aceito sem confirmacao x recusado (#68)
        return TERMINO_ABORT_NAO_CONFIRMADO if _abort_aceito(resultados) else TERMINO_ABORT_RECUSADO
    if takeoffs and not decolou:
        return TERMINO_FALHA_DECOLAGEM
    if complete_ok:
        return TERMINO_COMPLETE_TASK
    if finished.get("timeout") == "tempo":
        return TERMINO_TIMEOUT_TEMPO
    if max_steps and passos >= max_steps:
        return TERMINO_TIMEOUT_PASSOS
    if any(e.get("event") == "no_tool_call" for e in eventos):
        return TERMINO_SEM_TOOL_CALL
    return TERMINO_TIMEOUT_TEMPO


# ---------------------------------------------------------------- manifest
CAMPO_BASELINE_GRADE = "baseline_grade"             # `config.amostragem.baseline_grade` (Emenda 2, #130): grade efetiva + pontos percorridos da varredura_fixa
CAMPOS_AMOSTRAGEM_DO_GRAVADOR = ("espera_gt_s",)     # `config.amostragem.*` que o gravador decide e `started` nao sobrescreve


def _campo_amostragem(config: dict[str, Any], started: dict[str, Any], finished: dict[str, Any] | None = None) -> dict[str, Any]:
    """`config.amostragem` (ADITIVO, #89): parametros efetivos de amostragem da missao. O recorder traz os do
    `sim.yaml` (`camera_hz`, `render_hz`) em `config.amostragem`; o agente traz os seus em `started.amostragem`
    (o evento vence). EXCECAO (#110): `espera_gt_s` e do GRAVADOR (e dele o pareador que decide casado x expirado), entao o
    valor efetivo em `config.amostragem` prevalece sobre o de `started.amostragem`. Uma reconstrucao preserva o que o
    manifest anterior ja tinha. Sem nenhum dos dois (run anterior a #89) o campo nao aparece.
    `baseline_grade` (Emenda 2, #130, rodada 4; so a `varredura_fixa`): a grade efetiva vem do `started`; os pontos percorridos so existem no
    `finished` (`grade_pontos_percorridos`) e entram aqui como `baseline_grade.pontos_percorridos`, o numero que o artigo cita (quantos dos 24 pontos
    couberam no orcamento). Sem `finished.grade_pontos_percorridos` o campo NAO e inventado (nem preenchido com 0): fica o que o manifest anterior
    tinha, ou ausente; quem decide se a falta reprova e o validador."""
    da_config = config.get("amostragem")
    do_started = started.get("amostragem")
    da_config = da_config if isinstance(da_config, dict) else {}
    am = {**da_config, **(do_started if isinstance(do_started, dict) else {})}
    for campo in CAMPOS_AMOSTRAGEM_DO_GRAVADOR:
        if campo in da_config:
            am[campo] = da_config[campo]
    grade = am.get(CAMPO_BASELINE_GRADE)
    if isinstance(grade, dict):
        anterior = da_config.get(CAMPO_BASELINE_GRADE)      # uma reconstrucao sem `finished` preserva os percorridos que o manifest anterior tinha
        grade = {**(anterior if isinstance(anterior, dict) else {}), **grade}
        if isinstance(finished, dict) and "grade_pontos_percorridos" in finished:
            grade["pontos_percorridos"] = finished["grade_pontos_percorridos"]
        am[CAMPO_BASELINE_GRADE] = grade
    return {"amostragem": am} if am else {}


def _campo_detector(config: dict[str, Any], started: dict[str, Any]) -> dict[str, Any]:
    """`config.detector` (ADITIVO, #114): o detector que a run usou (`detector_info.DETECTOR_CAMPOS`: pesos, `sha256`, imgsz, conf,
    NMS, tiling, dispositivo, versoes, treino). O evento `started` do agente/baseline vence, INCLUSIVE com `detector: null`
    (`vlm_only`: o agente diz que nao ha detector, e um detector antigo nao o substitui; #117). So com a chave `detector`
    AUSENTE de `started` (log truncado, run anterior a #114) vale o `config.detector` de um manifest anterior (a reconstrucao
    preserva); sem nenhum dos dois o campo e `null`. O builder so repassa: a validade dos campos e do agregador (`--validar`)."""
    d = started["detector"] if "detector" in started else config.get("detector")
    return {"detector": d if isinstance(d, dict) else None}


def campos_de_validade(config: dict[str, Any], gt_problema: str, yolo_conf_min: float | None) -> dict[str, Any]:
    """Decisoes de validade tomadas ANTES do builder e que o disco nao guarda (#66, achado 1 do guardiao):
    `config.ground_truth.problema` (str, `""` se o GT valeu; texto que vira o motivo `ground_truth: ...`) e
    `config.yolo_conf_min` (piso do protocolo; `null` = checagem desligada, pilotos). Campos ADITIVOS: a
    reconstrucao (`scripts/reconstruir_manifest.py`) os le em vez de assumir."""
    return {"ground_truth": {**(config.get("ground_truth") or {}), "problema": str(gt_problema or "")},
            "yolo_conf_min": float(yolo_conf_min) if (yolo_conf_min is not None and math.isfinite(float(yolo_conf_min))) else None}


class _Relogios(NamedTuple):
    """Duracao da run em cada base de tempo; `base_t` decide qual vale (criterio de tempo, TTD, orcamento)."""

    base_t: str
    problema_clock: str
    usa_sim: bool
    dur_parede: float
    t_missao_parede: float
    t_missao_sim: float | None
    t_bruto: float | None
    sim_rate: float | None
    t_missao: float | None
    relogio: str


def _relogios_da_run(
    clock: dict[str, Any] | None,
    t0_sim: float | None,
    t1_sim: float | None,
    t0_mono: float | None,
    t1_mono: float | None,
    t0_wall: float,
    t1_wall: float,
) -> _Relogios:
    """Relogios: duracao, TTD e orcamento na MESMA base (simulacao(/clock), parede ou indeterminado)."""
    base_t, problema_clock = avaliar_clock(clock, t0_sim, t1_sim)
    usa_sim = base_t == "simulacao(/clock)"
    dur_parede = (t1_mono - t0_mono) if (t0_mono is not None and t1_mono is not None) else (t1_wall - t0_wall)
    t_missao_parede = round(dur_parede, 2)
    t_missao_sim = round(t1_sim - t0_sim, 2) if usa_sim else None
    # duracao BRUTA para o criterio do orcamento: 600,004 s nao vira 600,00 antes da comparacao (C10)
    t_bruto = (t1_sim - t0_sim) if usa_sim else (None if base_t == "indeterminado" else dur_parede)
    sim_rate = round((t1_sim - t0_sim) / max(dur_parede, 1e-6), 3) if usa_sim else None
    t_missao = t_missao_sim if usa_sim else (None if base_t == "indeterminado" else t_missao_parede)
    return _Relogios(base_t, problema_clock, usa_sim, dur_parede, t_missao_parede, t_missao_sim, t_bruto,
                     sim_rate, t_missao, relogio_do_manifest(base_t))


def _tempo_det_sim(c: dict[str, Any], rel: _Relogios, t0_sim: float | None) -> float | None:
    """Tempo de simulacao desde o inicio da run (None sem /clock confiavel, independente da base escolhida)."""
    if not rel.usa_sim or t0_sim is None or not isinstance(c.get("t_sim"), (int, float)):
        return None
    return round(c["t_sim"] - t0_sim, 2)


def _tempo_det(c: dict[str, Any], rel: _Relogios, t0_sim: float | None, t0_wall: float) -> float | None:
    """Tempo de uma confirmacao desde o inicio da run, na base escolhida (None se indeterminado)."""
    if rel.usa_sim:
        return round(c["t_sim"] - t0_sim, 2) if isinstance(c.get("t_sim"), (int, float)) and t0_sim is not None else None
    if rel.base_t == "indeterminado":
        return None
    return round(c["t_wall"] - t0_wall, 2)


class _Confirmacoes(NamedTuple):
    """Confirmacoes elegiveis classificadas contra o ground truth, mais os candidatos nao pontuados."""

    pessoas: list
    animadas: int
    confirmacoes: list[dict[str, Any]]
    candidatos: list[dict[str, Any]]
    verdadeiras: int
    fp: int
    nao_verif: int
    sem_pose: int
    erros: list[float]
    abstencoes: int | None = None   # observacoes em que a percepcao se absteve; None = sem confirmacao estruturada (c01)


def _classificar_confirmacoes(
    eventos: list[dict[str, Any]],
    t0_wall: float,
    ground_truth: dict[str, Any] | None,
    perception_mode: str,
    yolo_conf_min: float | None,
    fp_raio_m: float,
    projecao: ContextoProjecao | None = None,
    gt_instancias: dict[int, list[dict[str, Any]]] | None = None,
) -> _Confirmacoes:
    """Confirmacoes e classificacao espacial (verdadeira / falso_positivo / nao_verificavel / sem pose).

    Confirmacao com `confirmacao` estruturada (c02) NUNCA e pontuada pela posicao do drone (`fp_raio_m` nao vale):
    instancia do GT por frame ou projecao do pe da caixa (`_classe_estruturada`). So manifest SEM `confirmacao` (c01)
    segue o raio `fp_raio_m` entre o drone e a pessoa."""
    pessoas = pessoas_do_ground_truth(ground_truth)
    animadas = int((ground_truth or {}).get("people_animated_count", 0) or 0)
    conf_min = float(yolo_conf_min) if yolo_conf_min is not None else CONF_MIN_C01
    todas = extrair_confirmacoes(eventos, t0_wall, perception_mode=perception_mode, conf_min=conf_min,
                                 gt_instancias=gt_instancias)
    confirmacoes = [c for c in todas if c["elegivel"]]
    candidatos = [c for c in todas if not c["elegivel"]]
    verdadeiras = fp = nao_verif = sem_pose = 0
    erros: list[float] = []
    for c in confirmacoes:
        d = distancia_pessoa_mais_proxima(c["pose"], pessoas)
        c["dist_m"] = None if d is None else round(d, 2)
        if d is not None:
            erros.append(round(d, 2))
        por_instancia = _classe_estruturada(c, pessoas, projecao)
        if por_instancia is not None:
            c["classe"] = por_instancia
            verdadeiras += por_instancia == "verdadeira"
            fp += por_instancia == "falso_positivo"
            nao_verif += por_instancia == "nao_verificavel"
            sem_pose += por_instancia == "sem_ground_truth"
            continue
        if d is None:
            c["classe"] = "sem_pose_medida" if c["pose"] is None else "sem_ground_truth"
            sem_pose += 1
            continue
        if d <= fp_raio_m:  # comparacao sem arredondar
            c["classe"] = "verdadeira"
            verdadeiras += 1
        elif animadas > 0:
            # Regra provisoria da issue #36: pedestres animados nao tem posicao no GT, entao uma
            # confirmacao longe das pessoas estaticas pode ser um pedestre — nem TP nem FP.
            c["classe"] = "nao_verificavel"
            nao_verif += 1
        else:
            c["classe"] = "falso_positivo"
            fp += 1
    return _Confirmacoes(pessoas, animadas, confirmacoes, candidatos, verdadeiras, fp, nao_verif, sem_pose, erros,
                         _contar_abstencoes(eventos))


def _classe_estruturada(c: dict[str, Any], pessoas: list[tuple[float, float, float]],
                       projecao: ContextoProjecao | None) -> str | None:
    """Classifica uma confirmacao ESTRUTURADA (c02), anota `classe_instancia`/`criterio_classe` e devolve a `classe`;
    None = confirmacao legada (sem `confirmacao`, c01), que segue o criterio de distancia do drone.

    A posicao do DRONE nunca pontua aqui (#96). Primeiro a caixa unica e validada (finita, x2>x1, y2>y1): invalida =
    `sem_ground_truth` (`classe_instancia=sem_caixa`). Com `instancias` (GT por frame): instancia de maior IoU >= 0,5
    (`criterio_classe=instancia`). Sem `instancias`: projecao do pe da caixa no terreno a <= 3 m de vitima
    (`criterio_classe=projecao`); sem projecao confiavel = `nao_verificavel` com `motivo_projecao`. GT invalido nunca
    vira `verdadeira`."""
    conf = c.get(CONFIRMACAO_CAMPO)
    if not isinstance(conf, dict):
        return None
    instancias = c.get(INSTANCIAS_CAMPO)
    caixa = caixa_px_valida(conf.get("box"))
    if instancias is None:
        c["criterio_classe"] = CRITERIO_CLASSE_PROJECAO
        if caixa is None:
            c["classe_instancia"] = CLASSE_INSTANCIA_SEM_CAIXA
            return "sem_ground_truth"
        c["classe_instancia"] = CLASSE_INSTANCIA_SEM_GT
        return _classe_por_projecao(c, caixa, pessoas, projecao)
    classe_inst, prim, iou = instancia_da_caixa(conf.get("box"), instancias)
    c["classe_instancia"], c["criterio_classe"] = classe_inst, CRITERIO_CLASSE_INSTANCIA
    c["instancia_prim"], c["iou_instancia"] = prim, iou          # IoU sem arredondar (0,49996 nao vira 0,5)
    if classe_inst == CLASSE_INSTANCIA_VITIMA:
        return "verdadeira"
    if classe_inst in (CLASSE_INSTANCIA_GT_INVALIDO, CLASSE_INSTANCIA_SEM_CAIXA):
        return "sem_ground_truth"
    if classe_inst == CLASSE_INSTANCIA_EMPATE:
        return "nao_verificavel"
    return "falso_positivo"  # pedestre confirmado ou caixa sobre fundo/pessoa nao listada


def _classe_por_projecao(c: dict[str, Any], caixa: tuple[float, float, float, float],
                         pessoas: list[tuple[float, float, float]], projecao: ContextoProjecao | None) -> str:
    """Pe da caixa projetado no terreno x vitimas do GT: <= `RAIO_ALVO_PADRAO_M` = verdadeira, mais longe =
    falso_positivo, sem projecao confiavel (ou sem vitimas no GT) = nao_verificavel. Anota `dist_proj_m` (None se
    nao verificavel) e `motivo_projecao`. Pose ou CameraInfo nao associadas ao quadro (mesma base temporal, atraso
    dentro da tolerancia; #102) = nao_verificavel com `pose_nao_associada` / `calibracao_indisponivel`, antes de projetar."""
    c["dist_proj_m"] = None
    motivo = motivo_sem_associacao(c.get("associacao"), c.get("calibracao"))
    if motivo:      # pose/CameraInfo nao sao do instante do quadro (#102): sem projecao, nunca verdadeira
        c["motivo_projecao"] = motivo
        return "nao_verificavel"
    # a projecao usa os intrinsecos que a tool VALIDOU para o quadro (nao os do sim.yaml); outro modelo = sem calibracao (#110)
    projecao, divergencia = contexto_com_intrinsecos_do_quadro(projecao, c.get(INTRINSECOS_QUADRO_CAMPO))
    if divergencia:
        c["motivo_projecao"] = MOTIVO_PROJECAO_CALIBRACAO_INDISPONIVEL
        c["motivo_associacao"] = "; ".join(x for x in (c.get("motivo_associacao"), f"camera_info: {divergencia}") if x)
        return "nao_verificavel"
    ponto, motivo = projetar_pe(projecao, c.get("pose"), caixa)
    if ponto is not None and not pessoas:
        ponto, motivo = None, "ground truth sem vitimas para comparar com a projecao"
    if ponto is None:
        c["motivo_projecao"] = motivo
        return "nao_verificavel"
    d = min(math.hypot(ponto[0] - px, ponto[1] - py) for px, py, _ in pessoas)
    c["dist_proj_m"] = round(d, 2)
    return "verdadeira" if d <= RAIO_ALVO_PADRAO_M else "falso_positivo"    # comparacao sem arredondar


def _contar_abstencoes(eventos: list[dict[str, Any]]) -> int | None:
    """Quantas observacoes das tools de deteccao terminaram em abstencao (`confirmacao.abstain`); None se nenhuma
    trouxe `confirmacao` (run da c01). Cada observacao conta uma vez; sem observacoes vale o resultado da tool."""
    total, viu = 0, False
    for ev in eventos:
        if ev.get("event") != "tool_result" or ev.get("tool") not in TOOLS_DETECCAO:
            continue
        r = _decodificar(ev)
        if r is None or r.get("ok") is not True:
            continue
        obs = [o for o in r.get("observations") or [] if isinstance(o, dict)] or [r]
        for o in obs:
            conf = o.get(CONFIRMACAO_CAMPO)
            if isinstance(conf, dict) and "abstain" in conf and o.get("ok", True) is not False:
                viu = True
                total += conf.get("abstain") is True
    return total if viu else None


def _motivos_gt(gt_problema: str, ground_truth: dict[str, Any] | None, pessoas: list) -> list[str]:
    """Motivos de invalidez vindos do ground truth (ausente, com problema, spawn invalido ou sem pessoas)."""
    if gt_problema:
        return [f"{PREFIXO_MOTIVO_GT}{gt_problema}"]
    if ground_truth is None:
        return [f"{PREFIXO_MOTIVO_GT}{GT_MOTIVO_AUSENTE}"]
    problema_spawn = problema_de_spawn(ground_truth)  # defesa em profundidade (leitor ja recusa)
    if problema_spawn:
        return [f"{PREFIXO_MOTIVO_GT}{problema_spawn}"]
    if not pessoas:
        return [f"{PREFIXO_MOTIVO_GT}{GT_MOTIVO_SEM_PESSOAS} (vitimas; no cenario plano tambem people_static)"]
    return []


def _motivos_yolo_conf(started: dict[str, Any], perception_mode: str, yolo_conf_min: float | None) -> list[str]:
    """Motivos de invalidez do limiar YOLO efetivo (ausente, nao finito ou abaixo do piso do protocolo)."""
    motivos: list[str] = []
    if yolo_conf_min is not None and perception_mode != "vlm_only":
        conf_efetiva = started.get("yolo_conf")
        if not isinstance(conf_efetiva, (int, float)):
            motivos.append("yolo_conf: nao registrado em started (limiar efetivo desconhecido)")
        elif isinstance(conf_efetiva, bool) or not math.isfinite(float(conf_efetiva)):
            # NaN < 0,5 e falso: sem esta checagem o limiar invalido passaria como "acima do piso" (C7)
            motivos.append(f"yolo_conf: limiar efetivo nao finito ({conf_efetiva!r}) em started")
        elif conf_efetiva < yolo_conf_min:
            motivos.append(f"yolo_conf: limiar efetivo {conf_efetiva:g} < {yolo_conf_min:g} do protocolo")
    if yolo_conf_min is not None and not math.isfinite(float(yolo_conf_min)):
        motivos.append(f"yolo_conf: piso do protocolo nao finito ({yolo_conf_min!r})")
    return motivos


def _motivos_isolamento(started: dict[str, Any], stats: dict[str, Any] | None, perception_mode: str) -> list[str]:
    """Isolamento das condicoes (C6): em yolo_only/baseline nenhuma chamada de VISAO pode ter ido ao VLM;
    o planejador textual do agente continua existindo e e contado a parte (`chamadas_planejamento`)."""
    motivos: list[str] = []
    st = stats or {}
    visao = st.get("vlm_calls_vision") if stats else None
    if perception_mode == "yolo_only" and isinstance(visao, int) and visao > 0:
        motivos.append(f"isolamento: yolo_only com {visao} chamada(s) VLM de visao")
    if started.get("baseline") and stats and int(st.get("vlm_calls", 0) or 0) > 0:
        motivos.append("isolamento: baseline sem VLM com chamadas ao VLM")
    return motivos


def _motivos_de_invalidez(
    *,
    invalida_motivo: str,
    gt_problema: str,
    ground_truth: dict[str, Any] | None,
    pessoas: list,
    eventos: list[dict[str, Any]],
    started: dict[str, Any],
    finished: dict[str, Any],
    stats: dict[str, Any] | None,
    perception_mode: str,
    problema_clock: str,
    yolo_conf_min: float | None,
) -> list[str]:
    """Validade da run (falha de infraestrutura ou configuracao fora do protocolo): lista de motivos, na
    ordem em que aparecem em `motivo_invalida`; vazia = run valida."""
    motivos: list[str] = []
    if invalida_motivo:
        motivos.append(invalida_motivo)
    motivos += _motivos_gt(gt_problema, ground_truth, pessoas)
    motivos.extend(validar_sequencia(eventos))
    if finished.get("infra"):
        motivos.append(f"infra: {finished['infra']}")
    tipo_infra_vlm = infra_vlm_tipo(finished, stats)
    if tipo_infra_vlm:
        motivos.append(f"{MOTIVO_INFRA_VLM} ({tipo_infra_vlm})")
    if problema_clock:
        motivos.append(f"clock_sim: {problema_clock} (duracao/TTD/orcamento indeterminados na base simulada)")
    motivos += _motivos_yolo_conf(started, perception_mode, yolo_conf_min)
    motivos += _motivos_isolamento(started, stats, perception_mode)
    return motivos


def _criterio_de_sucesso(
    *,
    rel: _Relogios,
    orcamento_s: float,
    motivos_invalida: list[str],
    termino: str,
    verdadeiras: int,
    animadas: int,
    regra_confirmacao: str,
    max_steps: int,
) -> tuple[str, bool, bool, str]:
    """(criterio_tempo, sucesso_sem_tempo, sucesso, criterio) segundo o protocolo c01.

    Criterio de TEMPO (C10): o orcamento do c01 e em segundos SIMULADOS. `parede` (nunca houve /clock) nao pode
    ser pontuado como simulado: `nao_verificavel`; `indeterminado` idem; so a base `simulacao(/clock)` decide.
    Sucesso: confirmacao ELEGIVEL a <= fp_raio_m de pessoa estatica real E complete_task EXECUTADO (ok=true)
    dentro do orcamento; o autorrelato do agente nunca decide. `regra_confirmacao` descreve a regra que de fato
    classificou as confirmacoes (`_regra_de_confirmacao`)."""
    if rel.base_t == "simulacao(/clock)" and rel.t_bruto is not None:
        criterio_tempo = "ok" if rel.t_bruto <= orcamento_s else "fora_do_orcamento"
    else:
        criterio_tempo = "nao_verificavel"
    sucesso_sem_tempo = bool(not motivos_invalida and termino == "complete_task" and verdadeiras >= 1)
    sucesso = bool(sucesso_sem_tempo and criterio_tempo == "ok")
    criterio = (
        f"{regra_confirmacao}_e_complete_task_ok_"
        f"em_{max_steps or 'N'}_passos_e_{orcamento_s:g}s_{rel.base_t.split('(')[0]}"
    )
    if animadas > 0:
        criterio += "|cenario_com_pedestres(nao_verificavel)"
    if criterio_tempo == "fora_do_orcamento":
        criterio += "|fora_do_orcamento"
    elif criterio_tempo == "nao_verificavel":
        criterio += "|tempo_nao_verificavel"
    if motivos_invalida:
        criterio += "|run_invalida"
    return criterio_tempo, sucesso_sem_tempo, sucesso, criterio


def _bloco_projecao(cls: _Confirmacoes, projecao: ContextoProjecao | None) -> dict[str, Any]:
    """`config.projecao_alvo` (aditivo): camera, heightmap (sha256) e raio aplicados, ou o motivo de nao haver; so em run
    com confirmacao estruturada (manifest da c01 reconstruido continua identico)."""
    if cls.abstencoes is None:
        return {}
    ctx = projecao if projecao is not None else ContextoProjecao()
    return {"projecao_alvo": {**ctx.proveniencia(), "raio_m": RAIO_ALVO_PADRAO_M}}


def _regra_de_confirmacao(cls: _Confirmacoes, fp_raio_m: float) -> str:
    """Texto da regra que classificou as confirmacoes (`resultado.criterio`). Run SEM confirmacao estruturada (c01): o
    raio do drone, texto inalterado. Run com ela: so as regras efetivamente aplicadas (ambas se nenhuma confirmou);
    o raio do drone nunca aparece."""
    if cls.abstencoes is None:
        return f"confirmacao_elegivel_a_<={fp_raio_m:g}m_de_pessoa_estatica"
    usados = {c.get("criterio_classe") for c in cls.confirmacoes} or {CRITERIO_CLASSE_INSTANCIA, CRITERIO_CLASSE_PROJECAO}
    partes = []
    if CRITERIO_CLASSE_INSTANCIA in usados:
        partes.append(f"instancia_iou>={IOU_INSTANCIA_MIN:g}")
    if CRITERIO_CLASSE_PROJECAO in usados:
        partes.append(f"projecao_pe_caixa<={RAIO_ALVO_PADRAO_M:g}m_de_vitima")
    return "confirmacao_elegivel_por_" + "_ou_".join(partes)


def _bloco_vlm(stats: dict[str, Any] | None) -> dict[str, Any]:
    """Bloco `vlm` do manifest a partir do `mission_stats` (None = telemetria ausente)."""
    st = stats or {}
    erros_vlm = st.get("vlm_errors") if isinstance(st.get("vlm_errors"), dict) else {}
    return {
        # None = sem telemetria (mission_stats ausente), diferente de 0 chamadas
        "chamadas": int(st["vlm_calls"]) if stats and st.get("vlm_calls") is not None else None,
        "latencias_ms": list(st.get("vlm_latencies_ms") or []),
        "chamadas_planejamento": st.get("vlm_calls_planning") if stats else None,
        "chamadas_visao": st.get("vlm_calls_vision") if stats else None,
        "latencias_planejamento_ms": list(st.get("vlm_latencies_planning_ms") or []),
        "latencias_visao_ms": list(st.get("vlm_latencies_vision_ms") or []),
        "erros": dict(erros_vlm),
        "telemetria_ausente": stats is None,
        # pool de chaves (issue #38): indices, nunca valores. `backend_trocado=true` => a run usou um
        # backend/modelo de fallback: a analise deve EXCLUIR ou SEPARAR esta run.
        "backend_trocado": bool(st.get("vlm_backend_trocado")) if stats else None,
        "backend_usado": st.get("vlm_backend_usado") if stats else None,
        "modelos_usados": list(st.get("vlm_modelos_usados") or []),
        "trocas_chave": int(st.get("vlm_trocas_chave", 0) or 0) if stats else None,
        "trocas_backend": int(st.get("vlm_trocas_backend", 0) or 0) if stats else None,
        "chaves_usadas": list(st.get("vlm_chaves_usadas") or []),
        "erros_por_chave": dict(st.get("vlm_erros_por_chave") or {}),
        "eventos_pool": list(st.get("vlm_eventos_pool") or []),
    }


def _confirmacao_do_manifest(c: dict[str, Any]) -> dict[str, Any]:
    """Entrada de `deteccao.confirmacoes[]`. Campos da c01 sempre; os da confirmacao estruturada (#92) so quando a tool
    os trouxe, para que o manifest de uma run antiga reconstruida continue identico (campos aditivos)."""
    out = {"t_s": c["t_s"], "tool": c["tool"], "classe": c["classe"], "dist_m": c.get("dist_m"),
           "backend": c.get("backend"), "conf_yolo": c.get("conf_yolo"),
           # chaves de pareamento confirmacao <-> evidencia (#86): cada confirmacao carrega a SUA evidencia e o
           # carimbo do frame; o leitor nao depende de ordem de lista nem do status.log
           "mission_id": c.get("mission_id"), "frame_t_wall": c.get("frame_t_wall"),
           "frame_t_sim": c.get("frame_t_sim"), "evidencia": c.get("evidencia")}
    conf = c.get(CONFIRMACAO_CAMPO)
    if isinstance(conf, dict):
        out.update({"posture": conf.get("posture"), "box": conf.get("box"), "box_origem": conf.get("box_origem"),
                    "abstain": conf.get("abstain"), "classe_instancia": c.get("classe_instancia"),
                    "criterio_classe": c.get("criterio_classe")})
        if "instancia_prim" in c:
            out.update({"instancia_prim": c["instancia_prim"], "iou_instancia": c["iou_instancia"]})
        if "dist_proj_m" in c:      # criterio `projecao`: distancia do pe projetado a vitima (null = nao verificavel)
            out.update({"dist_proj_m": c["dist_proj_m"], "motivo_projecao": c.get("motivo_projecao", "")})
        if c.get("associacao") is not None or c.get("calibracao") is not None:   # associacao do quadro (#102): so se a tool a trouxe
            out.update({k: c.get(k) for k in CAMPOS_ASSOCIACAO})
    return out


def _bloco_deteccao(
    cls: _Confirmacoes, fp_raio_m: float, gt_frames: list[dict[str, Any]] | None = None, gt_reinicios: int | None = None,
) -> dict[str, Any]:
    """Bloco `deteccao` do manifest: contagens por classe, erro de posicao, evidencias e listas; `gt_por_frame` (#104)
    so quando o gravador casou o GT (`gt_frames`), com `reinicios` (#112) quando o gravador o contou."""
    confirmacoes, candidatos = cls.confirmacoes, cls.candidatos
    return {
        **({} if gt_frames is None else {GT_POR_FRAME_CAMPO: contagem_gt_por_frame(gt_frames, gt_reinicios)}),
        "confirmadas": len(confirmacoes),
        "verdadeiras": cls.verdadeiras,
        "falsos_positivos": cls.fp,
        "nao_verificaveis": cls.nao_verif,
        "sem_ground_truth": cls.sem_pose,
        "sem_pose_medida": sum(1 for c in confirmacoes if c.get("classe") == "sem_pose_medida"),
        "candidatos_nao_pontuados": len(candidatos),
        "raio_fp_m": fp_raio_m,
        "evidencias": [c["evidencia"] for c in confirmacoes if c.get("evidencia")],
        "erro_pos_m": cls.erros,
        "pessoas_reais": len(cls.pessoas),
        "pessoas_animadas": cls.animadas,
        **({"abstencoes": cls.abstencoes} if cls.abstencoes is not None else {}),
        "confirmacoes": [_confirmacao_do_manifest(c) for c in confirmacoes],
        "candidatos": [
            {"t_s": c["t_s"], "tool": c["tool"], "motivo": c["motivo_inelegivel"], "backend": c.get("backend")}
            for c in candidatos
        ],
    }


def _contagem_de_tools(eventos: list[dict[str, Any]]) -> dict[str, int]:
    """Quantas vezes cada tool devolveu `tool_result`."""
    contagem: dict[str, int] = {}
    for e in eventos:
        if e.get("event") == "tool_result":
            contagem[str(e.get("tool"))] = contagem.get(str(e.get("tool")), 0) + 1
    return contagem


def _agl_minima_m(range_rows: list[dict[str, float]]) -> float | None:
    """AGL minima em voo: ignora leituras antes da decolagem (< 0,3 m) e valores nao finitos."""
    agl_voo = [r["range"] for r in range_rows
               if r.get("range") is not None and math.isfinite(r["range"]) and r["range"] >= 0.3]
    return round(min(agl_voo), 2) if agl_voo else None


def _bloco_seguranca(range_rows: list[dict[str, float]], stats: dict[str, Any]) -> dict[str, Any]:
    """Bloco `seguranca` do manifest (AGL minimo medido; obstaculo/colisao ainda nao instrumentados)."""
    return {
        "agl_min_m": _agl_minima_m(range_rows),
        "obst_min_m": None,
        "colisoes": None,
        "setpoints_recusados": 0,
        "setpoints_clampados": int(stats.get("setpoints_clamped", 0) or 0),
    }


def build_manifest(
    *,
    campanha: str,
    run: str,
    seed: int,
    condicao: str,
    eventos: list[dict[str, Any]],
    pose_rows: list[dict[str, float]],
    range_rows: list[dict[str, float]],
    ground_truth: dict[str, Any] | None,
    config: dict[str, Any],
    commit_tracking: str,
    t0_wall: float,
    t1_wall: float,
    gt_problema: str = "",
    invalida_motivo: str = "",
    t0_sim: float | None = None,
    t1_sim: float | None = None,
    t0_mono: float | None = None,
    t1_mono: float | None = None,
    clock: dict[str, Any] | None = None,
    fp_raio_m: float = 15.0,
    orcamento_s: float = ORCAMENTO_S_C01,
    yolo_conf_min: float | None = CONF_MIN_C01,
    arquivos: list[str] | None = None,
    projecao: ContextoProjecao | None = None,
    gt_frames: list[dict[str, Any]] | None = None,  # pareamento do gravador (`gt_frames.jsonl`, #104); None = run legada
    gt_reinicios: int | None = None,                # descartes de epoca do pareador nesta run (#112); None = nao medido (legada)
    recuo_clock: list[dict[str, float]] | None = None,   # recuos do /clock DENTRO da run (#112); None = nao medido (legada)
) -> dict[str, Any]:
    """Monta o manifest. `eventos`: dicts de /v2/status com `_t` (parede, s) e, com /clock, `_ts` (simulacao).
    `projecao` (camera + heightmap, do recorder/reconstrucao) so vale p/ confirmacao estruturada sem GT por frame (#96)."""
    started = next((e for e in eventos if e.get("event") == "started"), {})
    finished = next((e for e in reversed(eventos) if e.get("event") in ("finished", "error")), {})
    stats = next((e for e in reversed(eventos) if e.get("event") == "mission_stats"), None)
    passos = max((int(e.get("step", 0)) for e in eventos if e.get("event") == "vlm_step"), default=0)
    max_steps = int(started.get("max_steps") or next((e.get("max_steps") for e in eventos if e.get("event") == "vlm_step"), 0) or 0)
    perception_mode = str(started.get("perception_mode", config.get("perception_mode", "")) or "")
    st = stats or {}
    termino = _termino(eventos, finished, passos, max_steps)
    rel = _relogios_da_run(clock, t0_sim, t1_sim, t0_mono, t1_mono, t0_wall, t1_wall)
    cls = _classificar_confirmacoes(eventos, t0_wall, ground_truth, perception_mode, yolo_conf_min, fp_raio_m, projecao, None if gt_frames is None else instancias_por_chave(gt_frames))
    motivos_invalida = _motivos_de_invalidez(
        invalida_motivo=invalida_motivo, gt_problema=gt_problema, ground_truth=ground_truth, pessoas=cls.pessoas,
        eventos=eventos, started=started, finished=finished, stats=stats, perception_mode=perception_mode,
        problema_clock=rel.problema_clock, yolo_conf_min=yolo_conf_min,
    )
    criterio_tempo, sucesso_sem_tempo, sucesso, criterio = _criterio_de_sucesso(
        rel=rel, orcamento_s=orcamento_s, motivos_invalida=motivos_invalida, termino=termino,
        verdadeiras=cls.verdadeiras, animadas=cls.animadas, regra_confirmacao=_regra_de_confirmacao(cls, fp_raio_m),
        max_steps=max_steps,
    )

    primeira = cls.confirmacoes[0] if cls.confirmacoes else None
    ttd_sim = _tempo_det_sim(primeira, rel, t0_sim) if primeira else None
    ttd_sim_motivo = motivo_ttd_sim_nulo(primeira, rel.usa_sim, ttd_sim)
    primeira_tp = next((c for c in cls.confirmacoes if c.get("classe") == "verdadeira"), None)

    return {
        "schema": SCHEMA,
        "campanha": campanha,
        "run": run,
        "mission_id": started.get("mission_id"),
        "seed": int(seed),
        "valida": not motivos_invalida,
        "motivo_invalida": SEPARADOR_MOTIVOS.join(motivos_invalida),
        "inicio": iso_local(t0_wall),
        "fim": iso_local(t1_wall),
        "commit_tracking": commit_tracking,
        "config": {
            **config,
            **campos_de_validade(config, gt_problema, yolo_conf_min),
            "vlm_model": config.get("vlm_model") or started.get("model") or "",
            "yolo_model": config.get("yolo_model") or started.get("yolo_model") or "",
            "yolo_conf": started.get("yolo_conf"),
            "vlm_pool": started.get("vlm_pool"),
            "yolo_confirm_vlm": started.get("yolo_confirm_vlm"),
            "limites": config.get("limites") or started.get("limits") or {},
            **_campo_amostragem(config, started, finished),
            **_campo_detector(config, started),
            "max_steps": max_steps,
            "perception_mode": perception_mode,
            "orcamento_s": orcamento_s,
            "sim_rate": rel.sim_rate,
            "relogio": rel.relogio,
            "tempo_base": rel.base_t,
            "clock": {**(clock or {}), "problema": rel.problema_clock},
            **_bloco_projecao(cls, projecao),
        },
        "tarefa": str(started.get("task", "")),
        "condicao": condicao,
        "resultado": {
            "sucesso": sucesso,
            "sucesso_agente": bool(finished.get("success", False)),
            "criterio_tempo": criterio_tempo,
            "sucesso_sem_tempo": sucesso_sem_tempo,
            "criterio": criterio,
            "passos": passos,
            "t_primeira_deteccao_s": _tempo_det(primeira, rel, t0_sim, t0_wall) if primeira else None,
            "t_primeira_verdadeira_s": _tempo_det(primeira_tp, rel, t0_sim, t0_wall) if primeira_tp else None,
            "t_primeira_deteccao_sim_s": ttd_sim,
            "t_primeira_deteccao_sim_motivo_nulo": ttd_sim_motivo,
            "t_primeira_deteccao_parede_s": round(primeira["t_wall"] - t0_wall, 2) if primeira else None,
            "t_missao_s": rel.t_missao,
            "t_missao_sim_s": rel.t_missao_sim,
            "t_missao_parede_s": rel.t_missao_parede,
            "termino": termino,
            "resumo_agente": str(finished.get("summary") or finished.get("error") or ""),
        },
        "tools": {"contagem": _contagem_de_tools(eventos)},
        "vlm": _bloco_vlm(stats),
        "trajetoria": {"distancia_m": distancia_trajetoria(pose_rows), "arquivo": "pose.csv", "amostras": len(pose_rows)},
        "seguranca": _bloco_seguranca(range_rows, st),
        "deteccao": _bloco_deteccao(cls, fp_raio_m, gt_frames, gt_reinicios),
        "arquivos": arquivos or ["pose.csv", "range_down.csv", "status.log"],
        **({} if recuo_clock is None else {ANOMALIAS_CAMPO: {ANOMALIA_RECUO_CLOCK: list(recuo_clock)}}),
    }
