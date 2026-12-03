"""Pareamento confirmacao <-> evidencia (issues #86, #87, #99): nucleo puro, sem I/O alem de ler `status.log`.

Fonte unica do pareamento para `scripts/repontuar_projecao.py` (pontuacao) e `scripts/empacotar_evidencias.py`
(pacote): as duas decidem que JSON de evidencia pertence a cada `deteccao.confirmacoes[]` do manifest pelas MESMAS
chaves e pelo MESMO codigo. Duas leituras do mesmo fluxo nunca podem divergir quanto a que quadro e de que confirmacao.

  * Manifest com chaves (#86/#87: `mission_id`, `frame_t_wall`, `frame_t_sim`, `evidencia` em cada confirmacao): a
    referencia e a da propria confirmacao, conferida contra o JSON da evidencia.
  * Manifest legado (c01): a referencia vem do `status.log` da run (`run_manifest.extrair_confirmacoes`) e e conferida
    contra o manifest (tool, backend, confianca, lista de evidencias) e contra o JSON; sem `status.log` =
    `pareamento_nao_verificavel`.

`conferir_par` acrescenta a conferencia do arquivo escolhido por um terceiro (o CSV da re-pontuacao) contra a
referencia da confirmacao: a troca de referencia de mesma cardinalidade e detectada.
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Mapping, Sequence

from . import run_manifest as rm

MARCA_EVIDENCIAS = "search_evidence"
MOTIVO_PAREAMENTO = "pareamento_divergente"
MOTIVO_NAO_VERIFICAVEL = "pareamento_nao_verificavel"
CHAVES_PAREAMENTO = ("mission_id", "frame_t_wall", "frame_t_sim", "evidencia")   # `deteccao.confirmacoes[]` de #86 em diante
TOL_FRAME_S = 1e-6       # `frame_t_wall` da evidencia x do status.log (mesmo float serializado)
TOL_FRAME_SIM_S = 1e-6   # `frame_t_sim` da evidencia x da confirmacao (#87): mesmo float serializado, em s simulados


def chave_evidencia(caminho: str) -> str:
    """`.../search_evidence/<busca>/<arq>` -> `<busca>/<arq>` (so o sufixo; o resto e de outra maquina)."""
    partes = str(caminho).replace("\\", "/").split("/")
    return "/".join(partes[partes.index(MARCA_EVIDENCIAS) + 1:]) if MARCA_EVIDENCIAS in partes else str(caminho)


def caminho_evidencia(evidencias_dir: Path, caminho_manifest: str) -> Path | None:
    """`.../search_evidence/<busca>/<arq>` do manifest -> o mesmo sufixo sob `evidencias_dir`.

    `None` se o caminho nao tem `search_evidence`, tem componente vazio/`.`/`..`/unidade ou escapa de
    `evidencias_dir` (nunca se le arquivo fora do diretorio de evidencias escolhido).
    """
    partes = str(caminho_manifest).replace("\\", "/").split("/")
    if MARCA_EVIDENCIAS not in partes:
        return None
    sufixo = partes[partes.index(MARCA_EVIDENCIAS) + 1:]
    if not sufixo or any(p in ("", ".", "..") or ":" in p for p in sufixo):
        return None
    alvo = evidencias_dir.joinpath(*sufixo)
    try:
        alvo.resolve().relative_to(evidencias_dir.resolve())
    except ValueError:
        return None
    return alvo


@dataclass(frozen=True)
class Referencia:
    """Evidencia de UMA confirmacao, segundo o status.log da run; `problema` != "" = nao pontuavel."""
    caminho: str | None
    t_wall: float | None
    problema: str = ""
    mission_id: str | None = None      # so no manifest com chaves de pareamento (#86); None = usa o da run
    confere_t_sim: bool = False        # manifest com chaves (#87): `frame_t_sim` (mesmo None) entra no pareamento
    t_sim: float | None = None         # None com `confere_t_sim` = frame sem /clock: a evidencia tambem nao pode ter


def eventos_do_status_log(run_dir: Path) -> list[dict[str, Any]] | None:
    p = run_dir / "status.log"
    if not p.is_file():
        return None
    eventos = []
    for linha in p.read_text(encoding="utf-8", errors="replace").splitlines():
        try:
            e = json.loads(linha)
        except json.JSONDecodeError:
            continue
        if isinstance(e, dict):
            eventos.append(e)
    return eventos


def _problema_da_run(m: Mapping[str, Any], eventos: Sequence[Mapping[str, Any]],
                     elegiveis: Sequence[Mapping[str, Any]]) -> str:
    """Divergencia que vale para a run toda (mission_id, quantidade, lista compactada de evidencias)."""
    det = m.get("deteccao") or {}
    ids = {str(e["mission_id"]) for e in eventos if e.get("mission_id")}
    if m.get("mission_id") and ids != {str(m["mission_id"])}:
        return f"mission_id do status.log {sorted(ids)} != manifest {m['mission_id']}"
    if len(elegiveis) != len(det.get("confirmacoes") or []):
        return f"{len(elegiveis)} confirmacoes no status.log x {len(det.get('confirmacoes') or [])} no manifest"
    do_log = [chave_evidencia(c["evidencia"]) for c in elegiveis if c.get("evidencia")]
    do_manifest = [chave_evidencia(x) for x in (det.get("evidencias") or [])]
    if do_log != do_manifest:
        return "lista de evidencias do manifest difere da do status.log"
    return ""


def _mesma_confirmacao(c_manifest: Mapping[str, Any], c_log: Mapping[str, Any]) -> bool:
    conf_m, conf_l = c_manifest.get("conf_yolo"), c_log.get("conf_yolo")
    mesma_conf = (conf_m is None and conf_l is None) or (
        conf_m is not None and conf_l is not None and math.isclose(float(conf_m), float(conf_l), abs_tol=1e-9))
    return c_manifest.get("tool") == c_log.get("tool") and c_manifest.get("backend") == c_log.get("backend") and mesma_conf


def _com_chaves_de_pareamento(confirmacoes: Sequence[Any]) -> bool:
    """Todas as confirmacoes do manifest carregam `mission_id`, `frame_t_wall`, `frame_t_sim` e `evidencia` (#86)."""
    return bool(confirmacoes) and all(isinstance(c, dict) and all(k in c for k in CHAVES_PAREAMENTO) for c in confirmacoes)


def _referencias_do_manifest(m: Mapping[str, Any]) -> list[Referencia]:
    """Referencia de cada confirmacao lida DELA MESMA (evidencia + carimbo + mission_id), sem `zip` nem status.log."""
    det = m.get("deteccao") or {}
    confirmacoes = list(det.get("confirmacoes") or [])
    chaves = [chave_evidencia(c["evidencia"]) for c in confirmacoes if c.get("evidencia")]
    if chaves != [chave_evidencia(x) for x in (det.get("evidencias") or [])]:
        problema = f"{MOTIVO_PAREAMENTO}: deteccao.evidencias difere das evidencias das confirmacoes do manifest"
        return [Referencia(None, None, problema) for _ in confirmacoes]
    refs = []
    for c in confirmacoes:
        t, mid, ts = c["frame_t_wall"], c["mission_id"], c["frame_t_sim"]
        if ts is not None and (isinstance(ts, bool) or not isinstance(ts, (int, float))):
            refs.append(Referencia(None, None, f"{MOTIVO_PAREAMENTO}: frame_t_sim da confirmacao do manifest nao e numero"))
        elif isinstance(t, bool) or not isinstance(t, (int, float)):
            refs.append(Referencia(None, None, f"{MOTIVO_PAREAMENTO}: confirmacao do manifest sem frame_t_wall"))
        elif mid and m.get("mission_id") and str(mid) != str(m["mission_id"]):
            refs.append(Referencia(None, None, f"{MOTIVO_PAREAMENTO}: mission_id da confirmacao ({mid}) != manifest ({m['mission_id']})"))
        else:
            refs.append(Referencia(c["evidencia"], float(t), "", str(mid) if mid else None, True,
                                   None if ts is None else float(ts)))
    return refs


def referencias_da_run(m: Mapping[str, Any], eventos: Sequence[dict[str, Any]] | None) -> list[Referencia]:
    """Uma `Referencia` por confirmacao do manifest, na ordem.

    Manifest com chaves de pareamento (#86): lida do proprio manifest. Manifest antigo (campanha c01): reconstruida
    do status.log da run (mesma extracao do manifest) e conferida item a item (caminho legado).
    """
    det = m.get("deteccao") or {}
    confirmacoes = list(det.get("confirmacoes") or [])
    if _com_chaves_de_pareamento(confirmacoes):
        return _referencias_do_manifest(m)
    if eventos is None:
        return [Referencia(None, None, MOTIVO_NAO_VERIFICAVEL + ": run sem status.log") for _ in confirmacoes]
    cfg = m.get("config") or {}
    modo = str(cfg.get("perception_mode") or next((e.get("perception_mode") for e in eventos if e.get("event") == "started"), "") or "")
    conf_min = float(cfg["yolo_conf"]) if isinstance(cfg.get("yolo_conf"), (int, float)) else rm.CONF_MIN_C01
    elegiveis = [c for c in rm.extrair_confirmacoes(list(eventos), 0.0, perception_mode=modo, conf_min=conf_min) if c["elegivel"]]
    problema_run = _problema_da_run(m, eventos, elegiveis)
    if problema_run:
        return [Referencia(None, None, f"{MOTIVO_PAREAMENTO}: {problema_run}") for _ in confirmacoes]
    refs = []
    for c_m, c_l in zip(confirmacoes, elegiveis):
        if not _mesma_confirmacao(c_m, c_l):
            refs.append(Referencia(None, None, f"{MOTIVO_PAREAMENTO}: confirmacao do manifest != a do status.log (tool/backend/confianca)"))
        else:
            refs.append(Referencia(c_l.get("evidencia"), c_l.get("t_wall")))
    return refs


def conferir_evidencia(ev: Mapping[str, Any], ref: Referencia, mission_id: Any) -> str:
    """Divergencia entre o JSON da evidencia e o que o status.log diz do mesmo frame ("" = confere)."""
    t = ev.get("frame_t_wall")
    if not isinstance(t, (int, float)) or ref.t_wall is None or abs(float(t) - ref.t_wall) > TOL_FRAME_S:
        return f"{MOTIVO_PAREAMENTO}: frame_t_wall da evidencia ({t}) != do status.log ({ref.t_wall})"
    if ref.confere_t_sim:
        ts = ev.get("frame_t_sim")
        if ref.t_sim is None:
            if ts is not None:
                return f"{MOTIVO_PAREAMENTO}: frame_t_sim da evidencia ({ts}) != da confirmacao (sem relogio simulado)"
        elif isinstance(ts, bool) or not isinstance(ts, (int, float)) or abs(float(ts) - ref.t_sim) > TOL_FRAME_SIM_S:
            return f"{MOTIVO_PAREAMENTO}: frame_t_sim da evidencia ({ts}) != da confirmacao ({ref.t_sim})"
    mission_id = ref.mission_id or mission_id
    if ev.get("mission_id") and mission_id and str(ev["mission_id"]) != str(mission_id):
        return f"{MOTIVO_PAREAMENTO}: mission_id da evidencia ({ev['mission_id']}) != da run ({mission_id})"
    return ""


def conferir_par(ev: Mapping[str, Any], ref: Referencia, mission_id: Any, evidencia_declarada: str) -> str:
    """Divergencia entre a referencia da confirmacao e o par (evidencia declarada por terceiro, JSON lido).

    `evidencia_declarada` e o `<busca>/<arquivo>` que o CSV da re-pontuacao atribuiu a esta confirmacao; a referencia
    (manifest com chaves ou status.log) e quem decide qual arquivo e o dela. `""` = confere.
    """
    if ref.problema:
        return ref.problema
    if not ref.caminho:
        return f"{MOTIVO_PAREAMENTO}: confirmacao sem evidencia na referencia"
    esperado = chave_evidencia(ref.caminho)
    if chave_evidencia(evidencia_declarada) != esperado:
        return f"{MOTIVO_PAREAMENTO}: evidencia declarada ({evidencia_declarada}) != da confirmacao ({esperado})"
    return conferir_evidencia(ev, ref, mission_id)
