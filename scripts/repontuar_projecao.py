#!/usr/bin/env python3
"""Re-pontuacao por PROJECAO DO ALVO de uma campanha ja gravada (issue #84, rodada 1 em #85; decisao do pesquisador em #46).

Para cada confirmacao das runs validas: caixa do alvo (YOLO, centro-inferior) + pose do drone no quadro +
intrinsecos de `config/sim.yaml` -> ponto no heightmap -> distancia HORIZONTAL a vitima mais proxima. A
confirmacao e `verdadeira_projetada` se essa distancia e <= --raio-alvo (padrao 3 m). E analise SUPLEMENTAR:
a campanha segue congelada e o `manifest.json` NUNCA e lido para escrita; as saidas vao ao lado:

  repontuacao_projecao.csv   uma linha por confirmacao
  resumo_projecao.csv        por condicao (+ linha `todas`): n, cobertura, fracao proxima [IC de Wilson], erro de posicao

O QUE ESTA METRICA E: a **fracao de caixas pontuaveis a <= 3 m de uma vitima** (colunas `frac_*`). Nao e taxa de
identificacao de vitima: a caixa pode estar sobre um pedestre em pe vizinho, e o pe da caixa tem vies geometrico
(metricas.md, "Re-pontuacao por projecao").

Associacao veredito <-> caixa, POR BRACO (`pa.REGRAS_ASSOCIACAO`, chaveada por `confirmacoes[].backend`):

  yolo       (yolo_only, varredura_fixa)  alvo operacional = `yolo.best`; pontua-se essa caixa e `caixas_multiplas`
                                          fica so como indicador (coluna), nunca como ambiguidade.
  yolo+vlm   (hibrido)                    o VLM julga o quadro inteiro: caixa unica pontua so se a descricao nao
                                          conflita com ela (`associacao_desconhecida`: cita pessoa deitada/vitima e
                                          a caixa esta sobre pessoa em pe, altura estimada >= 1,2 m; ou cita mais
                                          pessoas que caixas); varias caixas = `caixas_multiplas`.
  vlm        (vlm_only)                   sem caixa: `sem_caixa`.

Classes (`v2_vlm_drone.projecao_alvo`): verdadeira_projetada | pedestre_provavel (<= 2 m do SPAWN de um pedestre;
informativo, pedestres andam) | falso_positivo_projetado | ambiguo (`sem_caixa`, `caixas_multiplas`,
`associacao_desconhecida`; a classe da caixa escolhida fica em `classe_melhor_caixa`) | sem_projecao (raio sem
interseccao, pose nao medida, evidencia ausente, pareamento/cena divergente, colisao de evidencia). Cobertura =
pontuaveis (as 3 primeiras) / total; `frac_proxima` = verdadeiras / pontuaveis; `frac_pior_caso` = verdadeiras / total;
`frac_melhor_caixa` = sensibilidade que pontua tambem os ambiguos pela caixa escolhida; `frac_sem_truncados` =
sensibilidade sem as caixas cujo pe esta cortado pela borda inferior.

Pareamento confirmacao <-> evidencia: por CONFIRMACAO, nao por indice de lista. Manifest com chaves de pareamento
(#86: `mission_id`, `frame_t_wall`, `frame_t_sim`, `evidencia` em cada `deteccao.confirmacoes[]`): a referencia e a
da propria confirmacao, conferida contra o `mission_id`, o `frame_t_wall` e o `frame_t_sim` (tolerancia `TOL_FRAME_SIM_S`) do JSON da evidencia (sem `status.log`, sem
`zip`). Manifest antigo (c01): a referencia vem do `status.log` da run (`run_manifest.extrair_confirmacoes`) e e
conferida contra o manifest (tool, backend, confianca, lista de evidencias) e contra o JSON. Qualquer divergencia =
`sem_projecao` daquela confirmacao (`pareamento_divergente`); manifest antigo sem `status.log` =
`pareamento_nao_verificavel`; o caminho e restrito a --evidencias; o mesmo arquivo usado por duas confirmacoes =
`colisao_evidencia` nas duas.

Camera e terreno APLICADOS (#86 item 7): por run, o modelo de camera deste script (todos os campos do pinhole) e o
terreno/heightmap sao conferidos contra a `Config carregada:` do boot do Isaac da seed da run
(`runs/<campanha>/logs/isaac_seed<seed>.log`, `--logs`): camera diferente, `world.terrain` diferente ou `cena_hash`
(bloco `people` do log + heightmap aplicado) diferente do da run = `sem_projecao` com `calibracao_divergente` nas
confirmacoes da run. Sem o log da seed nao ha como verificar: a run pontua e um aviso lista a lacuna (os hashes de
`sim.yaml` por run nao servem: mudam com qualquer edicao do arquivo).

Uso (precisa de PyYAML; no WSL: `python3 scripts/repontuar_projecao.py ...`):
    python3 scripts/repontuar_projecao.py runs/c01_deslizamento --raio-alvo 3.0
    python3 scripts/repontuar_projecao.py /dados/runs/c01_deslizamento --saida runs/c01_deslizamento
As evidencias (`deteccao.evidencias[]`) sao achadas por `search_evidence/<busca>/<arquivo>` sob --evidencias
(padrao `<campanha>/../search_evidence`): os caminhos absolutos do manifest sao de outra maquina/montagem.
"""

from __future__ import annotations

import argparse
import ast
import csv
import dataclasses
import hashlib
import json
import math
import statistics
import sys
from collections import defaultdict
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Mapping, Sequence

_RAIZ = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(_RAIZ / "ros2_ws" / "src" / "v2_vlm_drone"))

from v2_vlm_drone import ground_truth as gtm  # noqa: E402
from v2_vlm_drone import projecao_alvo as pa  # noqa: E402
from v2_vlm_drone import run_manifest as rm  # noqa: E402

ARQ_LINHAS = "repontuacao_projecao.csv"
ARQ_RESUMO = "resumo_projecao.csv"
MARCA_EVIDENCIAS = "search_evidence"
MOTIVO_EVIDENCIA_AUSENTE = "evidencia_ausente"
MOTIVO_POSE_NAO_MEDIDA = "pose_nao_medida"
MOTIVO_SEM_INTERSECCAO = "raio_sem_interseccao"
MOTIVO_PAREAMENTO = "pareamento_divergente"
MOTIVO_NAO_VERIFICAVEL = "pareamento_nao_verificavel"
MOTIVO_COLISAO = "colisao_evidencia"
MOTIVO_CENA = "cena_divergente"
MOTIVO_CALIBRACAO = "calibracao_divergente"
PREFIXO_CONFIG_ISAAC = "Config carregada: "     # linha do boot do Isaac com a config EFETIVAMENTE aplicada na cena
ARQ_LOG_ISAAC = "isaac_seed{seed}.log"          # runs/<campanha>/logs/: um boot do Isaac por seed
CONDICAO_TODAS = "todas"
CHAVES_PAREAMENTO = ("mission_id", "frame_t_wall", "frame_t_sim", "evidencia")   # `deteccao.confirmacoes[]` de #86 em diante
TOL_FRAME_S = 1e-6       # `frame_t_wall` da evidencia x do status.log (mesmo float serializado)
TOL_FRAME_SIM_S = 1e-6   # `frame_t_sim` da evidencia x da confirmacao (#87): mesmo float serializado, em s simulados

COLUNAS = ["campanha", "run", "seed", "condicao", "idx_confirmacao", "backend", "classe_original", "dist_drone_m",
           "evidencia", "pareamento", "n_caixas", "caixas_multiplas", "alvo", "conf_caixa", "x1", "y1", "x2", "y2",
           "pe_truncado", "bordas_caixa", "altura_est_m", "menciona_deitada", "n_pessoas_descritas",
           "drone_x", "drone_y", "drone_z", "drone_yaw_deg", "x_proj", "y_proj", "z_proj", "dist_camera_m",
           "desloc_pe_040_m", "classe_projetada", "ambiguo", "motivo_associacao", "motivo_sem_projecao",
           "dist_vitima_m", "vitima_idx", "dist_pedestre_spawn_m", "pedestre_idx", "classe_melhor_caixa",
           "raio_alvo_m", "yaml_aplicado_sha256", "yaml_run_sha256", "fx", "fy", "cx", "cy", "pitch_down_deg",
           "orientation_mode", "alcance_m", "terreno", "cena_hash", "heightmap_sha256", "descricao_vlm"]
COLUNAS_RESUMO = ["condicao", "n_runs", "n_confirmacoes", "n_original_verdadeira", "verdadeira_projetada",
                  "pedestre_provavel", "falso_positivo_projetado", "ambiguo_sem_caixa", "ambiguo_caixas_multiplas",
                  "ambiguo_associacao_desconhecida", "sem_projecao", "pontuaveis", "cobertura", "frac_proxima",
                  "frac_ic_lo", "frac_ic_hi", "frac_pior_caso", "frac_pior_ic_lo", "frac_pior_ic_hi",
                  "erro_medio_pos_m", "erro_mediano_pos_m", "erro_max_pos_m", "n_melhor_caixa", "proximas_melhor_caixa",
                  "frac_melhor_caixa", "pe_truncado", "pontuaveis_sem_truncados", "proximas_sem_truncados",
                  "frac_sem_truncados", "n_caixas_multiplas", "raio_alvo_m", "raio_pedestre_m"]


class RepontuacaoErro(RuntimeError):
    """Entrada inconsistente (sim.yaml sem camera, heightmap ausente, manifest ilegivel)."""


def wilson(k: int, n: int, z: float = 1.96) -> tuple[float, float, float]:
    """(p, lo, hi) de Wilson; identico a `agregar_runs.wilson` (teste cruzado em tests/test_repontuar_projecao.py)."""
    if n == 0:
        return (float("nan"),) * 3
    p = k / n
    den = 1 + z * z / n
    c = (p + z * z / (2 * n)) / den
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / den
    return p, c - h, c + h


def _fmt(v: Any, nd: int = 4) -> Any:
    if v is None:
        return ""
    if isinstance(v, float):
        v = 0.0 if abs(v) < 5e-5 else v      # evita "-0" do limite inferior de Wilson com k = 0
        return "" if math.isnan(v) else f"{v:.{nd}f}".rstrip("0").rstrip(".") if nd else f"{v:.0f}"
    return v


def carregar_camera(sim_yaml: Path) -> tuple[pa.CameraPinhole, str]:
    """(camera, sha256 do arquivo) a partir de `sensors.camera` do sim.yaml."""
    try:
        import yaml  # noqa: PLC0415  (dependencia so deste CLI; o nucleo nao a usa)
    except ImportError as e:
        raise RepontuacaoErro("PyYAML ausente (rode no WSL: python3 scripts/repontuar_projecao.py ...)") from e
    cfg = yaml.safe_load(sim_yaml.read_text(encoding="utf-8")) or {}
    cam = ((cfg.get("sensors") or {}).get("camera"))
    if not isinstance(cam, dict):
        raise RepontuacaoErro(f"{sim_yaml}: sem sensors.camera")
    return pa.camera_de_sim_cfg(cam), hashlib.sha256(sim_yaml.read_bytes()).hexdigest()


def _chave_evidencia(caminho: str) -> str:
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


def _ler_json(p: Path) -> dict[str, Any]:
    try:
        j = json.loads(p.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as e:
        raise RepontuacaoErro(f"{p}: {e}") from e
    if not isinstance(j, dict):
        raise RepontuacaoErro(f"{p}: nao e objeto JSON")
    return j


class Cenario:
    """Heightmap do terreno (e seu sha256) por terreno; um GT por run."""

    def __init__(self, raiz: Path) -> None:
        self._raiz = raiz
        self._hm: dict[str, dict[str, Any]] = {}
        self._sha: dict[str, str] = {}

    def heightmap(self, terrain: str) -> dict[str, Any]:
        if terrain not in self._hm:
            hm = gtm.carregar_heightmap(self._raiz, terrain)
            if hm is None:
                raise RepontuacaoErro(f"heightmap do terreno {terrain!r} ausente/ilegivel em {gtm.caminho_heightmap(self._raiz, terrain)}")
            self._hm[terrain] = hm
            self._sha[terrain] = hashlib.sha256(gtm.caminho_heightmap(self._raiz, terrain).read_bytes()).hexdigest()  # type: ignore[union-attr]
        return self._hm[terrain]

    def sha256(self, terrain: str) -> str:
        self.heightmap(terrain)
        return self._sha[terrain]


@dataclass
class ContextoRun:
    """O que e fixo numa run: camera, terreno, alvos do GT, raios e as colunas de proveniencia (item 7)."""
    cam: pa.CameraPinhole
    hm: Mapping[str, Any]
    vitimas: Sequence[Sequence[float]]
    pedestres: Sequence[Sequence[float]]
    raio_alvo_m: float
    raio_pedestre_m: float
    proveniencia: dict[str, Any] = field(default_factory=dict)


@dataclass(frozen=True)
class Referencia:
    """Evidencia de UMA confirmacao, segundo o status.log da run; `problema` != "" = nao pontuavel."""
    caminho: str | None
    t_wall: float | None
    problema: str = ""
    mission_id: str | None = None      # so no manifest com chaves de pareamento (#86); None = usa o da run
    confere_t_sim: bool = False        # manifest com chaves (#87): `frame_t_sim` (mesmo None) entra no pareamento
    t_sim: float | None = None         # None com `confere_t_sim` = frame sem /clock: a evidencia tambem nao pode ter


def _eventos_do_status_log(run_dir: Path) -> list[dict[str, Any]] | None:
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
    do_log = [_chave_evidencia(c["evidencia"]) for c in elegiveis if c.get("evidencia")]
    do_manifest = [_chave_evidencia(x) for x in (det.get("evidencias") or [])]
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
    chaves = [_chave_evidencia(c["evidencia"]) for c in confirmacoes if c.get("evidencia")]
    if chaves != [_chave_evidencia(x) for x in (det.get("evidencias") or [])]:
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


def _conferir_evidencia(ev: Mapping[str, Any], ref: Referencia, mission_id: Any) -> str:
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


def _linha_base(campanha: str, m: Mapping[str, Any], i: int, c: Mapping[str, Any]) -> dict[str, Any]:
    return {"campanha": campanha, "run": m.get("run"), "seed": m.get("seed"), "condicao": m.get("condicao"),
            "idx_confirmacao": i, "backend": c.get("backend") or "", "classe_original": c.get("classe") or "",
            "dist_drone_m": c.get("dist_m")}


def _caixas(ev: Mapping[str, Any], backend: str | None) -> list[Mapping[str, Any]]:
    if backend == pa.BACKEND_VLM:
        return []
    return list((ev.get("yolo") or {}).get("detections") or [])


def _sem_projecao(linha: dict[str, Any], motivo: str, ambiguo: str = "") -> dict[str, Any]:
    return linha | {"classe_projetada": pa.AMBIGUO if ambiguo else pa.SEM_PROJECAO, "ambiguo": ambiguo,
                    "motivo_sem_projecao": motivo}


def _projetar_caixa_da_linha(linha: dict[str, Any], caixa: Mapping[str, Any], pose: Mapping[str, float],
                             ctx: ContextoRun, ambiguo: str) -> str:
    """Preenche ponto, distancias, altura e vies do pe; devolve a classe da caixa escolhida (`classe_melhor_caixa`)."""
    cam, bbox = ctx.cam, [float(v) for v in caixa["bbox_xyxy"]]
    ponto = pa.projetar_caixa(cam, pose, bbox, ctx.hm)
    cl = pa.classificar_ponto(ponto, ctx.vitimas, ctx.pedestres, ctx.raio_alvo_m, ctx.raio_pedestre_m)
    if ponto is None:
        linha["motivo_sem_projecao"] = MOTIVO_SEM_INTERSECCAO
        return cl.classe
    origem, _ = pa.raio_do_pixel(cam, pose, *pa.pe_da_caixa(bbox))
    altura = pa.altura_estimada_m(cam, pose, bbox, ponto)
    linha |= {"x_proj": ponto[0], "y_proj": ponto[1], "z_proj": ponto[2], "dist_camera_m": math.dist(origem, ponto),
              "desloc_pe_040_m": pa.deslocamento_por_altura_residual(cam, pose, bbox, ctx.hm),
              "altura_est_m": altura, "dist_vitima_m": cl.dist_vitima_m, "vitima_idx": cl.vitima_idx,
              "dist_pedestre_spawn_m": cl.dist_pedestre_m, "pedestre_idx": cl.pedestre_idx}
    return cl.classe


def projetar_confirmacao(base: dict[str, Any], ev: Mapping[str, Any] | None, ctx: ContextoRun) -> dict[str, Any]:
    """Linha completa (COLUNAS) de UMA confirmacao; `ev` None = evidencia ausente."""
    linha = {k: "" for k in COLUNAS} | base | ctx.proveniencia | {"raio_alvo_m": ctx.raio_alvo_m}
    if ev is None:
        return _sem_projecao(linha, MOTIVO_EVIDENCIA_AUSENTE)
    descricao = str(ev.get("description") or "")
    caixas = _caixas(ev, base["backend"])
    caixa = pa.caixa_escolhida(ev.get("confirmacao"))        # c02: a caixa que o agente confirmou (todos os bracos)
    if caixa is not None:
        caixas, ambiguo, alvo = [caixa], "", pa.ALVO_CAIXA_ESCOLHIDA
    else:
        caixa, ambiguo, alvo = pa.selecionar_caixa(caixas, base["backend"], (ev.get("yolo") or {}).get("best"))
    linha |= {"descricao_vlm": descricao[:200], "n_caixas": len(caixas), "caixas_multiplas": len(caixas) > 1, "alvo": alvo,
              "menciona_deitada": pa.menciona_deitada(descricao), "n_pessoas_descritas": pa.n_pessoas_descritas(descricao)}
    if caixa is None:
        return _sem_projecao(linha, "", ambiguo)
    bbox = [float(v) for v in caixa["bbox_xyxy"]]
    bordas = pa.bordas_tocadas(ctx.cam, bbox)
    linha |= {"conf_caixa": caixa.get("confidence"), "x1": bbox[0], "y1": bbox[1], "x2": bbox[2], "y2": bbox[3],
              "pe_truncado": "inferior" in bordas, "bordas_caixa": "+".join(bordas)}
    pose = ev.get("pose") or {}
    if not ev.get("pose_medida") or any(not isinstance(pose.get(k), (int, float)) for k in ("x", "y", "z", "yaw_deg")):
        return _sem_projecao(linha, MOTIVO_POSE_NAO_MEDIDA, ambiguo)
    linha |= {"drone_x": pose["x"], "drone_y": pose["y"], "drone_z": pose["z"], "drone_yaw_deg": pose["yaw_deg"]}
    classe_caixa = _projetar_caixa_da_linha(linha, caixa, pose, ctx, ambiguo)
    if not ambiguo and base["backend"] == pa.BACKEND_HIBRIDO and alvo != pa.ALVO_CAIXA_ESCOLHIDA:
        altura = linha["altura_est_m"] if linha["altura_est_m"] != "" else None
        conflito = pa.conflito_veredito_caixa(descricao, len(caixas), altura)
        if conflito:
            ambiguo, linha["motivo_associacao"] = pa.AMBIGUO_ASSOCIACAO, conflito
    return linha | {"ambiguo": ambiguo, "classe_melhor_caixa": classe_caixa,
                    "classe_projetada": pa.AMBIGUO if ambiguo else classe_caixa}


def _proveniencia(cam: pa.CameraPinhole, yaml_sha: str, m: Mapping[str, Any], gt: Mapping[str, Any], terreno: str,
                  heightmap_sha: str) -> dict[str, Any]:
    cfg = m.get("config") or {}
    return {"yaml_aplicado_sha256": yaml_sha, "yaml_run_sha256": cfg.get("sim_yaml_sha256") or "", "fx": cam.fx,
            "fy": cam.fy, "cx": cam.cx, "cy": cam.cy, "pitch_down_deg": cam.pitch_down_deg,
            "orientation_mode": cam.orientation_mode, "alcance_m": cam.alcance_m, "terreno": terreno,
            "cena_hash": cfg.get("cena_hash") or gt.get("cena_hash") or "", "heightmap_sha256": heightmap_sha}


def _problema_de_cena(m: Mapping[str, Any], gt: Mapping[str, Any], terreno: str) -> str:
    """Terreno/cena da run (manifest) x do ground truth gravado: diferentes = o heightmap pode nao ser o da run."""
    cfg = m.get("config") or {}
    if gt.get("terrain") and cfg.get("terrain") and gt["terrain"] != cfg["terrain"]:
        return f"{MOTIVO_CENA}: terreno do manifest ({cfg['terrain']}) != do ground truth ({gt['terrain']})"
    if gt.get("cena_hash") and cfg.get("cena_hash") and gt["cena_hash"] != cfg["cena_hash"]:
        return f"{MOTIVO_CENA}: cena_hash do manifest != do ground truth"
    return "" if terreno else f"{MOTIVO_CENA}: run sem terreno"


class LogsIsaac:
    """`Config carregada:` do boot do Isaac de cada seed: a calibracao e a cena que a run REALMENTE usou."""

    def __init__(self, diretorio: Path) -> None:
        self.diretorio = diretorio
        self._cache: dict[Any, dict[str, Any] | None] = {}

    def config(self, seed: Any) -> dict[str, Any] | None:
        """Config do ultimo boot da seed; `None` = log ausente, sem a linha ou ilegivel (nao verificavel)."""
        if seed not in self._cache:
            self._cache[seed] = self._ler(self.diretorio / ARQ_LOG_ISAAC.format(seed=seed))
        return self._cache[seed]

    @staticmethod
    def _ler(p: Path) -> dict[str, Any] | None:
        if not p.is_file():
            return None
        achada = None
        with p.open(encoding="utf-8", errors="replace") as f:
            for linha in f:
                if linha.startswith(PREFIXO_CONFIG_ISAAC):
                    achada = linha[len(PREFIXO_CONFIG_ISAAC):].strip()
        if achada is None:
            return None
        try:
            cfg = ast.literal_eval(achada)
        except (ValueError, SyntaxError):
            return None
        return cfg if isinstance(cfg, dict) else None


def _valor_igual(a: Any, b: Any) -> bool:
    if isinstance(a, (tuple, list)) and isinstance(b, (tuple, list)):
        return len(a) == len(b) and all(_valor_igual(x, y) for x, y in zip(a, b))
    if isinstance(a, (int, float)) and isinstance(b, (int, float)) and not isinstance(a, bool):
        return math.isclose(float(a), float(b), rel_tol=1e-9, abs_tol=1e-12)
    return a == b


def _problema_de_calibracao(cfg_isaac: Mapping[str, Any], cam: pa.CameraPinhole, terreno: str, hm: Mapping[str, Any],
                            cena_hash: str) -> str:
    """Camera, terreno e heightmap APLICADOS por este script x os do boot do Isaac da run ("" = confere).

    Camera: todos os campos do modelo pinhole (intrinsecos, montagem, pitch, modo, alcance) a partir de
    `sensors.camera` do log. Terreno: `world.terrain` do log e o `cena_hash` (bloco `people` do log + heightmap
    aplicado, mesma formula do Isaac e do recorder) contra o da run; heightmap diferente do da aquisicao muda o hash.
    """
    try:
        cam_log = pa.camera_de_sim_cfg((cfg_isaac.get("sensors") or {}).get("camera") or {})
    except ValueError as e:
        return f"{MOTIVO_CALIBRACAO}: camera do log do Isaac invalida ({e})"
    difere = [f.name for f in dataclasses.fields(cam) if not _valor_igual(getattr(cam, f.name), getattr(cam_log, f.name))]
    if difere:
        return f"{MOTIVO_CALIBRACAO}: camera aplicada difere da do Isaac em {', '.join(difere)}"
    terreno_log = (cfg_isaac.get("world") or {}).get("terrain")
    if terreno_log != terreno:
        return f"{MOTIVO_CALIBRACAO}: terreno aplicado ({terreno}) != do Isaac ({terreno_log})"
    if cena_hash and gtm.cena_hash(cfg_isaac.get("people"), hm) != cena_hash:
        return f"{MOTIVO_CALIBRACAO}: cena_hash recomputado com o heightmap aplicado != o da run"
    return ""


def _calibracao_da_run(m: Mapping[str, Any], gt: Mapping[str, Any], ctx: ContextoRun, terreno: str,
                       logs: LogsIsaac | None, avisos: list[str]) -> str:
    """Valida por run a camera e o terreno aplicados contra o boot do Isaac da seed; sem log, so avisa."""
    cfg_m, run = m.get("config") or {}, str(m.get("run"))
    cfg_isaac = logs.config(m.get("seed")) if logs is not None else None
    if cfg_isaac is None:
        onde = logs.diretorio if logs is not None else "(sem --logs)"
        avisos.append(f"{run}: calibracao e terreno NAO verificados por run (sem `{PREFIXO_CONFIG_ISAAC.strip()}` do Isaac "
                      f"para a seed {m.get('seed')} em {onde})")
        return ""
    return _problema_de_calibracao(cfg_isaac, ctx.cam, terreno, ctx.hm, str(cfg_m.get("cena_hash") or gt.get("cena_hash") or ""))


def linhas_da_run(run_dir: Path, evidencias_dir: Path, cam: pa.CameraPinhole, yaml_sha: str, cenario: Cenario,
                  raio_alvo_m: float, raio_pedestre_m: float, campanha: str, logs: LogsIsaac | None = None,
                  avisos: list[str] | None = None) -> list[dict[str, Any]]:
    """Linhas das confirmacoes de uma run (so leitura de manifest/status.log/ground_truth/evidencias/logs do Isaac)."""
    m = _ler_json(run_dir / "manifest.json")
    confirmacoes = list((m.get("deteccao") or {}).get("confirmacoes") or [])
    gt = _ler_json(run_dir / "ground_truth.json")
    terreno = str((m.get("config") or {}).get("terrain") or gt.get("terrain") or "")
    ctx = ContextoRun(cam, cenario.heightmap(terreno), gtm.pessoas_alvo(gt), gtm.pedestres_spawn(gt), raio_alvo_m, raio_pedestre_m,
                      _proveniencia(cam, yaml_sha, m, gt, terreno, cenario.sha256(terreno)))
    refs = referencias_da_run(m, _eventos_do_status_log(run_dir))
    problema_cena = _problema_de_cena(m, gt, terreno) or _calibracao_da_run(m, gt, ctx, terreno, logs, [] if avisos is None else avisos)
    out = []
    for i, (c, ref) in enumerate(zip(confirmacoes, refs)):
        base = _linha_base(campanha, m, i, c)
        ev, problema, chave = None, problema_cena or ref.problema, ""
        if not problema and ref.caminho:
            p = caminho_evidencia(evidencias_dir, ref.caminho)
            chave = _chave_evidencia(ref.caminho)
            if p is None:
                problema = f"{MOTIVO_PAREAMENTO}: caminho da evidencia fora de {MARCA_EVIDENCIAS}/ ({ref.caminho})"
            elif p.is_file():
                ev = _ler_json(p)
                problema = _conferir_evidencia(ev, ref, m.get("mission_id"))
        if problema:
            linha = _sem_projecao(projetar_confirmacao(base, None, ctx), problema.split(":", 1)[0])
            linha["pareamento"] = problema
        else:
            linha = projetar_confirmacao(base, ev, ctx)
            linha["pareamento"] = "ok" if ev is not None else MOTIVO_EVIDENCIA_AUSENTE
        linha["evidencia"] = chave
        out.append(linha)
    return out


def _marcar_colisoes(linhas: list[dict[str, Any]]) -> list[str]:
    """Mesmo arquivo de evidencia usado por mais de uma confirmacao: todas viram `sem_projecao` (colisao)."""
    por_arquivo: dict[str, list[dict[str, Any]]] = defaultdict(list)
    for x in linhas:
        if x["evidencia"] and x["pareamento"] == "ok":
            por_arquivo[x["evidencia"]].append(x)
    avisos = []
    for arq, ls in por_arquivo.items():
        if len(ls) > 1:
            avisos.append(f"{arq}: evidencia usada por {len(ls)} confirmacoes ({', '.join(str(x['run']) for x in ls)})")
            for x in ls:
                x |= {"classe_projetada": pa.SEM_PROJECAO, "ambiguo": "", "classe_melhor_caixa": "",
                      "motivo_sem_projecao": MOTIVO_COLISAO, "pareamento": f"{MOTIVO_COLISAO}: {arq}"}
    return avisos


def repontuar(campanha_dir: Path, evidencias_dir: Path, cam: pa.CameraPinhole, raiz: Path, raio_alvo_m: float,
              raio_pedestre_m: float, yaml_sha: str = "", logs_dir: Path | None = None) -> tuple[list[dict[str, Any]], list[str]]:
    """(linhas, avisos) de todas as runs com `valida=true`. `logs_dir` (padrao `<campanha>/logs`): logs do Isaac por seed."""
    cenario, linhas, avisos = Cenario(raiz), [], []
    logs = LogsIsaac(logs_dir or campanha_dir / "logs")
    for d in sorted(p for p in campanha_dir.iterdir() if p.is_dir() and p.name.startswith("run_")):
        mf = d / "manifest.json"
        if not mf.is_file():
            avisos.append(f"{d.name}: sem manifest.json (ignorada)")
            continue
        if not _ler_json(mf).get("valida", True):
            avisos.append(f"{d.name}: valida=false (ignorada)")
            continue
        linhas += linhas_da_run(d, evidencias_dir, cam, yaml_sha, cenario, raio_alvo_m, raio_pedestre_m, campanha_dir.name,
                                 logs, avisos)
    avisos += _marcar_colisoes(linhas)
    return linhas, avisos


def _contagem(ls: Sequence[Mapping[str, Any]], campo: str, valor: Any) -> int:
    return sum(1 for x in ls if x[campo] == valor)


def _resumo_grupo(nome: str, ls: Sequence[Mapping[str, Any]], raio_alvo_m: float, raio_pedestre_m: float) -> dict[str, Any]:
    n = len(ls)
    cont = {c: _contagem(ls, "classe_projetada", c) for c in pa.CLASSES}
    pontuaveis = [x for x in ls if x["classe_projetada"] in pa.CLASSES_PONTUAVEIS]
    pont, k = len(pontuaveis), cont[pa.VERDADEIRA_PROJETADA]
    erros = [float(x["dist_vitima_m"]) for x in pontuaveis if x["dist_vitima_m"] not in ("", None)]
    sr, lo, hi = wilson(k, pont)
    sp, plo, phi = wilson(k, n)
    sem_trunc = [x for x in pontuaveis if x["pe_truncado"] is not True]
    k_sem_trunc = sum(1 for x in sem_trunc if x["classe_projetada"] == pa.VERDADEIRA_PROJETADA)
    # sensibilidade: ambiguos pela caixa escolhida (`classe_melhor_caixa`)
    melhor = [x["classe_melhor_caixa"] for x in ls if x["classe_melhor_caixa"] in pa.CLASSES_PONTUAVEIS]
    k_melhor = sum(1 for c in melhor if c == pa.VERDADEIRA_PROJETADA)
    return {
        "condicao": nome, "n_runs": len({x["run"] for x in ls}), "n_confirmacoes": n,
        "n_original_verdadeira": _contagem(ls, "classe_original", "verdadeira"),
        "verdadeira_projetada": k, "pedestre_provavel": cont[pa.PEDESTRE_PROVAVEL],
        "falso_positivo_projetado": cont[pa.FALSO_POSITIVO_PROJETADO],
        "ambiguo_sem_caixa": _contagem(ls, "ambiguo", pa.AMBIGUO_SEM_CAIXA),
        "ambiguo_caixas_multiplas": _contagem(ls, "ambiguo", pa.AMBIGUO_CAIXAS_MULTIPLAS),
        "ambiguo_associacao_desconhecida": _contagem(ls, "ambiguo", pa.AMBIGUO_ASSOCIACAO),
        "sem_projecao": cont[pa.SEM_PROJECAO], "pontuaveis": pont, "cobertura": pont / n if n else float("nan"),
        "frac_proxima": sr, "frac_ic_lo": lo, "frac_ic_hi": hi, "frac_pior_caso": sp, "frac_pior_ic_lo": plo,
        "frac_pior_ic_hi": phi,
        "erro_medio_pos_m": statistics.fmean(erros) if erros else float("nan"),
        "erro_mediano_pos_m": statistics.median(erros) if erros else float("nan"),
        "erro_max_pos_m": max(erros) if erros else float("nan"),
        "n_melhor_caixa": len(melhor), "proximas_melhor_caixa": k_melhor,
        "frac_melhor_caixa": k_melhor / len(melhor) if melhor else float("nan"),
        "pe_truncado": _contagem(ls, "pe_truncado", True), "pontuaveis_sem_truncados": len(sem_trunc),
        "proximas_sem_truncados": k_sem_trunc,
        "frac_sem_truncados": k_sem_trunc / len(sem_trunc) if sem_trunc else float("nan"),
        "n_caixas_multiplas": _contagem(ls, "caixas_multiplas", True),
        "raio_alvo_m": raio_alvo_m, "raio_pedestre_m": raio_pedestre_m,
    }


def resumir(linhas: Sequence[Mapping[str, Any]], raio_alvo_m: float, raio_pedestre_m: float) -> list[dict[str, Any]]:
    """Resumo por condicao (ordem alfabetica) e a linha `todas`. Unidade = confirmacao (na c01, 1 por missao)."""
    out = [_resumo_grupo(c, [x for x in linhas if x["condicao"] == c], raio_alvo_m, raio_pedestre_m)
           for c in sorted({str(x["condicao"]) for x in linhas})]
    if linhas:
        out.append(_resumo_grupo(CONDICAO_TODAS, list(linhas), raio_alvo_m, raio_pedestre_m))
    return out


def _escrever(path: Path, colunas: Sequence[str], linhas: Sequence[Mapping[str, Any]]) -> None:
    with path.open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow(colunas)
        for x in linhas:
            w.writerow([_fmt(x.get(c, "")) for c in colunas])


def _imprimir(resumo: Sequence[Mapping[str, Any]]) -> None:
    print("fracao de caixas pontuaveis a <= raio de uma vitima (NAO e identificacao da vitima)")
    print(f"{'condicao':16s} {'n':>3s} {'pont':>4s} {'prox':>4s} {'ped':>3s} {'fp':>3s} {'amb(sc/cm/ad)':>14s} {'trunc':>5s} "
          f"{'frac [IC]':>22s} {'sem trunc':>9s} {'erro med/mdn (m)':>17s}")
    for r in resumo:
        frac = (f"{r['verdadeira_projetada']}/{r['pontuaveis']} {100 * r['frac_proxima']:.1f}% "
                f"[{100 * max(0.0, r['frac_ic_lo']):.0f},{100 * r['frac_ic_hi']:.0f}]") if r["pontuaveis"] else "--"
        sem = f"{r['proximas_sem_truncados']}/{r['pontuaveis_sem_truncados']}"
        err = f"{r['erro_medio_pos_m']:.1f} / {r['erro_mediano_pos_m']:.1f}" if r["pontuaveis"] else "--"
        amb = f"{r['ambiguo_sem_caixa']}/{r['ambiguo_caixas_multiplas']}/{r['ambiguo_associacao_desconhecida']}"
        print(f"{r['condicao']:16s} {r['n_confirmacoes']:3d} {r['pontuaveis']:4d} {r['verdadeira_projetada']:4d} "
              f"{r['pedestre_provavel']:3d} {r['falso_positivo_projetado']:3d} {amb:>14s} {r['pe_truncado']:5d} "
              f"{frac:>22s} {sem:>9s} {err:>17s}")


def main(argv: Sequence[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("campanha", type=Path, help="runs/<campanha> (contem run_*/manifest.json + ground_truth.json + status.log)")
    ap.add_argument("--raio-alvo", type=float, default=pa.RAIO_ALVO_PADRAO_M, help="raio (m) ponto projetado -> vitima (padrao 3,0)")
    ap.add_argument("--raio-pedestre", type=float, default=pa.RAIO_PEDESTRE_M, help="raio (m) ao spawn de pedestre (padrao 2,0; informativo)")
    ap.add_argument("--saida", type=Path, help="diretorio dos CSV (padrao: a propria campanha)")
    ap.add_argument("--evidencias", type=Path, help="raiz de search_evidence (padrao: <campanha>/../search_evidence)")
    ap.add_argument("--logs", type=Path, help=f"logs do Isaac ({ARQ_LOG_ISAAC}); padrao: <campanha>/logs")
    ap.add_argument("--sim-yaml", type=Path, default=_RAIZ / "config" / "sim.yaml")
    ap.add_argument("--raiz", type=Path, default=_RAIZ, help="raiz do tracking (heightmaps em apps/isaac_app/standalone/assets/terrains)")
    a = ap.parse_args(argv)
    campanha = a.campanha.resolve()
    saida = (a.saida or campanha)
    evid = a.evidencias or campanha.parent / MARCA_EVIDENCIAS
    try:
        cam, sha = carregar_camera(a.sim_yaml)
        linhas, avisos = repontuar(campanha, evid, cam, a.raiz, a.raio_alvo, a.raio_pedestre, sha, a.logs)
    except (RepontuacaoErro, ValueError) as e:
        print(f"erro: {e}", file=sys.stderr)
        return 2
    if not linhas:
        print("nenhuma confirmacao em runs validas", file=sys.stderr)
        return 1
    saida.mkdir(parents=True, exist_ok=True)
    resumo = resumir(linhas, a.raio_alvo, a.raio_pedestre)
    _escrever(saida / ARQ_LINHAS, COLUNAS, linhas)
    _escrever(saida / ARQ_RESUMO, COLUNAS_RESUMO, resumo)
    yaml_runs = {x["yaml_run_sha256"] for x in linhas}
    print(f"campanha {campanha.name}: {len(linhas)} confirmacoes, raio_alvo={a.raio_alvo} m, sim.yaml aplicado sha256={sha[:12]} "
          f"({len(yaml_runs)} hashes de YAML distintos nos manifests; camera aplicada fx={cam.fx:.2f} fy={cam.fy:.2f} "
          f"pitch={cam.pitch_down_deg} modo={cam.orientation_mode})")
    for av in avisos:
        print("  ~", av)
    divergentes = [x for x in linhas if x["pareamento"] not in ("ok", MOTIVO_EVIDENCIA_AUSENTE)]
    if divergentes:
        print(f"  ! {len(divergentes)} confirmacao(oes) sem pareamento/cena/calibracao verificados (sem_projecao): "
              f"{sorted({str(x['run']) for x in divergentes})}")
    _imprimir(resumo)
    print(f"gravados: {saida / ARQ_LINHAS}, {saida / ARQ_RESUMO}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
