#!/usr/bin/env python3
"""Re-pontuacao por PROJECAO DO ALVO de uma campanha ja gravada (issue #84; decisao do pesquisador em #46).

Para cada confirmacao das runs validas: caixa do alvo (YOLO, centro-inferior) + pose do drone no quadro +
intrinsecos de `config/sim.yaml` -> ponto no heightmap -> distancia HORIZONTAL a vitima mais proxima. A
confirmacao e `verdadeira_projetada` se essa distancia e <= --raio-alvo (padrao 3 m). E analise SUPLEMENTAR:
a campanha segue congelada e o `manifest.json` NUNCA e lido para escrita; as saidas vao ao lado:

  repontuacao_projecao.csv   uma linha por confirmacao
  resumo_projecao.csv        por condicao (+ linha `todas`): n, cobertura, SR projetada [IC de Wilson], erro de posicao

Classes (`v2_vlm_drone.projecao_alvo`): verdadeira_projetada | pedestre_provavel (<= 2 m do SPAWN de um pedestre;
informativo, pedestres andam) | falso_positivo_projetado | ambiguo (`sem_caixa`: vlm_only nao tem caixa;
`caixas_multiplas`: ha mais de uma caixa e o veredito do VLM nao identifica a instancia — a caixa de maior
confianca e so uma hipotese; a classe dela fica em `classe_melhor_caixa`) | sem_projecao (raio sem interseccao,
pose nao medida, evidencia ausente). Cobertura = pontuaveis (as 3 primeiras) / total; SR projetada =
verdadeiras / pontuaveis; `sr_pior_caso` = verdadeiras / total (ambiguos e sem projecao contam como falha); `sr_melhor_caixa` = sensibilidade
que pontua tambem os `caixas_multiplas` pela caixa de maior confianca (sobre as confirmacoes com caixa projetada).

Uso (precisa de PyYAML; no WSL: `python3 scripts/repontuar_projecao.py ...`):
    python3 scripts/repontuar_projecao.py runs/c01_deslizamento --raio-alvo 3.0
    python3 scripts/repontuar_projecao.py /dados/runs/c01_deslizamento --saida runs/c01_deslizamento
As evidencias (`deteccao.evidencias[]`) sao achadas por `search_evidence/<busca>/<arquivo>` sob --evidencias
(padrao `<campanha>/../search_evidence`): os caminhos absolutos do manifest sao de outra maquina/montagem.
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
import statistics
import sys
from pathlib import Path
from typing import Any, Mapping, Sequence

_RAIZ = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(_RAIZ / "ros2_ws" / "src" / "v2_vlm_drone"))

from v2_vlm_drone import ground_truth as gtm  # noqa: E402
from v2_vlm_drone import projecao_alvo as pa  # noqa: E402

ARQ_LINHAS = "repontuacao_projecao.csv"
ARQ_RESUMO = "resumo_projecao.csv"
MARCA_EVIDENCIAS = "search_evidence"
BACKEND_SEM_CAIXA = "vlm"        # `confirmacoes[].backend`: o VLM sozinho julga o quadro, sem caixa
MOTIVO_EVIDENCIA_AUSENTE = "evidencia_ausente"
MOTIVO_POSE_NAO_MEDIDA = "pose_nao_medida"
MOTIVO_SEM_INTERSECCAO = "raio_sem_interseccao"
CONDICAO_TODAS = "todas"

COLUNAS = ["campanha", "run", "seed", "condicao", "idx_confirmacao", "backend", "classe_original", "dist_drone_m",
           "evidencia", "n_caixas", "conf_caixa", "x1", "y1", "x2", "y2", "pe_truncado", "drone_x", "drone_y",
           "drone_z", "drone_yaw_deg", "x_proj", "y_proj", "z_proj", "dist_camera_m", "classe_projetada", "ambiguo",
           "motivo_sem_projecao", "dist_vitima_m", "vitima_idx", "dist_pedestre_spawn_m", "pedestre_idx",
           "classe_melhor_caixa", "descricao_vlm"]
COLUNAS_RESUMO = ["condicao", "n_runs", "n_confirmacoes", "n_original_verdadeira", "verdadeira_projetada",
                  "pedestre_provavel", "falso_positivo_projetado", "ambiguo_sem_caixa", "ambiguo_caixas_multiplas",
                  "sem_projecao", "pontuaveis", "cobertura", "sr_projetada", "sr_ic_lo", "sr_ic_hi", "sr_pior_caso",
                  "sr_pior_ic_lo", "sr_pior_ic_hi", "erro_medio_pos_m", "erro_mediano_pos_m", "erro_max_pos_m",
                  "n_melhor_caixa", "verdadeira_melhor_caixa", "sr_melhor_caixa", "pe_truncado", "raio_alvo_m",
                  "raio_pedestre_m"]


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


def caminho_evidencia(evidencias_dir: Path, caminho_manifest: str) -> Path:
    """`.../search_evidence/<busca>/<arq>` do manifest -> o mesmo sufixo sob `evidencias_dir`."""
    partes = caminho_manifest.replace("\\", "/").split("/")
    if MARCA_EVIDENCIAS not in partes:
        return Path(caminho_manifest)
    return evidencias_dir.joinpath(*partes[partes.index(MARCA_EVIDENCIAS) + 1:])


def _ler_json(p: Path) -> dict[str, Any]:
    try:
        j = json.loads(p.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as e:
        raise RepontuacaoErro(f"{p}: {e}") from e
    if not isinstance(j, dict):
        raise RepontuacaoErro(f"{p}: nao e objeto JSON")
    return j


class Cenario:
    """Heightmap do terreno + alvos e spawns de pedestre da run (um GT por run)."""

    def __init__(self, raiz: Path) -> None:
        self._raiz = raiz
        self._hm: dict[str, dict[str, Any]] = {}

    def heightmap(self, terrain: str) -> dict[str, Any]:
        if terrain not in self._hm:
            hm = gtm.carregar_heightmap(self._raiz, terrain)
            if hm is None:
                raise RepontuacaoErro(f"heightmap do terreno {terrain!r} ausente/ilegivel em {gtm.caminho_heightmap(self._raiz, terrain)}")
            self._hm[terrain] = hm
        return self._hm[terrain]


def _linha_base(campanha: str, m: Mapping[str, Any], i: int, c: Mapping[str, Any]) -> dict[str, Any]:
    return {"campanha": campanha, "run": m.get("run"), "seed": m.get("seed"), "condicao": m.get("condicao"),
            "idx_confirmacao": i, "backend": c.get("backend") or "", "classe_original": c.get("classe") or "",
            "dist_drone_m": c.get("dist_m")}


def _caixas(ev: Mapping[str, Any], backend: str | None) -> list[Mapping[str, Any]]:
    if backend == BACKEND_SEM_CAIXA:
        return []
    return list((ev.get("yolo") or {}).get("detections") or [])


def projetar_confirmacao(base: dict[str, Any], ev: Mapping[str, Any] | None, cam: pa.CameraPinhole, hm: Mapping[str, Any],
                         vitimas: Sequence[Sequence[float]], pedestres: Sequence[Sequence[float]],
                         raio_alvo_m: float, raio_pedestre_m: float) -> dict[str, Any]:
    """Linha completa (COLUNAS) de UMA confirmacao; `ev` None = evidencia ausente."""
    linha = {k: "" for k in COLUNAS} | base
    if ev is None:
        linha |= {"classe_projetada": pa.SEM_PROJECAO, "motivo_sem_projecao": MOTIVO_EVIDENCIA_AUSENTE}
        return linha
    linha["descricao_vlm"] = str(ev.get("description") or "")[:200]
    caixas = _caixas(ev, base["backend"])
    linha["n_caixas"] = len(caixas)
    caixa, motivo = pa.selecionar_caixa(caixas)       # o veredito do VLM nunca identifica a instancia (c01)
    if caixa is None:
        return linha | {"classe_projetada": pa.AMBIGUO, "ambiguo": motivo}
    bbox = [float(v) for v in caixa["bbox_xyxy"]]
    linha |= {"conf_caixa": caixa.get("confidence"), "x1": bbox[0], "y1": bbox[1], "x2": bbox[2], "y2": bbox[3],
              "pe_truncado": pa.caixa_truncada_embaixo(cam, bbox), "ambiguo": motivo}
    pose = ev.get("pose") or {}
    if not ev.get("pose_medida") or any(not isinstance(pose.get(k), (int, float)) for k in ("x", "y", "z", "yaw_deg")):
        return linha | {"classe_projetada": pa.AMBIGUO if motivo else pa.SEM_PROJECAO,
                        "motivo_sem_projecao": MOTIVO_POSE_NAO_MEDIDA}
    linha |= {"drone_x": pose["x"], "drone_y": pose["y"], "drone_z": pose["z"], "drone_yaw_deg": pose["yaw_deg"]}
    ponto = pa.projetar_caixa(cam, pose, bbox, hm)
    cl = pa.classificar_ponto(ponto, vitimas, pedestres, raio_alvo_m, raio_pedestre_m)
    if ponto is not None:
        origem, _ = pa.raio_do_pixel(cam, pose, *pa.pe_da_caixa(bbox))
        linha |= {"x_proj": ponto[0], "y_proj": ponto[1], "z_proj": ponto[2],
                  "dist_camera_m": math.dist(origem, ponto), "dist_vitima_m": cl.dist_vitima_m, "vitima_idx": cl.vitima_idx,
                  "dist_pedestre_spawn_m": cl.dist_pedestre_m, "pedestre_idx": cl.pedestre_idx}
    else:
        linha["motivo_sem_projecao"] = MOTIVO_SEM_INTERSECCAO
    linha["classe_melhor_caixa"] = cl.classe
    linha["classe_projetada"] = pa.AMBIGUO if motivo else cl.classe
    return linha


def linhas_da_run(run_dir: Path, evidencias_dir: Path, cam: pa.CameraPinhole, cenario: Cenario, raio_alvo_m: float,
                  raio_pedestre_m: float, campanha: str) -> list[dict[str, Any]]:
    """Linhas das confirmacoes de uma run (so leitura de manifest/ground_truth/evidencias)."""
    m = _ler_json(run_dir / "manifest.json")
    det = m.get("deteccao") or {}
    confirmacoes = list(det.get("confirmacoes") or [])
    evidencias = list(det.get("evidencias") or [])
    if len(evidencias) != len(confirmacoes):
        raise RepontuacaoErro(f"{run_dir.name}: {len(confirmacoes)} confirmacoes e {len(evidencias)} evidencias (pareamento por indice impossivel)")
    gt = _ler_json(run_dir / "ground_truth.json")
    hm = cenario.heightmap(str((m.get("config") or {}).get("terrain") or gt.get("terrain") or ""))
    vitimas, pedestres = gtm.pessoas_alvo(gt), gtm.pedestres_spawn(gt)
    out = []
    for i, (c, caminho) in enumerate(zip(confirmacoes, evidencias)):
        p = caminho_evidencia(evidencias_dir, str(caminho))
        ev = _ler_json(p) if p.is_file() else None
        linha = projetar_confirmacao(_linha_base(campanha, m, i, c), ev, cam, hm, vitimas, pedestres, raio_alvo_m, raio_pedestre_m)
        linha["evidencia"] = f"{p.parent.name}/{p.name}"
        out.append(linha)
    return out


def repontuar(campanha_dir: Path, evidencias_dir: Path, cam: pa.CameraPinhole, raiz: Path, raio_alvo_m: float,
              raio_pedestre_m: float) -> tuple[list[dict[str, Any]], list[str]]:
    """(linhas, avisos) de todas as runs com `valida=true`."""
    cenario, linhas, avisos = Cenario(raiz), [], []
    for d in sorted(p for p in campanha_dir.iterdir() if p.is_dir() and p.name.startswith("run_")):
        mf = d / "manifest.json"
        if not mf.is_file():
            avisos.append(f"{d.name}: sem manifest.json (ignorada)")
            continue
        if not _ler_json(mf).get("valida", True):
            avisos.append(f"{d.name}: valida=false (ignorada)")
            continue
        linhas += linhas_da_run(d, evidencias_dir, cam, cenario, raio_alvo_m, raio_pedestre_m, campanha_dir.name)
    return linhas, avisos


def _resumo_grupo(nome: str, ls: Sequence[Mapping[str, Any]], raio_alvo_m: float, raio_pedestre_m: float) -> dict[str, Any]:
    n = len(ls)
    cont = {c: sum(1 for x in ls if x["classe_projetada"] == c) for c in pa.CLASSES}
    pont = sum(cont[c] for c in pa.CLASSES_PONTUAVEIS)
    k = cont[pa.VERDADEIRA_PROJETADA]
    erros = [float(x["dist_vitima_m"]) for x in ls
             if x["classe_projetada"] in pa.CLASSES_PONTUAVEIS and x["dist_vitima_m"] not in ("", None)]
    sr, lo, hi = wilson(k, pont)
    sp, plo, phi = wilson(k, n)
    melhor = [x["classe_melhor_caixa"] for x in ls if x["classe_melhor_caixa"] in pa.CLASSES_PONTUAVEIS]   # sensibilidade: ambiguos pela caixa de maior confianca
    k_melhor = sum(1 for c in melhor if c == pa.VERDADEIRA_PROJETADA)
    return {
        "n_melhor_caixa": len(melhor), "verdadeira_melhor_caixa": k_melhor,
        "sr_melhor_caixa": k_melhor / len(melhor) if melhor else float("nan"),
        "condicao": nome, "n_runs": len({x["run"] for x in ls}), "n_confirmacoes": n,
        "n_original_verdadeira": sum(1 for x in ls if x["classe_original"] == "verdadeira"),
        "verdadeira_projetada": k, "pedestre_provavel": cont[pa.PEDESTRE_PROVAVEL],
        "falso_positivo_projetado": cont[pa.FALSO_POSITIVO_PROJETADO],
        "ambiguo_sem_caixa": sum(1 for x in ls if x["ambiguo"] == pa.AMBIGUO_SEM_CAIXA),
        "ambiguo_caixas_multiplas": sum(1 for x in ls if x["ambiguo"] == pa.AMBIGUO_CAIXAS_MULTIPLAS),
        "sem_projecao": cont[pa.SEM_PROJECAO], "pontuaveis": pont, "cobertura": pont / n if n else float("nan"),
        "sr_projetada": sr, "sr_ic_lo": lo, "sr_ic_hi": hi, "sr_pior_caso": sp, "sr_pior_ic_lo": plo, "sr_pior_ic_hi": phi,
        "erro_medio_pos_m": statistics.fmean(erros) if erros else float("nan"),
        "erro_mediano_pos_m": statistics.median(erros) if erros else float("nan"),
        "erro_max_pos_m": max(erros) if erros else float("nan"),
        "pe_truncado": sum(1 for x in ls if x["pe_truncado"] is True),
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
    print(f"{'condicao':16s} {'n':>3s} {'cob':>5s} {'verd':>4s} {'ped':>3s} {'fp':>3s} {'amb(sc/cm)':>10s} {'sr_proj [IC]':>20s} {'erro med/mdn (m)':>17s}")
    for r in resumo:
        sr = f"{100 * r['sr_projetada']:.0f}% [{100 * max(0.0, r['sr_ic_lo']):.0f},{100 * r['sr_ic_hi']:.0f}]" if r["pontuaveis"] else "--"
        err = f"{r['erro_medio_pos_m']:.1f} / {r['erro_mediano_pos_m']:.1f}" if r["pontuaveis"] else "--"
        print(f"{r['condicao']:16s} {r['n_confirmacoes']:3d} {100 * r['cobertura']:4.0f}% {r['verdadeira_projetada']:4d} "
              f"{r['pedestre_provavel']:3d} {r['falso_positivo_projetado']:3d} {r['ambiguo_sem_caixa']:4d}/{r['ambiguo_caixas_multiplas']:<5d} "
              f"{sr:>20s} {err:>17s}")


def main(argv: Sequence[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("campanha", type=Path, help="runs/<campanha> (contem run_*/manifest.json + ground_truth.json)")
    ap.add_argument("--raio-alvo", type=float, default=pa.RAIO_ALVO_PADRAO_M, help="raio (m) ponto projetado -> vitima (padrao 3,0)")
    ap.add_argument("--raio-pedestre", type=float, default=pa.RAIO_PEDESTRE_M, help="raio (m) ao spawn de pedestre (padrao 2,0; informativo)")
    ap.add_argument("--saida", type=Path, help="diretorio dos CSV (padrao: a propria campanha)")
    ap.add_argument("--evidencias", type=Path, help="raiz de search_evidence (padrao: <campanha>/../search_evidence)")
    ap.add_argument("--sim-yaml", type=Path, default=_RAIZ / "config" / "sim.yaml")
    ap.add_argument("--raiz", type=Path, default=_RAIZ, help="raiz do tracking (heightmaps em apps/isaac_app/standalone/assets/terrains)")
    a = ap.parse_args(argv)
    campanha = a.campanha.resolve()
    saida = (a.saida or campanha)
    evid = a.evidencias or campanha.parent / MARCA_EVIDENCIAS
    try:
        cam, sha = carregar_camera(a.sim_yaml)
        linhas, avisos = repontuar(campanha, evid, cam, a.raiz, a.raio_alvo, a.raio_pedestre)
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
    print(f"campanha {campanha.name}: {len(linhas)} confirmacoes, raio_alvo={a.raio_alvo} m, sim.yaml sha256={sha[:12]}")
    for av in avisos:
        print("  ~", av)
    _imprimir(resumo)
    print(f"gravados: {saida / ARQ_LINHAS}, {saida / ARQ_RESUMO}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
