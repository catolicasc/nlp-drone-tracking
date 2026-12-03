"""Descricao do detector de pessoa que produziu uma run (`manifest.config.detector`, issue #114).

Nucleo puro (stdlib): FONTE UNICA do formato. O detector real (`yolo_detector.descricao_detector`) so coleta os fatos do
ambiente (versoes, dispositivo, pesos) e chama `montar_config_detector`; o agente, o baseline e o no avulso publicam o dict
pronto em `ready`/`started`; o `run_manifest` o copia para `config.detector`; o agregador (skill `analise-resultados`) o valida
e confere a HOMOGENEIDADE da campanha pelo `sha256` dos pesos. Ninguem monta esse dict em outro lugar.

O `sha256` identifica o detector (o nome do arquivo nao: `yolov8n.pt` pode ser trocado por outro modelo sem mudar de nome).
Ele e calculado UMA vez por arquivo (cache por caminho, tamanho e mtime): o agente chama a descricao em `ready`, em cada
`started` e na descricao de amostragem, e os pesos nao sao relidos.
"""

from __future__ import annotations

import hashlib
import math
import os
from functools import lru_cache
from pathlib import Path
from typing import Any

# Campos de `config.detector` (todos presentes quando o campo existe; `null` onde a informacao nao se aplica).
CAMPO_MODELO = "modelo"                    # arquitetura/familia = nome do arquivo de pesos sem extensao (`yolov8n`)
CAMPO_PESOS = "pesos"                      # caminho dos pesos RELATIVO a raiz do projeto, em `/` (nunca absoluto)
CAMPO_SHA256 = "sha256"                    # sha256 (hex minusculo) do arquivo de pesos; null = arquivo nao encontrado
CAMPO_IMGSZ = "imgsz"                      # lado da imagem de inferencia (px)
CAMPO_CONF = "conf"                        # limiar de confianca efetivo
CAMPO_IOU_NMS = "iou_nms"                  # limiar de IoU da supressao de nao-maximos
CAMPO_TILING = "tiling"                    # null = sem tiling; senao {linhas, colunas, sobreposicao}
CAMPO_DEVICE = "device"                    # `cpu`, `0`, ... ou `auto` (YOLO_DEVICE vazio: o ultralytics escolhe)
CAMPO_ULTRALYTICS = "ultralytics_version"  # null = pacote nao instalado
CAMPO_TORCH = "torch_version"              # null = pacote nao instalado
CAMPO_TREINO = "treino"                    # proveniencia dos pesos: {dataset, seeds, commit}
DETECTOR_CAMPOS = (
    CAMPO_MODELO, CAMPO_PESOS, CAMPO_SHA256, CAMPO_IMGSZ, CAMPO_CONF, CAMPO_IOU_NMS, CAMPO_TILING, CAMPO_DEVICE,
    CAMPO_ULTRALYTICS, CAMPO_TORCH, CAMPO_TREINO,
)

# `treino` = proveniencia dos pesos. `dataset` = texto livre (nome + versao + licenca do conjunto); `seeds` = seeds de CENA
# (inteiros) cujos quadros entraram no treino, null se nao se aplica; `commit` = commit do codigo de treino, null se nao ha.
TREINO_DATASET = "dataset"
TREINO_SEEDS = "seeds"
TREINO_COMMIT = "commit"
TREINO_CAMPOS = (TREINO_DATASET, TREINO_SEEDS, TREINO_COMMIT)
TREINO_NAO_INFORMADO: dict[str, Any] = {TREINO_DATASET: None, TREINO_SEEDS: None, TREINO_COMMIT: None}

# `tiling` ativo: grade `linhas` x `colunas` de recortes com `sobreposicao` (fracao do lado do recorte).
TILING_LINHAS = "linhas"
TILING_COLUNAS = "colunas"
TILING_SOBREPOSICAO = "sobreposicao"
TILING_CAMPOS = (TILING_LINHAS, TILING_COLUNAS, TILING_SOBREPOSICAO)

DEVICE_AUTO = "auto"
# Padroes do `predict` do ultralytics que o detector da c01 usava sem declarar; agora sao passados e registrados.
IMGSZ_PADRAO = 640
IOU_NMS_PADRAO = 0.7

SHA256_HEX = 64
_HEX = frozenset("0123456789abcdef")


# ---------------------------------------------------------------- pesos
@lru_cache(maxsize=16)
def _sha256_cacheado(caminho: str, tamanho: int, mtime_ns: int) -> str:
    """sha256 do arquivo; `tamanho` e `mtime_ns` so entram na chave do cache (arquivo trocado = chave nova)."""
    h = hashlib.sha256()
    with open(caminho, "rb") as f:
        for bloco in iter(lambda: f.read(1 << 20), b""):
            h.update(bloco)
    return h.hexdigest()


def sha256_dos_pesos(pesos: Path) -> str | None:
    """sha256 dos pesos (calculado uma vez por arquivo), ou None se `pesos` nao e um arquivo."""
    p = Path(pesos)
    if not p.is_file():
        return None
    st = p.stat()
    return _sha256_cacheado(str(p.resolve()), st.st_size, st.st_mtime_ns)


def caminho_dos_pesos(pesos: Path | str, raiz: Path | None = None) -> Path:
    """Caminho absoluto dos pesos: `pesos` absoluto vale como esta; relativo e resolvido contra `raiz` (padrao: o cwd)."""
    p = Path(pesos)
    base = (Path(raiz) if raiz else Path.cwd()).resolve()
    return (p if p.is_absolute() else base / p).resolve()


def pesos_relativos(pesos: Path | str, raiz: Path | None = None) -> str:
    """Caminho dos pesos relativo a `raiz` (padrao: o cwd), em `/`. Fora da raiz vira caminho relativo com `..`; em outro
    drive (sem caminho relativo possivel) vira so o nome do arquivo. Nunca absoluto: o manifest nao leva o usuario da maquina."""
    base = (Path(raiz) if raiz else Path.cwd()).resolve()
    alvo = caminho_dos_pesos(pesos, raiz)
    try:
        return Path(os.path.relpath(alvo, base)).as_posix()
    except ValueError:  # outro drive no Windows
        return alvo.name


def modelo_dos_pesos(pesos: Path) -> str:
    """Nome da arquitetura = nome do arquivo sem extensao (`yolov8n.pt` -> `yolov8n`)."""
    return Path(pesos).stem


# ---------------------------------------------------------------- validacao
def _inteiro_positivo(v: Any) -> bool:
    return isinstance(v, int) and not isinstance(v, bool) and v > 0


def _fracao(v: Any, *, aberto_em_1: bool = False) -> bool:
    ok = isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) and 0.0 <= v
    return bool(ok) and (v < 1.0 if aberto_em_1 else v <= 1.0)


def _texto_ou_nulo(v: Any) -> bool:
    return v is None or (isinstance(v, str) and bool(v.strip()))


def _problemas_tiling(t: Any) -> list[str]:
    if t is None:
        return []
    if not isinstance(t, dict):
        return [f"{CAMPO_TILING}: esperado objeto {list(TILING_CAMPOS)} ou null"]
    faltam = [k for k in TILING_CAMPOS if k not in t]
    if faltam:
        return [f"{CAMPO_TILING}: faltam {faltam}"]
    prob = []
    for k in (TILING_LINHAS, TILING_COLUNAS):
        if not _inteiro_positivo(t[k]):
            prob.append(f"{CAMPO_TILING}.{k}: esperado inteiro >= 1 (veio {t[k]!r})")
    if not _fracao(t[TILING_SOBREPOSICAO], aberto_em_1=True):
        prob.append(f"{CAMPO_TILING}.{TILING_SOBREPOSICAO}: esperado numero em [0, 1) (veio {t[TILING_SOBREPOSICAO]!r})")
    return prob


def _problemas_treino(tr: Any) -> list[str]:
    if not isinstance(tr, dict):
        return [f"{CAMPO_TREINO}: esperado objeto {list(TREINO_CAMPOS)}"]
    faltam = [k for k in TREINO_CAMPOS if k not in tr]
    if faltam:
        return [f"{CAMPO_TREINO}: faltam {faltam}"]
    prob = []
    for k in (TREINO_DATASET, TREINO_COMMIT):
        if not _texto_ou_nulo(tr[k]):
            prob.append(f"{CAMPO_TREINO}.{k}: esperado texto nao vazio ou null (veio {tr[k]!r})")
    seeds = tr[TREINO_SEEDS]
    if seeds is not None and not (isinstance(seeds, list) and all(isinstance(s, int) and not isinstance(s, bool) for s in seeds)):
        prob.append(f"{CAMPO_TREINO}.{TREINO_SEEDS}: esperado lista de inteiros ou null (veio {seeds!r})")
    return prob


def validar_treino(treino: Any) -> list[str]:
    """Problemas (texto) de um bloco `treino`; lista vazia = valido."""
    return _problemas_treino(treino)


def validar_config_detector(d: Any) -> list[str]:
    """Problemas (texto) de um `config.detector`; lista vazia = valido. O agregador espelha estas regras
    (`agregar_runs._validar_detector`, teste cruzado em `tests/test_detector_info.py`)."""
    if not isinstance(d, dict):
        return ["detector: esperado objeto"]
    faltam = [k for k in DETECTOR_CAMPOS if k not in d]
    if faltam:
        return [f"detector: faltam campos {faltam}"]
    prob = []
    for k in (CAMPO_MODELO, CAMPO_PESOS, CAMPO_DEVICE):
        if not (isinstance(d[k], str) and d[k].strip()):
            prob.append(f"detector.{k}: esperado texto nao vazio (veio {d[k]!r})")
    sha = d[CAMPO_SHA256]
    if sha is not None and not (isinstance(sha, str) and len(sha) == SHA256_HEX and set(sha) <= _HEX):
        prob.append(f"detector.{CAMPO_SHA256}: esperado {SHA256_HEX} hex minusculos ou null (veio {sha!r})")
    if not _inteiro_positivo(d[CAMPO_IMGSZ]):
        prob.append(f"detector.{CAMPO_IMGSZ}: esperado inteiro > 0 (veio {d[CAMPO_IMGSZ]!r})")
    for k in (CAMPO_CONF, CAMPO_IOU_NMS):
        if not _fracao(d[k]):
            prob.append(f"detector.{k}: esperado numero em [0, 1] (veio {d[k]!r})")
    prob += [f"detector.{p}" for p in _problemas_tiling(d[CAMPO_TILING])]
    for k in (CAMPO_ULTRALYTICS, CAMPO_TORCH):
        if not _texto_ou_nulo(d[k]):
            prob.append(f"detector.{k}: esperado texto ou null (veio {d[k]!r})")
    prob += [f"detector.{p}" for p in _problemas_treino(d[CAMPO_TREINO])]
    return prob


# ---------------------------------------------------------------- montagem
def montar_config_detector(
    modelo: str,
    pesos_path: Path | str,
    imgsz: int,
    conf: float,
    iou_nms: float,
    tiling: dict[str, Any] | None,
    device: str | None,
    ultralytics_version: str | None,
    torch_version: str | None,
    treino: dict[str, Any] | None,
    *,
    raiz: Path | None = None,
) -> dict[str, Any]:
    """`config.detector` (#114): o dict que o agente, o baseline e o no avulso publicam em `ready`/`started`.

    `pesos_path` e o arquivo de pesos (relativo a `raiz`, padrao o cwd, ou absoluto): vira `pesos` relativo e `sha256` (None se
    o arquivo nao existe, ex.: o ultralytics ainda vai baixar). `device` vazio/None = `auto`. `treino` None = `TREINO_NAO_INFORMADO`.
    Valida o resultado e levanta ValueError se algum campo e invalido (falha explicita: nao grava descricao torta numa run).
    """
    d = {
        CAMPO_MODELO: str(modelo),
        CAMPO_PESOS: pesos_relativos(pesos_path, raiz),
        CAMPO_SHA256: sha256_dos_pesos(caminho_dos_pesos(pesos_path, raiz)),
        CAMPO_IMGSZ: imgsz,
        CAMPO_CONF: conf,
        CAMPO_IOU_NMS: iou_nms,
        CAMPO_TILING: None if tiling is None else dict(tiling),
        CAMPO_DEVICE: (device or "").strip() or DEVICE_AUTO,
        CAMPO_ULTRALYTICS: ultralytics_version,
        CAMPO_TORCH: torch_version,
        CAMPO_TREINO: dict(TREINO_NAO_INFORMADO if treino is None else treino),
    }
    problemas = validar_config_detector(d)
    if problemas:
        raise ValueError("config.detector invalido: " + "; ".join(problemas))
    return d


def rotulo_detector(d: dict[str, Any] | None) -> str:
    """Rotulo curto para a coluna `detector` do `resumo.csv`: `<modelo>@<8 primeiros hex do sha256>` (`sem_sha` se nao ha
    hash); vazio se a run nao tem `config.detector`. O agregador espelha esta regra (teste cruzado)."""
    if not isinstance(d, dict) or not d.get(CAMPO_MODELO):
        return ""
    sha = d.get(CAMPO_SHA256)
    return f"{d[CAMPO_MODELO]}@{sha[:8] if isinstance(sha, str) and sha else 'sem_sha'}"
