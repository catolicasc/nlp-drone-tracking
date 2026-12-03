#!/usr/bin/env python3
"""Empacota a evidencia de projecao de uma campanha: um quadro por confirmacao, com a caixa desenhada (issue #89).

Le `repontuacao_projecao.csv` (saida de `repontuar_projecao.py`: caixa, classe projetada, distancia) e o
`manifest.json` de cada run (condicao, seed, classe do protocolo) e grava, para cada confirmacao:

  <saida>/<run>/conf<NN>.png|jpg   o quadro da confirmacao com a caixa do alvo e o rotulo (classe projetada, distancia)
  <saida>/<run>/conf<NN>.json      o JSON da evidencia, copiado sem alteracao
  <saida>/indice.csv               run, condicao, seed, classe do protocolo, classe projetada, distancias, arquivos, bytes
                                   (+ coluna `motivo_exclusao` SO se alguma confirmacao saiu do pacote)
  <saida>/empacotamento.json       parametros e tamanho total (a declaracao do tamanho do pacote)

Pareamento (#99): o quadro de cada confirmacao e conferido pelas MESMAS chaves e pelo MESMO codigo da re-pontuacao
(`v2_vlm_drone.pareamento_evidencias`): manifest com `mission_id`/`frame_t_wall`/`frame_t_sim`/`evidencia` por confirmacao
(#86/#87) ou, no legado (c01), o `status.log` da run. A evidencia que o CSV atribui a `(run, idx)` tem de ser a da
referencia da confirmacao e o JSON tem de conferir o carimbo; divergencia (inclusive troca de referencia de mesma
cardinalidade), manifest ausente ou run sem `status.log` num manifest legado = a confirmacao SAI do pacote e o motivo vai em
`motivo_exclusao` do `indice.csv` (e em `empacotamento.json`). A classe do protocolo e a `classe` da confirmacao no manifest.

Os dados de origem (`manifest.json`, `search_evidence/`, o CSV) nunca sao alterados. Formato: PNG sem perda; se o total
passar de `--limite-mb` (50), TODOS os quadros saem em JPEG (`--jpeg`, qualidade) e sao reduzidos a `--max-largura`
pixels (o que for mais largo); o formato escolhido e declarado em `empacotamento.json` e na saida.

Uso:
    python3 scripts/empacotar_evidencias.py c01_deslizamento --runs /dados/tracking/runs \\
        --saida runs/c01_deslizamento/evidencias --max-largura 960 --jpeg 85
`<campanha>` e o nome (sob --runs, padrao `runs`) ou o caminho do diretorio da campanha; as evidencias ficam em
`<runs>/search_evidence/<busca>/<arquivo>` (caminho da coluna `evidencia` do CSV).
"""

from __future__ import annotations

import argparse
import csv
import io
import json
import shutil
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from PIL import Image, ImageDraw, ImageFont

_RAIZ = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(_RAIZ / "ros2_ws" / "src" / "v2_vlm_drone"))

from v2_vlm_drone import pareamento_evidencias as pe  # noqa: E402

ARQ_LINHAS = "repontuacao_projecao.csv"
ARQ_INDICE = "indice.csv"
ARQ_DECLARACAO = "empacotamento.json"
LIMITE_MB_PADRAO = 50.0
CORES_CLASSE = {
    "verdadeira_projetada": (46, 204, 113),
    "pedestre_provavel": (243, 156, 18),
    "falso_positivo_projetado": (231, 76, 60),
    "ambiguo": (241, 196, 15),
}
COR_SEM_CLASSE = (160, 160, 160)
COLUNAS_INDICE = ("campanha", "run", "seed", "condicao", "idx_confirmacao", "backend", "classe_protocolo", "classe_projetada",
                  "dist_drone_m", "dist_vitima_m", "dist_camera_m", "conf_caixa", "caixa_desenhada", "arquivo_imagem",
                  "arquivo_json", "bytes_imagem", "evidencia_origem")
COL_MOTIVO = "motivo_exclusao"


@dataclass(frozen=True)
class Quadro:
    """Um quadro pronto para gravar: linha do CSV, imagem ja desenhada e caminho da evidencia de origem."""
    linha: dict[str, str]
    imagem: Image.Image
    json_origem: Path
    caixa_desenhada: bool
    classe_protocolo: str = ""


@dataclass(frozen=True)
class Excluida:
    """Confirmacao que saiu do pacote: o pareamento com a evidencia nao confere (ou nao pode ser verificado)."""
    linha: dict[str, str]
    motivo: str


def _num(txt: str) -> float | None:
    try:
        return float(txt)
    except (TypeError, ValueError):
        return None


def ler_linhas(campanha_dir: Path) -> list[dict[str, str]]:
    """Linhas de `repontuacao_projecao.csv`; falha explicita se o arquivo nao existe."""
    arq = campanha_dir / ARQ_LINHAS
    if not arq.is_file():
        raise FileNotFoundError(f"{arq} nao existe: rode scripts/repontuar_projecao.py antes")
    with arq.open(encoding="utf-8", newline="") as f:
        return list(csv.DictReader(f))


class Pareador:
    """Referencias de cada run lidas UMA vez (manifest + status.log) pelo helper da re-pontuacao."""

    def __init__(self, campanha_dir: Path) -> None:
        self._dir = campanha_dir
        self._runs: dict[str, tuple[dict[str, Any], list[Any], list[pe.Referencia]] | str] = {}

    def _run(self, run: str) -> tuple[dict[str, Any], list[Any], list[pe.Referencia]] | str:
        if run not in self._runs:
            arq = self._dir / run / "manifest.json"
            if not arq.is_file():
                self._runs[run] = f"{pe.MOTIVO_NAO_VERIFICAVEL}: {run} sem manifest.json"
            else:
                try:
                    m = json.loads(arq.read_text(encoding="utf-8"))
                except (OSError, json.JSONDecodeError) as e:
                    self._runs[run] = f"{pe.MOTIVO_NAO_VERIFICAVEL}: manifest.json ilegivel ({e})"
                else:
                    conf = list((m.get("deteccao") or {}).get("confirmacoes") or [])
                    self._runs[run] = (m, conf, pe.referencias_da_run(m, pe.eventos_do_status_log(self._dir / run)))
        return self._runs[run]

    def parear(self, linha: dict[str, str], ev: dict[str, Any]) -> tuple[str, str]:
        """(motivo, classe do protocolo): `motivo` vazio = a evidencia da linha e a da confirmacao `idx` da run."""
        dados = self._run(linha["run"])
        if isinstance(dados, str):
            return dados, ""
        m, conf, refs = dados
        idx = int(linha["idx_confirmacao"])
        if not 0 <= idx < len(refs):
            return f"{pe.MOTIVO_PAREAMENTO}: confirmacao {idx} inexistente no manifest ({len(refs)} confirmacoes)", ""
        motivo = pe.conferir_par(ev, refs[idx], m.get("mission_id"), linha.get("evidencia", ""))
        return motivo, str(conf[idx].get("classe", ""))


def _escala(img: Image.Image, max_largura: int) -> tuple[Image.Image, float]:
    if max_largura <= 0 or img.width <= max_largura:
        return img, 1.0
    f = max_largura / img.width
    return img.resize((max_largura, round(img.height * f)), Image.LANCZOS), f


def desenhar(imagem: Image.Image, linha: dict[str, str], max_largura: int) -> tuple[Image.Image, bool]:
    """Reduz (se preciso) e desenha a caixa `x1,y1,x2,y2` da linha com o rotulo `classe  d=... m`."""
    img, f = _escala(imagem.convert("RGB"), max_largura)
    caixa = [_num(linha.get(k, "")) for k in ("x1", "y1", "x2", "y2")]
    if any(c is None for c in caixa):
        return img, False
    x1, y1, x2, y2 = (c * f for c in caixa)  # type: ignore[operator]
    cor = CORES_CLASSE.get(linha.get("classe_projetada", ""), COR_SEM_CLASSE)
    d = ImageDraw.Draw(img)
    d.rectangle([x1, y1, x2, y2], outline=cor, width=max(2, round(3 * f)))
    dist = _num(linha.get("dist_vitima_m", ""))
    rotulo = f"{linha.get('classe_projetada') or 'sem_projecao'}" + (f"  d={dist:.1f} m" if dist is not None else "")
    fonte = ImageFont.load_default()
    ancora = (x1, max(0.0, y1 - 14))
    d.rectangle(d.textbbox(ancora, rotulo, font=fonte), fill=(0, 0, 0))
    d.text(ancora, rotulo, fill=cor, font=fonte)
    return img, True


def caminho_png(evidencias: Path, evidencia: str) -> Path:
    """O PNG fica ao lado do JSON da evidencia (mesmo nome, extensao .png)."""
    return (evidencias / evidencia).with_suffix(".png")


def montar_quadros(campanha_dir: Path, evidencias: Path, max_largura: int) -> tuple[list[Quadro | Excluida], list[str]]:
    """(itens na ordem do CSV, avisos): quadro pareado, confirmacao excluida (com motivo) ou aviso de arquivo ausente."""
    itens: list[Quadro | Excluida] = []
    avisos: list[str] = []
    pareador = Pareador(campanha_dir)
    for linha in ler_linhas(campanha_dir):
        ev = linha.get("evidencia", "")
        js = pe.caminho_evidencia(evidencias, f"{pe.MARCA_EVIDENCIAS}/{ev}") if ev else None   # nunca fora de `evidencias`
        png = caminho_png(evidencias, ev) if js else None
        if js is None or png is None or not png.is_file() or not js.is_file():
            avisos.append(f"{linha['run']} conf {linha['idx_confirmacao']}: evidencia ausente ({ev or 'vazia'})")
            continue
        try:
            conteudo = json.loads(js.read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError):
            conteudo = None
        if not isinstance(conteudo, dict):
            itens.append(Excluida(linha, f"{pe.MOTIVO_PAREAMENTO}: JSON da evidencia ilegivel ({ev})"))
            continue
        motivo, classe = pareador.parear(linha, conteudo)
        if motivo:
            itens.append(Excluida(linha, motivo))
            continue
        with Image.open(png) as im:
            img, caixa = desenhar(im, linha, max_largura)
        itens.append(Quadro(linha, img, js, caixa, classe))
    return itens, avisos


def _bytes(img: Image.Image, formato: str, qualidade: int) -> bytes:
    buf = io.BytesIO()
    if formato == "jpg":
        img.save(buf, "JPEG", quality=qualidade, optimize=True)
    else:
        img.save(buf, "PNG", optimize=True)
    return buf.getvalue()


def escolher_formato(quadros: list[Quadro], limite_mb: float, qualidade: int) -> tuple[str, list[bytes]]:
    """PNG se o total cabe em `limite_mb`; senao JPEG `qualidade` para todos. Devolve (extensao, bytes por quadro)."""
    png = [_bytes(q.imagem, "png", 0) for q in quadros]
    if sum(map(len, png)) <= limite_mb * 1024 * 1024:
        return "png", png
    return "jpg", [_bytes(q.imagem, "jpg", qualidade) for q in quadros]


def gravar(saida: Path, itens: list[Quadro | Excluida], ext: str, dados: list[bytes]) -> list[dict[str, Any]]:
    """Grava imagens + JSON por run e devolve as linhas do indice (uma por item, na ordem do CSV)."""
    indice: list[dict[str, Any]] = []
    blobs = iter(dados)
    for it in itens:
        lin = it.linha
        run, idx = lin["run"], int(lin["idx_confirmacao"])
        comum = {"campanha": lin["campanha"], "run": run, "seed": lin["seed"], "condicao": lin["condicao"],
                 "idx_confirmacao": idx, "backend": lin["backend"], "classe_projetada": lin["classe_projetada"],
                 "dist_drone_m": lin["dist_drone_m"], "dist_vitima_m": lin["dist_vitima_m"],
                 "dist_camera_m": lin["dist_camera_m"], "conf_caixa": lin["conf_caixa"], "evidencia_origem": lin["evidencia"]}
        if isinstance(it, Excluida):
            indice.append(comum | {"classe_protocolo": "", "caixa_desenhada": "", "arquivo_imagem": "", "arquivo_json": "",
                                   "bytes_imagem": "", COL_MOTIVO: it.motivo})
            continue
        blob = next(blobs)
        pasta = saida / run
        pasta.mkdir(parents=True, exist_ok=True)
        base = f"conf{idx:02d}"
        (pasta / f"{base}.{ext}").write_bytes(blob)
        shutil.copyfile(it.json_origem, pasta / f"{base}.json")
        indice.append(comum | {"classe_protocolo": it.classe_protocolo, "caixa_desenhada": it.caixa_desenhada,
                               "arquivo_imagem": f"{run}/{base}.{ext}", "arquivo_json": f"{run}/{base}.json",
                               "bytes_imagem": len(blob), COL_MOTIVO: ""})
    return indice


def escrever_indice(saida: Path, indice: list[dict[str, Any]]) -> None:
    """`indice.csv`; a coluna `motivo_exclusao` so existe quando alguma confirmacao saiu do pacote."""
    colunas = COLUNAS_INDICE + ((COL_MOTIVO,) if any(i[COL_MOTIVO] for i in indice) else ())
    with (saida / ARQ_INDICE).open("w", encoding="utf-8", newline="") as f:
        w = csv.DictWriter(f, fieldnames=colunas, lineterminator="\n", extrasaction="ignore")
        w.writeheader()
        w.writerows(indice)


def tamanho_total(saida: Path) -> int:
    """Bytes de todos os arquivos do pacote (imagens, JSON, indice, declaracao)."""
    return sum(p.stat().st_size for p in saida.rglob("*") if p.is_file())


def empacotar(campanha_dir: Path, evidencias: Path, saida: Path, max_largura: int, jpeg: int, limite_mb: float) -> dict[str, Any]:
    """Gera o pacote e devolve a declaracao (tambem gravada em `empacotamento.json`). `ValueError` se nada sobra."""
    itens, avisos = montar_quadros(campanha_dir, evidencias, max_largura)
    quadros = [i for i in itens if isinstance(i, Quadro)]
    excluidas = [i for i in itens if isinstance(i, Excluida)]
    if not quadros:
        raise ValueError(f"nenhuma evidencia encontrada para {campanha_dir.name}: {(avisos + [e.motivo for e in excluidas])[:3]}")
    ext, dados = escolher_formato(quadros, limite_mb, jpeg)
    saida.mkdir(parents=True, exist_ok=True)
    indice = gravar(saida, itens, ext, dados)
    escrever_indice(saida, indice)
    decl: dict[str, Any] = {
        "campanha": campanha_dir.name, "quadros": len(quadros), "runs": len({q.linha["run"] for q in quadros}),
        "formato": "PNG sem perda" if ext == "png" else f"JPEG q{jpeg}", "max_largura_px": max_largura,
        "limite_mb": limite_mb, "bytes_imagens": sum(map(len, dados)), "avisos": avisos,
    }
    if excluidas:
        decl["excluidas"] = [{"run": e.linha["run"], "idx_confirmacao": int(e.linha["idx_confirmacao"]), "motivo": e.motivo}
                             for e in excluidas]
    (saida / ARQ_DECLARACAO).write_text(json.dumps(decl, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    decl["bytes_total"] = tamanho_total(saida)
    return decl


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n", 1)[0])
    ap.add_argument("campanha", help="nome (sob --runs) ou caminho do diretorio da campanha")
    ap.add_argument("--runs", type=Path, default=Path("runs"), help="raiz das runs (contem <campanha>/ e search_evidence/)")
    ap.add_argument("--evidencias", type=Path, default=None, help="padrao: <runs>/search_evidence")
    ap.add_argument("--saida", type=Path, default=None, help="padrao: <runs>/<campanha>/evidencias")
    ap.add_argument("--max-largura", type=int, default=960, help="largura maxima em px (0 = sem reduzir)")
    ap.add_argument("--jpeg", type=int, default=85, help="qualidade JPEG usada se o total em PNG passar de --limite-mb")
    ap.add_argument("--limite-mb", type=float, default=LIMITE_MB_PADRAO)
    a = ap.parse_args(argv)
    campanha_dir = Path(a.campanha) if Path(a.campanha).is_dir() else a.runs / a.campanha
    evidencias = a.evidencias or (a.runs / "search_evidence")
    saida = a.saida or (campanha_dir / "evidencias")
    try:
        decl = empacotar(campanha_dir, evidencias, saida, a.max_largura, a.jpeg, a.limite_mb)
    except (ValueError, FileNotFoundError) as e:
        raise SystemExit(str(e)) from e
    for av in decl["avisos"]:
        sys.stderr.write(f"aviso: {av}\n")
    for ex in decl.get("excluidas", []):
        sys.stderr.write(f"excluida do pacote: {ex['run']} conf {ex['idx_confirmacao']}: {ex['motivo']}\n")
    print(f"{decl['quadros']} quadros de {decl['runs']} runs em {saida} ({decl['formato']}, <= {a.max_largura} px)")
    print(f"tamanho do pacote: {decl['bytes_total'] / 1048576:.1f} MiB ({decl['bytes_total']} bytes)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
