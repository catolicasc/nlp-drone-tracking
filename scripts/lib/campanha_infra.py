#!/usr/bin/env python3
"""Parada do driver da campanha por falha de infraestrutura do VLM (issue #123). So stdlib; o driver (`scripts/win/campanha.sh`)
roda no Git Bash do Windows e chama este arquivo, que e a parte PURA e testavel (tests/test_campanha_infra.py).

Por que existe: na c02 a quota do VLM acabou na seed 4 e o driver seguiu ate a seed 12 gravando 23 missoes inuteis. Com a
regra de #62/#123 (`infra: vlm indisponivel` => run invalida, a re-executar) o driver sabe, pelo manifest recem-gravado, que a
missao nao mediu a condicao; duas assim em sequencia indicam quota/chave/rede fora do ar, nao azar: PARA, avisa e registra.

Uso (no driver):
    campanha_infra.py contar  <campanha_dir> <run> <condicao> <seguidas>      # imprime a nova contagem
    campanha_infra.py parada  <campanha_dir> <seed> <condicao> <limite> <run>...   # linha no diario.md
"""

from __future__ import annotations

import argparse
import json
import sys
from datetime import datetime
from pathlib import Path

# Prefixo do `motivo_invalida` da falha de infra do VLM: espelha `run_manifest.MOTIVO_INFRA_VLM` (teste cruzado).
PREFIXO_INFRA_VLM = "infra: vlm indisponivel"
SEPARADOR_MOTIVOS = ";"
# Condicoes que nao consultam o VLM: nem somam nem zeram a sequencia (a varredura fixa funciona com a quota esgotada).
CONDICOES_SEM_VLM = frozenset({"varredura_fixa"})
LIMITE_PADRAO = 2
DIARIO = "diario.md"
TITULO_PARADAS = "## Paradas do driver por infraestrutura do VLM (#123)"
CABECALHO_PARADAS = "| data | seed | condicao | runs consecutivas | acao |\n| --- | --- | --- | --- | --- |"


def run_com_infra_vlm(campanha_dir: Path, run: str) -> bool | None:
    """True se o manifest da run diz `infra: vlm indisponivel` (mesmo combinado com outra causa); False se nao; None se o
    manifest nao existe ou e ilegivel (o driver nao conclui nada)."""
    try:
        j = json.loads((Path(campanha_dir) / run / "manifest.json").read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None
    if not isinstance(j, dict):
        return None
    if j.get("valida", True) is not False:
        return False
    motivos = str(j.get("motivo_invalida") or "").split(SEPARADOR_MOTIVOS)
    return any(m.strip().startswith(PREFIXO_INFRA_VLM) for m in motivos)


def proxima_contagem(seguidas: int, condicao: str, infra: bool | None) -> int:
    """Missoes CONSECUTIVAS com infra do VLM: soma 1 se esta foi infra, zera se nao foi, mantem se a condicao nao usa o VLM ou
    o manifest nao foi lido (`infra is None`)."""
    if condicao in CONDICOES_SEM_VLM or infra is None:
        return seguidas
    return seguidas + 1 if infra else 0


def deve_parar(seguidas: int, limite: int) -> bool:
    return limite > 0 and seguidas >= limite


def registrar_parada(campanha_dir: Path, seed: str, condicao: str, limite: int, runs: list[str],
                     quando: datetime | None = None) -> Path:
    """Acrescenta a linha da parada ao `diario.md` (cria a secao se faltar; cria o arquivo se faltar)."""
    arq = Path(campanha_dir) / DIARIO
    texto = arq.read_text(encoding="utf-8") if arq.is_file() else ""
    agora = (quando or datetime.now()).strftime("%Y-%m-%d %H:%M")
    acao = (f"driver PAROU apos {limite} missoes consecutivas com `{PREFIXO_INFRA_VLM}` (quota, chave ou rede do VLM); "
            f"nada mais foi executado. Corrigir a causa e relancar com `--retomar` (repete so os pares invalidos e os ausentes)")
    linha = f"| {agora} | {seed} | {condicao} | {', '.join(runs)} | {acao} |\n"
    saida = texto if not texto or texto.endswith("\n") else texto + "\n"
    if TITULO_PARADAS not in saida:
        saida += f"\n{TITULO_PARADAS}\n\n{CABECALHO_PARADAS}\n"
    elif not saida.endswith("\n"):
        saida += "\n"
    arq.write_text(saida + linha, encoding="utf-8", newline="\n")
    return arq


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    c = sub.add_parser("contar")
    c.add_argument("campanha_dir", type=Path)
    c.add_argument("run")
    c.add_argument("condicao")
    c.add_argument("seguidas", type=int)
    p = sub.add_parser("parada")
    p.add_argument("campanha_dir", type=Path)
    p.add_argument("seed")
    p.add_argument("condicao")
    p.add_argument("limite", type=int)
    p.add_argument("runs", nargs="+")
    a = ap.parse_args(argv)
    if a.cmd == "contar":
        print(proxima_contagem(a.seguidas, a.condicao, run_com_infra_vlm(a.campanha_dir, a.run)))
    else:
        print(registrar_parada(a.campanha_dir, a.seed, a.condicao, a.limite, a.runs))
    return 0


if __name__ == "__main__":
    sys.exit(main())
