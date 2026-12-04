#!/usr/bin/env python3
"""Reconstroi o `manifest.json` de uma run gravada, a partir do que o recorder deixou no disco.

Entradas (todas dentro do diretorio da run, que NUNCA e alterado alem do manifest/backup):
  status.log        eventos de /v2/status com `_t`/`_m`/`_ts` (carimbos de parede, monotonico e simulacao)
  ground_truth.json snapshot do GT usado na run
  pose.csv          trajetoria
  range_down.csv    AGL (opcional)
  gt_frames.jsonl   (opcional) pareamento quadro analisado <-> instancias do GT feito pelo gravador (#104): sem ele
                    (run anterior a #104) vale o `instancias` do proprio `tool_result` e o manifest nao tem `gt_por_frame`
  manifest.json     (opcional) manifest anterior: so a configuracao que o status.log nao guarda
                    (`config`, `commit_tracking`, `condicao`, qualidade do /clock, e a telemetria do gravador que o
                    status.log nao guarda: `gt_por_frame.reinicios` e `anomalias.recuo_clock`, #112) e reaproveitada;
                    `config.ground_truth.problema` e `config.yolo_conf_min` (#66) sao LIDOS dele; manifest anterior
                    a #66 sem os campos: problema do GT pelo prefixo de `motivo_invalida`, piso = padrao do
                    protocolo (ou --yolo-conf-min); a origem de cada um fica em `config.reconstrucao`

A pontuacao e a validade vem SEMPRE de `run_manifest.build_manifest`, a mesma funcao do recorder:
reconstruir apos uma correcao de regra (ex.: #62, VLM indisponivel invalida a run) e reaplicar a regra
nova sobre a evidencia bruta, sem editar a mao.

Uso:
    python3 scripts/reconstruir_manifest.py runs/c01_deslizamento/run_011_3            # reescreve (backup antes)
    python3 scripts/reconstruir_manifest.py runs/c01_deslizamento/run_011_3 --saida /tmp/m.json
    python3 scripts/reconstruir_manifest.py runs/c01_deslizamento/run_011_3 --dry-run   # so imprime o resumo
"""

from __future__ import annotations

import argparse
import hashlib
import json
import shutil
import sys
from datetime import datetime
from functools import lru_cache
from pathlib import Path
from typing import Any

_RAIZ = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(_RAIZ / "ros2_ws" / "src" / "v2_vlm_drone"))

from v2_vlm_drone.projecao_alvo import contexto_do_repositorio  # noqa: E402
from v2_vlm_drone.run_manifest import (  # noqa: E402
    CLOCK_CAMPOS, CLOCK_RECONSTRUIDO_SEM_TELEMETRIA, CLOCK_SEM_MENSAGENS, CONF_MIN_C01, ORCAMENTO_S_C01, PREFIXO_MOTIVO_GT,
    SEPARADOR_MOTIVOS, build_manifest, gt_motivo_recalculavel, seed_do_run,
)
from v2_vlm_drone.status_events import (  # noqa: E402
    ANOMALIA_RECUO_CLOCK, ANOMALIAS_CAMPO, GT_FRAMES_REINICIOS, GT_POR_FRAME_CAMPO,
)
from v2_vlm_drone.run_recorder_core import (  # noqa: E402  (o formato da run tem UM parser, ao lado do escritor)
    CARIMBO_MONOTONICO, CARIMBO_PAREDE, CARIMBO_SIM, GT_FRAMES_ARQUIVO, FormatoRunErro,
    ler_gt_frames, ler_pose_csv, ler_range_csv, ler_status_log,
)

BACKUP = "manifest.anterior.json"


@lru_cache(maxsize=16)
def _projecao(raiz: Path, terreno: str, yaml_sha: str, yaml_bytes: bytes | None = None):
    """Camera (sim.yaml) + heightmap do terreno da run, relativos a `raiz` (#96); so a confirmacao estruturada os usa."""
    return contexto_do_repositorio(raiz, terreno, sim_yaml_sha256_da_run=yaml_sha, sim_yaml_bytes=yaml_bytes)


CRLF, LF = bytes([13, 10]), bytes([10])


def _variantes_eol(bruto: bytes) -> list[bytes]:
    """O yaml como esta, so com LF e so com CRLF: o driver edita o `config/sim.yaml` do Windows (CRLF) e a copia versionada
    em `logs/` normaliza para LF (`eol=lf`), mas o sha256 gravado na run e o do arquivo que o recorder leu."""
    lf = bruto.replace(CRLF, LF)
    return [bruto, lf, lf.replace(LF, CRLF)]


def yaml_da_aquisicao(run_dir: Path, yaml_sha: str, raiz: Path = _RAIZ) -> bytes | None:
    """Bytes do sim.yaml com que a run foi gravada, se o repositorio os guarda: `config/sim.yaml` ou a copia por seed do driver
    (`<campanha>/logs/sim_seed<S>.yaml`, #51/#116). So um arquivo cujo sha256 (em alguma das variantes de fim de linha) e o
    `config.sim_yaml_sha256` da run serve; `None` = nao ha (o contexto de projecao fica indisponivel, como antes) (#123)."""
    if not yaml_sha:
        return None
    candidatos = [Path(raiz) / "config" / "sim.yaml", *sorted((Path(run_dir).resolve().parent / "logs").glob("sim_seed*.yaml"))]
    for arq in candidatos:
        try:
            bruto = arq.read_bytes()
        except OSError:
            continue
        for variante in _variantes_eol(bruto):
            if hashlib.sha256(variante).hexdigest() == yaml_sha:
                return variante
    return None


class ReconstrucaoErro(RuntimeError):
    pass


def _lendo(leitor, caminho: Path) -> list[dict[str, Any]] | None:
    """Chama um `ler_*` do core e traduz o erro de formato (arquivo e linha) para `ReconstrucaoErro`."""
    try:
        return leitor(caminho)
    except FormatoRunErro as exc:
        raise ReconstrucaoErro(str(exc)) from exc


def ler_eventos(status_log: Path) -> list[dict[str, Any]]:
    return _lendo(ler_status_log, status_log)


def _carimbos(eventos: list[dict[str, Any]]) -> dict[str, Any]:
    """Tempos do builder a partir de `started` (abertura) e do terminal (fechamento), como o recorder os grava."""
    started = next((e for e in eventos if e.get("event") == "started"), None)
    terminal = next((e for e in reversed(eventos) if e.get("event") in ("finished", "error")), None)
    if started is None or terminal is None:
        raise ReconstrucaoErro("status.log sem `started` ou sem evento terminal (finished/error)")
    for ev, nome in ((started, "started"), (terminal, "terminal")):
        if not isinstance(ev.get(CARIMBO_PAREDE), (int, float)):
            raise ReconstrucaoErro(f"evento {nome} sem carimbo `{CARIMBO_PAREDE}`")
    return {
        "t0_wall": float(started[CARIMBO_PAREDE]), "t1_wall": float(terminal[CARIMBO_PAREDE]),
        "t0_mono": started.get(CARIMBO_MONOTONICO), "t1_mono": terminal.get(CARIMBO_MONOTONICO),
        "t0_sim": started.get(CARIMBO_SIM), "t1_sim": terminal.get(CARIMBO_SIM),
    }


DO_MANIFEST: Any = object()  # `yolo_conf_min` nao informado: vem do manifest anterior (ou do padrao do protocolo)


# Vocabulario de `config.reconstrucao.*_de` (de onde veio cada informacao); o schema esta em
# `.zcode/skills/experimentos/references/manifest-schema.md` e o agregador o espelha (teste cruzado).
ORIGEM_MANIFEST_ANTERIOR = "manifest_anterior"   # `config_de`, `clock_de`, `gt_problema_de`, `yolo_conf_min_de`
ORIGEM_STARTED = "started"                       # `config_de`: sem manifest anterior, so o evento `started`
ORIGEM_SEM_TELEMETRIA = "sem_telemetria"         # `clock_de`: sem a telemetria do /clock (relogio indeterminado)
ORIGEM_GT_MOTIVO = "motivo_invalida"             # `gt_problema_de`: manifest anterior a #66, motivos `ground_truth: ...`
ORIGEM_ARGUMENTO = "argumento"                   # `yolo_conf_min_de`: `--yolo-conf-min` explicito
ORIGEM_PADRAO_PROTOCOLO = "padrao_protocolo"     # `yolo_conf_min_de`: manifest anterior a #66, piso do protocolo c01
ORIGEM_GT_CONFIG = ORIGEM_MANIFEST_ANTERIOR      # `gt_problema_de`: `config.ground_truth.problema` (#66)
ORIGENS = {
    "config_de": frozenset({ORIGEM_MANIFEST_ANTERIOR, ORIGEM_STARTED}),
    "clock_de": frozenset({ORIGEM_MANIFEST_ANTERIOR, ORIGEM_SEM_TELEMETRIA}),
    "gt_problema_de": frozenset({ORIGEM_GT_CONFIG, ORIGEM_GT_MOTIVO}),
    "yolo_conf_min_de": frozenset({ORIGEM_ARGUMENTO, ORIGEM_MANIFEST_ANTERIOR, ORIGEM_PADRAO_PROTOCOLO}),
}


def _problema_do_gt(antigo: dict[str, Any]) -> tuple[str, str]:
    """(texto, origem) da validade do GT decidida pelo recorder antes do builder. Manifest da #66 em diante:
    `config.ground_truth.problema` (origem `manifest_anterior`). Anterior: os motivos `ground_truth: ...` de
    `motivo_invalida` (origem `motivo_invalida`); ai o texto e so um CANDIDATO (ver `_gt_problema_legado`)."""
    gt_cfg = (antigo.get("config") or {}).get("ground_truth")
    if isinstance(gt_cfg, dict) and "problema" in gt_cfg:
        return str(gt_cfg["problema"] or ""), ORIGEM_GT_CONFIG
    return "", ORIGEM_GT_MOTIVO


def _gt_problema_legado(antigo: dict[str, Any]) -> str:
    """Manifest anterior a #66: dos motivos `ground_truth: ...` do manifest anterior, so repassa o que o builder NAO
    recalcula (`gt_problema` do recorder, ex. `sessao desatualizada`; guardiao 3 da #68). `ausente`, spawn e sem pessoas
    (`rm.gt_motivo_recalculavel`) sao refeitos do GT lido: com o GT agora presente a run deixa de invalidar por eles.
    A decisao e pelo prefixo, nao por "nao reaparece no manifest novo": `ausente` some do novo exatamente quando o GT
    esta presente, e e nesse caso que ele NAO pode ser repassado."""
    for motivo in str(antigo.get("motivo_invalida") or "").split(SEPARADOR_MOTIVOS):
        if motivo.startswith(PREFIXO_MOTIVO_GT) and not gt_motivo_recalculavel(motivo[len(PREFIXO_MOTIVO_GT):]):
            return motivo[len(PREFIXO_MOTIVO_GT):]
    return ""


def _telemetria_do_gravador(antigo: dict[str, Any]) -> tuple[int | None, list[dict[str, Any]] | None]:
    """(`gt_por_frame.reinicios`, `anomalias.recuo_clock`) do manifest anterior (#112): so o gravador os observa (descarte de
    epoca do pareador, recuo do /clock), o status.log nao os guarda; None = o manifest anterior nao os tinha (run anterior a
    #112) e o manifest reconstruido tambem nao os declara."""
    reinicios = ((antigo.get("deteccao") or {}).get(GT_POR_FRAME_CAMPO) or {}).get(GT_FRAMES_REINICIOS)
    recuos = (antigo.get(ANOMALIAS_CAMPO) or {}).get(ANOMALIA_RECUO_CLOCK)
    return (reinicios if isinstance(reinicios, int) and not isinstance(reinicios, bool) else None,
            recuos if isinstance(recuos, list) else None)


def _piso_yolo(antigo: dict[str, Any], argumento: Any) -> tuple[float | None, str]:
    """(piso, origem) de `yolo_conf_min`: o argumento (explicito, 0/None = sem piso) vence; senao `config.yolo_conf_min`
    do manifest anterior (`null` = sem piso); manifest anterior a #66: o padrao do protocolo c01."""
    if argumento is not DO_MANIFEST:
        return (float(argumento) or None) if argumento is not None else None, ORIGEM_ARGUMENTO
    cfg = antigo.get("config") or {}
    if "yolo_conf_min" in cfg:
        return (float(cfg["yolo_conf_min"]) if cfg["yolo_conf_min"] is not None else None), ORIGEM_MANIFEST_ANTERIOR
    return CONF_MIN_C01, ORIGEM_PADRAO_PROTOCOLO


def reconstruir(
    run_dir: Path, *, yolo_conf_min: Any = DO_MANIFEST, fp_raio_m: float | None = None,
    orcamento_s: float | None = None, condicao: str | None = None, raiz: Path = _RAIZ,
) -> dict[str, Any]:
    """Monta o manifest da run em `run_dir` (nao grava nada).

    `condicao` vem do manifest anterior, do evento `started` ou deste argumento; sem nenhuma das tres a
    reconstrucao falha (nao ha como adivinha-la do `perception_mode`: `varredura_fixa` tambem e `yolo_only`).
    `yolo_conf_min` e `config.ground_truth.problema` vem do manifest anterior (ver o docstring do modulo)."""
    run_dir = Path(run_dir)
    eventos = ler_eventos(run_dir / "status.log")
    antigo: dict[str, Any] = {}
    if (run_dir / "manifest.json").is_file():
        antigo = json.loads((run_dir / "manifest.json").read_text(encoding="utf-8"))
    gt_path = run_dir / "ground_truth.json"
    gt = json.loads(gt_path.read_text(encoding="utf-8")) if gt_path.is_file() else None
    t = _carimbos(eventos)
    started = next(e for e in eventos if e.get("event") == "started")

    config = dict(antigo.get("config") or {})
    clock = config.get("clock") if isinstance(config.get("clock"), dict) else None
    origem_clock = ORIGEM_MANIFEST_ANTERIOR if clock else ORIGEM_SEM_TELEMETRIA
    # `telemetria_ausente` e o nome legado (090f3d2) de `reconstruido_sem_telemetria` (#73 item 6)
    sem_telemetria_antes = bool(clock and (clock.get(CLOCK_RECONSTRUIDO_SEM_TELEMETRIA) or clock.get("telemetria_ausente")))
    if clock and not sem_telemetria_antes:
        clock = {k: clock.get(k) for k in CLOCK_CAMPOS}
    else:  # sem a telemetria original (ou manifest ja reconstruido sem ela: #68) o /clock fica indeterminado
        origem_clock = ORIGEM_SEM_TELEMETRIA
        clock = {**CLOCK_SEM_MENSAGENS, CLOCK_RECONSTRUIDO_SEM_TELEMETRIA: True}
    config.pop("clock", None)  # o builder recompoe `config.clock` a partir de `clock` + problema
    gt_reinicios, recuo_clock = _telemetria_do_gravador(antigo)
    gt_problema, gt_problema_de = _problema_do_gt(antigo)
    if gt_problema_de == ORIGEM_GT_MOTIVO:  # sem o campo da #66: so o motivo que o builder nao recalcula
        gt_problema = _gt_problema_legado(antigo)
    piso, piso_de = _piso_yolo(antigo, yolo_conf_min)
    config["reconstrucao"] = {
        "script": "scripts/reconstruir_manifest.py",
        "em": datetime.now().astimezone().isoformat(timespec="seconds"),
        "config_de": ORIGEM_MANIFEST_ANTERIOR if antigo else ORIGEM_STARTED,
        "clock_de": origem_clock,
        "gt_problema_de": gt_problema_de,
        "yolo_conf_min_de": piso_de,
    }
    terminal = next(e for e in reversed(eventos) if e.get("event") in ("finished", "error"))
    nome_condicao = str(antigo.get("condicao") or started.get("condicao") or condicao or "")
    if not nome_condicao:
        raise ReconstrucaoErro("condicao desconhecida: sem manifest anterior nem `condicao` em started; passe --condicao")
    seed = antigo.get("seed")
    if seed is None:
        try:
            seed = seed_do_run(run_dir.name)
        except ValueError as exc:
            raise ReconstrucaoErro(f"seed desconhecida: sem manifest anterior e {exc}") from exc
    arquivos = antigo.get("arquivos") or [n for n in ("pose.csv", "range_down.csv", "status.log", "ground_truth.json",
                                                      GT_FRAMES_ARQUIVO) if (run_dir / n).is_file()]
    return build_manifest(
        campanha=str(antigo.get("campanha") or run_dir.parent.name),
        run=run_dir.name,
        seed=int(seed),
        condicao=nome_condicao,
        eventos=eventos,
        pose_rows=_lendo(ler_pose_csv, run_dir / "pose.csv"),
        range_rows=_lendo(ler_range_csv, run_dir / "range_down.csv"),
        ground_truth=gt,
        config=config,
        commit_tracking=str(antigo.get("commit_tracking") or ""),
        gt_problema=gt_problema,
        invalida_motivo=str(terminal.get("error") or "") if terminal.get("sintetico") else "",
        clock=clock,
        fp_raio_m=float(fp_raio_m if fp_raio_m is not None else (antigo.get("deteccao") or {}).get("raio_fp_m", 15.0)),
        orcamento_s=float(orcamento_s if orcamento_s is not None else config.get("orcamento_s", ORCAMENTO_S_C01)),
        yolo_conf_min=piso,
        arquivos=arquivos,
        gt_frames=_lendo(ler_gt_frames, run_dir / GT_FRAMES_ARQUIVO),
        gt_reinicios=gt_reinicios,
        recuo_clock=recuo_clock,
        projecao=_projecao(Path(raiz), str(config.get("terrain") or ""), str(config.get("sim_yaml_sha256") or ""),
                           yaml_da_aquisicao(run_dir, str(config.get("sim_yaml_sha256") or ""))),
        **t,
    )


def gravar(run_dir: Path, manifest: dict[str, Any], saida: Path | None = None) -> Path:
    """Grava o manifest; ao reescrever o da propria run, guarda o anterior em `manifest.anterior.json` (1a vez)."""
    run_dir = Path(run_dir)
    alvo = Path(saida) if saida else run_dir / "manifest.json"
    if saida is None and alvo.is_file() and not (run_dir / BACKUP).exists():
        shutil.copy2(alvo, run_dir / BACKUP)
    alvo.write_text(json.dumps(manifest, ensure_ascii=False, indent=2), encoding="utf-8")
    return alvo


def resumo(manifest: dict[str, Any]) -> dict[str, Any]:
    r = manifest["resultado"]
    return {"run": manifest["run"], "valida": manifest["valida"], "motivo_invalida": manifest["motivo_invalida"],
            "sucesso": r["sucesso"], "termino": r["termino"], "passos": r["passos"]}


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("run_dir", type=Path, nargs="+", help="diretorio(s) de run (runs/<campanha>/run_NNN_<seed>)")
    ap.add_argument("--saida", type=Path, help="grava aqui em vez de <run>/manifest.json (so com 1 run)")
    ap.add_argument("--dry-run", action="store_true", help="nao grava; imprime o resumo")
    ap.add_argument("--condicao", help="condicao da run quando nao ha manifest anterior (ex. vlm_only, hibrido, yolo_only)")
    ap.add_argument("--yolo-conf-min", type=float, default=DO_MANIFEST,
                    help="piso do protocolo (0 = pilotos); sem a opcao: `config.yolo_conf_min` do manifest anterior "
                         f"(manifest anterior a #66: {CONF_MIN_C01:g})")
    args = ap.parse_args(argv)
    if args.saida and len(args.run_dir) != 1:
        ap.error("--saida exige exatamente uma run")
    codigo = 0
    for rd in args.run_dir:
        try:
            m = reconstruir(rd, yolo_conf_min=args.yolo_conf_min, condicao=args.condicao)
        except (ReconstrucaoErro, OSError, KeyError, ValueError) as exc:
            print(f"[reconstruir_manifest] {rd}: ERRO {exc}", file=sys.stderr)
            codigo = 1
            continue
        if not args.dry_run:
            gravar(rd, m, args.saida)
        print(json.dumps(resumo(m), ensure_ascii=False))
    return codigo


if __name__ == "__main__":
    sys.exit(main())
