"""Ambiente declarativo da campanha c02 (issue #116): `runs/<campanha>/ambiente.env`, `scripts/lib/campanha_ambiente.sh`,
a precedencia do chamador sobre o `.env` em `v2_load_dotenv` e o driver `scripts/win/campanha.sh` em modo `--dry`.

Sem Isaac, sem WSL, sem VLM: so bash. O driver real nunca sobe a pilha aqui (o `--dry` sai antes de `derrubar_tudo`).
Tambem confere o `ambiente.env` da c02 contra os pesos versionados e contra o protocolo, para o texto e o driver nao divergirem.
"""

from __future__ import annotations

import hashlib
import json
import re
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

RAIZ = Path(__file__).resolve().parents[1]
LIB = RAIZ / "scripts" / "lib" / "campanha_ambiente.sh"
ENV_SH = RAIZ / "scripts" / "lib" / "env.sh"
C02 = RAIZ / "runs" / "c02_deslizamento"
BASH = shutil.which("bash")

pytestmark = pytest.mark.skipif(BASH is None, reason="bash indisponivel")

SHA_PESOS = "2331d7a25b6ec377e4ac014110a3bdd00bae91a307af19a556cfd20eaf1f0a5b"


def _bash(script: str, cwd: Path | None = None) -> subprocess.CompletedProcess:
    return subprocess.run([BASH, "-c", script], capture_output=True, text=True, timeout=60, cwd=cwd)


def _ambiente(tmp_path: Path, texto: str) -> Path:
    arq = tmp_path / "ambiente.env"
    arq.write_text(texto, encoding="utf-8")
    return arq


def _exports(arq: Path) -> subprocess.CompletedProcess:
    return _bash(f'source "{LIB.as_posix()}"; ambiente_campanha_exports "{arq.as_posix()}"')


# ---------------------------------------------------------------------------------------------------------------- parser

def test_exports_so_das_chaves_do_wsl_e_na_ordem_do_arquivo(tmp_path):
    arq = _ambiente(tmp_path, "# comentario\n\nYOLO_MODEL=models/a.pt\nCAMPANHA_PERFIL=c02\nMAVROS_USE_SIM_TIME=true\nYOLO_CONF=0.5\n")
    r = _exports(arq)
    assert r.returncode == 0, r.stderr
    assert r.stdout == "export YOLO_MODEL='models/a.pt'; export MAVROS_USE_SIM_TIME='true'; export YOLO_CONF='0.5'; "


def test_valor_de_chave_do_driver_e_ausente_vazio(tmp_path):
    arq = _ambiente(tmp_path, "CAMPANHA_PERFIL=c02\r\nCAMPANHA_YOLO_CONF_MIN=0.5\r\n")   # CRLF tolerado
    r = _bash(f'source "{LIB.as_posix()}"; a="$(ambiente_campanha_valor "{arq.as_posix()}" CAMPANHA_PERFIL)"; '
              f'b="$(ambiente_campanha_valor "{arq.as_posix()}" CAMPANHA_TIMEOUT_MISSAO_S)"; echo "[$a][$b]"')
    assert r.stdout.strip() == "[c02][]"


@pytest.mark.parametrize("linha", [
    "LVLM_API_KEY=abc",                    # chave fora da lista (nunca segredo aqui)
    "YOLO_MODEL=a b",                      # espaco
    "YOLO_MODEL='a'",                      # aspas
    "YOLO_MODEL=a;rm -rf x",               # injecao
    "YOLO_MODEL=$(id)",                    # expansao
    "yolo_model=a",                        # minuscula
    "YOLO_MODEL",                          # sem valor
    "YOLO_MODEL=a\nYOLO_MODEL=b",          # repetida
])
def test_ambiente_invalido_e_recusado(tmp_path, linha):
    r = _exports(_ambiente(tmp_path, linha + "\n"))
    assert r.returncode == 1 and r.stdout == "" and "ambiente_campanha" in r.stderr


def test_arquivo_inexistente_e_erro(tmp_path):
    r = _exports(tmp_path / "nao_existe.env")
    assert r.returncode == 1 and "inexistente" in r.stderr


# ----------------------------------------------------------------------------------------- precedencia sobre o .env

def _carregar_dotenv(tmp_path: Path, dotenv: str, antes: str = "", set_u: bool = True) -> dict[str, str]:
    (tmp_path / ".env").write_text(dotenv, encoding="utf-8")
    script = (f'{"set -u; " if set_u else ""}export PROJECT_ROOT="{tmp_path.as_posix()}"; {antes} source "{ENV_SH.as_posix()}"; '
              'v2_load_dotenv; env | grep -E "^(YOLO_|OUTRA_)" | sort')
    r = _bash(script)
    assert r.returncode == 0, r.stderr
    return dict(l.split("=", 1) for l in r.stdout.splitlines())


def test_export_do_chamador_prevalece_sobre_o_dotenv_no_detector(tmp_path):
    """O trap do #116: o `.env` tem YOLO_MODEL=yolov8n.pt e sobrescrevia o modelo exportado pelo driver."""
    got = _carregar_dotenv(tmp_path, "YOLO_MODEL=yolov8n.pt\nYOLO_CONF=0.35\nYOLO_DEVICE=cpu\nOUTRA_X=do_env\n",
                           antes="export YOLO_MODEL=models/c02.pt YOLO_IMGSZ=960 YOLO_CONF=0.5;")
    assert got == {"YOLO_MODEL": "models/c02.pt", "YOLO_IMGSZ": "960", "YOLO_CONF": "0.5", "YOLO_DEVICE": "cpu", "OUTRA_X": "do_env"}


def test_sem_export_do_chamador_o_dotenv_vale_como_na_c01(tmp_path):
    got = _carregar_dotenv(tmp_path, "YOLO_MODEL=yolov8n.pt\nYOLO_CONF=0.5\r\nOUTRA_X=1\n")
    assert got == {"YOLO_MODEL": "yolov8n.pt", "YOLO_CONF": "0.5", "OUTRA_X": "1"}


def test_so_as_chaves_do_detector_prevalecem(tmp_path):
    """Qualquer outra variavel exportada antes continua sendo sobrescrita pelo .env (comportamento anterior)."""
    got = _carregar_dotenv(tmp_path, "OUTRA_X=do_env\n", antes="export OUTRA_X=do_chamador;")
    assert got == {"OUTRA_X": "do_env"}


def test_dotenv_ausente_nao_falha(tmp_path):
    r = _bash(f'set -eu; export PROJECT_ROOT="{tmp_path.as_posix()}"; source "{ENV_SH.as_posix()}"; v2_load_dotenv; echo ok')
    assert r.returncode == 0 and r.stdout.strip() == "ok"


# ------------------------------------------------------------------------------- ambiente.env da c02 x pesos x protocolo

def _par(chave: str) -> str:
    r = _bash(f'source "{LIB.as_posix()}"; ambiente_campanha_valor "{(C02 / "ambiente.env").as_posix()}" {chave}')
    assert r.returncode == 0, r.stderr
    return r.stdout


def test_ambiente_da_c02_vale_para_o_detector_escolhido_na_113():
    assert _par("YOLO_MODEL") == "models/c02_yolov8s_person.pt"
    assert _par("YOLO_IMGSZ") == "960" and _par("YOLO_CONF") == "0.5" and _par("YOLO_TILING") == ""
    assert _par("YOLO_DEVICE") == "cpu"
    assert _par("MAVROS_USE_SIM_TIME") == "true"
    assert _par("CAMPANHA_PERFIL") == "c02" and _par("CAMPANHA_YOLO_CONF_MIN") == "0.5"
    assert _par("CAMPANHA_TIMEOUT_MISSAO_S") == "1800"


def test_pesos_da_c02_conferem_com_o_sha256_do_protocolo():
    pesos = RAIZ / _par("YOLO_MODEL")
    assert hashlib.sha256(pesos.read_bytes()).hexdigest() == SHA_PESOS
    sidecar = json.loads(pesos.with_name(pesos.name + ".treino.json").read_text(encoding="utf-8"))
    assert sidecar["sha256"] == SHA_PESOS


def test_perfil_do_ambiente_existe_no_sim_yaml_e_o_repositorio_segue_em_c01():
    yaml = pytest.importorskip("yaml")
    cfg = yaml.safe_load((RAIZ / "config" / "sim.yaml").read_text(encoding="utf-8"))
    assert _par("CAMPANHA_PERFIL") in cfg["profiles"]
    assert cfg["scenario"]["profile"] == "c01", "o driver restaura o sim.yaml; o repositorio nao pode guardar o perfil da c02"


def test_protocolo_congelado_cita_o_mesmo_detector_e_o_mesmo_ambiente():
    texto = (C02 / "protocolo.md").read_text(encoding="utf-8")
    for esperado in (SHA_PESOS, "models/c02_yolov8s_person.pt", "MAVROS_USE_SIM_TIME=true", "yolo_conf_min", "CONGELADO"):
        assert esperado in texto, esperado
    assert re.search(r"imgsz\s*(=|\*\*)?\s*960", texto) or "960" in texto
    assert "YOLOv8n conf" not in texto, "o §2 ainda descreve o detector da c01"
    assert re.search(r"CONGELADO em 2026-12-04 no commit `[0-9a-f]{7,40}`", texto), "cabecalho sem data e commit do congelamento"


def test_seeds_da_c02_sao_1_a_12():
    assert (C02 / "seeds.txt").read_text(encoding="utf-8").split() == [str(i) for i in range(1, 13)]


def test_lancar_sh_aponta_para_o_driver_e_para_a_campanha_certa():
    texto = (C02 / "lancar.sh").read_text(encoding="utf-8")
    assert "campanha.sh c02_deslizamento" in texto and "--retomar" in texto and "seeds.txt" in texto
    assert _bash(f'bash -n "{(C02 / "lancar.sh").as_posix()}"').returncode == 0


# ------------------------------------------------------------------------------------------- driver em modo --dry

def _arvore_dry(tmp_path: Path, com_ambiente: bool) -> Path:
    """Copia minima do tracking (driver, libs, sim.yaml, ambiente.env) para o `--dry` nao escrever no repositorio real."""
    raiz = tmp_path / "trk"
    for rel in ("scripts/win/campanha.sh", "scripts/lib/isaac_boot.sh", "scripts/lib/campanha_ambiente.sh", "scripts/lib/yamlset.py",
                "config/sim.yaml"):
        (raiz / rel).parent.mkdir(parents=True, exist_ok=True)
        shutil.copy(RAIZ / rel, raiz / rel)
    (raiz / "runs" / "cX_teste").mkdir(parents=True)
    if com_ambiente:
        shutil.copy(C02 / "ambiente.env", raiz / "runs" / "cX_teste" / "ambiente.env")
    # o driver chama `python`: no WSL so ha `python3`
    shim = tmp_path / "bin"
    shim.mkdir()
    (shim / "python").symlink_to(Path(sys.executable)) if sys.platform != "win32" else None
    return raiz


@pytest.mark.skipif(sys.platform == "win32", reason="o driver real roda no Git Bash; aqui so no Linux/WSL (shim de `python`)")
@pytest.mark.parametrize("com_ambiente", [True, False])
def test_driver_dry_loga_o_ambiente_e_nao_mexe_no_sim_yaml(tmp_path, com_ambiente):
    raiz = _arvore_dry(tmp_path, com_ambiente)
    antes = (raiz / "config" / "sim.yaml").read_bytes()
    r = _bash(f'PATH="{tmp_path.as_posix()}/bin:$PATH" bash scripts/win/campanha.sh cX_teste --seeds "1 2" --dry', cwd=raiz)
    assert r.returncode == 0, r.stdout + r.stderr
    log = (raiz / "runs" / "cX_teste" / "campanha.log").read_text(encoding="utf-8")
    assert re.search(r"--- seed 1: ordem(\s+\w+){4}\s*$", log, re.M) and "--- seed 2: ordem" in log
    if com_ambiente:
        assert "export YOLO_MODEL='models/c02_yolov8s_person.pt'" in log and "export MAVROS_USE_SIM_TIME='true'" in log
        assert "perfil=c02" in log and "yolo_conf_min=0.5" in log and "timeout_missao=1800s" in log
    else:
        assert "ambiente: (nenhum" in log and "timeout_missao=900s" in log
    assert (raiz / "config" / "sim.yaml").read_bytes() == antes


@pytest.mark.skipif(sys.platform == "win32", reason="driver real so no Linux/WSL com shim de `python`")
def test_driver_recusa_ambiente_invalido(tmp_path):
    raiz = _arvore_dry(tmp_path, True)
    (raiz / "runs" / "cX_teste" / "ambiente.env").write_text("LVLM_API_KEY=x\n", encoding="utf-8")
    r = _bash(f'PATH="{tmp_path.as_posix()}/bin:$PATH" bash scripts/win/campanha.sh cX_teste --seeds 1 --dry', cwd=raiz)
    assert r.returncode == 2 and "chave nao permitida" in r.stderr
