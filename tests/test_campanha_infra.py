"""Parada do driver por infra do VLM e `--retomar` (issue #123): `scripts/lib/campanha_infra.py` (puro) e o driver
`scripts/win/campanha.sh` com `wsl`/`powershell`/`taskkill` FALSOS (nenhuma pilha sobe; so bash + python).

A integracao com o driver roda so no Linux/WSL (o driver real roda no Git Bash, onde ha `python`; aqui um shim).
"""

from __future__ import annotations

import json
import random
import re
import shutil
import subprocess
import sys
from datetime import datetime
from pathlib import Path

import pytest

RAIZ = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RAIZ / "scripts" / "lib"))
sys.path.insert(0, str(RAIZ / "ros2_ws" / "src" / "v2_vlm_drone"))

import campanha_infra as ci  # noqa: E402
from v2_vlm_drone import run_manifest as rm  # noqa: E402

BASH = shutil.which("bash")
INFRA = f"{ci.PREFIXO_INFRA_VLM} (http_429)"


def _manifest(camp: Path, run: str, *, valida: bool, motivo: str = "", seed: int = 1, condicao: str = "hibrido") -> None:
    (camp / run).mkdir(parents=True, exist_ok=True)
    (camp / run / "manifest.json").write_text(json.dumps({"seed": seed, "condicao": condicao, "valida": valida, "motivo_invalida": motivo}),
                                              encoding="utf-8")


# ------------------------------------------------------------------------------------------------------ parte pura

def test_prefixo_do_driver_espelha_o_motivo_do_manifest():
    assert ci.PREFIXO_INFRA_VLM == rm.MOTIVO_INFRA_VLM


def test_run_com_infra_vlm_le_o_manifest_recem_gravado(tmp_path):
    _manifest(tmp_path, "run_001_1", valida=False, motivo=INFRA)
    _manifest(tmp_path, "run_002_1", valida=False, motivo=f"ground_truth: ausente; {INFRA}")      # combinado com outra causa
    _manifest(tmp_path, "run_003_1", valida=False, motivo="yolo_conf: limiar efetivo 0.3 < 0.5 do protocolo")
    _manifest(tmp_path, "run_004_1", valida=True)
    _manifest(tmp_path, "run_005_1", valida=True, motivo=INFRA)   # valida vence: so run invalida e infra
    assert [ci.run_com_infra_vlm(tmp_path, f"run_00{i}_1") for i in range(1, 6)] == [True, True, False, False, False]
    assert ci.run_com_infra_vlm(tmp_path, "run_099_1") is None                                  # sem manifest
    (tmp_path / "run_006_1").mkdir()
    (tmp_path / "run_006_1" / "manifest.json").write_text("{nao e json", encoding="utf-8")
    assert ci.run_com_infra_vlm(tmp_path, "run_006_1") is None                                  # ilegivel


def test_contagem_soma_zera_e_ignora_a_varredura_fixa_e_o_manifest_ilegivel():
    assert ci.proxima_contagem(0, "hibrido", True) == 1 and ci.proxima_contagem(1, "vlm_only", True) == 2
    assert ci.proxima_contagem(1, "yolo_only", False) == 0                                      # missao boa zera
    assert ci.proxima_contagem(1, "varredura_fixa", False) == 1 and ci.proxima_contagem(1, "varredura_fixa", True) == 1   # nao usa o VLM
    assert ci.proxima_contagem(1, "hibrido", None) == 1                                         # sem manifest: nao conclui
    assert "varredura_fixa" in ci.CONDICOES_SEM_VLM and "yolo_only" not in ci.CONDICOES_SEM_VLM  # yolo_only consulta o VLM (planejamento)


def test_deve_parar_no_limite_e_zero_desliga():
    assert [ci.deve_parar(n, 2) for n in (0, 1, 2, 3)] == [False, False, True, True]
    assert not ci.deve_parar(50, 0) and ci.LIMITE_PADRAO == 2


def test_registrar_parada_cria_a_secao_uma_vez_e_acrescenta_linhas(tmp_path):
    diario = tmp_path / "diario.md"
    diario.write_text("# Diario\n\n| data | run |\n| --- | --- |\n| x | y |", encoding="utf-8")                 # sem newline final
    ci.registrar_parada(tmp_path, "4", "vlm_only", 2, ["run_016_4", "run_017_4"], quando=datetime(2026, 12, 4, 4, 0))
    ci.registrar_parada(tmp_path, "5", "hibrido", 2, ["run_020_5", "run_021_5"], quando=datetime(2026, 12, 4, 5, 0))
    texto = diario.read_text(encoding="utf-8")
    assert texto.count(ci.TITULO_PARADAS) == 1 and texto.startswith("# Diario\n\n| data | run |\n| --- | --- |\n| x | y |\n")
    linhas = [l for l in texto.splitlines() if l.startswith("| 2026-12-04")]
    assert len(linhas) == 2 and "| 4 | vlm_only | run_016_4, run_017_4 |" in linhas[0] and "--retomar" in linhas[0]
    assert "infra: vlm indisponivel" in linhas[1]


def test_registrar_parada_cria_o_diario_se_nao_existe(tmp_path):
    arq = ci.registrar_parada(tmp_path, "1", "hibrido", 2, ["run_001_1"])
    assert arq.read_text(encoding="utf-8").lstrip().startswith(ci.TITULO_PARADAS)


def test_cli_contar_e_parada(tmp_path):
    _manifest(tmp_path, "run_001_1", valida=False, motivo=INFRA)
    r = subprocess.run([sys.executable, str(RAIZ / "scripts" / "lib" / "campanha_infra.py"), "contar", str(tmp_path), "run_001_1", "hibrido", "1"],
                       capture_output=True, text=True, timeout=30)
    assert r.returncode == 0 and r.stdout.strip() == "2"
    r = subprocess.run([sys.executable, str(RAIZ / "scripts" / "lib" / "campanha_infra.py"), "parada", str(tmp_path), "1", "hibrido", "2",
                        "run_001_1", "run_002_1"], capture_output=True, text=True, timeout=30)
    assert r.returncode == 0 and (tmp_path / "diario.md").is_file()


# --------------------------------------------------------------------------------------------- driver (Linux/WSL, shims)

pytestmark_driver = pytest.mark.skipif(BASH is None or sys.platform == "win32", reason="driver real so no Linux/WSL com shims")

FAKE_WSL = r"""#!/usr/bin/env bash
# `wsl -d <distro> -e bash -lc "<comando>"` falso: so a consulta da linha 'run fechado' faz algo (grava o manifest do cenario).
cmd="${@: -1}"
case "$cmd" in
  *"run fechado"*)
    n=$(cat "$FAKE_DIR/n" 2>/dev/null || echo 0); n=$((n + 1)); echo "$n" > "$FAKE_DIR/n"
    linha=$(sed -n "${n}p" "$FAKE_DIR/cenario")           # run|seed|condicao|infra(1/0)
    [ -n "$linha" ] || exit 0
    IFS='|' read -r run seed cond infra <<< "$linha"
    mkdir -p "$FAKE_RUNS/$run"
    if [ "$infra" = 1 ]; then v=false; m='infra: vlm indisponivel (http_429)'; t=erro; else v=true; m=''; t=complete_task; fi
    printf '{"seed": %s, "condicao": "%s", "valida": %s, "motivo_invalida": "%s"}' "$seed" "$cond" "$v" "$m" > "$FAKE_RUNS/$run/manifest.json"
    echo "$run | valida=${v^} sucesso=False termino=$t passos=1 ttd=None fp=0"
    ;;
esac
exit 0
"""

FAKE_POWERSHELL = '#!/usr/bin/env bash\necho "[boot] PRONTO"\nsleep 1\n'


def _arvore_driver(tmp_path: Path, cenario: list[str]) -> tuple[Path, dict[str, str]]:
    raiz = tmp_path / "trk"
    for rel in ("scripts/win/campanha.sh", "scripts/lib/isaac_boot.sh", "scripts/lib/campanha_ambiente.sh", "scripts/lib/campanha_infra.py",
                "scripts/lib/yamlset.py", "config/sim.yaml"):
        (raiz / rel).parent.mkdir(parents=True, exist_ok=True)
        shutil.copy(RAIZ / rel, raiz / rel)
    camp = raiz / "runs" / "cX_teste"
    camp.mkdir(parents=True)
    (camp / "diario.md").write_text("# Diario\n", encoding="utf-8")
    fake = tmp_path / "fake"
    (fake / "bin").mkdir(parents=True)
    for nome, corpo in (("wsl", FAKE_WSL), ("powershell", FAKE_POWERSHELL), ("taskkill", "#!/usr/bin/env bash\nexit 0\n")):
        (fake / "bin" / nome).write_text(corpo, encoding="utf-8", newline="\n")
        (fake / "bin" / nome).chmod(0o755)
    (fake / "bin" / "python").symlink_to(Path(sys.executable))
    (fake / "cenario").write_text("\n".join(cenario) + "\n", encoding="utf-8")
    env = {"PATH": f"{fake / 'bin'}:/usr/bin:/bin", "FAKE_DIR": str(fake), "FAKE_RUNS": str(camp), "HOME": str(tmp_path)}
    return raiz, env


def _driver(raiz: Path, env: dict[str, str], *args: str) -> subprocess.CompletedProcess:
    return subprocess.run([BASH, "scripts/win/campanha.sh", "cX_teste", *args], capture_output=True, text=True, timeout=180, cwd=raiz, env=env)


def _ordem(conds: list[str], seed: int) -> list[str]:
    """A ordem que o driver executa na seed (embaralhada pela propria seed, protocolo c01 §4)."""
    c = list(conds)
    random.Random(seed).shuffle(c)
    return c


def _cenario(conds: list[str], seed: int, padrao_vlm: list[int]) -> tuple[list[str], list[str]]:
    """Linhas `run|seed|condicao|infra` na ORDEM DE EXECUCAO: `padrao_vlm` atribui infra (1/0) as missoes que usam o VLM, em ordem;
    a varredura fixa nunca tem infra. Devolve (linhas, ordem)."""
    ordem = _ordem(conds, seed)
    pad = iter(padrao_vlm)
    linhas = [f"run_{i:03d}_{seed}|{seed}|{c}|{0 if c in ci.CONDICOES_SEM_VLM else next(pad)}" for i, c in enumerate(ordem, 1)]
    return linhas, ordem


CONDS_4 = ["hibrido", "yolo_only", "vlm_only", "varredura_fixa"]


@pytestmark_driver
def test_driver_para_apos_duas_missoes_consecutivas_com_infra_do_vlm_e_registra_no_diario(tmp_path):
    linhas, ordem = _cenario(CONDS_4, 1, [1, 1, 0])
    raiz, env = _arvore_driver(tmp_path, linhas)
    r = _driver(raiz, env, "--seeds", "1 2", "--condicoes", ",".join(CONDS_4))
    assert r.returncode == 3, r.stdout + r.stderr
    log = (raiz / "runs" / "cX_teste" / "campanha.log").read_text(encoding="utf-8")
    vlm = [c for c in ordem if c not in ci.CONDICOES_SEM_VLM]
    # para na 2a missao COM VLM (a varredura fixa, antes ou entre elas, nao conta); o que vinha depois nao roda
    parada = [i for i, c in enumerate(ordem) if c == vlm[1]][0]
    executadas = re.findall(r"^\S+ seed \d+ (\w+): run_\d+_\d+ \|", log, re.M)
    assert executadas == ordem[: parada + 1], (executadas, ordem)
    assert "PARADA: 2 missoes consecutivas com infra do VLM" in log and "relance com --retomar" in log
    assert "=== fim" not in log and "--- seed 2" not in log                            # nenhuma seed seguinte
    diario = (raiz / "runs" / "cX_teste" / "diario.md").read_text(encoding="utf-8")
    assert ci.TITULO_PARADAS in diario and "--retomar" in diario
    ultimos = re.search(r"\| 1 \| %s \| ([^|]*) \|" % re.escape(ordem[parada]), diario)
    assert ultimos and len(ultimos.group(1).split(",")) == 2                           # as 2 runs consecutivas ficam listadas
    assert (raiz / "config" / "sim.yaml").read_bytes() == (RAIZ / "config" / "sim.yaml").read_bytes()    # sim.yaml restaurado (trap EXIT)


@pytestmark_driver
def test_driver_missao_boa_entre_duas_com_infra_zera_a_sequencia_e_a_seed_termina(tmp_path):
    linhas, ordem = _cenario(CONDS_4, 1, [1, 0, 1])
    raiz, env = _arvore_driver(tmp_path, linhas)
    r = _driver(raiz, env, "--seeds", "1", "--condicoes", ",".join(CONDS_4))
    assert r.returncode == 0, r.stdout + r.stderr
    log = (raiz / "runs" / "cX_teste" / "campanha.log").read_text(encoding="utf-8")
    assert "PARADA" not in log and "=== fim" in log
    assert len(re.findall(r"^\S+ seed 1 \w+: run_", log, re.M)) == 4


@pytestmark_driver
def test_driver_parar_apos_infra_zero_desliga_e_valor_invalido_e_recusado(tmp_path):
    raiz, env = _arvore_driver(tmp_path, [f"run_00{i}_1|1|hibrido|1" for i in range(1, 5)])
    r = _driver(raiz, env, "--seeds", "1", "--condicoes", "hibrido,vlm_only,yolo_only,varredura_fixa", "--parar-apos-infra", "0")
    assert r.returncode == 0, r.stdout + r.stderr
    log = (raiz / "runs" / "cX_teste" / "campanha.log").read_text(encoding="utf-8")
    assert "PARADA" not in log and "=== fim" in log and "parar_apos_infra=0" in log
    r = _driver(raiz, env, "--seeds", "1", "--parar-apos-infra", "x")
    assert r.returncode == 2 and "--parar-apos-infra" in r.stderr


@pytestmark_driver
def test_retomar_repete_os_invalidos_por_infra_e_o_par_ausente_e_pula_os_validos(tmp_path):
    """`tem_run_valida` do driver: so manifest `valida=true` conta; par com run invalida por infra ou sem run volta a ser executado."""
    raiz, env = _arvore_driver(tmp_path, [])
    camp = raiz / "runs" / "cX_teste"
    _manifest(camp, "run_001_8", valida=True, seed=8, condicao="varredura_fixa")
    _manifest(camp, "run_002_8", valida=False, motivo=INFRA, seed=8, condicao="hibrido")
    _manifest(camp, "run_003_8", valida=False, motivo=INFRA, seed=8, condicao="vlm_only")
    _manifest(camp, "run_004_9", valida=True, seed=9, condicao="hibrido")
    # yolo_only da seed 8 nunca foi gravado (o par ausente da c02)
    r = _driver(raiz, env, "--seeds", "8 9", "--retomar", "--dry")
    assert r.returncode == 0, r.stdout + r.stderr
    log = (camp / "campanha.log").read_text(encoding="utf-8")
    assert "seed 8 varredura_fixa: ja tem run valida, pulando" in log
    assert "seed 9 hibrido: ja tem run valida, pulando" in log
    pend8 = re.search(r"--- seed 8: ordem (.*)", log).group(1).split()
    assert sorted(pend8) == ["hibrido", "vlm_only", "yolo_only"]                    # os 2 invalidos por infra + o ausente
    pend9 = re.search(r"--- seed 9: ordem (.*)", log).group(1).split()
    assert sorted(pend9) == ["varredura_fixa", "vlm_only", "yolo_only"]             # o resto da seed 9 (nunca rodou)
