"""Espera do boot do Isaac no driver de campanha (scripts/lib/isaac_boot.sh; issue #59 do repo pai).

Sem Isaac: o "app" e um processo bash curto que grava um log sintetico e sai. O driver real nao e executado
(ele derruba kit.exe e a pilha do WSL); so a funcao `esperar_boot_isaac`, que ele usa em `subir_isaac`.
"""

from __future__ import annotations

import shutil
import subprocess
import time
from pathlib import Path

import pytest

LIB = Path(__file__).resolve().parents[1] / "scripts" / "lib" / "isaac_boot.sh"
BASH = shutil.which("bash")

pytestmark = pytest.mark.skipif(BASH is None, reason="bash indisponivel")


def _rodar(tmp_path: Path, app: str, tentativas: int = 20, gap: float = 0.2) -> tuple[int, str, float]:
    """Sobe `app` (bash -c) em segundo plano gravando no log, espera o boot e devolve (rc, motivo, segundos)."""
    log = tmp_path / "isaac_seed1.log"
    script = (
        f'source "{LIB.as_posix()}"; '
        f'( {app} ) > "{log.as_posix()}" 2>&1 & pid=$!; '
        f'esperar_boot_isaac "{log.as_posix()}" "$pid" {tentativas} {gap}; rc=$?; '
        'printf "%s\\n%s\\n" "$rc" "$ISAAC_BOOT_MOTIVO"'
    )
    t0 = time.monotonic()
    out = subprocess.run([BASH, "-c", script], capture_output=True, text=True, timeout=60, check=True).stdout.splitlines()
    return int(out[0]), (out[1] if len(out) > 1 else ""), time.monotonic() - t0


def test_boot_pronto_retorna_sucesso(tmp_path):
    rc, motivo, _ = _rodar(tmp_path, 'echo "[sim] carregando"; echo "[px4] aguardando PX4 externo"; sleep 3')
    assert rc == 0 and motivo == ""


def test_saida_fatal_do_app_falha_rapido_com_motivo(tmp_path):
    """Log sintetico do diretorio de GT somente leitura: o app imprime ERRO FATAL e sai com codigo 2."""
    app = 'echo "[ground_truth] ERRO FATAL: nao consegui gravar sessao_atual.json (somente leitura)"; sleep 30'
    rc, motivo, dt = _rodar(tmp_path, app, tentativas=100, gap=0.2)
    assert rc == 1 and "saida fatal" in motivo and "ERRO FATAL" in motivo
    assert dt < 5                                                    # nao espera as 100 tentativas (20 s) nem o app (30 s)


def test_valueerror_de_asset_exclude_e_erro_de_configuracao_sao_fatais(tmp_path):
    rc, motivo, _ = _rodar(tmp_path, 'echo "ValueError: people.asset_exclude: o filtro do IRA excluiria"; sleep 30')
    assert rc == 1 and "asset_exclude" in motivo
    rc, motivo, _ = _rodar(tmp_path, 'echo "[config] ERRO DE CONFIGURACAO: people.seed ausente"; sleep 30')
    assert rc == 1 and "ERRO DE CONFIGURACAO" in motivo


def test_fim_do_processo_sem_linha_fatal_falha_com_o_codigo_de_saida(tmp_path):
    rc, motivo, dt = _rodar(tmp_path, 'echo "[kit] carregando extensoes"; exit 3', tentativas=100, gap=0.2)
    assert rc == 1 and "terminou antes do PLAY" in motivo and "codigo 3" in motivo and "carregando extensoes" in motivo
    assert dt < 5


def test_processo_pronto_e_encerrado_nao_conta_como_aborto(tmp_path):
    rc, _, _ = _rodar(tmp_path, 'echo "aguardando PX4 externo"; exit 0')
    assert rc == 0


def test_tempo_esgotado_quando_nada_acontece(tmp_path):
    rc, motivo, _ = _rodar(tmp_path, "sleep 5", tentativas=3, gap=0.1)
    assert rc == 1 and "tempo esgotado" in motivo


def _rodar_retomada(tmp_path: Path, log_antigo: str, filho: str, abrir_em_s: float = 0.6, preparar: bool = True) -> tuple[int, str]:
    """Reproduz `subir_isaac` na RETOMADA: o log da tentativa anterior ja existe e o filho so abre o log (em
    append) depois de `abrir_em_s` segundos. `preparar` liga o truncamento no pai (`preparar_log_isaac`)."""
    log = tmp_path / "isaac_seed1.log"
    log.write_text(log_antigo, encoding="utf-8")
    script = (
        f'source "{LIB.as_posix()}"; L="{log.as_posix()}"; '
        + ('preparar_log_isaac "$L" || exit 9; ' if preparar else "")
        + f'( sleep {abrir_em_s}; exec >> "$L" 2>&1; {filho} ) & pid=$!; '
        'esperar_boot_isaac "$L" "$pid" 40 0.1; rc=$?; printf "%s\n%s\n" "$rc" "$ISAAC_BOOT_MOTIVO"'
    )
    out = subprocess.run([BASH, "-c", script], capture_output=True, text=True, timeout=60, check=True).stdout.splitlines()
    return int(out[0]), (out[1] if len(out) > 1 else "")


FATAL_ANTIGO = "[ground_truth] ERRO FATAL: tentativa anterior\n"
PRONTO_ANTIGO = "[px4] aguardando PX4 externo\n"


def test_retomada_ignora_erro_fatal_da_tentativa_anterior(tmp_path):
    """Corrida (#64): filho atrasa a abertura do log; log antigo tem erro fatal; boot novo nominal -> sucesso."""
    rc, motivo = _rodar_retomada(tmp_path, FATAL_ANTIGO, 'echo "[px4] aguardando PX4 externo"; sleep 3')
    assert rc == 0 and motivo == ""


def test_retomada_nao_aceita_prontidao_antiga_se_o_filho_sai_com_codigo_2(tmp_path):
    """Log antigo com prontidao + novo launcher que sai com codigo 2 sem escrever nada -> falha, nao sucesso."""
    rc, motivo = _rodar_retomada(tmp_path, PRONTO_ANTIGO, "exit 2")
    assert rc == 1 and "codigo 2" in motivo


def test_sem_truncar_no_pai_a_corrida_reaparece(tmp_path):
    """Controle negativo: sem `preparar_log_isaac` o erro fatal antigo derruba o boot nominal (comportamento de c7d9ef9)."""
    rc, motivo = _rodar_retomada(tmp_path, FATAL_ANTIGO, 'echo "[px4] aguardando PX4 externo"; sleep 3', preparar=False)
    assert rc == 1 and "saida fatal" in motivo


def test_campanha_trunca_no_pai_e_abre_o_log_em_append():
    """O driver usa `preparar_log_isaac` antes do `&` e o filho abre `>>` (nao trunca de novo, atrasado)."""
    campanha = (Path(__file__).resolve().parents[1] / "scripts" / "win" / "campanha.sh").read_text(encoding="utf-8")
    corpo = campanha.split("subir_isaac() {", 1)[1].split("\n}\n", 1)[0]
    assert corpo.index("preparar_log_isaac") < corpo.index("&\n")
    assert '>> "$L"' in corpo and '> "$L"' not in corpo.replace('>> "$L"', "")
