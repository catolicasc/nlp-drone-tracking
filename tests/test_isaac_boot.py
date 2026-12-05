"""Espera do boot do Isaac no driver de campanha (scripts/lib/isaac_boot.sh; issues #59 e #66 do repo pai).

Os marcadores vem de `apps/isaac_app/standalone/boot_markers.py` (`MARCADOR_PRONTO`, `MARCADOR_FATAL`, `fatal()`):
o log sintetico e montado com as constantes do app, nunca com texto copiado.

Sem Isaac: o "app" e um processo bash curto que grava um log sintetico e sai. O driver real nao e executado
(ele derruba kit.exe e a pilha do WSL); so a funcao `esperar_boot_isaac`, que ele usa em `subir_isaac`.
"""

from __future__ import annotations

import shutil
import subprocess
import sys
import time
from pathlib import Path

import pytest

APP = Path(__file__).resolve().parents[1] / "apps" / "isaac_app" / "standalone"
sys.path.insert(0, str(APP))
import boot_markers as bm  # noqa: E402  (fonte do contrato app<->driver, issue #66)

LIB = Path(__file__).resolve().parents[1] / "scripts" / "lib" / "isaac_boot.sh"
BASH = shutil.which("bash")
PRONTO = bm.MARCADOR_PRONTO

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


def test_marcadores_do_shell_sao_os_do_app():
    """A copia shell do contrato nao pode divergir de boot_markers.py (o driver so conhece o texto por ela)."""
    script = f'source "{LIB.as_posix()}"; printf "%s\\n%s\\n" "$ISAAC_BOOT_MARCADOR_PRONTO" "$ISAAC_BOOT_MARCADOR_FATAL"'
    out = subprocess.run([BASH, "-c", script], capture_output=True, text=True, timeout=30, check=True)
    assert out.stdout.splitlines() == [bm.MARCADOR_PRONTO, bm.MARCADOR_FATAL]


def test_boot_pronto_retorna_sucesso(tmp_path):
    rc, motivo, _ = _rodar(tmp_path, f'echo "[sim] carregando"; echo "{PRONTO}"; sleep 3')
    assert rc == 0 and motivo == ""


def test_mensagens_de_px4_ja_nao_sinalizam_pronto(tmp_path):
    """O texto do Pegasus/PX4 deixou de ser o contrato: so o marcador declarado vale."""
    rc, motivo, _ = _rodar(tmp_path, 'echo "[px4] autolaunch desativado: aguardando PX4 externo em udp"; sleep 3',
                           tentativas=3, gap=0.1)
    assert rc == 1 and "tempo esgotado" in motivo


def test_saida_fatal_do_app_falha_rapido_com_motivo(tmp_path):
    """Log sintetico do diretorio de GT somente leitura: o app declara o marcador fatal e sai com codigo 2."""
    app = f'echo "{bm.MARCADOR_FATAL}: [ground_truth] nao consegui gravar sessao_atual.json (somente leitura)"; sleep 30'
    rc, motivo, dt = _rodar(tmp_path, app, tentativas=100, gap=0.2)
    assert rc == 1 and "saida fatal" in motivo and bm.MARCADOR_FATAL in motivo and "somente leitura" in motivo
    assert dt < 5                                                    # nao espera as 100 tentativas (20 s) nem o app (30 s)


def test_fatal_real_do_modulo_e_reconhecido_pelo_driver(tmp_path):
    """Ponta a ponta: `boot_markers.fatal()` (chamado por main.py nos tres caminhos) em processo Python real, lido
    por `esperar_boot_isaac`."""
    py = (f"import sys; sys.path.insert(0, {APP.as_posix()!r}); import boot_markers as b; "
          "b.fatal('people.asset_exclude: colisao')")
    rc, motivo, dt = _rodar(tmp_path, f'"{Path(sys.executable).as_posix()}" -c "{py}"; sleep 30', tentativas=100, gap=0.2)
    assert rc == 1 and "asset_exclude" in motivo and dt < 10


def test_fatal_e_pronto_imprimem_o_marcador(capsys):
    with pytest.raises(SystemExit) as ei:
        bm.fatal("motivo x", codigo=3)
    assert ei.value.code == 3 and capsys.readouterr().out == f"{bm.MARCADOR_FATAL}: motivo x\n"
    with pytest.raises(SystemExit) as ei:
        bm.fatal("padrao")
    assert ei.value.code == 2                                         # codigo padrao dos tres caminhos de main.py
    capsys.readouterr()
    bm.pronto()
    assert capsys.readouterr().out == f"{bm.MARCADOR_PRONTO}\n"


def test_fim_do_processo_sem_linha_fatal_falha_com_o_codigo_de_saida(tmp_path):
    rc, motivo, dt = _rodar(tmp_path, 'echo "[kit] carregando extensoes"; exit 3', tentativas=100, gap=0.2)
    assert rc == 1 and "terminou antes do marcador de pronto" in motivo and "codigo 3" in motivo
    assert "carregando extensoes" in motivo and dt < 5


def test_processo_pronto_e_encerrado_nao_conta_como_aborto(tmp_path):
    rc, _, _ = _rodar(tmp_path, f'echo "{PRONTO}"; exit 0')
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


FATAL_ANTIGO = f"{bm.MARCADOR_FATAL}: tentativa anterior\n"
PRONTO_ANTIGO = f"{PRONTO}\n"


def test_retomada_ignora_erro_fatal_da_tentativa_anterior(tmp_path):
    """Corrida (#64): filho atrasa a abertura do log; log antigo tem erro fatal; boot novo nominal -> sucesso."""
    rc, motivo = _rodar_retomada(tmp_path, FATAL_ANTIGO, f'echo "{PRONTO}"; sleep 3')
    assert rc == 0 and motivo == ""


def test_retomada_nao_aceita_prontidao_antiga_se_o_filho_sai_com_codigo_2(tmp_path):
    """Log antigo com prontidao + novo launcher que sai com codigo 2 sem escrever nada -> falha, nao sucesso."""
    rc, motivo = _rodar_retomada(tmp_path, PRONTO_ANTIGO, "exit 2")
    assert rc == 1 and "codigo 2" in motivo


def test_sem_truncar_no_pai_a_corrida_reaparece(tmp_path):
    """Controle negativo: sem `preparar_log_isaac` o erro fatal antigo derruba o boot nominal (comportamento de c7d9ef9)."""
    rc, motivo = _rodar_retomada(tmp_path, FATAL_ANTIGO, f'echo "{PRONTO}"; sleep 3', preparar=False)
    assert rc == 1 and "saida fatal" in motivo


def test_lancar_em_log_trunca_no_pai_abre_em_append_e_expoe_o_pid(tmp_path):
    """`lancar_em_log` (usado por subir_isaac): o log antigo com erro fatal some no pai, o filho escreve em
    append e `ISAAC_BOOT_PID` serve a `esperar_boot_isaac` (comando sintetico, sem parsear campanha.sh)."""
    log = tmp_path / "isaac_seed1.log"
    log.write_text(FATAL_ANTIGO, encoding="utf-8")
    script = (
        f'source "{LIB.as_posix()}"; L="{log.as_posix()}"; '
        f"lancar_em_log \"$L\" bash -c 'sleep 0.6; echo \"{PRONTO}\"; sleep 3' || exit 9; "
        'esperar_boot_isaac "$L" "$ISAAC_BOOT_PID" 40 0.1; rc=$?; printf "%s\n%s\n" "$rc" "$ISAAC_BOOT_MOTIVO"'
    )
    out = subprocess.run([BASH, "-c", script], capture_output=True, text=True, timeout=60, check=True).stdout.splitlines()
    assert out[0] == "0" and FATAL_ANTIGO.strip() not in log.read_text(encoding="utf-8")


# ------------------------------------------------------------------ caminho_sem_sobrescrever (Emenda 2, #130, rodada 2): evidencia de boot nunca reescrita
def _caminho_novo(caminho: Path, antes: list[str] = ()) -> str:
    script = f'source "{LIB.as_posix()}"; caminho_sem_sobrescrever "{caminho.as_posix()}"'
    return subprocess.run([BASH, "-c", script], capture_output=True, text=True, timeout=30, check=True).stdout


def test_caminho_sem_sobrescrever_devolve_o_proprio_caminho_se_nao_existe(tmp_path):
    alvo = tmp_path / "isaac_seed1.log"
    assert _caminho_novo(alvo) == alvo.as_posix()


@pytest.mark.parametrize("nome", ["isaac_seed1.log", "sim_seed1.yaml", "sem_extensao"])
def test_caminho_sem_sobrescrever_nunca_devolve_um_caminho_que_existe(tmp_path, nome):
    alvo = tmp_path / nome
    alvo.write_text("evidencia\n", encoding="utf-8")
    vistos = {alvo.as_posix()}
    for _ in range(3):                                           # mesmo segundo: o contador desempata
        novo = _caminho_novo(alvo)
        assert novo not in vistos and not Path(novo).exists()
        assert Path(novo).parent == tmp_path and Path(novo).name.startswith(Path(nome).stem if "." in nome else nome)
        if "." in nome:
            assert Path(novo).suffix == alvo.suffix              # a extensao fica (`.log`/`.yaml`: o glob `sim_seed*.yaml` da reconstrucao segue valendo)
        Path(novo).write_text("outra\n", encoding="utf-8")
        vistos.add(novo)
    assert alvo.read_text(encoding="utf-8") == "evidencia\n"



# ------------------------------------------------------------------ criar_arquivo_novo (#130, rodada 3): escolher E criar, atomico; symlink quebrado conta como existente
def _criar(caminho: Path, *, check: bool = True) -> subprocess.CompletedProcess:
    script = f'source "{LIB.as_posix()}"; criar_arquivo_novo "{caminho.as_posix()}"'
    return subprocess.run([BASH, "-c", script], capture_output=True, text=True, timeout=30, check=check)


def test_criar_arquivo_novo_cria_o_proprio_caminho_quando_livre_e_nao_trunca_o_existente(tmp_path):
    alvo = tmp_path / "isaac_seed1.log"
    r = _criar(alvo)
    assert r.stdout == alvo.as_posix() and alvo.is_file() and alvo.stat().st_size == 0
    alvo.write_text("evidencia do boot anterior\n", encoding="utf-8")
    r2 = _criar(alvo)
    assert r2.stdout != alvo.as_posix() and Path(r2.stdout).is_file() and Path(r2.stdout).stat().st_size == 0
    assert alvo.read_text(encoding="utf-8") == "evidencia do boot anterior\n"             # o original intacto


def test_criar_arquivo_novo_em_diretorio_ausente_falha_sem_criar_nada(tmp_path):
    r = _criar(tmp_path / "nao_existe" / "isaac_seed1.log", check=False)
    assert r.returncode == 1 and r.stdout == "" and not (tmp_path / "nao_existe").exists()


def test_criar_arquivo_novo_nao_devolve_um_symlink_quebrado(tmp_path):
    alvo = tmp_path / "isaac_seed1.log"
    try:
        alvo.symlink_to(tmp_path / "alvo_que_nao_existe")
    except (OSError, NotImplementedError):
        pytest.skip("symlink indisponivel neste sistema de arquivos")
    novo = _criar(alvo).stdout
    assert novo != alvo.as_posix() and Path(novo).is_file() and not Path(novo).is_symlink()
    assert not (tmp_path / "alvo_que_nao_existe").exists()                               # nada foi criado atras do symlink


def test_lancamentos_simultaneos_no_mesmo_segundo_recebem_arquivos_distintos_e_nenhum_e_truncado(tmp_path):
    """A corrida do parecer: dois lancamentos no mesmo segundo escolhiam o mesmo nome e o segundo truncava o primeiro."""
    alvo = tmp_path / "isaac_seed1.log"
    alvo.write_text("boot pre-emenda\n", encoding="utf-8")
    script = (f'source "{LIB.as_posix()}"; '
              f'for i in $(seq 1 12); do ( c="$(criar_arquivo_novo "{alvo.as_posix()}")" && echo "dono $i" >> "$c" && echo "$c" >> "{(tmp_path / "caminhos.txt").as_posix()}" ) & done; wait')
    subprocess.run([BASH, "-c", script], capture_output=True, text=True, timeout=60, check=True)
    caminhos = (tmp_path / "caminhos.txt").read_text(encoding="utf-8").split()
    assert len(caminhos) == 12 and len(set(caminhos)) == 12                              # nenhum par recebeu o mesmo arquivo
    donos = sorted(Path(c).read_text(encoding="utf-8").strip() for c in caminhos)
    assert donos == sorted(f"dono {i}" for i in range(1, 13))                              # cada arquivo guarda so o que o seu dono escreveu
    assert alvo.read_text(encoding="utf-8") == "boot pre-emenda\n"


def test_caminho_sem_sobrescrever_trata_symlink_quebrado_como_existente(tmp_path):
    alvo = tmp_path / "sim_seed1.yaml"
    try:
        alvo.symlink_to(tmp_path / "nada")
    except (OSError, NotImplementedError):
        pytest.skip("symlink indisponivel neste sistema de arquivos")
    assert _caminho_novo(alvo) != alvo.as_posix()
