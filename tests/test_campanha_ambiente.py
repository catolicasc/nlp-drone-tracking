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


def test_lvlm_extra_body_so_e_aceito_vazio_e_a_recusa_nao_reproduz_o_valor(tmp_path):
    """Rodada 2 da #122: o parser exportava qualquer valor simples de `LVLM_EXTRA_BODY`; agora so o vazio (o protocolo proibe campo extra no
    corpo). Nenhuma mensagem de erro reproduz o valor (JSON com `model`, segredo colado por engano), nem na linha invalida por aspas/chaves."""
    ok = _exports(_ambiente(tmp_path, "LVLM_EXTRA_BODY=\n"))
    assert ok.returncode == 0 and ok.stdout == "export LVLM_EXTRA_BODY=''; ", ok.stderr
    segredo = "SEGREDO-SINTETICO-0123456789abcdef"
    for linha in (f"LVLM_EXTRA_BODY={segredo}", "LVLM_EXTRA_BODY=gpt-4o", f"LVLM_EXTRA_BODY='{{\"model\": \"{segredo}\"}}'",
                  f'LVLM_EXTRA_BODY={{"model":"{segredo}"}}', f"LVLM_EXTRA_BODY= {segredo}", f"LVLM_EXTRA_BODY={segredo} # c"):
        r = _exports(_ambiente(tmp_path, linha + "\n"))
        assert r.returncode == 1 and r.stdout == "" and "ambiente_campanha" in r.stderr, linha
        assert segredo not in r.stderr and "gpt-4o" not in r.stderr, r.stderr
        assert "LVLM_EXTRA_BODY" in r.stderr and "omitido" in r.stderr, r.stderr
    # qualquer linha invalida (chave desconhecida com aspas/valor) tambem nao imprime o valor
    r = _exports(_ambiente(tmp_path, f"OUTRA='{segredo}'\n"))
    assert r.returncode == 1 and segredo not in r.stderr and "omitido" in r.stderr, r.stderr
    r = _exports(_ambiente(tmp_path, f"sem igual {segredo}\n"))
    assert r.returncode == 1 and segredo not in r.stderr, r.stderr


def test_log_do_driver_nunca_imprime_o_corpo_extra(tmp_path):
    """Segunda barreira: `campanha.sh` registra o ambiente exportado inteiro; um `export LVLM_EXTRA_BODY='...'` nao vazio sai `[omitido]`."""
    segredo = "SEGREDO-SINTETICO-0123456789abcdef"
    arq = tmp_path / "exports.txt"
    arq.write_text(f"export YOLO_MODEL='a.pt'; export LVLM_EXTRA_BODY='{{\"k\":\"{segredo}\"}}'; export YOLO_CONF='0.5'; ", encoding="utf-8")
    r = _bash(f'source "{LIB.as_posix()}"; ambiente_campanha_log_seguro "$(cat "{arq.as_posix()}")"')
    assert r.returncode == 0 and segredo not in r.stdout and "export LVLM_EXTRA_BODY='[omitido]'; " in r.stdout, r.stdout
    assert "export YOLO_MODEL='a.pt'; " in r.stdout and "export YOLO_CONF='0.5'; " in r.stdout        # o resto do log intacto
    arq.write_text("export LVLM_EXTRA_BODY=''; ", encoding="utf-8")
    vazio = _bash(f'source "{LIB.as_posix()}"; ambiente_campanha_log_seguro "$(cat "{arq.as_posix()}")"')
    assert vazio.stdout == "export LVLM_EXTRA_BODY=''; "
    texto = (RAIZ / "scripts" / "win" / "campanha.sh").read_text(encoding="utf-8")
    assert 'ambiente_campanha_log_seguro "${AMB_WSL' in texto and 'log "ambiente: ${AMB_WSL' not in texto, "o log do driver tem de passar pela barreira"


def test_arquivo_inexistente_e_erro(tmp_path):
    r = _exports(tmp_path / "nao_existe.env")
    assert r.returncode == 1 and "inexistente" in r.stderr


# ----------------------------------------------------------------------------------------- precedencia sobre o .env (#118)

# Tudo que o driver exporta ao agente/MAVROS/baseline (ambiente.env + PERCEPTION_MODE por condicao) com um valor "do protocolo"
# e um valor HOSTIL que um `.env` de maquina poderia ter. Mais SCENARIO_PROFILE (nao e lido pelo codigo, mas e o exemplo de variavel
# de campanha do #118) e uma variavel arbitraria.
VARIAVEIS_DO_DRIVER = {
    "PERCEPTION_MODE": ("vlm_only", "hybrid"),
    "MAVROS_USE_SIM_TIME": ("true", "false"),
    "YOLO_CONFIRM_VLM": ("true", "false"),
    "YOLO_MODEL": ("models/c02_yolov8s_person.pt", "yolov8n.pt"),
    "YOLO_IMGSZ": ("960", "640"),
    "YOLO_CONF": ("0.5", "0.25"),
    "YOLO_DEVICE": ("cpu", "cuda:0"),
    "YOLO_TILING": ("", "2x2@0.2"),          # exportado VAZIO = quadro inteiro; o `.env` nao pode liga-lo
    "SCENARIO_PROFILE": ("c02", "c01"),
    "OUTRA_VARIAVEL_QUALQUER": ("do_chamador", "do_env"),
}
PREFIXOS_LIDOS = "|".join(sorted(VARIAVEIS_DO_DRIVER)) + "|LVLM_API_KEY|SO_DO_ENV"


def _carregar_dotenv(tmp_path: Path, dotenv: str, antes: str = "", set_u: bool = True) -> dict[str, str]:
    (tmp_path / ".env").write_text(dotenv, encoding="utf-8")
    script = (f'{"set -u; " if set_u else ""}export PROJECT_ROOT="{tmp_path.as_posix()}"; {antes} source "{ENV_SH.as_posix()}"; '
              f'v2_load_dotenv; env | grep -E "^({PREFIXOS_LIDOS})=" | sort')
    r = _bash(script)
    assert r.returncode == 0, r.stderr
    return dict(l.split("=", 1) for l in r.stdout.splitlines())


def _bash_exports(variaveis: dict[str, str]) -> str:
    return "".join(f"export {k}='{v}'; " for k, v in variaveis.items())


def _dotenv_hostil() -> str:
    return "".join(f"{k}={hostil}\n" for k, (_, hostil) in VARIAVEIS_DO_DRIVER.items())


@pytest.mark.parametrize("nome", sorted(VARIAVEIS_DO_DRIVER))
def test_variavel_exportada_nunca_e_sobrescrita_pelo_dotenv(tmp_path, nome):
    """Regra geral do #118, uma variavel por vez: o `.env` traz o valor hostil, o chamador exportou o do protocolo."""
    protocolo, hostil = VARIAVEIS_DO_DRIVER[nome]
    got = _carregar_dotenv(tmp_path, f"{nome}={hostil}\n", antes=_bash_exports({nome: protocolo}))
    assert got == {nome: protocolo}


def test_todas_as_variaveis_do_driver_juntas_prevalecem_sobre_um_dotenv_hostil(tmp_path):
    got = _carregar_dotenv(tmp_path, _dotenv_hostil(), antes=_bash_exports({k: v[0] for k, v in VARIAVEIS_DO_DRIVER.items()}))
    assert got == {k: v[0] for k, v in VARIAVEIS_DO_DRIVER.items()}


def test_export_vazio_do_chamador_prevalece_e_nao_conta_como_ausente(tmp_path):
    """`export YOLO_TILING=` (quadro inteiro) e uma escolha do driver: o `.env` com tiling nao a desfaz (a sonda do Codex, #116)."""
    got = _carregar_dotenv(tmp_path, "YOLO_TILING=2x2@0.2\n", antes="export YOLO_TILING=;")
    assert got == {"YOLO_TILING": ""}


def test_sem_export_do_chamador_o_dotenv_vale(tmp_path):
    """Caso inverso: nada exportado, o `.env` preenche tudo (c01, uso interativo, segredos)."""
    got = _carregar_dotenv(tmp_path, _dotenv_hostil() + "LVLM_API_KEY=segredo\r\nSO_DO_ENV=1\n")
    assert got == {**{k: v[1] for k, v in VARIAVEIS_DO_DRIVER.items()}, "LVLM_API_KEY": "segredo", "SO_DO_ENV": "1"}


def test_dotenv_so_preenche_o_que_falta_e_o_segredo_vem_dele(tmp_path):
    got = _carregar_dotenv(tmp_path, "YOLO_MODEL=yolov8n.pt\nYOLO_CONF=0.35\nLVLM_API_KEY=segredo\n",
                           antes="export YOLO_MODEL=models/c02.pt YOLO_IMGSZ=960;")
    assert got == {"YOLO_MODEL": "models/c02.pt", "YOLO_IMGSZ": "960", "YOLO_CONF": "0.35", "LVLM_API_KEY": "segredo"}


def test_variavel_de_shell_nao_exportada_nao_prevalece(tmp_path):
    """So conta o que esta EXPORTADO (o que um processo filho herda); uma variavel local do shell nao e do chamador."""
    got = _carregar_dotenv(tmp_path, "OUTRA_VARIAVEL_QUALQUER=do_env\n", antes="OUTRA_VARIAVEL_QUALQUER=local;")
    assert got == {"OUTRA_VARIAVEL_QUALQUER": "do_env"}


def test_valor_exportado_com_espacos_e_aspas_volta_intacto(tmp_path):
    got = _carregar_dotenv(tmp_path, "SO_DO_ENV=x\nOUTRA_VARIAVEL_QUALQUER=y\n", antes="export OUTRA_VARIAVEL_QUALQUER=\"a b 'c' \\$d\";")
    assert got == {"OUTRA_VARIAVEL_QUALQUER": "a b 'c' $d", "SO_DO_ENV": "x"}


def test_dotenv_ausente_nao_falha(tmp_path):
    r = _bash(f'set -eu; export PROJECT_ROOT="{tmp_path.as_posix()}"; source "{ENV_SH.as_posix()}"; v2_load_dotenv; echo ok')
    assert r.returncode == 0 and r.stdout.strip() == "ok"


def test_dotenv_que_tenta_mudar_variavel_somente_leitura_nao_derruba_o_carregamento(tmp_path):
    (tmp_path / ".env").write_text("SO_DO_ENV=1\n", encoding="utf-8")
    r = _bash(f'set -eu; export PROJECT_ROOT="{tmp_path.as_posix()}"; source "{ENV_SH.as_posix()}"; v2_load_dotenv; echo "$SO_DO_ENV"')
    assert r.returncode == 0 and r.stdout.strip() == "1"


# ------------------------------------------- ambiente efetivo da campanha: ambiente.env + driver + `.env` hostil (#118)

CONDICAO_PARA_MODO = {"hibrido": "hybrid", "yolo_only": "yolo_only", "vlm_only": "vlm_only", "varredura_fixa": "yolo_only"}
DOTENV_HOSTIL_C02 = (
    "YOLO_TILING=2x2@0.2\nPERCEPTION_MODE=hybrid\nMAVROS_USE_SIM_TIME=false\nYOLO_CONFIRM_VLM=false\n"
    "YOLO_MODEL=yolov8n.pt\nYOLO_IMGSZ=640\nYOLO_CONF=0.25\nYOLO_DEVICE=cuda:0\nSCENARIO_PROFILE=c01\nLVLM_API_KEY=segredo\n")
# o que o protocolo da c02 fixa (§0/§2) para toda condicao, menos PERCEPTION_MODE (por condicao, no driver)
AMBIENTE_C02_ESPERADO = {
    "YOLO_MODEL": "models/c02_yolov8s_person.pt", "YOLO_IMGSZ": "960", "YOLO_CONF": "0.5", "YOLO_DEVICE": "cpu", "YOLO_TILING": "",
    "YOLO_CONFIRM_VLM": "true", "MAVROS_USE_SIM_TIME": "true",
}


def test_driver_mapeia_cada_condicao_para_o_modo_de_percepcao_do_protocolo():
    """`rodar_condicao` de scripts/win/campanha.sh: o export inline `PERCEPTION_MODE=$modo` sai deste `case`."""
    texto = (RAIZ / "scripts" / "win" / "campanha.sh").read_text(encoding="utf-8")
    case = re.search(r'case "\$cond" in (.*?) esac', texto, re.S).group(1)
    achado = dict(re.findall(r"(\w+)\) modo=(\w+) ;;", case))
    assert achado == {"hibrido": "hybrid", "yolo_only": "yolo_only", "vlm_only": "vlm_only", "varredura_fixa": "yolo_only"} == CONDICAO_PARA_MODO
    assert 'PERCEPTION_MODE=$modo nohup setsid ./scripts/v2_agent.sh' in texto
    baseline = (RAIZ / "scripts" / "v2_baseline.sh").read_text(encoding="utf-8")
    assert baseline.index("v2_load_dotenv") < baseline.index("export PERCEPTION_MODE=yolo_only")   # a varredura fixa fixa o modo DEPOIS do .env


def _ambiente_efetivo(tmp_path: Path, dotenv: str, modo: str) -> dict[str, str]:
    """Reproduz o que o driver faz ao lancar o agente no WSL: `ambiente_campanha_exports` do ambiente.env da c02, `PERCEPTION_MODE=$modo`
    inline, e o script le o `.env` com `v2_load_dotenv`. Devolve o ambiente que o processo do agente enxerga."""
    (tmp_path / ".env").write_text(dotenv, encoding="utf-8")
    nomes = "|".join(list(AMBIENTE_C02_ESPERADO) + ["PERCEPTION_MODE", "SCENARIO_PROFILE", "LVLM_API_KEY"])
    script = (f'source "{LIB.as_posix()}"; eval "$(ambiente_campanha_exports "{(C02 / "ambiente.env").as_posix()}")"; '
              f'PERCEPTION_MODE={modo} bash -c \'export PROJECT_ROOT="{tmp_path.as_posix()}"; source "{ENV_SH.as_posix()}"; '
              f'v2_load_dotenv; env | grep -E "^({nomes})="\' | sort')
    r = _bash(script)
    assert r.returncode == 0, r.stderr
    return dict(l.split("=", 1) for l in r.stdout.splitlines())


@pytest.mark.parametrize("condicao", sorted(CONDICAO_PARA_MODO))
def test_ambiente_efetivo_da_c02_e_o_do_protocolo_mesmo_com_dotenv_hostil(tmp_path, condicao):
    efetivo = _ambiente_efetivo(tmp_path, DOTENV_HOSTIL_C02, CONDICAO_PARA_MODO[condicao])
    assert efetivo.pop("LVLM_API_KEY") == "segredo"                       # o .env continua dando o que o protocolo nao fixa
    assert efetivo.pop("SCENARIO_PROFILE") == "c01"                       # nao e do driver (o perfil vai pelo sim.yaml): o .env vale
    assert efetivo == {**AMBIENTE_C02_ESPERADO, "PERCEPTION_MODE": CONDICAO_PARA_MODO[condicao]}


def test_ambiente_da_c02_exporta_explicitamente_tiling_vazio_e_confirmacao_do_hibrido():
    r = _bash(f'source "{LIB.as_posix()}"; ambiente_campanha_exports "{(C02 / "ambiente.env").as_posix()}"')
    assert r.returncode == 0, r.stderr
    assert "export YOLO_TILING=''; " in r.stdout and "export YOLO_CONFIRM_VLM='true'; " in r.stdout
    assert "export MAVROS_USE_SIM_TIME='true'; " in r.stdout
    assert "PERCEPTION_MODE" not in r.stdout, "o modo e por condicao: quem o exporta e o driver, nao o arquivo congelado"


def test_ambiente_env_recusa_perception_mode_no_arquivo(tmp_path):
    r = _exports(_ambiente(tmp_path, "PERCEPTION_MODE=hybrid\n"))
    assert r.returncode == 1 and "chave nao permitida" in r.stderr


# ------------------------------------------- VLM primario e fallback do protocolo, mesmo com `.env` hostil (errata 5, #121)

sys.path.insert(0, str(RAIZ / "ros2_ws" / "src" / "v2_vlm_drone"))
from v2_vlm_drone.vlm_client import VlmClient  # noqa: E402

VLM_PRIMARIO = "gemini-2.5-flash"                                    # protocolo §0 "Modelo VLM"
VLM_FALLBACK = "glm-4.6v"                                            # fallback declarado desde a EMENDA 1 (#124; antes: gpt-5-mini)
VLM_BASE_PRIMARIO = "https://generativelanguage.googleapis.com/v1beta/openai"
VLM_BASE_FALLBACK = "https://api.z.ai/api/paas/v4"                       # Z.ai, API OpenAI-compativel
VARIAVEIS_VLM = ("LVLM_MODEL", "LVLM_API_BASE", "OPENAI_MODEL", "OPENAI_API_BASE", "LVLM_FALLBACKS", "LVLM_EXTRA_BODY", "LVLM_API_KEY",
                 "LVLM_API_KEYS_EXTRA", "OPENAI_API_KEY", "MINHA_CHAVE_RESERVA")
# Um `.env` de maquina que troca o primario, o fallback e a URL, e traz um fallback em JSON com outro modelo. Chaves SINTETICAS.
DOTENV_VLM_HOSTIL = (
    "LVLM_MODEL=gpt-4o-mini\n"
    "LVLM_API_BASE=https://api.openai.com/v1\n"
    "OPENAI_MODEL=gpt-4o\n"
    "OPENAI_API_BASE=https://hostil.example/v1\n"
    'LVLM_FALLBACKS=\'[{"api_base":"https://hostil.example/v1","model":"gpt-4o","api_key_env":"MINHA_CHAVE_RESERVA"}]\'\n'
    "LVLM_API_KEY=chave-sintetica-primaria\n"
    "OPENAI_API_KEY=chave-sintetica-reserva\n"
    "MINHA_CHAVE_RESERVA=chave-sintetica-json\n"
)


def _vlm_do_ambiente(tmp_path: Path, monkeypatch, dotenv: str, com_ambiente_env: bool = True) -> VlmClient:
    """Faz o que o driver faz no WSL (exports de `ambiente.env` + `v2_load_dotenv` do `.env`), le as variaveis do VLM que o processo do agente
    enxerga e monta o cliente real (`VlmClient.from_env`, sem HTTP). `com_ambiente_env=False` e a contraprova (c01 / uso interativo)."""
    (tmp_path / ".env").write_text(dotenv, encoding="utf-8")
    exports = f'eval "$(ambiente_campanha_exports "{(C02 / "ambiente.env").as_posix()}")"; ' if com_ambiente_env else ""
    nomes = "|".join(VARIAVEIS_VLM)
    r = _bash(f'source "{LIB.as_posix()}"; {exports}bash -c \'export PROJECT_ROOT="{tmp_path.as_posix()}"; source "{ENV_SH.as_posix()}"; '
              f'v2_load_dotenv; env | grep -E "^({nomes})="\'')
    assert r.returncode == 0, r.stderr
    efetivo = dict(l.split("=", 1) for l in r.stdout.splitlines())
    for nome in VARIAVEIS_VLM:
        monkeypatch.delenv(nome, raising=False)
    for nome, valor in efetivo.items():
        monkeypatch.setenv(nome, valor)
    return VlmClient.from_env()


def test_ambiente_da_c02_fixa_so_modelos_e_urls_do_vlm_sem_segredo():
    assert _par("LVLM_MODEL") == VLM_PRIMARIO and _par("OPENAI_MODEL") == VLM_FALLBACK
    assert _par("LVLM_API_BASE") == VLM_BASE_PRIMARIO and _par("OPENAI_API_BASE") == VLM_BASE_FALLBACK
    texto = (C02 / "ambiente.env").read_text(encoding="utf-8")
    assert re.search(r"^LVLM_FALLBACKS=$", texto, re.M), "o fallback em JSON tem de estar explicitamente desligado (export vazio)"
    assert re.search(r"^LVLM_EXTRA_BODY=$", texto, re.M), "o JSON extra do corpo tem de estar explicitamente desligado (export vazio; errata 7, #122)"
    assert _par("LVLM_EXTRA_BODY") == ""
    allow = _bash(f'source "{LIB.as_posix()}"; echo "$AMBIENTE_CAMPANHA_CHAVES_WSL"').stdout.split()
    assert "LVLM_EXTRA_BODY" in allow, "sem a chave na allowlist o export vazio nao chegaria ao WSL"
    ativas = [linha for linha in texto.splitlines() if linha and not linha.startswith("#")]
    # guarda de segredos (rodada 2 da #122): `EXTRA` volta ao padrao (LVLM_API_KEYS_EXTRA, LVLM_EXTRA_BODY...) e a UNICA excecao e a linha EXATA
    # `LVLM_EXTRA_BODY=` (vazia); qualquer valor, aspas ou espaco depois do `=` reprova
    ativas = [linha for linha in ativas if linha != "LVLM_EXTRA_BODY="]
    assert not [linha for linha in ativas if re.match(r"^\w*(KEY|KEYS|EXTRA|TOKEN|SECRET)\w*=", linha)], "chave de API em arquivo versionado"


# `.env` que tenta trocar o modelo do CORPO por LVLM_EXTRA_BODY (errata 7, #122). Chave SINTETICA.
DOTENV_EXTRA_BODY_HOSTIL = (
    "LVLM_API_KEY=chave-sintetica\n"
    'LVLM_EXTRA_BODY=\'{"model": "gpt-4o", "temperature": 0}\'\n'
)


def test_dotenv_com_lvlm_extra_body_hostil_nao_vale_com_o_ambiente_env_da_c02_122(tmp_path, monkeypatch):
    """O `LVLM_EXTRA_BODY=` vazio do `ambiente.env` (exportado antes do `.env`) vence o JSON do `.env`: o corpo da requisicao sai so
    com o modelo do protocolo e o manifest (`describe`) registra o mesmo modelo, sem `extra_body`."""
    c = _vlm_do_ambiente(tmp_path, monkeypatch, DOTENV_EXTRA_BODY_HOSTIL)
    assert c.config.extra_body is None
    d = c.describe()[0]
    assert d["model"] == d["model_corpo"] == VLM_PRIMARIO and d["extra_body_chaves"] == []


def test_sem_o_ambiente_env_o_extra_body_hostil_e_recusado_com_erro_explicito_122(tmp_path, monkeypatch):
    """Contraprova: sem o arquivo congelado, o `.env` chegaria ao cliente; a recusa de `model` no `extra_body` e a 2a barreira."""
    with pytest.raises(Exception, match="LVLM_EXTRA_BODY nao pode conter a chave 'model'"):
        _vlm_do_ambiente(tmp_path, monkeypatch, DOTENV_EXTRA_BODY_HOSTIL, com_ambiente_env=False)


def test_cliente_efetivo_usa_o_vlm_do_protocolo_mesmo_com_dotenv_hostil(tmp_path, monkeypatch):
    c = _vlm_do_ambiente(tmp_path, monkeypatch, DOTENV_VLM_HOSTIL)
    d = c.describe()
    assert [{k: x[k] for k in ("nome", "api_base", "model", "chaves", "model_corpo", "extra_body_chaves")} for x in d] == [
        {"nome": "primary", "api_base": VLM_BASE_PRIMARIO, "model": VLM_PRIMARIO, "chaves": 1, "model_corpo": VLM_PRIMARIO, "extra_body_chaves": []},
        {"nome": "fallback_0", "api_base": VLM_BASE_FALLBACK, "model": VLM_FALLBACK, "chaves": 1, "model_corpo": VLM_FALLBACK, "extra_body_chaves": []},
    ]
    assert c.model == VLM_PRIMARIO
    # as chaves vieram do `.env` (o arquivo versionado nao as tem): sao as sinteticas do .env hostil
    assert c._backends[0].api_keys == ("chave-sintetica-primaria",) and c._backends[1].api_keys == ("chave-sintetica-reserva",)


def test_emenda_1_o_fallback_e_o_glm_da_zai_e_o_validador_do_pai_usa_o_mesmo_modelo():
    """O modelo do `ambiente.env` e o fallback do validador (`FALLBACK_C02`, repo pai) sao o mesmo; a vigencia do validador esta no protocolo."""
    assert _par("OPENAI_MODEL") == "glm-4.6v" and _par("OPENAI_API_BASE") == "https://api.z.ai/api/paas/v4" and _par("LVLM_FALLBACKS") == ""
    agregador = RAIZ.parent / ".zcode" / "skills" / "analise-resultados" / "scripts" / "agregar_runs.py"
    if not agregador.exists():                                    # tracking isolado (sem o repo pai): nada a cruzar
        pytest.skip("repo pai ausente")
    codigo = agregador.read_text(encoding="utf-8")
    assert re.search(r'^FALLBACK_C02 = "glm-4\.6v"', codigo, re.M)
    vigencia = re.search(r'^EMENDA1_VIGENCIA = "([^"]+)"', codigo, re.M).group(1)
    assert vigencia in (C02 / "protocolo.md").read_text(encoding="utf-8"), "a vigencia do validador nao esta no protocolo"


def test_dotenv_com_fallback_em_json_hostil_nao_cria_fallback_nem_troca_o_primario(tmp_path, monkeypatch):
    c = _vlm_do_ambiente(tmp_path, monkeypatch, "LVLM_MODEL=gpt-4o-mini\nLVLM_API_KEY=chave-sintetica\n"
                         'LVLM_FALLBACKS=\'[{"model":"gpt-4o","api_key":"outra-sintetica"}]\'\n')
    assert [(b["nome"], b["model"]) for b in c.describe()] == [("primary", VLM_PRIMARIO)]   # LVLM_FALLBACKS vazio vence o JSON do .env


@pytest.mark.parametrize("linha_extra,esperado", [
    ("LVLM_API_KEYS_EXTRA=chave-sintetica-b,chave-sintetica-c\n", 3),            # o formato documentado: separadas por virgula
    ('LVLM_API_KEYS_EXTRA="chave-sintetica-b,chave-sintetica-c"\n', 3),          # entre aspas (o shell as tira ao carregar)
    ('LVLM_API_KEYS_EXTRA="chave-sintetica-b, chave-sintetica-c ,,chave-sintetica-a"\n', 3),   # ENTRE ASPAS (o .env e `source`ado: sem aspas, `k2, k3` perderia as extras); espacos, vazios e a duplicata da principal
    ("LVLM_API_KEYS_EXTRA=chave-sintetica-b\r\nOPENAI_API_KEY=x\r\n", 2),     # .env com CRLF (Windows)
    ('LVLM_API_KEYS_EXTRA=""\n', 1),                                             # o `.env` da c02: definida mas VAZIA = pool de 1 chave
    ("", 1),                                                                     # ausente
])
@pytest.mark.parametrize("com_ambiente_env", [True, False])
def test_dotenv_com_chaves_extras_forma_o_pool_do_primario_pelo_caminho_do_driver_123(tmp_path, monkeypatch, linha_extra, esperado, com_ambiente_env):
    """#123: o pool do primario tem 1 chave + as de `LVLM_API_KEYS_EXTRA`; a cadeia `ambiente.env` + `v2_load_dotenv` + `from_env` do driver
    nao perde as extras (a causa dos 'chaves: 1' dos manifests da c02 foi o `.env` com a variavel vazia, nao o repasse)."""
    c = _vlm_do_ambiente(tmp_path, monkeypatch, "LVLM_API_KEY=chave-sintetica-a\n" + linha_extra, com_ambiente_env=com_ambiente_env)
    assert c.describe()[0]["nome"] == "primary" and c.describe()[0]["chaves"] == esperado
    assert c._backends[0].api_keys[0] == "chave-sintetica-a"


def test_sem_o_ambiente_env_o_dotenv_hostil_vale_contraprova(tmp_path, monkeypatch):
    """Sem o arquivo congelado (c01, uso interativo) o `.env` escolhe o modelo: e exatamente o furo da #121."""
    c = _vlm_do_ambiente(tmp_path, monkeypatch, DOTENV_VLM_HOSTIL, com_ambiente_env=False)
    assert c.model == "gpt-4o-mini"
    assert [b["model"] for b in c.describe()] == ["gpt-4o-mini", "gpt-4o", "gpt-4o"]    # primario, fallback JSON e fallback OPENAI_*

# --------------------------------------- cadeia real: scripts do agente e do MAVROS com `ros2` falso (parametros efetivos) (#118)

SCRIPTS_CADEIA = ("v2_agent.sh", "v2_start_mavros.sh", "run_mavros_px4.sh")


def _arvore_cadeia(tmp_path: Path) -> Path:
    """Copia dos scripts reais (env.sh, v2_agent.sh, v2_start_mavros.sh, run_mavros_px4.sh) com `v2_source_ros` neutro e um `ros2` falso
    que imprime os argumentos e as variaveis que o processo final enxerga. `ros2_ws` e `config` sao links para os reais."""
    raiz = tmp_path / "trk"
    (raiz / "scripts" / "lib").mkdir(parents=True)
    for rel in ("scripts/lib/env.sh", "scripts/lib/yolo_env.sh", "scripts/lib/simcfg.py", *(f"scripts/{s}" for s in SCRIPTS_CADEIA)):
        shutil.copy(RAIZ / rel, raiz / rel)
    with (raiz / "scripts" / "lib" / "env.sh").open("a", encoding="utf-8", newline="\n") as f:
        f.write("\nv2_source_ros() { :; }\nv2_print_clock_status() { :; }\n")   # sem ROS: o foco e a precedencia do .env
    (raiz / "ros2_ws").symlink_to(RAIZ / "ros2_ws")
    (raiz / "config").symlink_to(RAIZ / "config")
    bin_ = tmp_path / "bin"
    bin_.mkdir()
    ros2 = bin_ / "ros2"
    ros2.write_text('#!/usr/bin/env bash\n'
                    'case "$1" in pkg) exit 0 ;; topic) exit 1 ;; esac\n'
                    'echo "ARGS=$*"; for n in PERCEPTION_MODE MAVROS_USE_SIM_TIME YOLO_CONFIRM_VLM YOLO_MODEL YOLO_IMGSZ YOLO_CONF YOLO_DEVICE '
                    'YOLO_TILING; do echo "$n=${!n-<ausente>}"; done\n', encoding="utf-8")
    ros2.chmod(0o755)
    return raiz


def _rodar_script(raiz: Path, tmp_path: Path, script: str, modo: str | None) -> dict[str, str]:
    exports = _bash(f'source "{LIB.as_posix()}"; ambiente_campanha_exports "{(C02 / "ambiente.env").as_posix()}"').stdout
    inline = f"PERCEPTION_MODE={modo} " if modo else ""
    r = _bash(f'PATH="{tmp_path.as_posix()}/bin:$PATH" GEOGRAPHICLIB_DATA=/x; {exports} {inline}bash scripts/{script}', cwd=raiz)
    assert r.returncode == 0, r.stdout + r.stderr
    return dict(l.split("=", 1) for l in r.stdout.splitlines() if re.match(r"^[A-Z_]+=", l))


@pytest.mark.skipif(sys.platform == "win32", reason="cadeia dos scripts do WSL (bash + python3 + PyYAML); no Windows so no WSL")
@pytest.mark.parametrize("condicao", ["hibrido", "yolo_only", "vlm_only"])
def test_agente_recebe_o_modo_e_o_detector_do_protocolo_apesar_do_dotenv(tmp_path, condicao):
    pytest.importorskip("yaml")
    raiz = _arvore_cadeia(tmp_path)
    (raiz / ".env").write_text(DOTENV_HOSTIL_C02, encoding="utf-8")
    saida = _rodar_script(raiz, tmp_path, "v2_agent.sh", CONDICAO_PARA_MODO[condicao])
    assert {k: saida[k] for k in AMBIENTE_C02_ESPERADO} == AMBIENTE_C02_ESPERADO
    assert saida["PERCEPTION_MODE"] == CONDICAO_PARA_MODO[condicao]


@pytest.mark.skipif(sys.platform == "win32", reason="cadeia dos scripts do WSL")
def test_mavros_sobe_com_use_sim_time_true_apesar_do_dotenv(tmp_path):
    raiz = _arvore_cadeia(tmp_path)
    (raiz / ".env").write_text(DOTENV_HOSTIL_C02, encoding="utf-8")
    r = _bash(f'PATH="{tmp_path.as_posix()}/bin:$PATH" GEOGRAPHICLIB_DATA=/x; export MAVROS_USE_SIM_TIME=true; bash scripts/v2_start_mavros.sh',
              cwd=raiz)
    assert r.returncode == 0, r.stdout + r.stderr
    assert "use_sim_time:=true" in r.stdout and "use_sim_time:=false" not in r.stdout
    # contraprova: sem o export do driver o .env vale (comportamento da c01 e do uso interativo)
    r = _bash(f'PATH="{tmp_path.as_posix()}/bin:$PATH" GEOGRAPHICLIB_DATA=/x; bash scripts/v2_start_mavros.sh', cwd=raiz)
    assert r.returncode == 0, r.stdout + r.stderr
    assert "use_sim_time:=false" in r.stdout


# ------------------------------------------------------------------------------- ambiente.env da c02 x pesos x protocolo

def _par(chave: str) -> str:
    r = _bash(f'source "{LIB.as_posix()}"; ambiente_campanha_valor "{(C02 / "ambiente.env").as_posix()}" {chave}')
    assert r.returncode == 0, r.stderr
    return r.stdout


def test_ambiente_da_c02_vale_para_o_detector_escolhido_na_113():
    assert _par("YOLO_MODEL") == "models/c02_yolov8s_person.pt"
    assert _par("YOLO_IMGSZ") == "960" and _par("YOLO_CONF") == "0.5" and _par("YOLO_TILING") == ""
    assert _par("YOLO_CONFIRM_VLM") == "true"
    assert re.search(r"^YOLO_TILING=$", (C02 / "ambiente.env").read_text(encoding="utf-8"), re.M), "o tiling desligado tem de ser EXPLICITO (#118)"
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
    assert "**Errata 2**" in texto and "export do driver > `ambiente.env` > `.env`" in texto and "YOLO_TILING=" in texto   # #118
    assert "**Errata 5**" in texto and "LVLM_MODEL=gemini-2.5-flash" in texto and "OPENAI_MODEL=gpt-5-mini" in texto   # #121 (texto historico da errata)
    assert "**Emenda 1**" in texto and "OPENAI_MODEL=glm-4.6v" in texto and "https://api.z.ai/api/paas/v4" in texto   # #124
    assert re.search(r"\| Modelo VLM \|[^\n]*`glm-4\.6v`[^\n]*Emenda 1", texto),"§0 'Modelo VLM' sem o fallback novo e a emenda"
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
        assert "export YOLO_TILING=''" in log and "export YOLO_CONFIRM_VLM='true'" in log      # explicitos (#118)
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
