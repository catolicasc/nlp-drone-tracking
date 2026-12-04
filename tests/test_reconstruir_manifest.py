"""scripts/reconstruir_manifest.py: refaz o manifest.json de uma run a partir de status.log + GT + pose (issue #62).

Os dados sao a c01 run_011_3 REAL (VLM devolveu HTTP 503 e a run saiu valida=true) copiada em
tests/fixtures/c01_run_011_3; o teste trabalha numa copia em tmp_path e nunca toca em runs/.
"""

from __future__ import annotations

import json
import shutil
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))

import reconstruir_manifest as rec  # noqa: E402

sys.path.insert(0, str(ROOT / "ros2_ws" / "src" / "v2_vlm_drone"))
from v2_vlm_drone import run_manifest as rm  # noqa: E402

FIXTURE = ROOT / "tests" / "fixtures" / "c01_run_011_3"


@pytest.fixture()
def run(tmp_path) -> Path:
    destino = tmp_path / "c01_deslizamento" / "run_011_3"
    shutil.copytree(FIXTURE, destino)
    return destino


def test_run_011_3_reconstruida_sai_invalida_por_infra_do_vlm(run):
    antes = json.loads((run / "manifest.json").read_text(encoding="utf-8"))
    assert antes["valida"] is True and antes["vlm"]["erros"] == {"http_503": 1}  # o defeito que a #62 corrige
    m = rec.reconstruir(run)
    assert m["valida"] is False
    assert m["motivo_invalida"] == "infra: vlm indisponivel (http_503)"
    assert m["resultado"]["sucesso"] is False and m["resultado"]["termino"] == "erro"


def test_reconstrucao_preserva_o_que_o_status_log_e_o_gt_determinam(run):
    antes = json.loads((run / "manifest.json").read_text(encoding="utf-8"))
    m = rec.reconstruir(run)
    for chave in ("run", "campanha", "seed", "mission_id", "condicao", "commit_tracking", "tarefa", "inicio", "fim"):
        assert m[chave] == antes[chave], chave
    for chave in ("passos", "termino", "t_missao_s", "t_missao_sim_s", "t_primeira_deteccao_s", "t_primeira_verdadeira_s",
                  "criterio_tempo", "t_primeira_deteccao_parede_s"):
        assert m["resultado"][chave] == antes["resultado"][chave], chave
    # a reconstrucao pelo status.log acrescenta as chaves de pareamento (#86) nas confirmacoes do manifest antigo
    novas = ("mission_id", "frame_t_wall", "frame_t_sim", "evidencia")
    assert all(k in c for c in m["deteccao"]["confirmacoes"] for k in novas)
    assert {c["mission_id"] for c in m["deteccao"]["confirmacoes"]} == {antes["mission_id"]}
    sem_novas = {**m["deteccao"], "confirmacoes": [{k: v for k, v in c.items() if k not in novas}
                                                   for c in m["deteccao"]["confirmacoes"]]}
    assert sem_novas == antes["deteccao"] and m["vlm"] == antes["vlm"] and m["tools"] == antes["tools"]
    assert m["trajetoria"] == antes["trajetoria"] and m["seguranca"] == antes["seguranca"]
    assert m["config"]["tempo_base"] == antes["config"]["tempo_base"] and m["config"]["clock"] == antes["config"]["clock"]
    assert m["config"]["reconstrucao"]["clock_de"] == "manifest_anterior"


def test_gravar_faz_backup_do_manifest_anterior_uma_vez(run):
    original = (run / "manifest.json").read_text(encoding="utf-8")
    assert rec.main([str(run)]) == 0
    assert (run / rec.BACKUP).read_text(encoding="utf-8") == original
    novo = json.loads((run / "manifest.json").read_text(encoding="utf-8"))
    assert novo["valida"] is False
    assert rec.main([str(run)]) == 0  # 2a vez nao sobrescreve o backup com o manifest ja reconstruido
    assert (run / rec.BACKUP).read_text(encoding="utf-8") == original


def test_dry_run_e_saida_nao_alteram_a_run(run, tmp_path, capsys):
    original = (run / "manifest.json").read_text(encoding="utf-8")
    assert rec.main([str(run), "--dry-run"]) == 0
    assert json.loads(capsys.readouterr().out)["valida"] is False
    assert (run / "manifest.json").read_text(encoding="utf-8") == original and not (run / rec.BACKUP).exists()
    saida = tmp_path / "m.json"
    assert rec.main([str(run), "--saida", str(saida)]) == 0
    assert json.loads(saida.read_text(encoding="utf-8"))["valida"] is False
    assert (run / "manifest.json").read_text(encoding="utf-8") == original


def test_sem_manifest_anterior_reconstroi_do_started_e_declara_clock_sem_telemetria(run):
    (run / "manifest.json").unlink()
    m = rec.reconstruir(run, condicao="vlm_only")
    assert m["run"] == "run_011_3" and m["campanha"] == "c01_deslizamento" and m["seed"] == 3 and m["condicao"] == "vlm_only"
    assert m["valida"] is False and m["motivo_invalida"].startswith("infra: vlm indisponivel")
    assert m["config"]["reconstrucao"]["config_de"] == "started"
    assert m["config"]["reconstrucao"]["clock_de"] == "sem_telemetria"
    assert m["config"]["vlm_pool"][0]["nome"] == "primary"  # vem do `started`


def test_sem_manifest_anterior_a_condicao_nao_e_adivinhada(run, capsys):
    (run / "manifest.json").unlink()
    with pytest.raises(rec.ReconstrucaoErro, match="condicao desconhecida"):
        rec.reconstruir(run)
    assert rec.main([str(run), "--dry-run"]) == 1 and "condicao desconhecida" in capsys.readouterr().err
    assert rec.main([str(run), "--dry-run", "--condicao", "vlm_only"]) == 0


def test_motivo_de_gt_do_manifest_anterior_nao_se_perde_na_reconstrucao(run):
    antes = json.loads((run / "manifest.json").read_text(encoding="utf-8"))
    antes["motivo_invalida"] = "ground_truth: sessao desatualizada (session_id diferente)"
    antes["valida"] = False
    (run / "manifest.json").write_text(json.dumps(antes), encoding="utf-8")
    m = rec.reconstruir(run)
    assert m["valida"] is False and "ground_truth: sessao desatualizada (session_id diferente)" in m["motivo_invalida"]


def test_status_log_truncado_falha_com_erro_claro(run, capsys):
    linhas = (run / "status.log").read_text(encoding="utf-8").splitlines()
    (run / "status.log").write_text("\n".join(linhas[:-1]) + "\n", encoding="utf-8")  # sem o terminal
    assert rec.main([str(run)]) == 1
    assert "sem `started` ou sem evento terminal" in capsys.readouterr().err


# ---------------------------------------------------------------- #68: reconstrucao idempotente, t1_sim, motivos de GT recalculaveis
def test_reconstruir_duas_vezes_preserva_o_clock_sem_telemetria(run):
    (run / "manifest.json").unlink()
    m1 = rec.reconstruir(run, condicao="vlm_only")
    c1 = m1["config"]["clock"]
    assert c1[rm.CLOCK_RECONSTRUIDO_SEM_TELEMETRIA] is True and c1["problema"] == rm.PROBLEMA_CLOCK_SEM_TELEMETRIA
    assert m1["config"]["tempo_base"] == "indeterminado" and m1["config"]["relogio"] == "indeterminado"
    rec.gravar(run, m1)
    m2 = rec.reconstruir(run)  # 2a vez, agora COM manifest anterior (o do passo 1)
    c2 = m2["config"]["clock"]
    assert c2[rm.CLOCK_RECONSTRUIDO_SEM_TELEMETRIA] is True and c2["problema"] == rm.PROBLEMA_CLOCK_SEM_TELEMETRIA
    assert m2["config"]["tempo_base"] == "indeterminado" and m2["config"]["relogio"] == "indeterminado"
    assert m2["config"]["reconstrucao"]["clock_de"] == "sem_telemetria"
    assert "clock_sim: sem_telemetria" in m2["motivo_invalida"] and m2["valida"] is False


def test_manifest_legado_com_clock_telemetria_ausente_continua_sem_telemetria(run):
    """#73 item 6: `config.clock.telemetria_ausente` (090f3d2) vale como `reconstruido_sem_telemetria`."""
    (run / "manifest.json").unlink()
    m1 = rec.reconstruir(run, condicao="vlm_only")
    legado = json.loads(json.dumps(m1))
    clock = legado["config"]["clock"]
    clock["telemetria_ausente"] = clock.pop(rm.CLOCK_RECONSTRUIDO_SEM_TELEMETRIA)
    clock.pop("problema", None)
    rec.gravar(run, legado)
    m2 = rec.reconstruir(run)
    c2 = m2["config"]["clock"]
    assert c2[rm.CLOCK_RECONSTRUIDO_SEM_TELEMETRIA] is True and c2["problema"] == rm.PROBLEMA_CLOCK_SEM_TELEMETRIA
    assert m2["config"]["reconstrucao"]["clock_de"] == "sem_telemetria"
    assert m2["valida"] is False and "clock_sim: sem_telemetria" in m2["motivo_invalida"]


def test_clock_iniciado_depois_de_started_nao_vira_base_de_parede_valida(run):
    """So o terminal tem `_ts` (t1_sim): havia /clock, mas sem t0_sim a missao nao tem base simulada confiavel."""
    (run / "manifest.json").unlink()
    linhas = (run / "status.log").read_text(encoding="utf-8").splitlines()
    saida = []
    for ln in linhas:
        ev = json.loads(ln)
        if ev.get("event") == "started":
            ev.pop(rec.CARIMBO_SIM, None)
        saida.append(json.dumps(ev, ensure_ascii=False))
    (run / "status.log").write_text(chr(10).join(saida) + chr(10), encoding="utf-8")
    t = rec._carimbos(rec.ler_eventos(run / "status.log"))
    if t["t1_sim"] is None:
        pytest.skip("a fixture nao tem `_ts` no evento terminal")
    assert t["t0_sim"] is None
    m = rec.reconstruir(run, condicao="vlm_only")
    assert m["config"]["tempo_base"] == "indeterminado" and m["config"]["relogio"] != "parede"


def _legado_sem_campos_da_66(run, motivo, valida=False):
    antes = json.loads((run / "manifest.json").read_text(encoding="utf-8"))
    antes["config"].get("ground_truth", {}).pop("problema", None)  # manifest anterior a #66
    antes["motivo_invalida"], antes["valida"] = motivo, valida
    (run / "manifest.json").write_text(json.dumps(antes), encoding="utf-8")


def test_legado_gt_ausente_com_gt_presente_deixa_de_invalidar_por_gt(run):
    """O builder RECALCULA `ground_truth: ausente`: o repasse do motivo antigo o congelaria (guardiao 3)."""
    _legado_sem_campos_da_66(run, f"{rm.PREFIXO_MOTIVO_GT}ausente")
    m = rec.reconstruir(run)
    assert rm.PREFIXO_MOTIVO_GT not in m["motivo_invalida"], m["motivo_invalida"]
    assert m["config"]["ground_truth"]["problema"] == ""


@pytest.mark.parametrize("recalculavel", ["ausente", "sem pessoas pontuaveis (vitimas; no cenario plano tambem people_static)"])
def test_legado_motivos_recalculaveis_de_gt_nao_sao_repassados(run, recalculavel):
    _legado_sem_campos_da_66(run, f"{rm.PREFIXO_MOTIVO_GT}{recalculavel}{rm.SEPARADOR_MOTIVOS}{rm.MOTIVO_INFRA_VLM} (http_503)")
    m = rec.reconstruir(run)
    assert m["config"]["ground_truth"]["problema"] == "" and rm.PREFIXO_MOTIVO_GT not in m["motivo_invalida"]
    assert m["motivo_invalida"] == f"{rm.MOTIVO_INFRA_VLM} (http_503)"


def test_legado_sessao_desatualizada_continua_invalidando(run):
    _legado_sem_campos_da_66(run, f"{rm.PREFIXO_MOTIVO_GT}sessao desatualizada (session_id diferente)")
    m = rec.reconstruir(run)
    assert m["valida"] is False and f"{rm.PREFIXO_MOTIVO_GT}sessao desatualizada (session_id diferente)" in m["motivo_invalida"]
    assert m["config"]["ground_truth"]["problema"] == "sessao desatualizada (session_id diferente)"


def test_config_reconstrucao_so_emite_origens_do_vocabulario_documentado_no_schema(run):
    """#75: cada `*_de` gravado esta em `ORIGENS` e `manifest-schema.md` documenta cada origem do vocabulario."""
    atual = json.loads((run / "manifest.json").read_text(encoding="utf-8"))
    atual["config"]["yolo_conf_min"] = 0.5  # manifest da #66 em diante
    atual["config"]["ground_truth"] = {**(atual["config"].get("ground_truth") or {}), "problema": ""}
    (run / "manifest.json").write_text(json.dumps(atual), encoding="utf-8")
    casos = [rec.reconstruir(run), rec.reconstruir(run, yolo_conf_min=0.6)]
    legado = json.loads((run / "manifest.json").read_text(encoding="utf-8"))
    legado["config"].pop("yolo_conf_min", None)
    legado["config"].pop("ground_truth", None)
    (run / "manifest.json").write_text(json.dumps(legado), encoding="utf-8")
    casos.append(rec.reconstruir(run))
    (run / "manifest.json").unlink()
    casos.append(rec.reconstruir(run, condicao="vlm_only"))
    vistos: dict[str, set[str]] = {k: set() for k in rec.ORIGENS}
    for m in casos:
        recon = m["config"]["reconstrucao"]
        assert set(recon) == {"script", "em", *rec.ORIGENS}
        for campo, valor in recon.items():
            if campo in rec.ORIGENS:
                assert valor in rec.ORIGENS[campo], (campo, valor)
                vistos[campo].add(valor)
    assert vistos == {k: set(v) for k, v in rec.ORIGENS.items()}  # os quatro casos exercitam todas as origens
    schema = ROOT.parent / ".zcode" / "skills" / "experimentos" / "references" / "manifest-schema.md"
    if not schema.is_file():
        pytest.skip("repositorio pai nao disponivel")
    texto = schema.read_text(encoding="utf-8")
    assert "config.reconstrucao" in texto
    for origens in rec.ORIGENS.values():
        for origem in origens:
            assert f"`{origem}`" in texto, origem


def test_reconstrucao_preserva_config_amostragem_do_manifest_anterior(run):
    """#89: campo aditivo `config.amostragem` do manifest anterior sobrevive a reconstrucao."""
    arq = run / "manifest.json"
    antes = json.loads(arq.read_text(encoding="utf-8"))
    antes["config"]["amostragem"] = {"camera_hz": 15, "render_hz": 30, "settle_sec_padrao": 1.0}
    arq.write_text(json.dumps(antes), encoding="utf-8")
    assert rec.reconstruir(run)["config"]["amostragem"] == {"camera_hz": 15, "render_hz": 30, "settle_sec_padrao": 1.0}


# ---------------------------------------------------------------- #123: c02 run_016_4 REAL (pool esgotado por HTTP 429)

FIXTURE_C02 = ROOT / "tests" / "fixtures" / "c02_run_016_4"


def _diferencas(a: dict, b: dict, prefixo: str = "") -> set[str]:
    out: set[str] = set()
    for k in set(a) | set(b):
        if k not in a or k not in b:
            out.add(prefixo + k)
        elif isinstance(a[k], dict) and isinstance(b[k], dict):
            out |= _diferencas(a[k], b[k], f"{prefixo}{k}.")
        elif a[k] != b[k]:
            out.add(prefixo + k)
    return out


@pytest.fixture()
def run_c02(tmp_path) -> Path:
    destino = tmp_path / "c02_deslizamento" / "run_016_4"
    shutil.copytree(FIXTURE_C02, destino)
    return destino


def test_run_c02_com_pool_esgotado_por_429_gravada_como_valida_sai_invalida_por_infra_na_reconstrucao(run_c02):
    """Evidencia real da c02: `event=error` 'VLM HTTP 429 ... pool esgotado', `erro_tipo` ausente, `vlm.erros={'http_429': 2}`, valida=True."""
    antes = json.loads((run_c02 / "manifest.json").read_text(encoding="utf-8"))
    assert antes["valida"] is True and antes["resultado"]["termino"] == "erro" and antes["vlm"]["erros"] == {"http_429": 2}
    assert "erro_tipo" not in antes["resultado"] or antes["resultado"]["erro_tipo"] is None   # o defeito que a #123 corrige
    m = rec.reconstruir(run_c02)
    assert m["valida"] is False and m["motivo_invalida"] == "infra: vlm indisponivel (http_429)"
    assert m["resultado"]["sucesso"] is False and m["resultado"]["termino"] == "erro"
    # so a validade (e o texto do criterio que a espelha) muda; nada medido
    assert _diferencas(antes, m) == {"valida", "motivo_invalida", "resultado.criterio", "config.reconstrucao"}
    assert m["resultado"]["criterio"] == antes["resultado"]["criterio"] + "|run_invalida"
    assert m["vlm"] == antes["vlm"] and m["tools"] == antes["tools"] and m["trajetoria"] == antes["trajetoria"]


def test_run_c02_reconstruida_duas_vezes_e_estavel(run_c02):
    original = (run_c02 / "manifest.json").read_text(encoding="utf-8")
    assert rec.main([str(run_c02)]) == 0
    primeiro = json.loads((run_c02 / "manifest.json").read_text(encoding="utf-8"))
    assert rec.main([str(run_c02)]) == 0
    segundo = json.loads((run_c02 / "manifest.json").read_text(encoding="utf-8"))
    assert _diferencas(primeiro, segundo) <= {"config.reconstrucao.em"}      # idempotente (so o carimbo de quando muda)
    assert segundo["valida"] is False and (run_c02 / rec.BACKUP).read_text(encoding="utf-8") == original   # o backup e o original


# ---------------------------------------------------------------- #123: o sim.yaml da aquisicao (logs/sim_seed<S>.yaml) para a projecao

FIXTURE_C02_VALIDA = ROOT / "tests" / "fixtures" / "c02_run_014_4"        # hibrido, valida, com confirmacao estruturada (projecao_alvo)
FIXTURE_C02_LOGS = ROOT / "tests" / "fixtures" / "c02_logs"                 # sim_seed4.yaml: o do driver, ja com seed/perfil da c02


@pytest.fixture()
def campanha_c02(tmp_path) -> Path:
    base = tmp_path / "c02_deslizamento"
    shutil.copytree(FIXTURE_C02_VALIDA, base / "run_014_4")
    shutil.copytree(FIXTURE_C02_LOGS, base / "logs")
    return base


def test_run_valida_da_c02_reconstruida_fica_igual_com_o_yaml_da_aquisicao_em_logs(campanha_c02):
    """O `config/sim.yaml` do repositorio nao e o da seed 4; sem `logs/sim_seed4.yaml` a camera da projecao some e o bloco muda."""
    run = campanha_c02 / "run_014_4"
    antes = json.loads((run / "manifest.json").read_text(encoding="utf-8"))
    assert antes["valida"] is True and antes["config"]["projecao_alvo"]["disponivel"] is True
    m = rec.reconstruir(run)
    assert _diferencas(antes, m) == {"config.reconstrucao"}      # nada mais mudou: nem a validade nem o bloco da projecao


def test_sem_o_yaml_da_aquisicao_a_projecao_fica_indisponivel_como_antes(campanha_c02):
    shutil.rmtree(campanha_c02 / "logs")
    run = campanha_c02 / "run_014_4"
    m = rec.reconstruir(run)
    assert m["config"]["projecao_alvo"]["disponivel"] is False and "sim.yaml atual difere" in m["config"]["projecao_alvo"]["motivo"]
    assert m["valida"] is True                                    # so a projecao de apoio e afetada; a classificacao por instancia vale


@pytest.mark.parametrize("eol", ["lf", "crlf"])
def test_yaml_da_aquisicao_aceita_a_copia_versionada_em_lf_e_o_sha_do_arquivo_em_crlf(campanha_c02, eol):
    """A copia por seed fica em LF no git (`eol=lf`) mas o recorder hasheou o arquivo do Windows (CRLF, o caso da seed 1 da c02)."""
    import hashlib

    run = campanha_c02 / "run_014_4"
    yaml_lf = (campanha_c02 / "logs" / "sim_seed4.yaml").read_bytes().replace(rec.CRLF, rec.LF)
    (campanha_c02 / "logs" / "sim_seed4.yaml").write_bytes(yaml_lf)
    alvo = yaml_lf if eol == "lf" else yaml_lf.replace(rec.LF, rec.CRLF)
    antes = json.loads((run / "manifest.json").read_text(encoding="utf-8"))
    antes["config"]["sim_yaml_sha256"] = hashlib.sha256(alvo).hexdigest()
    (run / "manifest.json").write_text(json.dumps(antes), encoding="utf-8")
    assert rec.yaml_da_aquisicao(run, antes["config"]["sim_yaml_sha256"]) == alvo
    assert rec.reconstruir(run)["config"]["projecao_alvo"]["disponivel"] is True


def test_yaml_da_aquisicao_so_serve_com_o_sha_da_run(campanha_c02):
    run = campanha_c02 / "run_014_4"
    assert rec.yaml_da_aquisicao(run, "0" * 64) is None and rec.yaml_da_aquisicao(run, "") is None
