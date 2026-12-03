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
    assert m["deteccao"] == antes["deteccao"] and m["vlm"] == antes["vlm"] and m["tools"] == antes["tools"]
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
