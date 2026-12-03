"""Formato do diretorio da run: constantes e leitores do core + reconstrucao (issue #66, achados 6 e 7 do guardiao).

Escritor e leitor sao o MESMO modulo (`run_recorder_core`): o teste grava com o recorder e le com `ler_*`.
"""

from __future__ import annotations

import json
import shutil
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2_ws" / "src" / "v2_vlm_drone"))
sys.path.insert(0, str(ROOT / "scripts"))

import reconstruir_manifest as rec  # noqa: E402
from v2_vlm_drone import run_manifest as rm  # noqa: E402
from v2_vlm_drone import run_recorder_core as rc  # noqa: E402

GT = {"schema": 2, "session_id": "s1", "completo": True, "seed": 7, "terrain": "", "spawn": {"incompleto": False},
      "victims": [{"x": 5.0, "y": 4.0, "z": 0.3}], "people_static": [], "people_animated_count": 0}
FIXTURE = ROOT / "tests" / "fixtures" / "c01_run_011_3"


def _gravar_run(tmp_path: Path) -> tuple[rc.RunRecorderCore, Path]:
    core = rc.RunRecorderCore(
        campanha_dir=tmp_path / "c", campanha="c", seed=7, condicao="hibrido", config={"terrain": ""}, commit="abc",
        carregar_gt=lambda: (GT, tmp_path / "gt.json", ""), pose_period_s=0.0,
    )
    core.on_clock(1000.0, 99.0)
    core.on_status({"event": "started", "task": "t", "max_steps": 25, "perception_mode": "hybrid", "yolo_conf": 0.5,
                    "mission_id": "A"}, 100.0, 100.0)
    run = core.run_dir
    core.on_pose(1.5, -2.25, 3.125, 100.4)
    core.on_clock(1001.0, 101.0)
    core.on_pose(1.6, -2.2, 3.1, 101.4)
    core.on_range(0.2996, 101.5)
    core.on_range(2.5, 102.0)
    core.on_status({"event": "mission_stats", "vlm_calls": 1, "vlm_latencies_ms": [10.0], "mission_id": "A"}, 102.5, 102.5)
    core.on_status({"event": "finished", "success": False, "summary": "fim", "mission_id": "A"}, 103.0, 103.0)
    return core, run


def test_round_trip_escreve_com_o_core_e_le_com_o_core(tmp_path):
    core, run = _gravar_run(tmp_path)
    assert (run / "pose.csv").read_text(encoding="utf-8").splitlines()[0] == ",".join(rc.POSE_CSV_CAMPOS)
    assert (run / "range_down.csv").read_text(encoding="utf-8").splitlines()[0] == ",".join(rc.RANGE_CSV_CAMPOS)
    assert core.pose_rows and rc.ler_pose_csv(run / "pose.csv") == core.pose_rows
    assert core.range_rows[0]["range"] == 0.3                                       # mesma precisao do CSV (#63 item 8)
    assert rc.ler_range_csv(run / "range_down.csv") == core.range_rows
    eventos = rc.ler_status_log(run / "status.log")
    assert eventos == core.eventos and [e["event"] for e in eventos] == ["started", "mission_stats", "finished"]
    assert all(c in e for e in eventos for c in (rc.CARIMBO_PAREDE, rc.CARIMBO_MONOTONICO, rc.CARIMBO_SIM))
    m = json.loads((run / "manifest.json").read_text(encoding="utf-8"))
    assert tuple(k for k in m["config"]["clock"] if k in rc.CLOCK_CAMPOS) == rc.CLOCK_CAMPOS
    assert set(rc.CLOCK_SEM_MENSAGENS) == set(rc.CLOCK_CAMPOS)


def test_reconstrucao_da_run_gravada_pelo_core_reproduz_a_pontuacao(tmp_path):
    _, run = _gravar_run(tmp_path)
    original = json.loads((run / "manifest.json").read_text(encoding="utf-8"))
    m = rec.reconstruir(run)
    assert m["trajetoria"] == original["trajetoria"] and m["seguranca"] == original["seguranca"]
    assert m["resultado"]["passos"] == original["resultado"]["passos"]


def test_leitores_apontam_arquivo_e_linha_do_valor_invalido(tmp_path):
    pose = tmp_path / "pose.csv"
    pose.write_text("t_s,t_sim_s,x,y,z\n0.1,0.0,1,2,3\n0.2,0.1,abc,2,3\n", encoding="utf-8")
    with pytest.raises(rc.FormatoRunErro, match=r"pose\.csv:3: campo `x` nao numerico"):
        rc.ler_pose_csv(pose)
    rng = tmp_path / "range_down.csv"
    rng.write_text("t_s,range_m\n0.1,1.0\n0.2,xx\n", encoding="utf-8")
    with pytest.raises(rc.FormatoRunErro, match=r"range_down\.csv:3: campo `range_m`"):
        rc.ler_range_csv(rng)
    rng.write_text("t_s,range_m\n0.1,\n", encoding="utf-8")
    assert rc.ler_range_csv(rng) == [{"t_s": 0.1, "range": None}]                  # vazio = sem leitura (nao e invalido)
    assert rc.ler_range_csv(tmp_path / "ausente.csv") == []
    log = tmp_path / "status.log"
    log.write_text('{"event": "started"}\n\n{quebrado\n', encoding="utf-8")
    with pytest.raises(rc.FormatoRunErro, match=r"status\.log:3: JSON invalido"):
        rc.ler_status_log(log)


def test_reconstrucao_com_numero_invalido_levanta_reconstrucao_erro_com_arquivo_e_linha(tmp_path, capsys):
    run = tmp_path / "c01_deslizamento" / "run_011_3"
    shutil.copytree(FIXTURE, run)
    linhas = (run / "range_down.csv").read_text(encoding="utf-8").splitlines()
    linhas[2] = linhas[2].split(",")[0] + ",2m"
    (run / "range_down.csv").write_text("\n".join(linhas) + "\n", encoding="utf-8")
    with pytest.raises(rec.ReconstrucaoErro, match=r"range_down\.csv:3"):
        rec.reconstruir(run)
    assert rec.main([str(run), "--dry-run"]) == 1 and "range_down.csv:3" in capsys.readouterr().err


def test_seed_do_run_e_o_inverso_de_proximo_run(tmp_path):
    for seed in (0, 3, 42, 123456):
        assert rm.seed_do_run(rm.proximo_run(tmp_path / "vazia", seed)) == seed
    assert rm.seed_do_run("run_1000_7") == 7
    for ruim in ("run_011", "run_x_3", "campanha_011_3", "run_011_x", "run_011_3_4"):
        with pytest.raises(ValueError, match="fora do formato"):
            rm.seed_do_run(ruim)


def test_reconstrucao_sem_manifest_e_com_nome_fora_do_formato_nao_adivinha_a_seed(tmp_path):
    run = tmp_path / "c01_deslizamento" / "run_011_3"
    shutil.copytree(FIXTURE, run)
    (run / "manifest.json").unlink()
    assert rec.reconstruir(run, condicao="vlm_only")["seed"] == 3                    # seed_do_run
    renomeada = run.parent / "copia_da_run"
    run.rename(renomeada)
    with pytest.raises(rec.ReconstrucaoErro, match="seed desconhecida"):
        rec.reconstruir(renomeada, condicao="vlm_only")
