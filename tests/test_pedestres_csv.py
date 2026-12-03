"""`pedestres.csv` no gravador (issue #93): formato escrito pelo core e lido por `ler_pedestres_csv`, mais o encaixe
com o JSON de `/people/poses` (`cena_dinamica`). Puro: usa o `RunRecorderCore`, a logica que o no ROS chama."""

from __future__ import annotations

import json

import pytest

from v2_vlm_drone import cena_dinamica as cd
from v2_vlm_drone import run_recorder_core as rc

GT = {"schema": 2, "session_id": "s1", "completo": True, "seed": 7, "terrain": "", "spawn": {"incompleto": False},
      "victims": [{"x": 5.0, "y": 4.0, "z": 0.3}], "people_static": [], "people_animated_count": 0}
P0, P1 = "/World/Characters/pedestrians/pedestrians_0", "/World/Characters/pedestrians/pedestrians_1"


def _core(tmp_path):
    return rc.RunRecorderCore(campanha_dir=tmp_path / "c", campanha="c", seed=7, condicao="hibrido",
                              config={"terrain": ""}, commit="abc", carregar_gt=lambda: (GT, tmp_path / "gt.json", ""),
                              pose_period_s=0.0)


def _iniciar(core, sim0=1000.0):
    core.on_clock(sim0, 99.0)
    core.on_status({"event": "started", "task": "t", "max_steps": 25, "perception_mode": "hybrid", "yolo_conf": 0.5,
                    "mission_id": "A"}, 100.0, 100.0)


def _fim(core):
    core.on_status({"event": "finished", "success": False, "summary": "fim", "mission_id": "A"}, 110.0, 110.0)


def _amostra(t_sim, x0):
    """Uma mensagem de /people/poses, passando pelo MESMO escritor/leitor que Isaac e recorder usam."""
    t, ped = cd.ler_poses(cd.montar_poses(t_sim, cd.ordenar_por_prim([{"prim": P1, "x": x0 + 1, "y": 2.0, "z": 0.1},
                                                                      {"prim": P0, "x": x0, "y": 1.0, "z": 0.0, "v": 1.1}])))
    return t, ped


def test_pedestres_csv_ida_e_volta_com_t_sim_relativo_ao_started(tmp_path):
    core = _core(tmp_path)
    _iniciar(core)
    run = core.run_dir
    for k in range(3):                                           # 2 Hz de simulacao: 1000.5, 1001.0, 1001.5
        t_msg, ped = _amostra(1000.0 + 0.5 * (k + 1), 3.0 * k)
        core.on_pedestres(t_msg, ped, 101.0 + k)
    _fim(core)
    assert (run / "pedestres.csv").read_text(encoding="utf-8").splitlines()[0] == ",".join(rc.PEDESTRES_CSV_CAMPOS)
    linhas = rc.ler_pedestres_csv(run / "pedestres.csv")
    assert linhas == core.pedestres_rows and len(linhas) == 6                      # 3 amostras x 2 pedestres
    assert [(l["t_s"], l["t_sim_s"]) for l in linhas[::2]] == [(1.0, 0.5), (2.0, 1.0), (3.0, 1.5)]
    assert [l["prim"] for l in linhas[:2]] == [P0, P1]
    assert linhas[0]["x"] == 0.0 and linhas[2]["x"] == 3.0
    m = json.loads((run / "manifest.json").read_text(encoding="utf-8"))
    assert "pedestres.csv" in m["arquivos"]


def test_run_sem_poses_nao_cria_pedestres_csv_nem_o_lista(tmp_path):
    core = _core(tmp_path)
    _iniciar(core)
    run = core.run_dir
    _fim(core)
    assert not (run / "pedestres.csv").exists() and rc.ler_pedestres_csv(run / "pedestres.csv") == []
    assert "pedestres.csv" not in json.loads((run / "manifest.json").read_text(encoding="utf-8"))["arquivos"]


def test_poses_fora_de_run_aberta_ou_vazias_sao_ignoradas_e_a_run_seguinte_recomeca(tmp_path):
    core = _core(tmp_path)
    core.on_pedestres(5.0, _amostra(5.0, 0.0)[1], 50.0)                            # sem run aberta: nada
    assert core.pedestres_rows == []
    _iniciar(core)
    core.on_pedestres(1000.5, [], 101.0)                                          # amostra sem pedestres: nada
    core.on_pedestres(1000.5, _amostra(1000.5, 0.0)[1], 101.0)
    _fim(core)
    assert len(core.pedestres_rows) == 2
    core.on_clock(2000.0, 200.0)
    core.on_status({"event": "started", "task": "t", "max_steps": 25, "perception_mode": "hybrid", "yolo_conf": 0.5,
                    "mission_id": "B"}, 201.0, 201.0)
    assert core.pedestres_rows == []                                              # nova run, sem heranca


def test_ler_pedestres_csv_recusa_celula_nao_numerica_com_arquivo_e_linha(tmp_path):
    arq = tmp_path / "pedestres.csv"
    arq.write_text(",".join(rc.PEDESTRES_CSV_CAMPOS) + f"\n1.0,0.5,{P0},abc,2,0\n", encoding="utf-8")
    with pytest.raises(rc.FormatoRunErro, match=r"pedestres\.csv:2: campo `x` nao numerico"):
        rc.ler_pedestres_csv(arq)
    arq.write_text("t_s,prim,x\n", encoding="utf-8")
    with pytest.raises(rc.FormatoRunErro, match="cabecalho sem"):
        rc.ler_pedestres_csv(arq)
