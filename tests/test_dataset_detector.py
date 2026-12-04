"""Conjuntos do detector (#113): formato YOLO/indice, amostragem, recusa das seeds da c02 e o preset de voo `dataset`."""
from __future__ import annotations

import math
import sys
from pathlib import Path

import pytest

RAIZ = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RAIZ / "scripts" / "lib"))
sys.path.insert(0, str(RAIZ / "scripts"))

import dataset_detector as dd  # noqa: E402


def _inst(classe, caixa, vis=1.0, prim="/p", dist=None):
    return {"prim": prim, "classe": classe, "caixa": caixa, "visibilidade": vis, "dist_camera_m": dist}


def test_linhas_yolo_normalizam_e_so_rotulam_instancias_visiveis_e_com_tamanho():
    insts = [_inst("vitima", [96.0, 54.0, 192.0, 108.0]), _inst("pedestre", [0.0, 0.0, 48.0, 27.0]),
             _inst("vitima", [10.0, 10.0, 60.0, 30.0], vis=0.1),            # pouco visivel: ignorar
             _inst("pedestre", [10.0, 10.0, 11.0, 30.0])]                   # fino demais: ignorar
    assert dd.linhas_yolo(insts, 960, 540) == ["0 0.150000 0.150000 0.100000 0.100000", "1 0.025000 0.025000 0.050000 0.050000"]
    assert [l.split()[0] for l in dd.linhas_yolo(insts, 960, 540, uma_classe=True)] == ["0", "0"]


def test_caixa_fora_do_quadro_e_recortada():
    assert dd.recortar_caixa([-5, -2, 970, 545], 960, 540) == [0.0, 0.0, 960.0, 540.0]
    assert dd.linhas_yolo([_inst("vitima", [940.0, 500.0, 990.0, 560.0])], 960, 540)[0].startswith("0 0.989583 0.962963 0.020833 0.074074")


def test_indice_marca_o_que_conta_como_rotulo():
    linha = dd.linha_indice(arquivo="images/s111_5.png", seed=111, conjunto="aval", carimbo_ns=5_000_000_000, frame_wh=(960, 540), pose=None,
                            instancias=[_inst("vitima", [0.0, 0.0, 50.0, 20.0], dist=12.3456), _inst("pedestre", [0, 0, 50, 20], vis=0.2)])
    assert linha["t_sim_s"] == 5.0 and linha["pose_6dof"] is None
    assert [(i["classe"], i["rotulo"]) for i in linha["instancias"]] == [("vitima", True), ("pedestre", False)]
    assert linha["instancias"][0]["dist_camera_m"] == 12.35


def test_amostragem_separa_quadros_com_alvo_dos_de_fundo():
    assert dd.deve_gravar(10.0, 9.6, -1e9, True, 0.5, 3.0) is False and dd.deve_gravar(10.0, 9.4, -1e9, True, 0.5, 3.0) is True
    assert dd.deve_gravar(10.0, 9.9, 7.5, False, 0.5, 3.0) is False and dd.deve_gravar(10.0, 9.9, 6.9, False, 0.5, 3.0) is True
    assert dd.deve_gravar(10.0, 0.0, -1e9, False, 0.5, 0.0) is False          # 0 = nunca grava fundo


@pytest.mark.parametrize("seed,ok", [(1, False), (12, False), (13, True), (101, True), (112, True)])
def test_seeds_da_c02_sao_recusadas(seed, ok):
    assert dd.seed_permitida(seed) is ok


def test_roteiro_dataset_cobre_6_a_35_m_e_3_a_9_m_dentro_do_raio():
    pytest.importorskip("rclpy")
    pytest.importorskip("mavros_msgs")
    import v2_voo_gt as vg

    vit = [(9.3, 25.2, 2.0), (-23.1, -2.9, 0.2), (3.5, -27.3, 0.05)]
    r = vg.roteiro_dataset(vit)
    assert len(r) == 4 + 5 * len(vit)
    assert all(math.hypot(x, y) <= 38.0 + 1e-6 for x, y, *_ in r)
    assert {w[2] for w in r[4:]} == {3.0, 5.0, 7.0, 9.0}
    for i, (vx, vy, _vz) in enumerate(vit):
        bloco = r[4 + 5 * i:4 + 5 * i + 5]
        ds = [math.hypot(vx - x, vy - y) for x, y, *_ in bloco]
        assert min(ds) >= 6.0 and max(ds) <= 35.0 and len({round(d) for d in ds}) >= 4
        for x, y, _z, yaw, _t in bloco:
            assert abs((yaw - math.degrees(math.atan2(vy - y, vx - x)) + 180) % 360 - 180) < 1e-6
    assert [w[:3] for w in vg.roteiro_dataset([])] == [(0.0, 0.0, 5.0)] * 4


def test_roteiro_dataset_sobe_sobre_o_terreno_e_descarta_buraco_do_mapa():
    """Seed 104 da #113: o ponto lateral caiu no interior do bloco de encosta (buraco do heightmap) e o drone bateu."""
    pytest.importorskip("rclpy")
    pytest.importorskip("mavros_msgs")
    import v2_voo_gt as vg

    vit = [(0.0, 30.0, 0.0)]                                    # na reta origem->vitima (x = 0): pontos em y = 0, 10, 18, 23; lateral em (10, 30)

    def terreno(x, y):
        if x > 7.0:                                              # buraco: a vizinhanca do ponto lateral inteira
            return None
        return 6.0 if 20.0 <= y <= 26.0 else 0.0                # colina de 6 m perto da vitima

    sem = vg.roteiro_dataset(vit)
    com = vg.roteiro_dataset(vit, terreno=terreno)
    assert len(sem) == 4 + 5 and len(com) == 4 + 4               # o lateral foi descartado
    assert all(w[2] >= 6.0 + vg.FOLGA_TERRENO_M for w in com if 17.0 <= w[1] <= 27.0)   # sobre a colina, com folga
    assert min(w[2] for w in com if w[1] < 5.0) == 5.0           # no plano, a altura nominal (o giro a 5 m e o ponto a 9 m)


# ---------------------------------------------------------------- treinar_detector: nunca apaga o --workdir (#117, achado 3 do Codex)
def test_preparar_workdir_recusa_destino_ocupado_sem_apagar_e_aceita_novo_ou_vazio(tmp_path):
    import treinar_detector as td

    ocupado = tmp_path / "ocupado"
    (ocupado / "images").mkdir(parents=True)
    (ocupado / "indice.jsonl").write_text("conjunto de origem", encoding="utf-8")
    with pytest.raises(SystemExit, match="RECUSADO.*nada foi apagado"):
        td.preparar_workdir(ocupado)
    assert (ocupado / "indice.jsonl").read_text(encoding="utf-8") == "conjunto de origem" and (ocupado / "images").is_dir()
    arquivo = tmp_path / "arquivo"
    arquivo.write_text("x", encoding="utf-8")
    with pytest.raises(SystemExit, match="RECUSADO"):
        td.preparar_workdir(arquivo)
    vazio = tmp_path / "vazio"
    vazio.mkdir()
    assert td.preparar_workdir(vazio) == vazio
    assert td.preparar_workdir(tmp_path / "novo" / "ds") == tmp_path / "novo" / "ds" and (tmp_path / "novo" / "ds").is_dir()


def test_cli_do_treino_com_workdir_igual_ao_conjunto_de_origem_recusa_antes_de_tocar_em_nada(tmp_path, monkeypatch):
    import treinar_detector as td

    origem = tmp_path / "origem"
    origem.mkdir()
    (origem / "indice.jsonl").write_text("{}\n", encoding="utf-8")
    monkeypatch.setattr(sys, "argv", ["treinar_detector.py", "--conjunto-sintetico", str(origem), "--seeds-treino", "101",
                                      "--seeds-val", "109", "--saida-pesos", "models/x.pt", "--workdir", str(origem)])
    with pytest.raises(SystemExit, match="RECUSADO"):
        td.main()
    assert (origem / "indice.jsonl").read_text(encoding="utf-8") == "{}\n"
