"""scripts/repontuar_projecao.py (issue #84): re-pontuacao suplementar por projecao do alvo, sobre runs sinteticas."""

from __future__ import annotations

import csv
import hashlib
import importlib.util
import json
import math
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
sys.path.insert(0, str(ROOT / "ros2_ws" / "src" / "v2_vlm_drone"))

import repontuar_projecao as rp  # noqa: E402
from v2_vlm_drone import projecao_alvo as pa  # noqa: E402

TERRENO = "cenario_teste"
CAMERA = {"width": 960, "height": 540, "focal_length_mm": 18.0, "horizontal_aperture_mm": 20.955,
          "vertical_aperture_mm": 11.785, "position": [0.18, 0.0, -0.01], "pitch_down_deg": 25.0}
PE_CENTRO = [440.0, 100.0, 520.0, 270.0]        # pe = centro do quadro -> ~7,0 m a frente do drone a 3 m de altura
X_CENTRO = 0.18 + 2.99 / math.tan(math.radians(25.0))


def _escrever(p: Path, obj) -> None:
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text(json.dumps(obj), encoding="utf-8")


def _evidencia(caixas, pose_medida=True, descricao="", z=3.0) -> dict:
    return {"found": True, "pose_medida": pose_medida, "description": descricao,
            "pose": {"x": 0.0, "y": 0.0, "z": z, "yaw_deg": 0.0},
            "yolo": {"detections": [{"class_name": "person", "confidence": c, "bbox_xyxy": b} for c, b in caixas]}}


def _run(campanha: Path, nome: str, condicao: str, backend: str, ev: dict | None, *, valida=True,
         vitimas=((X_CENTRO + 0.5, 0.5),), pedestres=((-10.0, -10.0),)) -> None:
    d = campanha / nome
    ev_path = campanha.parent / "search_evidence" / f"busca_{nome}" / "target_step_001.json"
    if ev is not None:
        _escrever(ev_path, ev)
    _escrever(d / "manifest.json", {
        "run": nome, "seed": 1, "valida": valida, "condicao": condicao, "config": {"terrain": TERRENO},
        "deteccao": {"confirmacoes": [{"classe": "verdadeira", "backend": backend, "dist_m": 7.0}],
                     "evidencias": [f"/mnt/outra/maquina/runs/search_evidence/busca_{nome}/target_step_001.json"]}})
    _escrever(d / "ground_truth.json", {
        "terrain": TERRENO, "victims": [{"x": x, "y": y, "z": 0.0} for x, y in vitimas],
        "pedestrians_spawn": [{"x": x, "y": y, "z": 0.0} for x, y in pedestres]})


@pytest.fixture()
def cenario(tmp_path):
    raiz = tmp_path / "tracking"
    hm = {"x0": -40.0, "y0": -40.0, "step": 1.0, "nx": 81, "ny": 81, "z": [0.0] * (81 * 81)}
    _escrever(raiz / "apps" / "isaac_app" / "standalone" / "assets" / "terrains" / TERRENO / "heightmap.json", hm)
    campanha = tmp_path / "runs" / "c_teste"
    campanha.mkdir(parents=True)
    return raiz, campanha, pa.camera_de_sim_cfg(CAMERA)


def _rodar(cenario, raio=3.0):
    raiz, campanha, cam = cenario
    return rp.repontuar(campanha, campanha.parent / "search_evidence", cam, raiz, raio, 2.0)


def test_confirmacao_perto_da_vitima_e_verdadeira_projetada(cenario):
    _run(cenario[1], "run_001_1", "yolo_only", "yolo", _evidencia([(0.9, PE_CENTRO)]))
    (linha,), _ = _rodar(cenario)
    assert linha["classe_projetada"] == pa.VERDADEIRA_PROJETADA and linha["ambiguo"] == ""
    assert linha["x_proj"] == pytest.approx(X_CENTRO, abs=5e-3) and linha["y_proj"] == pytest.approx(0.0, abs=5e-3)
    assert linha["dist_vitima_m"] == pytest.approx(math.hypot(0.5, 0.5), abs=5e-3)
    assert linha["evidencia"] == "busca_run_001_1/target_step_001.json"      # achada sob --evidencias, nao pelo caminho do manifest
    assert linha["pe_truncado"] is False and linha["dist_camera_m"] > X_CENTRO


def test_drone_perto_da_vitima_mas_alvo_longe_e_falso_positivo_projetado(cenario):
    # a regra antiga (distancia do DRONE <= 15 m) daria verdadeira; a projecao nao
    _run(cenario[1], "run_001_1", "yolo_only", "yolo", _evidencia([(0.9, PE_CENTRO)]), vitimas=((0.0, 6.0),))
    (linha,), _ = _rodar(cenario)
    assert linha["classe_original"] == "verdadeira"
    assert linha["classe_projetada"] == pa.FALSO_POSITIVO_PROJETADO and linha["dist_vitima_m"] > 3.0


def test_alvo_no_spawn_de_pedestre_e_pedestre_provavel(cenario):
    _run(cenario[1], "run_001_1", "yolo_only", "yolo", _evidencia([(0.9, PE_CENTRO)]),
         vitimas=((0.0, 30.0),), pedestres=((X_CENTRO + 1.0, 0.0),))
    (linha,), _ = _rodar(cenario)
    assert linha["classe_projetada"] == pa.PEDESTRE_PROVAVEL and linha["dist_pedestre_spawn_m"] == pytest.approx(1.0, abs=5e-3)


def test_raio_alvo_e_parametro(cenario):
    _run(cenario[1], "run_001_1", "yolo_only", "yolo", _evidencia([(0.9, PE_CENTRO)]), vitimas=((X_CENTRO, 4.0),))
    assert _rodar(cenario, raio=3.0)[0][0]["classe_projetada"] == pa.FALSO_POSITIVO_PROJETADO
    assert _rodar(cenario, raio=5.0)[0][0]["classe_projetada"] == pa.VERDADEIRA_PROJETADA


def test_varias_caixas_sao_ambiguas_mas_guardam_a_classe_da_melhor(cenario):
    outra = [100.0, 100.0, 150.0, 300.0]
    _run(cenario[1], "run_002_1", "hibrido", "yolo+vlm", _evidencia([(0.6, outra), (0.9, PE_CENTRO)], descricao="pessoa deitada"))
    (linha,), _ = _rodar(cenario)
    assert linha["classe_projetada"] == pa.AMBIGUO and linha["ambiguo"] == pa.AMBIGUO_CAIXAS_MULTIPLAS
    assert linha["n_caixas"] == 2 and linha["conf_caixa"] == pytest.approx(0.9)
    assert linha["classe_melhor_caixa"] == pa.VERDADEIRA_PROJETADA            # sensibilidade: a de maior confianca


def test_vlm_only_nao_tem_caixa_mesmo_que_o_json_traga_deteccoes(cenario):
    _run(cenario[1], "run_003_1", "vlm_only", "vlm", _evidencia([(0.9, PE_CENTRO)]))
    (linha,), _ = _rodar(cenario)
    assert linha["classe_projetada"] == pa.AMBIGUO and linha["ambiguo"] == pa.AMBIGUO_SEM_CAIXA and linha["x_proj"] == ""


def test_raio_sem_interseccao_e_sem_projecao(cenario):
    # a 30 m de altura a borda superior do quadro toca o solo a ~248 m, alem do alcance da camera (200 m)
    _run(cenario[1], "run_004_1", "yolo_only", "yolo", _evidencia([(0.9, [400.0, 0.0, 500.0, 0.0])], z=30.0))
    (linha,), _ = _rodar(cenario)
    assert linha["classe_projetada"] == pa.SEM_PROJECAO and linha["motivo_sem_projecao"] == rp.MOTIVO_SEM_INTERSECCAO


def test_pose_nao_medida_e_evidencia_ausente_sao_sem_projecao(cenario):
    _run(cenario[1], "run_005_1", "yolo_only", "yolo", _evidencia([(0.9, PE_CENTRO)], pose_medida=False))
    _run(cenario[1], "run_006_1", "yolo_only", "yolo", None)
    linhas, _ = _rodar(cenario)
    assert [x["motivo_sem_projecao"] for x in linhas] == [rp.MOTIVO_POSE_NAO_MEDIDA, rp.MOTIVO_EVIDENCIA_AUSENTE]
    assert {x["classe_projetada"] for x in linhas} == {pa.SEM_PROJECAO}


def test_pe_truncado_na_borda_inferior_e_marcado(cenario):
    _run(cenario[1], "run_007_1", "yolo_only", "yolo", _evidencia([(0.9, [440.0, 300.0, 520.0, 539.5])]))
    (linha,), _ = _rodar(cenario)
    assert linha["pe_truncado"] is True


def test_run_invalida_e_ignorada_com_aviso(cenario):
    _run(cenario[1], "run_001_1", "yolo_only", "yolo", _evidencia([(0.9, PE_CENTRO)]), valida=False)
    linhas, avisos = _rodar(cenario)
    assert linhas == [] and any("valida=false" in a for a in avisos)


def test_pareamento_confirmacao_evidencia_inconsistente_falha_explicita(cenario):
    _run(cenario[1], "run_001_1", "yolo_only", "yolo", _evidencia([(0.9, PE_CENTRO)]))
    mf = cenario[1] / "run_001_1" / "manifest.json"
    m = json.loads(mf.read_text(encoding="utf-8"))
    m["deteccao"]["evidencias"] = []
    mf.write_text(json.dumps(m), encoding="utf-8")
    with pytest.raises(rp.RepontuacaoErro, match="pareamento"):
        _rodar(cenario)


def test_heightmap_ausente_falha_explicita(cenario):
    raiz, campanha, cam = cenario
    _run(campanha, "run_001_1", "yolo_only", "yolo", _evidencia([(0.9, PE_CENTRO)]))
    (raiz / "apps" / "isaac_app" / "standalone" / "assets" / "terrains" / TERRENO / "heightmap.json").unlink()
    with pytest.raises(rp.RepontuacaoErro, match="heightmap"):
        _rodar(cenario)


# -------------------------------------------------------------------- resumo
def _linhas_resumo(cenario):
    c = cenario[1]
    _run(c, "run_001_1", "hibrido", "yolo+vlm", _evidencia([(0.9, PE_CENTRO)]))                              # verdadeira
    _run(c, "run_002_1", "hibrido", "yolo+vlm", _evidencia([(0.9, PE_CENTRO)]), vitimas=((0.0, 20.0),))       # fp (erro grande)
    _run(c, "run_003_1", "hibrido", "yolo+vlm", _evidencia([(0.9, PE_CENTRO), (0.8, [100, 100, 150, 300])]))  # ambigua
    _run(c, "run_004_1", "vlm_only", "vlm", _evidencia([]))                                                   # sem caixa
    return _rodar(cenario)[0]


def test_resumo_por_condicao_cobertura_sr_e_erro(cenario):
    resumo = {r["condicao"]: r for r in rp.resumir(_linhas_resumo(cenario), 3.0, 2.0)}
    h = resumo["hibrido"]
    assert (h["n_confirmacoes"], h["verdadeira_projetada"], h["falso_positivo_projetado"], h["ambiguo_caixas_multiplas"]) == (3, 1, 1, 1)
    assert h["pontuaveis"] == 2 and h["cobertura"] == pytest.approx(2 / 3)
    assert h["sr_projetada"] == pytest.approx(0.5) and h["sr_pior_caso"] == pytest.approx(1 / 3)
    assert h["n_original_verdadeira"] == 3                       # o critério antigo contava as 3
    d_verd, d_fp = math.hypot(0.5, 0.5), math.hypot(X_CENTRO, 20.0)
    assert h["erro_medio_pos_m"] == pytest.approx((d_verd + d_fp) / 2, abs=0.02)
    assert (h["n_melhor_caixa"], h["verdadeira_melhor_caixa"]) == (3, 2)           # sensibilidade: a ambigua entra pela melhor caixa
    assert h["sr_melhor_caixa"] == pytest.approx(2 / 3)
    v = resumo["vlm_only"]
    assert v["ambiguo_sem_caixa"] == 1 and v["pontuaveis"] == 0 and v["cobertura"] == 0.0 and math.isnan(v["sr_projetada"])
    assert resumo[rp.CONDICAO_TODAS]["n_confirmacoes"] == 4


def test_wilson_igual_ao_do_agregador():
    p = ROOT.parent / ".zcode" / "skills" / "analise-resultados" / "scripts" / "agregar_runs.py"
    if not p.is_file():
        pytest.skip("agregar_runs.py fora do checkout (submodulo isolado)")
    spec = importlib.util.spec_from_file_location("agregar_runs_ref", p)
    ag = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = ag
    spec.loader.exec_module(ag)
    for k, n in [(0, 12), (1, 12), (5, 12), (12, 12), (1, 1)]:
        assert rp.wilson(k, n) == pytest.approx(ag.wilson(k, n))
    assert all(math.isnan(v) for v in rp.wilson(0, 0))


# ---------------------------------------------------------------------- CLI
def test_cli_grava_csv_ao_lado_e_nunca_toca_no_manifest(cenario, tmp_path, capsys):
    pytest.importorskip("yaml")
    raiz, campanha, _ = cenario
    _run(campanha, "run_001_1", "yolo_only", "yolo", _evidencia([(0.9, PE_CENTRO)]))
    sim = tmp_path / "sim.yaml"
    sim.write_text("sensors:\n  camera:\n" + "".join(f"    {k}: {v}\n" for k, v in CAMERA.items()), encoding="utf-8")
    antes = {p: hashlib.sha256(p.read_bytes()).hexdigest() for p in campanha.rglob("*") if p.is_file()}
    assert rp.main([str(campanha), "--sim-yaml", str(sim), "--raiz", str(raiz), "--raio-alvo", "3.0"]) == 0
    assert {p: hashlib.sha256(p.read_bytes()).hexdigest() for p in antes} == antes      # nada pre-existente mudou
    linhas = list(csv.DictReader((campanha / rp.ARQ_LINHAS).open(encoding="utf-8")))
    resumo = list(csv.DictReader((campanha / rp.ARQ_RESUMO).open(encoding="utf-8")))
    assert list(linhas[0]) == rp.COLUNAS and linhas[0]["classe_projetada"] == pa.VERDADEIRA_PROJETADA
    assert [r["condicao"] for r in resumo] == ["yolo_only", rp.CONDICAO_TODAS] and resumo[0]["sr_projetada"] == "1"
    assert "yolo_only" in capsys.readouterr().out


def test_cli_sem_camera_no_sim_yaml_falha(cenario, tmp_path, capsys):
    pytest.importorskip("yaml")
    raiz, campanha, _ = cenario
    _run(campanha, "run_001_1", "yolo_only", "yolo", _evidencia([(0.9, PE_CENTRO)]))
    sim = tmp_path / "sim.yaml"
    sim.write_text("sensors:\n  lidar: {}\n", encoding="utf-8")
    assert rp.main([str(campanha), "--sim-yaml", str(sim), "--raiz", str(raiz)]) == 2
    assert "sensors.camera" in capsys.readouterr().err
