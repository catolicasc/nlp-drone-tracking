"""scripts/repontuar_projecao.py (issues #84 e #85): re-pontuacao suplementar por projecao do alvo, sobre runs sinteticas."""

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
MODO = {"yolo": "yolo_only", "yolo+vlm": "hybrid", "vlm": "vlm_only"}
CAM = pa.camera_de_sim_cfg(CAMERA)


def _pixel(ponto, z_drone=3.0):
    """Projeta um ponto do mundo no quadro (drone em (0, 0, z_drone), yaw 0) - o inverso do raio do modulo."""
    rx, ry, rz = ponto[0] - 0.18, ponto[1], ponto[2] - (z_drone - 0.01)
    p = math.radians(25.0)
    frente, baixo = rx * math.cos(p) - rz * math.sin(p), -rx * math.sin(p) - rz * math.cos(p)
    return CAM.cx + CAM.fx * (-ry) / frente, CAM.cy + CAM.fy * baixo / frente


def _caixa(x, y, altura, meia_largura=20.0):
    """Caixa de uma pessoa com o pe em (x, y, 0) e `altura` m (1,7 = em pe; 0,4 = deitada)."""
    u, v_pe = _pixel((x, y, 0.0))
    _, v_topo = _pixel((x, y, altura))
    return [u - meia_largura, v_topo, u + meia_largura, v_pe]


EM_PE = _caixa(X_CENTRO, 0.0, 1.7)
DEITADA = _caixa(X_CENTRO, 0.0, 0.4, meia_largura=45.0)


def _escrever(p: Path, obj) -> None:
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text(json.dumps(obj), encoding="utf-8")


def _evidencia(caixas, pose_medida=True, descricao="", z=3.0, t=1000.0) -> dict:
    dets = [{"class_name": "person", "confidence": c, "bbox_xyxy": b} for c, b in caixas]
    best = max(dets, key=lambda d: d["confidence"]) if dets else None
    return {"found": True, "pose_medida": pose_medida, "description": descricao, "frame_t_wall": t,
            "pose": {"x": 0.0, "y": 0.0, "z": z, "yaw_deg": 0.0}, "yolo": {"detections": dets, "best": best}}


def _evento_tool(ev_path: str, ev: dict, backend: str, mission: str) -> dict:
    obs = {"ok": True, "found": True, "vlm_confirmed": backend != "yolo", "backend": backend, "frame_t_wall": ev["frame_t_wall"],
           "pose": ev["pose"], "pose_medida": ev["pose_medida"], "yolo": ev["yolo"], "evidence": {"meta_path": ev_path}}
    return {"event": "tool_result", "tool": "search_for_target", "mission_id": mission,
            "result": json.dumps({"ok": True, "found": True, "observations": [obs]}), "_t": ev["frame_t_wall"] + 1.0}


def _run_multi(campanha: Path, nome: str, condicao: str, itens, *, valida=True, vitimas=((X_CENTRO + 0.5, 0.5),),
               pedestres=((-10.0, -10.0),), status_log=True, mission="mis_1", campos_novos=False) -> None:
    """Run com uma confirmacao por item `(backend, evidencia | None)`; escreve evidencias, status.log, manifest, GT."""
    d = campanha / nome
    eventos = [{"event": "started", "perception_mode": MODO[itens[0][0]], "mission_id": mission}]
    confirmacoes, evidencias = [], []
    for i, (backend, ev) in enumerate(itens):
        ev = None if ev is None else {**ev, "frame_t_wall": ev["frame_t_wall"] + i}
        caminho = f"/mnt/outra/maquina/runs/search_evidence/busca_{nome}/target_step_{i:03d}.json"
        if ev is not None:
            _escrever(campanha.parent / "search_evidence" / f"busca_{nome}" / f"target_step_{i:03d}.json", ev)
        base = ev or _evidencia([(0.9, PE_CENTRO)], t=1000.0 + i)
        eventos.append(_evento_tool(caminho, base, backend, mission))
        best = (base["yolo"]["best"] or {}).get("confidence")
        conf = {"tool": "search_for_target", "classe": "verdadeira", "backend": backend, "dist_m": 7.0, "conf_yolo": best}
        if campos_novos:      # manifest de #86: cada confirmacao carrega a SUA evidencia e o carimbo do frame
            conf |= {"mission_id": mission, "frame_t_wall": base["frame_t_wall"], "frame_t_sim": None,
                     "evidencia": caminho if ev is not None else None}
        confirmacoes.append(conf)
        if ev is not None or not campos_novos:
            evidencias.append(caminho)
    if status_log:
        d.mkdir(parents=True, exist_ok=True)
        (d / "status.log").write_text("\n".join(json.dumps(e) for e in eventos) + "\n", encoding="utf-8")
    _escrever(d / "manifest.json", {
        "run": nome, "seed": 1, "valida": valida, "condicao": condicao, "mission_id": mission,
        "config": {"terrain": TERRENO, "perception_mode": MODO[itens[0][0]], "yolo_conf": 0.5, "sim_yaml_sha256": "ab" * 32,
                   "cena_hash": "cc" * 32},
        "deteccao": {"confirmacoes": confirmacoes, "evidencias": evidencias}})
    _escrever(d / "ground_truth.json", {
        "terrain": TERRENO, "cena_hash": "cc" * 32, "victims": [{"x": x, "y": y, "z": 0.0} for x, y in vitimas],
        "pedestrians_spawn": [{"x": x, "y": y, "z": 0.0} for x, y in pedestres]})


def _run(campanha: Path, nome: str, condicao: str, backend: str, ev: dict | None, **kw) -> None:
    _run_multi(campanha, nome, condicao, [(backend, ev)], **kw)


@pytest.fixture()
def cenario(tmp_path):
    raiz = tmp_path / "tracking"
    hm = {"x0": -40.0, "y0": -40.0, "step": 1.0, "nx": 81, "ny": 81, "z": [0.0] * (81 * 81)}
    _escrever(raiz / "apps" / "isaac_app" / "standalone" / "assets" / "terrains" / TERRENO / "heightmap.json", hm)
    campanha = tmp_path / "runs" / "c_teste"
    campanha.mkdir(parents=True)
    return raiz, campanha, CAM


def _rodar(cenario, raio=3.0):
    raiz, campanha, cam = cenario
    return rp.repontuar(campanha, campanha.parent / "search_evidence", cam, raiz, raio, 2.0, "yy" * 32)


def _uma(cenario, **kw):
    (linha,), avisos = _rodar(cenario, **kw)
    return linha


# ----------------------------------------------------- braco YOLO: alvo = yolo.best
def test_confirmacao_perto_da_vitima_e_verdadeira_projetada(cenario):
    _run(cenario[1], "run_001_1", "yolo_only", "yolo", _evidencia([(0.9, PE_CENTRO)]))
    linha = _uma(cenario)
    assert linha["classe_projetada"] == pa.VERDADEIRA_PROJETADA and linha["ambiguo"] == "" and linha["pareamento"] == "ok"
    assert linha["x_proj"] == pytest.approx(X_CENTRO, abs=5e-3) and linha["y_proj"] == pytest.approx(0.0, abs=5e-3)
    assert linha["dist_vitima_m"] == pytest.approx(math.hypot(0.5, 0.5), abs=5e-3)
    assert linha["evidencia"] == "busca_run_001_1/target_step_000.json"      # achada sob --evidencias, nao pelo caminho do manifest
    assert linha["pe_truncado"] is False and linha["dist_camera_m"] > X_CENTRO and linha["alvo"] == pa.ALVO_YOLO_BEST


def test_drone_perto_da_vitima_mas_alvo_longe_e_falso_positivo_projetado(cenario):
    # a regra antiga (distancia do DRONE <= 15 m) daria verdadeira; a projecao nao
    _run(cenario[1], "run_001_1", "yolo_only", "yolo", _evidencia([(0.9, PE_CENTRO)]), vitimas=((0.0, 6.0),))
    linha = _uma(cenario)
    assert linha["classe_original"] == "verdadeira"
    assert linha["classe_projetada"] == pa.FALSO_POSITIVO_PROJETADO and linha["dist_vitima_m"] > 3.0


def test_alvo_no_spawn_de_pedestre_e_pedestre_provavel(cenario):
    _run(cenario[1], "run_001_1", "yolo_only", "yolo", _evidencia([(0.9, PE_CENTRO)]),
         vitimas=((0.0, 30.0),), pedestres=((X_CENTRO + 1.0, 0.0),))
    linha = _uma(cenario)
    assert linha["classe_projetada"] == pa.PEDESTRE_PROVAVEL and linha["dist_pedestre_spawn_m"] == pytest.approx(1.0, abs=5e-3)


def test_raio_alvo_e_parametro(cenario):
    _run(cenario[1], "run_001_1", "yolo_only", "yolo", _evidencia([(0.9, PE_CENTRO)]), vitimas=((X_CENTRO, 4.0),))
    assert _rodar(cenario, raio=3.0)[0][0]["classe_projetada"] == pa.FALSO_POSITIVO_PROJETADO
    assert _rodar(cenario, raio=5.0)[0][0]["classe_projetada"] == pa.VERDADEIRA_PROJETADA


def test_yolo_com_varias_caixas_pontua_a_melhor_e_mantem_o_indicador(cenario):
    outra = [100.0, 100.0, 150.0, 300.0]
    _run(cenario[1], "run_001_1", "varredura_fixa", "yolo", _evidencia([(0.6, outra), (0.9, PE_CENTRO)]))
    linha = _uma(cenario)
    assert linha["classe_projetada"] == pa.VERDADEIRA_PROJETADA and linha["ambiguo"] == ""      # nao e ambiguo nos bracos YOLO
    assert linha["n_caixas"] == 2 and linha["caixas_multiplas"] is True and linha["conf_caixa"] == pytest.approx(0.9)


def test_yolo_best_manda_mesmo_que_nao_seja_a_de_maior_confianca(cenario):
    outra = [100.0, 100.0, 150.0, 300.0]
    ev = _evidencia([(0.6, outra), (0.9, PE_CENTRO)])
    ev["yolo"]["best"] = {"class_name": "person", "confidence": 0.6, "bbox_xyxy": outra}
    _run(cenario[1], "run_001_1", "varredura_fixa", "yolo", ev)
    linha = _uma(cenario)
    assert linha["conf_caixa"] == pytest.approx(0.6) and linha["classe_projetada"] != pa.AMBIGUO


# ------------------------------------------------------------- braco hibrido: associacao
def test_hibrido_varias_caixas_sao_ambiguas_mas_guardam_a_classe_da_escolhida(cenario):
    outra = [100.0, 100.0, 150.0, 300.0]
    _run(cenario[1], "run_002_1", "hibrido", "yolo+vlm", _evidencia([(0.6, outra), (0.9, PE_CENTRO)], descricao="pessoa"))
    linha = _uma(cenario)
    assert linha["classe_projetada"] == pa.AMBIGUO and linha["ambiguo"] == pa.AMBIGUO_CAIXAS_MULTIPLAS
    assert linha["n_caixas"] == 2 and linha["conf_caixa"] == pytest.approx(0.9) and linha["alvo"] == pa.ALVO_HIPOTESE
    assert linha["classe_melhor_caixa"] == pa.VERDADEIRA_PROJETADA            # sensibilidade: a de maior confianca


def test_hibrido_caixa_unica_baixa_com_descricao_deitada_pontua(cenario):
    _run(cenario[1], "run_002_1", "hibrido", "yolo+vlm", _evidencia([(0.9, DEITADA)], descricao="Pessoa deitada no chão."))
    linha = _uma(cenario)
    assert linha["classe_projetada"] == pa.VERDADEIRA_PROJETADA and linha["altura_est_m"] < pa.ALTURA_EM_PE_MIN_M
    assert linha["menciona_deitada"] is True and linha["motivo_associacao"] == ""


def test_hibrido_caixa_unica_sobre_pessoa_em_pe_com_descricao_deitada_e_associacao_desconhecida(cenario):
    # a regra da run_045_12/run_015_4 (#85 item 1): o VLM descreve alguem deitado, a caixa envolve um pedestre em pe
    _run(cenario[1], "run_002_1", "hibrido", "yolo+vlm", _evidencia([(0.9, EM_PE)], descricao="Pessoa deitada no chão."))
    linha = _uma(cenario)
    assert linha["altura_est_m"] == pytest.approx(1.7, abs=0.05)
    assert linha["classe_projetada"] == pa.AMBIGUO and linha["ambiguo"] == pa.AMBIGUO_ASSOCIACAO
    assert linha["motivo_associacao"] == "descricao_deitada_caixa_em_pe"
    assert linha["classe_melhor_caixa"] == pa.VERDADEIRA_PROJETADA            # a caixa estaria a <= 3 m: fica como sensibilidade


def test_hibrido_mais_pessoas_descritas_que_caixas_e_associacao_desconhecida(cenario):
    _run(cenario[1], "run_002_1", "hibrido", "yolo+vlm",
         _evidencia([(0.9, DEITADA)], descricao="Pessoa na lama e outra pessoa ao fundo."))
    linha = _uma(cenario)
    assert linha["ambiguo"] == pa.AMBIGUO_ASSOCIACAO and linha["motivo_associacao"] == "mais_pessoas_descritas_que_caixas"
    assert linha["n_pessoas_descritas"] == 2


def test_hibrido_caixa_em_pe_sem_citar_deitada_continua_pontuavel(cenario):
    _run(cenario[1], "run_002_1", "hibrido", "yolo+vlm", _evidencia([(0.9, EM_PE)], descricao="Pessoa de camisa clara."))
    assert _uma(cenario)["classe_projetada"] == pa.VERDADEIRA_PROJETADA


def test_vlm_only_nao_tem_caixa_mesmo_que_o_json_traga_deteccoes(cenario):
    _run(cenario[1], "run_003_1", "vlm_only", "vlm", _evidencia([(0.9, PE_CENTRO)]))
    linha = _uma(cenario)
    assert linha["classe_projetada"] == pa.AMBIGUO and linha["ambiguo"] == pa.AMBIGUO_SEM_CAIXA and linha["x_proj"] == ""


# ---------------------------------------------------------- sem projecao / truncamento
def test_raio_sem_interseccao_e_sem_projecao(cenario):
    # a 30 m de altura a borda superior do quadro toca o solo a ~248 m, alem do alcance da camera (200 m)
    _run(cenario[1], "run_004_1", "yolo_only", "yolo", _evidencia([(0.9, [400.0, 0.0, 500.0, 0.0])], z=30.0))
    linha = _uma(cenario)
    assert linha["classe_projetada"] == pa.SEM_PROJECAO and linha["motivo_sem_projecao"] == rp.MOTIVO_SEM_INTERSECCAO


def test_pose_nao_medida_e_evidencia_ausente_sao_sem_projecao(cenario):
    _run(cenario[1], "run_005_1", "yolo_only", "yolo", _evidencia([(0.9, PE_CENTRO)], pose_medida=False))
    _run(cenario[1], "run_006_1", "yolo_only", "yolo", None)
    linhas, _ = _rodar(cenario)
    assert [x["motivo_sem_projecao"] for x in linhas] == [rp.MOTIVO_POSE_NAO_MEDIDA, rp.MOTIVO_EVIDENCIA_AUSENTE]
    assert {x["classe_projetada"] for x in linhas} == {pa.SEM_PROJECAO}


def test_pe_truncado_por_tolerancia_e_borda_da_caixa_ficam_na_linha(cenario):
    # y2 = 536,2 (caso real da run_001_1): a regra antiga de 2 px nao pegava; 0,99 * 540 = 534,6 pega
    _run(cenario[1], "run_007_1", "yolo_only", "yolo", _evidencia([(0.9, [440.0, 300.0, 520.0, 536.2])]))
    linha = _uma(cenario)
    assert linha["pe_truncado"] is True and linha["bordas_caixa"] == "inferior"


def test_caixa_cortada_em_cima_registra_a_borda_sem_marcar_pe_truncado(cenario):
    _run(cenario[1], "run_007_1", "yolo_only", "yolo", _evidencia([(0.9, [440.0, 1.4, 520.0, 270.0])]))
    linha = _uma(cenario)
    assert linha["pe_truncado"] is False and linha["bordas_caixa"] == "superior"


def test_vies_do_pe_vai_para_a_linha(cenario):
    _run(cenario[1], "run_001_1", "yolo_only", "yolo", _evidencia([(0.9, PE_CENTRO)]))
    assert _uma(cenario)["desloc_pe_040_m"] == pytest.approx(0.40 / math.tan(math.radians(25.0)), abs=5e-3)


def test_run_invalida_e_ignorada_com_aviso(cenario):
    _run(cenario[1], "run_001_1", "yolo_only", "yolo", _evidencia([(0.9, PE_CENTRO)]), valida=False)
    linhas, avisos = _rodar(cenario)
    assert linhas == [] and any("valida=false" in a for a in avisos)


def test_heightmap_ausente_falha_explicita(cenario):
    raiz, campanha, cam = cenario
    _run(campanha, "run_001_1", "yolo_only", "yolo", _evidencia([(0.9, PE_CENTRO)]))
    (raiz / "apps" / "isaac_app" / "standalone" / "assets" / "terrains" / TERRENO / "heightmap.json").unlink()
    with pytest.raises(rp.RepontuacaoErro, match="heightmap"):
        _rodar(cenario)


# ----------------------------------------------- pareamento por confirmacao (#85 item 2)
def _manifest_de(campanha: Path, nome: str) -> tuple[Path, dict]:
    mf = campanha / nome / "manifest.json"
    return mf, json.loads(mf.read_text(encoding="utf-8"))


def test_referencia_trocada_por_outra_run_e_detectada_mesmo_com_mesma_cardinalidade(cenario):
    # o experimento do revisor: o manifest de A passa a apontar a evidencia de B (1 confirmacao cada)
    c = cenario[1]
    _run(c, "run_001_1", "yolo_only", "yolo", _evidencia([(0.9, PE_CENTRO)]), vitimas=((50.0, 50.0),))
    _run(c, "run_015_4", "yolo_only", "yolo", _evidencia([(0.9, PE_CENTRO)]))
    mf, m = _manifest_de(c, "run_015_4")
    m["deteccao"]["evidencias"] = ["/outra/maquina/search_evidence/busca_run_001_1/target_step_000.json"]
    mf.write_text(json.dumps(m), encoding="utf-8")
    linhas, _ = _rodar(cenario)
    trocada = next(x for x in linhas if x["run"] == "run_015_4")
    assert trocada["classe_projetada"] == pa.SEM_PROJECAO and trocada["motivo_sem_projecao"] == rp.MOTIVO_PAREAMENTO
    assert "lista de evidencias" in trocada["pareamento"]
    assert next(x for x in linhas if x["run"] == "run_001_1")["pareamento"] == "ok"      # a outra run segue intacta


def test_frame_t_wall_da_evidencia_diferente_do_status_log_e_divergencia(cenario):
    _run(cenario[1], "run_001_1", "yolo_only", "yolo", _evidencia([(0.9, PE_CENTRO)]))
    p = cenario[1].parent / "search_evidence" / "busca_run_001_1" / "target_step_000.json"
    ev = json.loads(p.read_text(encoding="utf-8"))
    ev["frame_t_wall"] += 3.0
    p.write_text(json.dumps(ev), encoding="utf-8")
    linha = _uma(cenario)
    assert linha["motivo_sem_projecao"] == rp.MOTIVO_PAREAMENTO and "frame_t_wall" in linha["pareamento"]


def test_mission_id_da_evidencia_diferente_da_run_e_divergencia(cenario):
    _run(cenario[1], "run_001_1", "yolo_only", "yolo", {**_evidencia([(0.9, PE_CENTRO)]), "mission_id": "outra_missao"})
    assert "mission_id da evidencia" in _uma(cenario)["pareamento"]


def test_mission_id_do_status_log_diferente_do_manifest_e_divergencia(cenario):
    c = cenario[1]
    _run(c, "run_001_1", "yolo_only", "yolo", _evidencia([(0.9, PE_CENTRO)]))
    mf, m = _manifest_de(c, "run_001_1")
    m["mission_id"] = "mis_de_outra_run"
    mf.write_text(json.dumps(m), encoding="utf-8")
    assert "mission_id do status.log" in _uma(cenario)["pareamento"]


def test_confirmacao_do_manifest_diferente_da_do_status_log_e_divergencia(cenario):
    c = cenario[1]
    _run(c, "run_001_1", "yolo_only", "yolo", _evidencia([(0.9, PE_CENTRO)]))
    mf, m = _manifest_de(c, "run_001_1")
    m["deteccao"]["confirmacoes"][0]["conf_yolo"] = 0.51
    mf.write_text(json.dumps(m), encoding="utf-8")
    assert "tool/backend/confianca" in _uma(cenario)["pareamento"]


def test_quantidade_de_confirmacoes_diferente_e_por_run_mas_nao_aborta_a_campanha(cenario):
    c = cenario[1]
    _run(c, "run_001_1", "yolo_only", "yolo", _evidencia([(0.9, PE_CENTRO)]))
    _run(c, "run_002_1", "yolo_only", "yolo", _evidencia([(0.9, PE_CENTRO)]))
    mf, m = _manifest_de(c, "run_001_1")
    m["deteccao"]["confirmacoes"].append(dict(m["deteccao"]["confirmacoes"][0]))
    mf.write_text(json.dumps(m), encoding="utf-8")
    linhas, _ = _rodar(cenario)
    assert [x["pareamento"][:21] for x in linhas] == ["pareamento_divergente"] * 2 + ["ok"]
    assert linhas[-1]["classe_projetada"] == pa.VERDADEIRA_PROJETADA


def test_sem_status_log_nao_ha_como_verificar_o_pareamento(cenario):
    _run(cenario[1], "run_001_1", "yolo_only", "yolo", _evidencia([(0.9, PE_CENTRO)]), status_log=False)
    linha = _uma(cenario)
    assert linha["motivo_sem_projecao"] == rp.MOTIVO_NAO_VERIFICAVEL and linha["classe_projetada"] == pa.SEM_PROJECAO


def test_falta_de_evidencia_e_por_confirmacao_nao_por_run(cenario):
    c = cenario[1]
    _run_multi(c, "run_001_1", "yolo_only", [("yolo", _evidencia([(0.9, PE_CENTRO)])), ("yolo", None), ("yolo", _evidencia([(0.9, PE_CENTRO)]))])
    linhas, _ = _rodar(cenario)
    assert [x["pareamento"] for x in linhas] == ["ok", rp.MOTIVO_EVIDENCIA_AUSENTE, "ok"]
    assert [x["classe_projetada"] for x in linhas] == [pa.VERDADEIRA_PROJETADA, pa.SEM_PROJECAO, pa.VERDADEIRA_PROJETADA]


@pytest.mark.parametrize("caminho", ["/x/search_evidence/../../segredo.json", "/x/search_evidence/", "/x/outro_lugar/a.json",
                                     "/x/search_evidence/C:/a.json", "/x/search_evidence/b//a.json"])
def test_caminho_fora_do_diretorio_de_evidencias_e_recusado(tmp_path, caminho):
    assert rp.caminho_evidencia(tmp_path / "search_evidence", caminho) is None


def test_caminho_valido_resolve_sob_o_diretorio_escolhido(tmp_path):
    base = tmp_path / "search_evidence"
    assert rp.caminho_evidencia(base, "C:\\runs\\search_evidence\\busca_1\\a.json") == base / "busca_1" / "a.json"


def test_evidencia_apontando_para_fora_do_diretorio_nao_e_lida(cenario):
    c = cenario[1]
    _run(c, "run_001_1", "yolo_only", "yolo", _evidencia([(0.9, PE_CENTRO)]))
    for nome in ("manifest.json", "status.log"):
        p = c / "run_001_1" / nome
        p.write_text(p.read_text(encoding="utf-8").replace("search_evidence/busca_run_001_1", "search_evidence/../../busca"), encoding="utf-8")
    assert "fora de search_evidence" in _uma(cenario)["pareamento"]


def test_dois_confirmacoes_com_o_mesmo_arquivo_de_evidencia_colidem(cenario):
    c = cenario[1]
    _run(c, "run_001_1", "yolo_only", "yolo", _evidencia([(0.9, PE_CENTRO)]))
    _run(c, "run_002_1", "yolo_only", "yolo", _evidencia([(0.9, PE_CENTRO)]))
    for nome in ("manifest.json", "status.log"):       # a run_002_1 passa a referenciar o arquivo da run_001_1 (mesmo frame)
        p = c / "run_002_1" / nome
        p.write_text(p.read_text(encoding="utf-8").replace("busca_run_002_1", "busca_run_001_1"), encoding="utf-8")
    linhas, avisos = _rodar(cenario)
    assert {x["motivo_sem_projecao"] for x in linhas} == {rp.MOTIVO_COLISAO} and len([a for a in avisos if "NAO verificados" not in a]) == 1
    assert {x["classe_projetada"] for x in linhas} == {pa.SEM_PROJECAO}


# ------------------- pareamento pelas chaves da confirmacao no manifest (#86 item 2); legado (c01) pelo status.log
def _duas_confirmacoes_iguais(c: Path, **kw) -> None:
    """Duas confirmacoes com o MESMO tool/backend/confianca e frames diferentes (o caso que o `zip` nao distingue)."""
    ev = _evidencia([(0.9, PE_CENTRO)])
    _run_multi(c, "run_001_1", "yolo_only", [("yolo", ev), ("yolo", ev)], vitimas=((X_CENTRO + 0.5, 0.5),), **kw)


def test_manifest_novo_pareia_pelas_chaves_da_confirmacao_sem_status_log(cenario):
    _duas_confirmacoes_iguais(cenario[1], campos_novos=True, status_log=False)
    linhas, avisos = _rodar(cenario)
    assert [x["pareamento"] for x in linhas] == ["ok", "ok"] and not [a for a in avisos if "NAO verificados" not in a]
    assert [x["evidencia"] for x in linhas] == ["busca_run_001_1/target_step_000.json", "busca_run_001_1/target_step_001.json"]
    assert {x["classe_projetada"] for x in linhas} == {pa.VERDADEIRA_PROJETADA}


def test_manifest_novo_ordem_das_confirmacoes_nao_importa(cenario):
    # o experimento do revisor: inverter as confirmacoes do manifest. Pelo status.log (zip) cada uma seria ligada ao
    # frame errado; pelas chaves, cada confirmacao continua com a PROPRIA evidencia
    c = cenario[1]
    _duas_confirmacoes_iguais(c, campos_novos=True)
    mf, m = _manifest_de(c, "run_001_1")
    m["deteccao"]["confirmacoes"].reverse()
    m["deteccao"]["evidencias"].reverse()
    mf.write_text(json.dumps(m), encoding="utf-8")
    linhas, _ = _rodar(cenario)
    assert [x["pareamento"] for x in linhas] == ["ok", "ok"]
    assert [x["evidencia"] for x in linhas] == ["busca_run_001_1/target_step_001.json", "busca_run_001_1/target_step_000.json"]


def test_manifest_novo_evidencia_trocada_entre_confirmacoes_e_divergencia(cenario):
    # mesma cardinalidade, tool/backend/confianca iguais: so o carimbo do frame denuncia a troca de referencia
    c = cenario[1]
    _duas_confirmacoes_iguais(c, campos_novos=True)
    mf, m = _manifest_de(c, "run_001_1")
    a, b = m["deteccao"]["confirmacoes"]
    a["evidencia"], b["evidencia"] = b["evidencia"], a["evidencia"]
    m["deteccao"]["evidencias"].reverse()
    mf.write_text(json.dumps(m), encoding="utf-8")
    linhas, _ = _rodar(cenario)
    assert [x["classe_projetada"] for x in linhas] == [pa.SEM_PROJECAO, pa.SEM_PROJECAO]
    assert all(x["motivo_sem_projecao"] == rp.MOTIVO_PAREAMENTO and "frame_t_wall" in x["pareamento"] for x in linhas)


def test_manifest_novo_referencia_de_outra_run_com_mesma_cardinalidade_e_divergencia(cenario):
    c = cenario[1]
    _run(c, "run_001_1", "yolo_only", "yolo", _evidencia([(0.9, PE_CENTRO)], t=1000.0), vitimas=((50.0, 50.0),), campos_novos=True)
    _run(c, "run_015_4", "yolo_only", "yolo", _evidencia([(0.9, PE_CENTRO)], t=2000.0), campos_novos=True)
    mf, m = _manifest_de(c, "run_015_4")
    m["deteccao"]["confirmacoes"][0]["evidencia"] = "/outra/maquina/search_evidence/busca_run_001_1/target_step_000.json"
    m["deteccao"]["evidencias"] = [m["deteccao"]["confirmacoes"][0]["evidencia"]]
    mf.write_text(json.dumps(m), encoding="utf-8")
    linhas, _ = _rodar(cenario)
    trocada = next(x for x in linhas if x["run"] == "run_015_4")
    assert trocada["motivo_sem_projecao"] == rp.MOTIVO_PAREAMENTO and "frame_t_wall" in trocada["pareamento"]
    assert next(x for x in linhas if x["run"] == "run_001_1")["pareamento"] == "ok"


def test_manifest_novo_lista_de_evidencias_removida_de_um_lado_e_divergencia_da_run(cenario):
    c = cenario[1]
    _duas_confirmacoes_iguais(c, campos_novos=True)
    mf, m = _manifest_de(c, "run_001_1")
    m["deteccao"]["evidencias"] = m["deteccao"]["evidencias"][:1]
    mf.write_text(json.dumps(m), encoding="utf-8")
    linhas, _ = _rodar(cenario)
    assert all("deteccao.evidencias" in x["pareamento"] for x in linhas)


def test_manifest_novo_mission_id_da_confirmacao_diferente_do_manifest_e_divergencia(cenario):
    c = cenario[1]
    _run(c, "run_001_1", "yolo_only", "yolo", _evidencia([(0.9, PE_CENTRO)]), campos_novos=True)
    mf, m = _manifest_de(c, "run_001_1")
    m["deteccao"]["confirmacoes"][0]["mission_id"] = "mis_de_outra_run"
    mf.write_text(json.dumps(m), encoding="utf-8")
    assert "mission_id da confirmacao" in _uma(cenario)["pareamento"]


def test_manifest_novo_mission_id_da_evidencia_diferente_da_confirmacao_e_divergencia(cenario):
    _run(cenario[1], "run_001_1", "yolo_only", "yolo", {**_evidencia([(0.9, PE_CENTRO)]), "mission_id": "outra"}, campos_novos=True)
    assert "mission_id da evidencia" in _uma(cenario)["pareamento"]


def _com_t_sim(cenario, t_manifest, t_evidencia):
    c = cenario[1]
    ev = _evidencia([(0.9, PE_CENTRO)])
    if t_evidencia is not None:
        ev["frame_t_sim"] = t_evidencia
    _run(c, "run_001_1", "yolo_only", "yolo", ev, campos_novos=True)
    mf, m = _manifest_de(c, "run_001_1")
    m["deteccao"]["confirmacoes"][0]["frame_t_sim"] = t_manifest
    mf.write_text(json.dumps(m), encoding="utf-8")
    return _uma(cenario)


def test_manifest_novo_frame_t_sim_igual_pareia(cenario):
    assert _com_t_sim(cenario, 177.096, 177.096)["pareamento"] == "ok"


def test_manifest_novo_frame_t_sim_da_evidencia_divergente_e_pareamento_divergente(cenario):
    # o experimento do revisor: so o relogio simulado difere (177,096 x 178,096), frame_t_wall e mission_id iguais
    linha = _com_t_sim(cenario, 177.096, 178.096)
    assert linha["motivo_sem_projecao"] == rp.MOTIVO_PAREAMENTO and "frame_t_sim" in linha["pareamento"]


def test_manifest_novo_frame_t_sim_dentro_da_tolerancia_declarada_pareia(cenario):
    assert _com_t_sim(cenario, 177.096, 177.096 + rp.TOL_FRAME_SIM_S / 2)["pareamento"] == "ok"
    assert "frame_t_sim" in _com_t_sim(cenario, 177.096, 177.096 + 10 * rp.TOL_FRAME_SIM_S)["pareamento"]


def test_manifest_novo_frame_t_sim_numerico_na_confirmacao_e_ausente_na_evidencia_diverge(cenario):
    assert "frame_t_sim" in _com_t_sim(cenario, 177.096, None)["pareamento"]


def test_manifest_novo_frame_t_sim_nulo_na_confirmacao_e_numerico_na_evidencia_diverge(cenario):
    assert "frame_t_sim" in _com_t_sim(cenario, None, 177.096)["pareamento"]


def test_manifest_novo_frame_t_sim_nulo_dos_dois_lados_pareia(cenario):
    assert _com_t_sim(cenario, None, None)["pareamento"] == "ok"


def test_manifest_novo_sem_frame_t_wall_na_confirmacao_nao_pontua(cenario):
    c = cenario[1]
    _run(c, "run_001_1", "yolo_only", "yolo", _evidencia([(0.9, PE_CENTRO)]), campos_novos=True)
    mf, m = _manifest_de(c, "run_001_1")
    m["deteccao"]["confirmacoes"][0]["frame_t_wall"] = None
    mf.write_text(json.dumps(m), encoding="utf-8")
    linha = _uma(cenario)
    assert linha["motivo_sem_projecao"] == rp.MOTIVO_PAREAMENTO and "sem frame_t_wall" in linha["pareamento"]


def test_manifest_novo_confirmacao_sem_evidencia_e_ausente_so_ela(cenario):
    c = cenario[1]
    _run_multi(c, "run_001_1", "yolo_only", [("yolo", _evidencia([(0.9, PE_CENTRO)])), ("yolo", None)], campos_novos=True)
    linhas, _ = _rodar(cenario)
    assert [x["pareamento"] for x in linhas] == ["ok", rp.MOTIVO_EVIDENCIA_AUSENTE]


def test_manifest_antigo_sem_chaves_segue_pelo_status_log(cenario):
    # c01: as confirmacoes nao tem mission_id/frame_t_wall/evidencia; o caminho legado continua valido (e exige status.log)
    c = cenario[1]
    _duas_confirmacoes_iguais(c)
    assert [x["pareamento"] for x in _rodar(cenario)[0]] == ["ok", "ok"]
    mf, m = _manifest_de(c, "run_001_1")
    assert all("frame_t_wall" not in x for x in m["deteccao"]["confirmacoes"])
    (c / "run_001_1" / "status.log").unlink()
    assert {x["motivo_sem_projecao"] for x in _rodar(cenario)[0]} == {rp.MOTIVO_NAO_VERIFICAVEL}


def test_manifest_parcial_com_so_algumas_chaves_usa_o_caminho_legado(cenario):
    c = cenario[1]
    _run(c, "run_001_1", "yolo_only", "yolo", _evidencia([(0.9, PE_CENTRO)]), campos_novos=True)
    mf, m = _manifest_de(c, "run_001_1")
    del m["deteccao"]["confirmacoes"][0]["mission_id"]
    mf.write_text(json.dumps(m), encoding="utf-8")
    assert _uma(cenario)["pareamento"] == "ok"       # status.log presente: pareia como no c01


# ----------------------------------------------- proveniencia: calibracao e cena (#85 item 7)
def test_linha_registra_calibracao_hashes_e_terreno(cenario):
    _run(cenario[1], "run_001_1", "yolo_only", "yolo", _evidencia([(0.9, PE_CENTRO)]))
    linha = _uma(cenario)
    assert linha["yaml_aplicado_sha256"] == "yy" * 32 and linha["yaml_run_sha256"] == "ab" * 32
    assert (linha["fx"], linha["fy"]) == (CAM.fx, CAM.fy) and (linha["cx"], linha["cy"]) == (480.0, 270.0)
    assert linha["orientation_mode"] == "forward_down" and linha["pitch_down_deg"] == 25.0 and linha["alcance_m"] == 200.0
    assert linha["cena_hash"] == "cc" * 32 and linha["terreno"] == TERRENO and len(linha["heightmap_sha256"]) == 64


def test_cena_do_manifest_diferente_da_do_ground_truth_nao_pontua(cenario):
    c = cenario[1]
    _run(c, "run_001_1", "yolo_only", "yolo", _evidencia([(0.9, PE_CENTRO)]))
    mf, m = _manifest_de(c, "run_001_1")
    m["config"]["cena_hash"] = "dd" * 32
    mf.write_text(json.dumps(m), encoding="utf-8")
    linha = _uma(cenario)
    assert linha["motivo_sem_projecao"] == rp.MOTIVO_CENA and linha["classe_projetada"] == pa.SEM_PROJECAO


def test_terreno_do_manifest_diferente_do_ground_truth_nao_pontua(cenario):
    c = cenario[1]
    _run(c, "run_001_1", "yolo_only", "yolo", _evidencia([(0.9, PE_CENTRO)]))
    gt = c / "run_001_1" / "ground_truth.json"
    j = json.loads(gt.read_text(encoding="utf-8"))
    j["terrain"] = "outro"
    gt.write_text(json.dumps(j), encoding="utf-8")
    assert _uma(cenario)["motivo_sem_projecao"] == rp.MOTIVO_CENA


# ------------- camera e terreno APLICADOS x boot do Isaac da run (#86 item 7)
PESSOAS_ISAAC = {"count": 4, "seed": 1, "victims": {"count": 2, "seed": 1}}


def _log_isaac(campanha: Path, seed=1, *, camera=None, terreno=TERRENO, pessoas=None, com_linha=True) -> None:
    """`logs/isaac_seed<seed>.log` com a linha `Config carregada:` (repr de dict, como o main.py imprime)."""
    cfg = {"world": {"terrain": terreno}, "people": PESSOAS_ISAAC if pessoas is None else pessoas,
           "sensors": {"camera": CAMERA if camera is None else camera}}
    (campanha / "logs").mkdir(exist_ok=True)
    corpo = ("[setup] ruido antes\n" + (f"Config carregada: {cfg!r}\n" if com_linha else "") + "[setup] ruido depois\n")
    (campanha / "logs" / f"isaac_seed{seed}.log").write_text(corpo, encoding="utf-8")


def _run_com_cena_do_isaac(cenario, **kw) -> None:
    """Run cujo `cena_hash` (manifest e GT) e o REAL: people do Isaac + o heightmap em disco; e o log do Isaac."""
    raiz, c, _ = cenario
    hm = json.loads((raiz / "apps/isaac_app/standalone/assets/terrains" / TERRENO / "heightmap.json").read_text(encoding="utf-8"))
    hash_real = rp.gtm.cena_hash(PESSOAS_ISAAC, hm)
    _run(c, "run_001_1", "yolo_only", "yolo", _evidencia([(0.9, PE_CENTRO)]))
    for nome in ("manifest.json", "ground_truth.json"):
        p = c / "run_001_1" / nome
        j = json.loads(p.read_text(encoding="utf-8"))
        (j["config"] if nome == "manifest.json" else j)["cena_hash"] = hash_real
        p.write_text(json.dumps(j), encoding="utf-8")
    _log_isaac(c, **kw)


def test_calibracao_e_terreno_aplicados_iguais_aos_do_isaac_pontuam(cenario):
    _run_com_cena_do_isaac(cenario)
    linhas, avisos = _rodar(cenario)
    assert linhas[0]["classe_projetada"] == pa.VERDADEIRA_PROJETADA and linhas[0]["pareamento"] == "ok"
    assert not any("NAO verificados" in a for a in avisos)


def test_camera_aplicada_diferente_da_do_isaac_e_calibracao_divergente(cenario):
    # o experimento do revisor: 35 graus em vez dos 25 registrados mudaria 1,6 m para 4,8 m e ainda pareava `ok`
    _run_com_cena_do_isaac(cenario, camera={**CAMERA, "pitch_down_deg": 35.0})
    linha = _rodar(cenario)[0][0]
    assert linha["classe_projetada"] == pa.SEM_PROJECAO and linha["motivo_sem_projecao"] == rp.MOTIVO_CALIBRACAO
    assert "pitch_down_deg" in linha["pareamento"]


@pytest.mark.parametrize("campo,valor,nome", [("focal_length_mm", 24.0, "fx"), ("position", [0.30, 0.0, -0.01], "offset_corpo"),
                                              ("width", 1280, "width")])
def test_cada_parametro_da_camera_e_conferido(cenario, campo, valor, nome):
    _run_com_cena_do_isaac(cenario, camera={**CAMERA, campo: valor})
    assert nome in _rodar(cenario)[0][0]["pareamento"]


def test_heightmap_aplicado_diferente_do_da_aquisicao_e_calibracao_divergente(cenario):
    # o outro experimento do revisor: elevar o heightmap em 1 m trocava a classe com o mesmo `cena_hash` declarado
    _run_com_cena_do_isaac(cenario)
    raiz = cenario[0]
    p = raiz / "apps/isaac_app/standalone/assets/terrains" / TERRENO / "heightmap.json"
    hm = json.loads(p.read_text(encoding="utf-8"))
    hm["z"] = [1.0] * len(hm["z"])
    p.write_text(json.dumps(hm), encoding="utf-8")
    linha = _rodar(cenario)[0][0]
    assert linha["motivo_sem_projecao"] == rp.MOTIVO_CALIBRACAO and "cena_hash" in linha["pareamento"]


def test_terreno_do_log_do_isaac_diferente_do_aplicado_e_divergente(cenario):
    _run_com_cena_do_isaac(cenario, terreno="outro_terreno")
    linha = _rodar(cenario)[0][0]
    assert linha["motivo_sem_projecao"] == rp.MOTIVO_CALIBRACAO and "outro_terreno" in linha["pareamento"]


def test_log_do_isaac_e_o_da_seed_da_run(cenario):
    _run_com_cena_do_isaac(cenario)
    _log_isaac(cenario[1], seed=2, camera={**CAMERA, "pitch_down_deg": 35.0})     # outro boot: nao vale para a seed 1
    assert _rodar(cenario)[0][0]["pareamento"] == "ok"


def test_sem_log_do_isaac_a_run_pontua_e_o_aviso_lista_a_lacuna(cenario):
    _run(cenario[1], "run_001_1", "yolo_only", "yolo", _evidencia([(0.9, PE_CENTRO)]))
    linhas, avisos = _rodar(cenario)
    assert linhas[0]["classe_projetada"] == pa.VERDADEIRA_PROJETADA
    assert any("run_001_1" in a and "NAO verificados" in a and "seed 1" in a for a in avisos)


def test_log_sem_a_linha_de_config_tambem_nao_e_verificavel(cenario):
    _run_com_cena_do_isaac(cenario, com_linha=False)
    linhas, avisos = _rodar(cenario)
    assert linhas[0]["pareamento"] == "ok" and any("NAO verificados" in a for a in avisos)


def test_cli_aceita_logs_em_outro_diretorio(cenario, tmp_path, capsys):
    pytest.importorskip("yaml")
    raiz, campanha, _ = cenario
    _run_com_cena_do_isaac(cenario, camera={**CAMERA, "pitch_down_deg": 35.0})
    (campanha / "logs").rename(tmp_path / "meus_logs")
    sim = _sim_yaml(tmp_path)
    assert rp.main([str(campanha), "--sim-yaml", str(sim), "--raiz", str(raiz), "--logs", str(tmp_path / "meus_logs")]) == 0
    linhas = list(csv.DictReader((campanha / rp.ARQ_LINHAS).open(encoding="utf-8")))
    assert linhas[0]["motivo_sem_projecao"] == rp.MOTIVO_CALIBRACAO


# -------------------------------------------------------------------- resumo
def _linhas_resumo(cenario):
    c = cenario[1]
    _run(c, "run_001_1", "hibrido", "yolo+vlm", _evidencia([(0.9, DEITADA)], descricao="Pessoa deitada."))      # verdadeira
    _run(c, "run_002_1", "hibrido", "yolo+vlm", _evidencia([(0.9, DEITADA)], descricao="Pessoa deitada."), vitimas=((0.0, 20.0),))   # fp
    _run(c, "run_003_1", "hibrido", "yolo+vlm", _evidencia([(0.9, PE_CENTRO), (0.8, [100, 100, 150, 300])]))  # varias caixas
    _run(c, "run_004_1", "hibrido", "yolo+vlm", _evidencia([(0.9, EM_PE)], descricao="Pessoa deitada."))      # associacao desconhecida
    _run(c, "run_005_1", "vlm_only", "vlm", _evidencia([]))                                                   # sem caixa
    _run(c, "run_006_1", "yolo_only", "yolo", _evidencia([(0.9, [440.0, 300.0, 520.0, 538.0])]))              # verdadeira? (pe truncado)
    return _rodar(cenario)[0]


def test_resumo_por_condicao_cobertura_fracao_e_sensibilidades(cenario):
    resumo = {r["condicao"]: r for r in rp.resumir(_linhas_resumo(cenario), 3.0, 2.0)}
    h = resumo["hibrido"]
    assert (h["n_confirmacoes"], h["verdadeira_projetada"], h["falso_positivo_projetado"]) == (4, 1, 1)
    assert (h["ambiguo_caixas_multiplas"], h["ambiguo_associacao_desconhecida"], h["ambiguo_sem_caixa"]) == (1, 1, 0)
    assert h["pontuaveis"] == 2 and h["cobertura"] == pytest.approx(2 / 4)
    assert h["frac_proxima"] == pytest.approx(0.5) and h["frac_pior_caso"] == pytest.approx(1 / 4)
    assert h["n_original_verdadeira"] == 4                       # o criterio antigo contava as 4
    d_verd, d_fp = math.hypot(0.5, 0.5), math.hypot(X_CENTRO, 20.0)
    assert h["erro_medio_pos_m"] == pytest.approx((d_verd + d_fp) / 2, abs=0.02)
    assert (h["n_melhor_caixa"], h["proximas_melhor_caixa"]) == (4, 3)           # sensibilidade: ambiguos entram pela caixa escolhida
    assert h["frac_melhor_caixa"] == pytest.approx(3 / 4)
    v = resumo["vlm_only"]
    assert v["ambiguo_sem_caixa"] == 1 and v["pontuaveis"] == 0 and v["cobertura"] == 0.0 and math.isnan(v["frac_proxima"])
    assert resumo[rp.CONDICAO_TODAS]["n_confirmacoes"] == 6
    assert list(h) == rp.COLUNAS_RESUMO


def test_resumo_sensibilidade_sem_caixas_truncadas(cenario):
    y = {r["condicao"]: r for r in rp.resumir(_linhas_resumo(cenario), 3.0, 2.0)}["yolo_only"]
    assert (y["pe_truncado"], y["pontuaveis"], y["pontuaveis_sem_truncados"], y["proximas_sem_truncados"]) == (1, 1, 0, 0)
    assert math.isnan(y["frac_sem_truncados"])
    h = {r["condicao"]: r for r in rp.resumir(_linhas_resumo(cenario), 3.0, 2.0)}["hibrido"]
    assert (h["pe_truncado"], h["pontuaveis_sem_truncados"], h["frac_sem_truncados"]) == (0, 2, pytest.approx(0.5))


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


def test_resumo_igual_ao_do_agregador_sobre_o_csv_por_confirmacao(cenario, tmp_path):
    """O agregador recomputa o resumo a partir do CSV por confirmacao: mesma conta que `resumir` (uma fonte de verdade por teste)."""
    p = ROOT.parent / ".zcode" / "skills" / "analise-resultados" / "scripts" / "agregar_runs.py"
    if not p.is_file():
        pytest.skip("agregar_runs.py fora do checkout (submodulo isolado)")
    spec = importlib.util.spec_from_file_location("agregar_runs_ref2", p)
    ag = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = ag
    spec.loader.exec_module(ag)
    linhas = _linhas_resumo(cenario)
    rp._escrever(tmp_path / "l.csv", rp.COLUNAS, linhas)
    lidas = list(csv.DictReader((tmp_path / "l.csv").open(encoding="utf-8")))
    ref = {r["condicao"]: r for r in rp.resumir(linhas, 3.0, 2.0)}
    for cond, r in ag.resumir_projecao(lidas).items():
        for col in ("n_confirmacoes", "pontuaveis", "verdadeira_projetada", "ambiguo_sem_caixa", "ambiguo_caixas_multiplas",
                    "ambiguo_associacao_desconhecida", "pe_truncado", "pontuaveis_sem_truncados", "proximas_sem_truncados"):
            assert r[col] == ref[cond][col], (cond, col)
        for col in ("cobertura", "frac_proxima", "frac_ic_lo", "frac_ic_hi", "erro_medio_pos_m"):
            assert r[col] == pytest.approx(ref[cond][col], abs=2e-4, nan_ok=True), (cond, col)


# ---------------------------------------------------------------------- CLI
def _sim_yaml(tmp_path: Path, extra: str = "") -> Path:
    sim = tmp_path / "sim.yaml"
    sim.write_text("sensors:\n  camera:\n" + "".join(f"    {k}: {v}\n" for k, v in CAMERA.items()) + extra, encoding="utf-8")
    return sim


def test_cli_grava_csv_ao_lado_e_nunca_toca_no_manifest(cenario, tmp_path, capsys):
    pytest.importorskip("yaml")
    raiz, campanha, _ = cenario
    _run(campanha, "run_001_1", "yolo_only", "yolo", _evidencia([(0.9, PE_CENTRO)]))
    sim = _sim_yaml(tmp_path)
    antes = {p: hashlib.sha256(p.read_bytes()).hexdigest() for p in campanha.rglob("*") if p.is_file()}
    assert rp.main([str(campanha), "--sim-yaml", str(sim), "--raiz", str(raiz), "--raio-alvo", "3.0"]) == 0
    assert {p: hashlib.sha256(p.read_bytes()).hexdigest() for p in antes} == antes      # nada pre-existente mudou
    linhas = list(csv.DictReader((campanha / rp.ARQ_LINHAS).open(encoding="utf-8")))
    resumo = list(csv.DictReader((campanha / rp.ARQ_RESUMO).open(encoding="utf-8")))
    assert list(linhas[0]) == rp.COLUNAS and linhas[0]["classe_projetada"] == pa.VERDADEIRA_PROJETADA
    assert linhas[0]["yaml_aplicado_sha256"] == hashlib.sha256(sim.read_bytes()).hexdigest()
    assert [r["condicao"] for r in resumo] == ["yolo_only", rp.CONDICAO_TODAS] and resumo[0]["frac_proxima"] == "1"
    saida = capsys.readouterr().out
    assert "yolo_only" in saida and "NAO e identificacao" in saida


def test_cli_sem_camera_no_sim_yaml_falha(cenario, tmp_path, capsys):
    pytest.importorskip("yaml")
    raiz, campanha, _ = cenario
    _run(campanha, "run_001_1", "yolo_only", "yolo", _evidencia([(0.9, PE_CENTRO)]))
    sim = tmp_path / "sim.yaml"
    sim.write_text("sensors:\n  lidar: {}\n", encoding="utf-8")
    assert rp.main([str(campanha), "--sim-yaml", str(sim), "--raiz", str(raiz)]) == 2
    assert "sensors.camera" in capsys.readouterr().err


def test_cli_rejeita_orientacao_de_camera_nao_suportada(cenario, tmp_path, capsys):
    pytest.importorskip("yaml")
    raiz, campanha, _ = cenario
    _run(campanha, "run_001_1", "yolo_only", "yolo", _evidencia([(0.9, PE_CENTRO)]))
    sim = _sim_yaml(tmp_path, extra="    orientation_mode: look_at_target\n")
    assert rp.main([str(campanha), "--sim-yaml", str(sim), "--raiz", str(raiz)]) == 2
    assert "orientation_mode" in capsys.readouterr().err


# ----------------------------------------------------- c02 (#92): a caixa escolhida pelo agente e a que se projeta
def _evidencia_c02(box, backend_box="yolo", **kw):
    ev = _evidencia([(0.9, PE_CENTRO)], **kw)       # a `best` do YOLO e OUTRA caixa (a de pe no centro)
    ev["confirmacao"] = {"found": True, "posture": "lying", "box": box, "box_origem": backend_box, "abstain": False,
                         "motivo": "", "box_conf": 0.7}
    return ev


def test_confirmacao_estruturada_projeta_a_caixa_escolhida_e_nao_a_best(cenario):
    # vitima ao lado da DEITADA; a caixa em pe (best) apontaria para outro lugar
    _run(cenario[1], "run_001_1", "hibrido", "yolo+vlm", _evidencia_c02(DEITADA), vitimas=((X_CENTRO + 0.3, 0.2),))
    linha = _uma(cenario)
    assert linha["alvo"] == pa.ALVO_CAIXA_ESCOLHIDA and linha["ambiguo"] == "" and linha["n_caixas"] == 1
    assert (linha["x1"], linha["y1"], linha["x2"], linha["y2"]) == tuple(DEITADA)
    assert linha["classe_projetada"] == pa.VERDADEIRA_PROJETADA


def test_confirmacao_estruturada_do_vlm_only_e_pontuavel_por_projecao(cenario):
    # na c01 o vlm_only nao tinha caixa (sem_caixa); na c02 a caixa normalizada do VLM (ja em pixels) e projetada
    _run(cenario[1], "run_001_1", "vlm_only", "vlm", _evidencia_c02(DEITADA, "vlm"), vitimas=((X_CENTRO + 0.3, 0.2),))
    linha = _uma(cenario)
    assert linha["alvo"] == pa.ALVO_CAIXA_ESCOLHIDA and linha["classe_projetada"] == pa.VERDADEIRA_PROJETADA


def test_confirmacao_estruturada_nao_confirmada_ou_invalida_cai_na_regra_antiga():
    assert pa.caixa_escolhida({"found": False, "box": [1, 2, 3, 4]}) is None
    assert pa.caixa_escolhida({"found": True, "box": None}) is None
    assert pa.caixa_escolhida({"found": True, "box": [5, 5, 1, 1]}) is None
    assert pa.caixa_escolhida({"found": True, "box": [1, 2, float("nan"), 4]}) is None
    assert pa.caixa_escolhida(None) is None
    conta = {"found": True, "posture": "lying", "abstain": False, "box": [1, 2, 3, 4], "box_conf": 0.6}
    assert pa.caixa_escolhida(conta) == {"bbox_xyxy": [1.0, 2.0, 3.0, 4.0], "confidence": 0.6}
    # a mesma regra do manifest: standing, abstencao ou found sem caixa valida nao contam (#96)
    assert pa.caixa_escolhida({**conta, "posture": "standing"}) is None
    assert pa.caixa_escolhida({**conta, "abstain": True}) is None
    assert pa.caixa_escolhida({**conta, "abstain": None}) is None


# ----------------------------------------------------- #109 (achado 11): a repontuacao respeita `associacao_quadro`
def _assoc_pose(associacao: str, motivo: str = "") -> dict:
    bloco = {"associacao": associacao, "base": "simulacao", "dt_s": 0.02 if associacao == "origem" else None,
             "tol_s": 0.1, "motivo": motivo}
    return {"pose": bloco, "camera_info": {**bloco, "associacao": "origem", "motivo": ""}}


def test_evidencia_legada_da_c01_sem_o_bloco_mantem_o_comportamento_e_declara_legado(cenario):
    _run(cenario[1], "run_001_1", "yolo_only", "yolo", _evidencia([(0.9, PE_CENTRO)]))     # sem `associacao_quadro`
    linha = _uma(cenario)
    assert linha["classe_projetada"] == pa.VERDADEIRA_PROJETADA and linha["associacao"] == rp.ASSOCIACAO_LEGADO == "legado"
    assert linha["associacao_motivo"] == "" and linha["motivo_sem_projecao"] == ""


def test_evidencia_com_pose_associada_pela_origem_reponta_como_antes(cenario):
    ev = {**_evidencia([(0.9, PE_CENTRO)]), "associacao_quadro": _assoc_pose("origem")}
    _run(cenario[1], "run_001_1", "yolo_only", "yolo", ev)
    linha = _uma(cenario)
    assert linha["classe_projetada"] == pa.VERDADEIRA_PROJETADA and linha["associacao"] == "origem"
    assert linha["x_proj"] != "" and linha["dist_vitima_m"] != ""


def test_pose_de_parede_x_imagem_sim_nao_reponta_e_o_motivo_vem_do_bloco(cenario):
    """Sondagem do Codex (achado 11): pose recebida (`pose_medida=true`) mas nao associada pela origem: o manifest oficial
    da `nao_verificavel`; a repontuacao dava `verdadeira_projetada`. Agora: `sem_projecao` com `pose_nao_associada`."""
    motivo = "base temporal distinta: quadro em simulacao, poses na base parede"
    ev = {**_evidencia([(0.9, PE_CENTRO)]), "associacao_quadro": _assoc_pose("indisponivel", motivo)}
    assert ev["pose_medida"] is True and ev["pose"]["z"] == 3.0
    _run(cenario[1], "run_001_1", "yolo_only", "yolo", ev)
    linha = _uma(cenario)
    assert linha["classe_projetada"] == pa.SEM_PROJECAO and linha["motivo_sem_projecao"] == "pose_nao_associada"
    assert (linha["associacao"], linha["associacao_motivo"]) == ("indisponivel", motivo)
    assert linha["x_proj"] == "" and linha["dist_vitima_m"] == "" and linha["drone_x"] == ""      # nada projetado
    resumo = rp.resumir([linha], 3.0, 2.0)
    assert resumo[-1]["sem_projecao"] == 1 and resumo[-1]["verdadeira_projetada"] == 0 and resumo[-1]["pontuaveis"] == 0


@pytest.mark.parametrize("bloco", [{}, {"pose": None}, {"pose": {"associacao": "recepcao"}}, {"pose": {}}, "origem", None],
                         ids=["vazio", "pose_nula", "recepcao", "pose_vazia", "tipo_errado", "nulo"])
def test_bloco_presente_mas_malformado_nunca_conta_como_associado(cenario, bloco):
    ev = {**_evidencia([(0.9, PE_CENTRO)]), "associacao_quadro": bloco}
    _run(cenario[1], "run_001_1", "yolo_only", "yolo", ev)
    linha = _uma(cenario)
    assert linha["classe_projetada"] == pa.SEM_PROJECAO and linha["associacao"] == "indisponivel"
    assert linha["motivo_sem_projecao"] == "pose_nao_associada" and linha["associacao_motivo"]


def test_a_coluna_associacao_sai_no_csv_e_so_usa_o_vocabulario_declarado(cenario, tmp_path):
    _run_multi(cenario[1], "run_001_1", "yolo_only",
               [("yolo", _evidencia([(0.9, PE_CENTRO)])),
                ("yolo", {**_evidencia([(0.9, PE_CENTRO)]), "associacao_quadro": _assoc_pose("origem")}),
                ("yolo", {**_evidencia([(0.9, PE_CENTRO)]), "associacao_quadro": _assoc_pose("indisponivel", "x")}),
                ("yolo", None)])
    linhas, _ = _rodar(cenario)
    assert [x["associacao"] for x in linhas] == ["legado", "origem", "indisponivel", ""]       # evidencia ausente: sem coluna
    assert {x["associacao"] for x in linhas} - {""} <= set(rp.ASSOCIACOES_REPONTUACAO)
    assert "associacao" in rp.COLUNAS and "associacao_motivo" in rp.COLUNAS


# ------------- qual boot e o da run (#130, rodada 3): sessao do GT x `[ground_truth] sessao ... publicada` do log; sem casamento inequivoco, recusa
SESSAO_PRE = "93ec194d38bd4ed4b31070e5f112b3a6"      # boot da execucao pre-emenda da seed 1
SESSAO_POS = "5c0de1ffa11ed0f0aaaabbbbccccdddd"      # boot da re-execucao (Emenda 2)


def _log_boot(campanha: Path, nome: str, sessao: str | None, *, camera=None, terreno=TERRENO) -> Path:
    """Log de boot `logs/<nome>` com a linha da sessao (None = log legado, sem ela) e a `Config carregada:`."""
    cfg = {"world": {"terrain": terreno}, "people": PESSOAS_ISAAC, "sensors": {"camera": CAMERA if camera is None else camera}}
    (campanha / "logs").mkdir(exist_ok=True)
    linhas = ["[setup] ruido antes"]
    if sessao:
        linhas += [f"[ground_truth] sessao {sessao[:8]} publicada (em andamento) -> C:\\x\\sessao_atual.json",
                   f"[ground_truth] sessao {sessao[:8]} publicada (completa) -> C:\\x\\sessao_atual.json"]
    linhas += [f"Config carregada: {cfg!r}", "[setup] ruido depois"]
    p = campanha / "logs" / nome
    p.write_text("\n".join(linhas) + "\n", encoding="utf-8")
    return p


def _run_com_sessao(cenario, sessao: str | None, *, nome="run_001_1", pos_emenda=False) -> None:
    """`_run_com_cena_do_isaac` sem log, com `session_id` no GT e, se pedido, `baseline_regra_parada` (so a run pos-Emenda 2 o grava)."""
    raiz, c, _ = cenario
    hm = json.loads((raiz / "apps/isaac_app/standalone/assets/terrains" / TERRENO / "heightmap.json").read_text(encoding="utf-8"))
    hash_real = rp.gtm.cena_hash(PESSOAS_ISAAC, hm)
    _run(c, nome, "yolo_only", "yolo", _evidencia([(0.9, PE_CENTRO)]))
    for arq in ("manifest.json", "ground_truth.json"):
        p = c / nome / arq
        j = json.loads(p.read_text(encoding="utf-8"))
        (j["config"] if arq == "manifest.json" else j)["cena_hash"] = hash_real
        if arq == "ground_truth.json" and sessao:
            j["session_id"] = sessao
        if arq == "manifest.json" and pos_emenda:
            j["config"]["amostragem"] = {"baseline_regra_parada": "grade_completa"}
        p.write_text(json.dumps(j), encoding="utf-8")


def test_run_pre_e_pos_emenda_pegam_cada_uma_o_seu_boot_pelo_carimbo_da_sessao(cenario):
    c = cenario[1]
    _log_boot(c, "isaac_seed1.log", SESSAO_PRE, camera={**CAMERA, "pitch_down_deg": 35.0})                  # o boot velho: outra camera
    _log_boot(c, "isaac_seed1.20261205T031500.log", SESSAO_POS)                                              # o boot da re-execucao: a camera certa
    _run_com_sessao(cenario, SESSAO_POS, pos_emenda=True)
    linha = _rodar(cenario)[0][0]
    assert linha["pareamento"] == "ok" and linha["classe_projetada"] == pa.VERDADEIRA_PROJETADA        # NAO usou o log de nome fixo (35 graus divergiria)
    _run_com_sessao(cenario, SESSAO_PRE)
    assert _rodar(cenario)[0][0]["motivo_sem_projecao"] == rp.MOTIVO_CALIBRACAO                        # a run pre-emenda ve o boot velho (camera de 35 graus)


def test_run_pos_emenda_com_so_o_log_pre_emenda_e_recusada_em_vez_de_certificada_em_silencio(cenario):
    c = cenario[1]
    _log_boot(c, "isaac_seed1.log", SESSAO_PRE)                       # o unico log: o boot da execucao anterior
    _run_com_sessao(cenario, SESSAO_POS, pos_emenda=True)
    with pytest.raises(rp.RepontuacaoErro, match="nenhum log de boot .* anuncia a sessao 5c0de1ff"):
        _rodar(cenario)


def test_main_recusa_com_erro_saida_2_e_sem_escrever_csv(cenario, tmp_path, capsys):
    pytest.importorskip("yaml")
    raiz, campanha, _ = cenario
    _log_boot(campanha, "isaac_seed1.log", SESSAO_PRE)
    _run_com_sessao(cenario, SESSAO_POS, pos_emenda=True)
    sim = _sim_yaml(tmp_path)
    assert rp.main([str(campanha), "--sim-yaml", str(sim), "--raiz", str(raiz)]) == 2
    err = capsys.readouterr().err
    assert "erro:" in err and "anuncia a sessao" in err
    assert not (campanha / rp.ARQ_LINHAS).exists() and not (campanha / rp.ARQ_RESUMO).exists()


def test_sessao_da_run_que_nenhum_log_anuncia_e_recusada_mesmo_sem_run_pos_emenda(cenario):
    c = cenario[1]
    _log_boot(c, "isaac_seed1.log", SESSAO_PRE)
    _run_com_sessao(cenario, "ffffffff" + "0" * 24)
    with pytest.raises(rp.RepontuacaoErro, match="anuncia a sessao ffffffff"):
        _rodar(cenario)


def test_dois_logs_que_anunciam_a_mesma_sessao_sao_ambiguos(cenario):
    c = cenario[1]
    _log_boot(c, "isaac_seed1.log", SESSAO_PRE)
    _log_boot(c, "isaac_seed1.20261205T031500.log", SESSAO_PRE)
    _run_com_sessao(cenario, SESSAO_PRE)
    with pytest.raises(rp.RepontuacaoErro, match="mais de um log de boot anuncia"):
        _rodar(cenario)


def test_varios_logs_sem_sessao_verificavel_nao_se_escolhe_um(cenario):
    c = cenario[1]
    _log_boot(c, "isaac_seed1.log", None)
    _log_boot(c, "isaac_seed1.20261205T031500.log", None)                    # dois boots, nenhum anuncia sessao
    _run_com_sessao(cenario, SESSAO_PRE)
    with pytest.raises(rp.RepontuacaoErro, match="2 logs de boot"):
        _rodar(cenario)
    _run_com_sessao(cenario, None)                                           # GT sem session_id: tambem nao casa
    with pytest.raises(rp.RepontuacaoErro, match="2 logs de boot"):
        _rodar(cenario)


def test_run_pos_emenda_com_log_legado_sem_sessao_e_recusada_mas_a_pre_emenda_segue_como_antes(cenario):
    c = cenario[1]
    _log_boot(c, "isaac_seed1.log", None)                                    # um unico log legado
    _run_com_sessao(cenario, SESSAO_POS, pos_emenda=True)
    with pytest.raises(rp.RepontuacaoErro, match="pos-Emenda 2"):
        _rodar(cenario)
    _run_com_sessao(cenario, SESSAO_PRE)                                     # run anterior a Emenda 2: o comportamento antigo (um so log, sem como casar)
    assert _rodar(cenario)[0][0]["pareamento"] == "ok"


def test_log_de_outra_seed_com_prefixo_igual_nao_entra_nos_candidatos(cenario):
    c = cenario[1]
    _log_boot(c, "isaac_seed1.log", SESSAO_PRE)
    _log_boot(c, "isaac_seed10.log", SESSAO_POS)
    _log_boot(c, "isaac_seed10.20261205T031500.log", SESSAO_POS)
    logs = rp.LogsIsaac(c / "logs")
    assert [p.name for p in logs.candidatos(1)] == ["isaac_seed1.log"]
    assert [p.name for p in logs.candidatos(10)] == ["isaac_seed10.log", "isaac_seed10.20261205T031500.log"]    # o fixo primeiro, depois os carimbados
