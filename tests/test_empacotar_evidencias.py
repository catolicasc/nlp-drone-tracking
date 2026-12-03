"""scripts/empacotar_evidencias.py: pacote de evidencia por confirmacao com a caixa desenhada (issue #89).

Campanha sintetica em tmp_path (CSV da re-pontuacao + manifests + evidencias): nunca toca em `runs/`.
"""

from __future__ import annotations

import csv
import json
import sys
from pathlib import Path

import pytest

pytest.importorskip("PIL")
from PIL import Image  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))

import empacotar_evidencias as emp  # noqa: E402

COLUNAS = ["campanha", "run", "seed", "condicao", "idx_confirmacao", "backend", "classe_original", "dist_drone_m", "evidencia",
           "conf_caixa", "x1", "y1", "x2", "y2", "classe_projetada", "dist_vitima_m", "dist_camera_m"]
VERDE = (46, 204, 113)
MISSAO = "mis_1"


def _evidencia(i: int) -> dict:
    return {"found": True, "frame_t_wall": 1000.0 + i, "frame_t_sim": None, "mission_id": MISSAO,
            "yolo": {"best": {"confidence": 0.9}}, "n": i}


def _evento_tool(caminho: str, ev: dict) -> dict:
    obs = {"ok": True, "found": True, "vlm_confirmed": False, "backend": "yolo", "frame_t_wall": ev["frame_t_wall"],
           "yolo": ev["yolo"], "evidence": {"meta_path": caminho}}
    return {"event": "tool_result", "tool": "search_for_target", "mission_id": MISSAO,
            "result": json.dumps({"ok": True, "found": True, "observations": [obs]}), "_t": ev["frame_t_wall"] + 1.0}


def _campanha(tmp_path: Path, largura: int = 1920, sem_caixa: bool = False, n: int = 1, legado: bool = False,
              status_log: bool = True) -> tuple[Path, Path]:
    """Campanha sintetica com `n` confirmacoes na run_001_1: manifest com chaves (#86) ou legado + status.log (c01)."""
    runs = tmp_path / "runs"
    camp = runs / "cx"
    ev = runs / "search_evidence" / "busca_1"
    ev.mkdir(parents=True)
    run = camp / "run_001_1"
    run.mkdir(parents=True)
    eventos = [{"event": "started", "perception_mode": "yolo_only", "mission_id": MISSAO}]
    confirmacoes, evidencias, linhas = [], [], []
    for i in range(n):
        Image.new("RGB", (largura, largura // 2), (10 + i, 10, 10)).save(ev / f"target_{i:02d}.png")
        dados = _evidencia(i)
        (ev / f"target_{i:02d}.json").write_text(json.dumps(dados), encoding="utf-8")
        caminho = f"/outra/maquina/runs/search_evidence/busca_1/target_{i:02d}.json"
        eventos.append(_evento_tool(caminho, dados))
        conf = {"tool": "search_for_target", "classe": f"classe{i}", "backend": "yolo", "conf_yolo": 0.9}
        if not legado:
            conf |= {"mission_id": MISSAO, "frame_t_wall": dados["frame_t_wall"], "frame_t_sim": None, "evidencia": caminho}
        confirmacoes.append(conf)
        evidencias.append(caminho)
        linhas.append({"campanha": "cx", "run": "run_001_1", "seed": "1", "condicao": "hibrido", "idx_confirmacao": str(i),
                       "backend": "yolo", "classe_original": "x", "dist_drone_m": "10.3", "evidencia": f"busca_1/target_{i:02d}.json",
                       "conf_caixa": "0.9", "x1": "" if sem_caixa else "100", "y1": "" if sem_caixa else "100",
                       "x2": "" if sem_caixa else "300", "y2": "" if sem_caixa else "400",
                       "classe_projetada": "verdadeira_projetada", "dist_vitima_m": "1.5", "dist_camera_m": "9.9"})
    (run / "manifest.json").write_text(json.dumps({
        "run": "run_001_1", "mission_id": MISSAO, "config": {"perception_mode": "yolo_only", "yolo_conf": 0.5},
        "deteccao": {"confirmacoes": confirmacoes, "evidencias": evidencias}}), encoding="utf-8")
    if status_log:
        (run / "status.log").write_text("\n".join(json.dumps(e) for e in eventos) + "\n", encoding="utf-8")
    _escrever_csv(camp, linhas)
    return camp, runs


def _escrever_csv(camp: Path, linhas: list[dict]) -> None:
    with (camp / emp.ARQ_LINHAS).open("w", encoding="utf-8", newline="") as f:
        w = csv.DictWriter(f, fieldnames=COLUNAS)
        w.writeheader()
        w.writerows(linhas)


def _indice(saida: Path) -> list[dict]:
    return list(csv.DictReader((saida / emp.ARQ_INDICE).open(encoding="utf-8")))


def test_pacote_tem_png_json_indice_e_caixa_na_cor_da_classe(tmp_path):
    camp, runs = _campanha(tmp_path, largura=960)
    saida = tmp_path / "saida"
    decl = emp.empacotar(camp, runs / "search_evidence", saida, max_largura=960, jpeg=85, limite_mb=50)
    assert decl["quadros"] == 1 and decl["formato"] == "PNG sem perda" and decl["bytes_total"] > 0
    img = Image.open(saida / "run_001_1" / "conf00.png").convert("RGB")
    assert img.size == (960, 480) and img.getpixel((100, 250)) == VERDE  # aresta esquerda da caixa
    assert (saida / "run_001_1" / "conf00.json").read_bytes() == (runs / "search_evidence" / "busca_1" / "target_00.json").read_bytes()
    linhas = _indice(saida)
    assert "motivo_exclusao" not in linhas[0] and linhas[0]["classe_protocolo"] == "classe0" and linhas[0]["classe_projetada"] == "verdadeira_projetada"
    assert linhas[0]["condicao"] == "hibrido" and linhas[0]["seed"] == "1" and linhas[0]["dist_vitima_m"] == "1.5"
    assert json.loads((saida / emp.ARQ_DECLARACAO).read_text(encoding="utf-8"))["quadros"] == 1


def test_acima_do_limite_vira_jpeg_reduzido_e_a_caixa_acompanha_a_escala(tmp_path):
    camp, runs = _campanha(tmp_path, largura=1920)
    saida = tmp_path / "saida"
    decl = emp.empacotar(camp, runs / "search_evidence", saida, max_largura=960, jpeg=85, limite_mb=0.0)
    assert decl["formato"] == "JPEG q85"
    img = Image.open(saida / "run_001_1" / "conf00.jpg").convert("RGB")
    assert img.size == (960, 480)
    r, g, b = img.getpixel((50, 125))  # x=100*0.5, y=250*0.5: aresta esquerda da caixa escalada; JPEG tolera pequena deriva
    assert g > 150 > r and abs(b - 113) < 60


def test_sem_caixa_copia_o_quadro_e_marca_caixa_desenhada_falso(tmp_path):
    camp, runs = _campanha(tmp_path, largura=960, sem_caixa=True)
    saida = tmp_path / "saida"
    emp.empacotar(camp, runs / "search_evidence", saida, max_largura=960, jpeg=85, limite_mb=50)
    assert list(csv.DictReader((saida / emp.ARQ_INDICE).open(encoding="utf-8")))[0]["caixa_desenhada"] == "False"


def test_evidencia_ausente_vira_aviso_e_sem_nenhuma_falha_explicita(tmp_path):
    camp, runs = _campanha(tmp_path)
    (runs / "search_evidence" / "busca_1" / "target_00.png").unlink()
    with pytest.raises(ValueError, match="nenhuma evidencia"):
        emp.empacotar(camp, runs / "search_evidence", tmp_path / "s", 960, 85, 50)


def test_sem_csv_da_repontuacao_falha_explicita(tmp_path):
    (tmp_path / "vazia").mkdir()
    with pytest.raises(FileNotFoundError, match="repontuar_projecao"):
        emp.ler_linhas(tmp_path / "vazia")


# ------------------- pareamento confirmacao <-> evidencia pelo helper da re-pontuacao (#99)

def _pacote(camp: Path, runs: Path, tmp_path: Path) -> tuple[dict, list[dict]]:
    saida = tmp_path / "saida"
    decl = emp.empacotar(camp, runs / "search_evidence", saida, max_largura=960, jpeg=85, limite_mb=50)
    return decl, _indice(saida)


def _trocar_evidencias_no_csv(camp: Path) -> None:
    """Mesma cardinalidade: o CSV atribui a evidencia 1 a confirmacao 0 e vice-versa."""
    linhas = list(csv.DictReader((camp / emp.ARQ_LINHAS).open(encoding="utf-8")))
    linhas[0]["evidencia"], linhas[1]["evidencia"] = linhas[1]["evidencia"], linhas[0]["evidencia"]
    _escrever_csv(camp, linhas)


def test_manifest_novo_pareado_por_chave_sem_status_log(tmp_path):
    camp, runs = _campanha(tmp_path, largura=960, n=2, status_log=False)
    decl, indice = _pacote(camp, runs, tmp_path)
    assert decl["quadros"] == 2 and "excluidas" not in decl
    assert [i["classe_protocolo"] for i in indice] == ["classe0", "classe1"] and "motivo_exclusao" not in indice[0]


def test_manifest_novo_troca_de_referencia_de_mesma_cardinalidade_exclui_as_duas(tmp_path):
    camp, runs = _campanha(tmp_path, largura=960, n=3, status_log=False)
    _trocar_evidencias_no_csv(camp)
    decl, indice = _pacote(camp, runs, tmp_path)
    assert decl["quadros"] == 1 and [e["idx_confirmacao"] for e in decl["excluidas"]] == [0, 1]
    assert [bool(i["arquivo_imagem"]) for i in indice] == [False, False, True]
    assert all("evidencia declarada" in i["motivo_exclusao"] and "pareamento_divergente" in i["motivo_exclusao"] for i in indice[:2])
    assert indice[0]["arquivo_json"] == "" and not (tmp_path / "saida" / "run_001_1" / "conf00.png").exists()


def test_legado_pareado_pelo_status_log(tmp_path):
    camp, runs = _campanha(tmp_path, largura=960, n=2, legado=True)
    decl, indice = _pacote(camp, runs, tmp_path)
    assert decl["quadros"] == 2 and "excluidas" not in decl and indice[1]["classe_protocolo"] == "classe1"


def test_legado_troca_de_referencia_e_detectada_pelo_status_log(tmp_path):
    camp, runs = _campanha(tmp_path, largura=960, n=3, legado=True)
    _trocar_evidencias_no_csv(camp)
    decl, indice = _pacote(camp, runs, tmp_path)
    assert decl["quadros"] == 1 and "evidencia declarada" in indice[0]["motivo_exclusao"]


def test_legado_sem_status_log_nao_e_verificavel_e_sai_do_pacote(tmp_path):
    camp, runs = _campanha(tmp_path, largura=960, n=2, legado=True)
    (camp / "run_001_1" / "status.log").unlink()
    with pytest.raises(ValueError, match="pareamento_nao_verificavel"):
        _pacote(camp, runs, tmp_path)


def test_carimbo_do_json_diferente_do_manifest_exclui_a_confirmacao(tmp_path):
    camp, runs = _campanha(tmp_path, largura=960, n=2, status_log=False)
    alvo = runs / "search_evidence" / "busca_1" / "target_01.json"
    alvo.write_text(json.dumps({**_evidencia(1), "frame_t_wall": 5555.0}), encoding="utf-8")
    decl, indice = _pacote(camp, runs, tmp_path)
    assert decl["quadros"] == 1 and "frame_t_wall da evidencia" in indice[1]["motivo_exclusao"]


def test_manifest_ausente_nao_vira_classe_vazia_silenciosa(tmp_path):
    camp, runs = _campanha(tmp_path, largura=960, n=1, status_log=False)
    (camp / "run_001_1" / "manifest.json").unlink()
    with pytest.raises(ValueError, match="sem manifest.json"):
        _pacote(camp, runs, tmp_path)
