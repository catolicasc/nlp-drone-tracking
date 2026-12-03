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


def _campanha(tmp_path: Path, largura: int = 1920, sem_caixa: bool = False) -> tuple[Path, Path]:
    runs = tmp_path / "runs"
    camp = runs / "cx"
    ev = runs / "search_evidence" / "busca_1"
    ev.mkdir(parents=True)
    Image.new("RGB", (largura, largura // 2), (10, 10, 10)).save(ev / "person_found.png")
    (ev / "person_found.json").write_text('{"event": "person_found"}', encoding="utf-8")
    (camp / "run_001_1").mkdir(parents=True)
    (camp / "run_001_1" / "manifest.json").write_text(
        json.dumps({"deteccao": {"confirmacoes": [{"classe": "verdadeira"}]}}), encoding="utf-8")
    linha = {"campanha": "cx", "run": "run_001_1", "seed": "1", "condicao": "hibrido", "idx_confirmacao": "0", "backend": "yolo",
             "classe_original": "x", "dist_drone_m": "10.3", "evidencia": "busca_1/person_found.json", "conf_caixa": "0.9",
             "x1": "" if sem_caixa else "100", "y1": "" if sem_caixa else "100", "x2": "" if sem_caixa else "300",
             "y2": "" if sem_caixa else "400", "classe_projetada": "verdadeira_projetada", "dist_vitima_m": "1.5",
             "dist_camera_m": "9.9"}
    with (camp / emp.ARQ_LINHAS).open("w", encoding="utf-8", newline="") as f:
        w = csv.DictWriter(f, fieldnames=COLUNAS)
        w.writeheader()
        w.writerow(linha)
    return camp, runs


def test_pacote_tem_png_json_indice_e_caixa_na_cor_da_classe(tmp_path):
    camp, runs = _campanha(tmp_path, largura=960)
    saida = tmp_path / "saida"
    decl = emp.empacotar(camp, runs / "search_evidence", saida, max_largura=960, jpeg=85, limite_mb=50)
    assert decl["quadros"] == 1 and decl["formato"] == "PNG sem perda" and decl["bytes_total"] > 0
    img = Image.open(saida / "run_001_1" / "conf00.png").convert("RGB")
    assert img.size == (960, 480) and img.getpixel((100, 250)) == VERDE  # aresta esquerda da caixa
    assert (saida / "run_001_1" / "conf00.json").read_text(encoding="utf-8") == '{"event": "person_found"}'
    linhas = list(csv.DictReader((saida / emp.ARQ_INDICE).open(encoding="utf-8")))
    assert linhas[0]["classe_protocolo"] == "verdadeira" and linhas[0]["classe_projetada"] == "verdadeira_projetada"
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
    (runs / "search_evidence" / "busca_1" / "person_found.png").unlink()
    with pytest.raises(SystemExit, match="nenhuma evidencia"):
        emp.empacotar(camp, runs / "search_evidence", tmp_path / "s", 960, 85, 50)


def test_sem_csv_da_repontuacao_falha_explicita(tmp_path):
    (tmp_path / "vazia").mkdir()
    with pytest.raises(FileNotFoundError, match="repontuar_projecao"):
        emp.ler_linhas(tmp_path / "vazia")
