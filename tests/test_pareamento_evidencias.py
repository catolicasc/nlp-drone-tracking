"""v2_vlm_drone.pareamento_evidencias: pareamento confirmacao <-> evidencia, fonte unica da re-pontuacao e do pacote (#99).

A cobertura fina do caminho legado e do manifest com chaves esta em test_repontuar_projecao.py; aqui, o contrato do modulo.
"""

from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2_ws" / "src" / "v2_vlm_drone"))

from v2_vlm_drone import pareamento_evidencias as pe  # noqa: E402

CAMINHO = "/outra/maquina/runs/search_evidence/busca_1/target_00.json"


def _manifest(**conf) -> dict:
    c = {"tool": "search_for_target", "backend": "yolo", "conf_yolo": 0.9, "mission_id": "m", "frame_t_wall": 10.0,
         "frame_t_sim": None, "evidencia": CAMINHO} | conf
    return {"mission_id": "m", "deteccao": {"confirmacoes": [c], "evidencias": [CAMINHO]}}


def test_chave_evidencia_guarda_so_o_sufixo_apos_search_evidence():
    assert pe.chave_evidencia(CAMINHO) == "busca_1/target_00.json"


def test_manifest_com_chaves_gera_referencia_da_propria_confirmacao_sem_status_log():
    (ref,) = pe.referencias_da_run(_manifest(), None)
    assert ref.problema == "" and ref.caminho == CAMINHO and ref.t_wall == 10.0 and ref.confere_t_sim


def test_manifest_legado_sem_status_log_nao_e_verificavel():
    m = _manifest()
    del m["deteccao"]["confirmacoes"][0]["frame_t_wall"]
    (ref,) = pe.referencias_da_run(m, None)
    assert ref.problema.startswith(pe.MOTIVO_NAO_VERIFICAVEL)


def test_conferir_par_detecta_evidencia_declarada_diferente_da_da_confirmacao():
    (ref,) = pe.referencias_da_run(_manifest(), None)
    ev = {"frame_t_wall": 10.0, "frame_t_sim": None, "mission_id": "m"}
    assert pe.conferir_par(ev, ref, "m", "busca_1/target_00.json") == ""
    assert "evidencia declarada" in pe.conferir_par(ev, ref, "m", "busca_1/target_01.json")


def test_conferir_par_detecta_carimbo_e_mission_id_do_json():
    (ref,) = pe.referencias_da_run(_manifest(), None)
    assert "frame_t_wall" in pe.conferir_par({"frame_t_wall": 11.0, "frame_t_sim": None}, ref, "m", "busca_1/target_00.json")
    assert "mission_id" in pe.conferir_par({"frame_t_wall": 10.0, "frame_t_sim": None, "mission_id": "x"}, ref, "m",
                                           "busca_1/target_00.json")
