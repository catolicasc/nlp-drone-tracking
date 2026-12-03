"""Vocabulario dos eventos de /v2/status (status_events.py; issue #66, achado 5 do guardiao).

O escritor (agente) e o leitor (run_manifest) importam a MESMA constante, e o cliente HTTP nao a conhece.
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2_ws" / "src" / "v2_vlm_drone"))

from v2_vlm_drone import run_manifest as rm  # noqa: E402
from v2_vlm_drone import status_events as se  # noqa: E402
from v2_vlm_drone import vlm_client  # noqa: E402


def test_vocabulario_de_erro_tipo_e_fechado_e_vem_do_modulo_de_eventos():
    assert se.ERRO_TIPO_INFRA_VLM == "infra_vlm"
    assert se.ERROS_TIPO == frozenset({se.ERRO_TIPO_INFRA_VLM})
    assert rm.ERRO_TIPO_INFRA_VLM is se.ERRO_TIPO_INFRA_VLM          # o scorer le a mesma constante do escritor
    assert not hasattr(vlm_client, "ERRO_TIPO_INFRA_VLM")             # o transporte HTTP nao e dono do vocabulario


def test_desfechos_do_cliente_sao_constantes_do_vocabulario_de_attempts():
    assert vlm_client.DESFECHOS_INFRA_FIXOS == (vlm_client.DESFECHO_TIMEOUT, vlm_client.DESFECHO_URL_ERROR)
    assert (vlm_client.DESFECHO_TIMEOUT, vlm_client.DESFECHO_URL_ERROR) == ("timeout", "url_error")  # gravado em vlm_attempts[].outcome


def test_campos_de_identificacao_cobrem_os_identificadores_do_protocolo():
    assert {"event", "tool", "mission_id", "step"} <= se.CAMPOS_IDENTIFICACAO
    assert "error" not in se.CAMPOS_IDENTIFICACAO and "result" not in se.CAMPOS_IDENTIFICACAO  # texto livre segue redigido


def test_vocabulario_local_e_fechado_disjunto_do_texto_livre_e_com_tool_desconhecida_constante():
    assert {"perception_mode", "outcome", "backend", "erro_percepcao", "termino", "base", "classe", "modo"} <= se.CAMPOS_VOCABULARIO_LOCAL
    assert not ({"error", "summary", "result", "task", "reason", "content"} & se.CAMPOS_VOCABULARIO_LOCAL)  # texto livre segue redigido
    assert se.TOOL_DESCONHECIDA and "[chave]" not in se.TOOL_DESCONHECIDA


# ------------------------------------------------------------ isolamento do GT por instancia (#101)
def test_campos_so_gravador_sao_instancias_e_a_chave_do_quadro():
    assert se.CAMPOS_SO_GRAVADOR == frozenset({"instancias", "instancias_chave_ns"})
    assert se.INSTANCIAS_CAMPO in se.CAMPOS_SO_GRAVADOR and se.INSTANCIAS_CHAVE_NS_CAMPO in se.CAMPOS_SO_GRAVADOR


def test_sem_campos_so_gravador_remove_em_qualquer_profundidade_sem_alterar_o_original():
    gt = [{"prim": "/World/Victims/v", "classe": "vitima", "bbox": [1.0, 2.0, 3.0, 4.0]}]
    obj = {"ok": True, "found": True, "instancias": gt, "instancias_chave_ns": 7,
           "first_match": {"step": 1, "instancias": gt, "confirmacao": {"box": [1, 2, 3, 4]}},
           "observations": [{"step": 1, "instancias": gt, "instancias_chave_ns": 7, "found": True, "yolo": {"detections": []}},
                            {"step": 2, "instancias_chave_ns": 8, "aninhado": [{"x": {"instancias": []}}]}]}
    copia = json.loads(json.dumps(obj))
    saida = se.sem_campos_so_gravador(obj)
    assert obj == copia                                                            # funcao pura: nao muta a entrada
    assert saida == {"ok": True, "found": True,
                     "first_match": {"step": 1, "confirmacao": {"box": [1, 2, 3, 4]}},
                     "observations": [{"step": 1, "found": True, "yolo": {"detections": []}},
                                      {"step": 2, "aninhado": [{"x": {}}]}]}
    assert se.sem_campos_so_gravador([1, "a", None, {"instancias": 1, "k": 2}]) == [1, "a", None, {"k": 2}]
    assert se.sem_campos_so_gravador("instancias") == "instancias" and se.sem_campos_so_gravador(3) == 3


def test_json_sem_campos_so_gravador_serializa_sem_escapar_e_deixa_passar_o_que_nao_e_json():
    texto = json.dumps({"description": "câmera à vista", "instancias": [{"prim": "p"}], "ok": True}, ensure_ascii=False)
    assert json.loads(se.json_sem_campos_so_gravador(texto)) == {"description": "câmera à vista", "ok": True}
    assert "câmera à vista" in se.json_sem_campos_so_gravador(texto) and "\\u" not in se.json_sem_campos_so_gravador(texto)
    assert se.json_sem_campos_so_gravador("erro: nao e json") == "erro: nao e json"
    assert se.json_sem_campos_so_gravador("") == ""
