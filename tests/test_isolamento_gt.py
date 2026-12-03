"""Isolamento do ground truth por instancia (issue #101, BLOQUEANTE da c02): `instancias` e `instancias_chave_ns`
(`status_events.CAMPOS_SO_GRAVADOR`) vao ao GRAVADOR (`/v2/status`) e NUNCA ao VLM (historico, memoria, quadro anotado).

A cadeia e a REAL: `V2RosTools.execute` -> `_perceive_person` (com `instancias` pareadas ao quadro) -> agente
(`_executar_tool`/`_despachar_tools`) -> cliente VLM falso que grava cada `messages` recebido. So YOLO e clientes sao
espioes. Precisa de rclpy no ambiente (WSL); sem ROS o modulo e pulado. O filtro puro e testado em `test_status_events.py`.
"""

from __future__ import annotations

import json
import sys
import zlib
from pathlib import Path
from types import SimpleNamespace

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2_ws" / "src" / "v2_vlm_drone"))

pytest.importorskip("rclpy")
pytest.importorskip("mavros_msgs")

from v2_vlm_drone import status_events as se  # noqa: E402
from v2_vlm_drone.v2_vlm_agent_node import V2VlmAgentNode  # noqa: E402
from test_agent_node import ToolsFalsas, VlmFalso, _no, chamada  # noqa: E402
from test_perception_mode import CAIXA_DEITADA, make_real_tools  # noqa: E402

# GT do quadro 0 (carimbo do Image() do teste): caixas e prims DISTINTOS da caixa do YOLO (CAIXA_DEITADA) e com valores
# que nao aparecem por acaso em nenhum outro campo (center +- size/2 -> [x1, y1, x2, y2]).
PRIM_VITIMA = "/World/Victims/victim_gt_secreta"
PRIM_PEDESTRE = "/World/Characters/pedestrians/ped_gt_secreto"
BBOX_VITIMA = [612.5, 287.25, 701.5, 301.75]
BBOX_PEDESTRE = [101.25, 203.5, 141.75, 281.5]
MARCADORES = ("instancias", "instancias_chave_ns", PRIM_VITIMA, PRIM_PEDESTRE, "victim_gt_secreta", "ped_gt_secreto",
              '"vitima"', '"pedestre"', *(repr(v) for v in BBOX_VITIMA + BBOX_PEDESTRE))
FERRAMENTAS = (
    ("detect_person_in_frame", {"confirm_vlm": True}),
    ("scan_for_people", {"sweeps": 1, "step_deg": 120, "confirm_vlm": True}),
    ("search_for_target", {"target_description": "homem de azul", "sweeps": 1, "step_deg": 120, "confirm_vlm": True}),
)


def _deteccao(prim, classe, bbox):
    x1, y1, x2, y2 = bbox
    return SimpleNamespace(
        id=prim, results=[SimpleNamespace(hypothesis=SimpleNamespace(class_id=classe, score=1.0))],
        bbox=SimpleNamespace(center=SimpleNamespace(position=SimpleNamespace(x=(x1 + x2) / 2, y=(y1 + y2) / 2)),
                             size_x=x2 - x1, size_y=y2 - y1))


def tools_com_gt(mode: str):
    """V2RosTools real com `instancias` (vitima + pedestre) pareadas ao quadro que as tools vao analisar."""
    t = make_real_tools(mode, yolo_found=mode != "vlm_only")
    msg = SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=0, nanosec=0)),
                          detections=[_deteccao(PRIM_VITIMA, "vitima", BBOX_VITIMA),
                                      _deteccao(PRIM_PEDESTRE, "pedestre", BBOX_PEDESTRE)])
    t._on_instancias(msg)
    gt = t._instancias_do_frame(t._frame_reg.image)
    assert [i["prim"] for i in gt[se.INSTANCIAS_CAMPO]] == [PRIM_VITIMA, PRIM_PEDESTRE]   # a premissa do teste vale
    return t


def contem_chave(obj, chaves=se.CAMPOS_SO_GRAVADOR) -> bool:
    if isinstance(obj, dict):
        return any(k in chaves or contem_chave(v, chaves) for k, v in obj.items())
    if isinstance(obj, list):
        return any(contem_chave(v, chaves) for v in obj)
    return False


class VlmQueGravaMensagens(VlmFalso):
    """Planejador falso: guarda uma copia (JSON) de cada `messages` recebido, antes de a lista crescer."""

    def __init__(self, roteiro):
        super().__init__(roteiro)
        self.historicos: list[str] = []

    def chat(self, messages, **kw):
        self.historicos.append(json.dumps(messages, ensure_ascii=False))
        return super().chat(messages, **kw)


class FerramentasComPercepcaoReal(ToolsFalsas):
    """Tools do agente: as tres de percepcao rodam no `V2RosTools` real (com GT); o resto segue o duplo de laco."""

    def __init__(self, reais):
        super().__init__()
        self.reais = reais
        self.perception_mode = reais.perception_mode
        self.completos: list[str] = []

    def execute(self, name, args):
        if name in dict(FERRAMENTAS):
            completo = self.reais.execute(name, args)
            self.completos.append(completo)
            return completo
        return super().execute(name, args)


def missao(mode: str, nome: str, args: dict, *, nativo: bool = True):
    reais = tools_com_gt(mode)
    vlm = VlmQueGravaMensagens([chamada(nome, **args), chamada("complete_task", summary="ok", success=True)])
    tools = FerramentasComPercepcaoReal(reais)
    node = _no(vlm, tools)
    node._native_tools_supported = nativo
    node._run_task("procure vitimas")
    return node, vlm, tools, reais


def texto_ao_modelo(vlm: VlmQueGravaMensagens) -> str:
    """Tudo o que o planejador recebeu alem do prompt de sistema (que e estatico e escrito por nos)."""
    msgs = [m for h in vlm.historicos for m in json.loads(h) if m.get("role") != "system"]
    return json.dumps(msgs, ensure_ascii=False)


def vazamentos(texto: str) -> list[str]:
    return [m for m in MARCADORES if m in texto]


@pytest.mark.parametrize("nativo", [True, False], ids=["tools_nativas", "protocolo_json"])
@pytest.mark.parametrize("mode", ["hybrid", "yolo_only", "vlm_only"])
@pytest.mark.parametrize("nome,args", FERRAMENTAS, ids=[n for n, _ in FERRAMENTAS])
def test_o_modelo_nunca_le_o_gt_por_instancia_mas_o_gravador_le(nome, args, mode, nativo):
    node, vlm, tools, reais = missao(mode, nome, args, nativo=nativo)
    completo = tools.completos[0]
    # a premissa: o resultado COMPLETO da tool carrega o GT (senao o teste nao prova nada)
    assert contem_chave(json.loads(completo)) and PRIM_VITIMA in completo

    # (i) o historico enviado ao VLM de planejamento nao tem o GT, e o resultado da tool chegou la (so filtrado)
    visto = texto_ao_modelo(vlm)
    assert vazamentos(visto) == [], f"GT vazou ao VLM: {vazamentos(visto)}"
    assert "perception_mode" in visto and ("tool_call_id" in visto or "Resultado da tool" in visto)

    # (ii) a memoria (da tool e do agente) tambem nao tem o GT
    memorias = " ".join([reais._memory.summary(), *reais._memory.findings, *reais._memory.actions, node._memory.summary()])
    assert "detect_person_in_frame" in memorias or nome in memorias            # a acao entrou na memoria
    assert vazamentos(memorias) == [], f"GT vazou para a memoria: {vazamentos(memorias)}"

    # (iii) o gravador recebe o resultado COMPLETO em /v2/status (sem filtro): mesmo JSON que a tool devolveu
    eventos = [e for e in node.eventos if e["event"] == "tool_result" and e["tool"] == nome]
    assert len(eventos) == 1 and json.loads(eventos[0]["result"]) == json.loads(completo)
    assert contem_chave(json.loads(eventos[0]["result"]), {se.INSTANCIAS_CAMPO}) and PRIM_VITIMA in eventos[0]["result"]


@pytest.mark.parametrize("nome,args", FERRAMENTAS[1:], ids=[n for n, _ in FERRAMENTAS[1:]])
def test_observations_do_scan_e_da_busca_levam_o_gt_ao_gravador_e_nao_ao_modelo(nome, args):
    node, vlm, tools, _ = missao("hybrid", nome, args)
    completo = json.loads(tools.completos[0])
    assert completo["observations"] and all(se.INSTANCIAS_CAMPO in o for o in completo["observations"])
    assert vazamentos(texto_ao_modelo(vlm)) == []
    publicado = json.loads(next(e["result"] for e in node.eventos if e["event"] == "tool_result" and e["tool"] == nome))
    assert all(se.INSTANCIAS_CAMPO in o for o in publicado["observations"])


def test_o_teste_enxerga_o_vazamento_se_o_filtro_for_removido(monkeypatch):
    """Mutacao: com `_para_o_modelo` neutralizado, o MESMO detector de vazamento dispara (o teste nao e vacuo)."""
    monkeypatch.setattr(V2VlmAgentNode, "_para_o_modelo", staticmethod(lambda r: r))
    for nativo in (True, False):
        _, vlm, _, _ = missao("hybrid", "detect_person_in_frame", {"confirm_vlm": True}, nativo=nativo)
        assert {"instancias", PRIM_VITIMA} <= set(vazamentos(texto_ao_modelo(vlm)))


def test_a_memoria_da_tool_nao_recebe_o_gt_nem_com_o_resultado_completo_devolvido():
    """`execute` devolve o resultado completo ao agente, mas `add_action` guarda so a copia filtrada."""
    t = tools_com_gt("hybrid")
    completo = t.execute("detect_person_in_frame", {"confirm_vlm": True})
    assert se.INSTANCIAS_CAMPO in json.loads(completo) and PRIM_VITIMA in completo
    assert vazamentos(" ".join(t._memory.actions) + t._memory.summary()) == []
    assert any(a.endswith("-> " + se.json_sem_campos_so_gravador(completo)[:220]) for a in t._memory.actions)


# ---------------------------------------------------------------------------- quadro anotado (so caixas do YOLO)
def _pixels_do_png(data_url: str) -> tuple[int, int, bytes]:
    import base64
    import struct

    png = base64.b64decode(data_url.split(",", 1)[1])
    pos, idat, w, h = 8, b"", 0, 0
    while pos < len(png):
        tam, tipo = struct.unpack(">I4s", png[pos: pos + 8])
        corpo = png[pos + 8: pos + 8 + tam]
        if tipo == b"IHDR":
            w, h = struct.unpack(">II", corpo[:8])
        elif tipo == b"IDAT":
            idat += corpo
        pos += 12 + tam
    bruto = zlib.decompress(idat)
    linhas = [bruto[r * (1 + w * 3) + 1: (r + 1) * (1 + w * 3)] for r in range(h)]   # filtro 0 (image_utils._png_de_rgb)
    return w, h, b"".join(linhas)


def _pixel(w, rgb, x, y):
    i = (int(y) * w + int(x)) * 3
    return tuple(rgb[i: i + 3])


def test_o_quadro_anotado_enviado_ao_vlm_tem_so_as_caixas_do_yolo():
    t = tools_com_gt("hybrid")                      # quadro preto 960x540: qualquer pixel colorido e desenho de caixa
    t.execute("detect_person_in_frame", {"confirm_vlm": True})
    partes = [p for m in t._vlm.mensagens[-1] for p in m["content"] if p["type"] == "image_url"]
    assert len(partes) == 1
    w, h, rgb = _pixels_do_png(partes[0]["image_url"]["url"])
    x1, y1, x2, y2 = CAIXA_DEITADA
    assert _pixel(w, rgb, x1, (y1 + y2) / 2) != (0, 0, 0)                        # a caixa do YOLO foi desenhada (sanidade)
    for bbox in (BBOX_VITIMA, BBOX_PEDESTRE):                                    # nenhuma caixa do GT, nem a moldura
        gx1, gy1, gx2, gy2 = bbox
        for x, y in ((gx1, gy1), (gx2, gy1), (gx1, gy2), (gx2, gy2), (gx1, (gy1 + gy2) / 2), ((gx1 + gx2) / 2, gy1),
                     ((gx1 + gx2) / 2, gy2), (gx2, (gy1 + gy2) / 2)):
            assert _pixel(w, rgb, x, y) == (0, 0, 0), f"pixel do GT {bbox} desenhado no quadro do VLM"
    # o texto da pergunta tambem nao cita o GT
    texto = json.dumps(t._vlm.mensagens, ensure_ascii=False).replace(partes[0]["image_url"]["url"], "")
    assert vazamentos(texto) == []
