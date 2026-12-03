"""Auto-teste da regra R8 do guard (`tests/test_arquitetura.py`, issue #107): o resultado de tool COMPLETO nunca chega ao
prompt do VLM sem o filtro de campos so-gravador. Modulos sinteticos (com e sem filtro, com alias, sem o helper) mais uma
mutacao do codigo REAL: a regra reprova o que deve e nao quebra (a falha antiga era `AttributeError` quando o helper sumia).
Puro (AST); nao precisa de ROS."""

from __future__ import annotations

import ast
import textwrap

import pytest
import test_arquitetura as ta
from test_arquitetura import AGENTE, FERRAMENTAS, AlvoR8

ALVO_AGENTE, ALVO_FERRAMENTAS = ta.ALVOS_R8


def viola(fonte: str, alvo: AlvoR8) -> list[tuple[int, str]]:
    return ta._r8(ast.parse(textwrap.dedent(fonte)), alvo)


HELPER_OK = """
    from x import json_sem_campos_so_gravador

    class No:
        @staticmethod
        def _para_o_modelo(result):
            return json_sem_campos_so_gravador(result)
"""


def agente(corpo: str, helper: str = HELPER_OK) -> str:
    """Modulo sintetico do agente: o helper + um metodo `despachar` com o corpo dado."""
    corpo = textwrap.indent(textwrap.dedent(corpo), " " * 8)
    return textwrap.dedent(helper) + "\n    def despachar(self, messages, json_messages, call):\n" + corpo + "\n"


# ------------------------------------------------------------------ agente: messages / json_messages
def test_com_filtro_passa_nos_dois_ramos():
    assert viola(agente("""
        result = self._executar_tool(call)
        messages.append({"role": "tool", "content": self._para_o_modelo(result)})
        messages.append({"role": "user", "content": f"Resultado: {self._para_o_modelo(result)}"})
        messages.append(call)
        json_messages = messages + [{"role": "system", "content": "protocolo"}]
        """), ALVO_AGENTE) == []


def test_alias_filtrado_passa():
    assert viola(agente("""
        result = self._executar_tool(call)
        seguro = self._para_o_modelo(result)
        messages.append({"role": "tool", "content": seguro})
        """), ALVO_AGENTE) == []


@pytest.mark.parametrize("corpo", [
    'messages.append({"role": "tool", "content": result})',                                  # direto
    'messages.append({"role": "user", "content": f"Resultado: {result}"})',                    # f-string
    'messages.append({"role": "tool", "content": result_json})',                               # `result*`
    'r = result\nmessages.append({"role": "tool", "content": r})',                             # alias (o caso do achado 2)
    'a = result\nb = a\nmessages.append({"role": "tool", "content": b})',                      # alias encadeado
    'dado = json.loads(result)\nmessages.append({"role": "tool", "content": dado})',           # derivado
    'texto = f"x {result}"\nmessages.append({"role": "user", "content": texto})',
    'messages.extend([{"role": "tool", "content": result}])',
    'messages.insert(0, {"role": "tool", "content": result})',
    'messages += [{"role": "tool", "content": result}]',
    'json_messages.append({"role": "tool", "content": result})',
    'json_messages = messages + [{"role": "tool", "content": result}]',
    'messages.append(role="tool", content=result)',                                            # argumento nomeado
])
def test_sem_filtro_e_alias_reprovam(corpo):
    fonte = agente("result = self._executar_tool(call)\nresult_json = result\n" + corpo)
    achados = viola(fonte, ALVO_AGENTE)
    assert achados and all("sem `_para_o_modelo(...)`" in d for _, d in achados), achados


def test_alias_e_apontado_como_alias():
    achados = viola(agente('result = self._executar_tool(call)\nr = result\nmessages.append(r)'), ALVO_AGENTE)
    assert len(achados) == 1 and "`r` (alias de `result`)" in achados[0][1]


def test_filtrar_so_um_dos_ramos_nao_basta():
    achados = viola(agente("""
        result = self._executar_tool(call)
        messages.append({"role": "tool", "content": self._para_o_modelo(result)})
        messages.append({"role": "user", "content": f"Resultado: {result}"})
        """), ALVO_AGENTE)
    assert len(achados) == 1


def test_helper_ausente_reporta_violacao_em_vez_de_quebrar():
    sem_helper = "class No:\n    pass\n"
    achados = viola(agente('messages.append({"role": "tool", "content": self._para_o_modelo(result)})', sem_helper), ALVO_AGENTE)
    assert achados and "helper `_para_o_modelo` ausente" in achados[0][1]


def test_helper_que_nao_chama_o_filtro_reporta_violacao():
    achados = viola(agente('messages.append({"role": "tool", "content": self._para_o_modelo(result)})',
                           "class No:\n    @staticmethod\n    def _para_o_modelo(result):\n        return result\n"), ALVO_AGENTE)
    assert achados and "não chama `json_sem_campos_so_gravador`" in achados[0][1]


def test_o_ramo_do_helper_ausente_chega_a_violacao_do_guard_sem_attribute_error(tmp_path, monkeypatch):
    """Regressao do achado 2 (`_violacao` recebia um no AST no lugar do caminho): o guard inteiro reporta a violacao."""
    (tmp_path / "agente.py").write_text(agente('messages.append(result)', "class No:\n    pass\n"), encoding="utf-8")
    monkeypatch.setattr(ta, "ROOT", tmp_path)
    monkeypatch.setattr(ta, "ALVOS_R8", (ALVO_AGENTE._replace(arquivo=tmp_path / "agente.py"),))
    v: list[str] = []
    ta._r8_resultado_de_tool_filtrado(v)
    assert any("agente.py:1 R8" in x and "ausente" in x for x in v), v
    assert any("R8" in x and "sem `_para_o_modelo(...)`" in x for x in v), v


# ------------------------------------------------------------------ ros_tools: memoria (vira prompt)
def ferramentas(corpo: str) -> str:
    return ("class Tools:\n    def execute(self, name, args):\n"
            + textwrap.indent(textwrap.dedent(corpo), " " * 8) + "\n")


def test_memoria_com_filtro_passa():
    assert viola(ferramentas("""
        result = handler(args)
        self._memory.add_action(f"{name}({args}) -> {json_sem_campos_so_gravador(result)[:220]}")
        self._memory.add_action(f"{name} FAILED: {texto_erro}")
        self._memory.add_finding(f"camera: {answer[:300]}")
        """), ALVO_FERRAMENTAS) == []


@pytest.mark.parametrize("chamada", [
    'self._memory.add_action(f"{name}({args}) -> {result[:220]}")',
    'self._memory.add_finding(result)',
    'r = result\nself._memory.add_action(f"{name} -> {r}")',
    'self._memory.add_action(f"{name} -> {json.dumps(result_dict)}")',
    'self._memory.add_action(text=f"{result}")',
])
def test_memoria_sem_filtro_reprova(chamada):
    achados = viola(ferramentas("result = handler(args)\nresult_dict = {}\n" + chamada), ALVO_FERRAMENTAS)
    assert achados and all("sem `json_sem_campos_so_gravador(...)`" in d for _, d in achados), achados


# ------------------------------------------------------------------ o codigo REAL: passa, e a mutacao do filtro reprova
def test_codigo_real_passa():
    for alvo in ta.ALVOS_R8:
        assert ta._r8(ta._tree(alvo.arquivo), alvo) == []


@pytest.mark.parametrize("arquivo,alvo,de,para", [
    (AGENTE, ALVO_AGENTE, '"content": self._para_o_modelo(result)})', '"content": result})'),
    (AGENTE, ALVO_AGENTE, "{self._para_o_modelo(result)}", "{result}"),
    (AGENTE, ALVO_AGENTE, "return json_sem_campos_so_gravador(result)", "return result"),
    (FERRAMENTAS, ALVO_FERRAMENTAS, "{json_sem_campos_so_gravador(result)[:220]}", "{result[:220]}"),
])
def test_remover_o_filtro_do_codigo_real_e_detectado(arquivo, alvo, de, para):
    fonte = arquivo.read_text(encoding="utf-8")
    assert fonte.count(de) == 1, f"o trecho `{de}` mudou: atualize este teste junto com o codigo"
    assert ta._r8(ast.parse(fonte.replace(de, para)), alvo)
