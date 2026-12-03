"""Topico do GT por instancia resolvido da configuracao por UMA funcao, usada pelo escritor E pelos leitores (issue #104,
achado 3 da revisao da #93): mudar `sensors.camera.instances.topic` (ou o `namespace`) nunca deixa o GT publicado sem leitor.

Puro, sem ROS nem Isaac: o escritor (`anotador_instancias.setup_instancias`) so importa Isaac dentro de funcoes.
"""

from __future__ import annotations

import ast
import copy
from pathlib import Path

import pytest
import yaml

from v2_vlm_drone import cena_dinamica as cd
from v2_vlm_drone import ground_truth as gt

ROOT = Path(__file__).resolve().parents[1]
SIM_YAML = ROOT / "config" / "sim.yaml"


def config_com(topic=None, namespace=None, enabled=True) -> dict:
    cam: dict = {"enabled": True, "frame_id": "drone_camera", "instances": {"enabled": enabled, "hz": 0}}
    if topic is not None:
        cam["instances"]["topic"] = topic
    if namespace is not None:
        cam["namespace"] = namespace
    return {"sensors": {"camera": cam}}


@pytest.mark.parametrize("cfg,esperado", [
    (None, "/drone/camera/instances"),
    ({}, "/drone/camera/instances"),
    ({"sensors": {"camera": {}}}, "/drone/camera/instances"),
    (config_com(), "/drone/camera/instances"),
    (config_com(topic="gt"), "/drone/camera/gt"),
    (config_com(topic="/gt/"), "/drone/camera/gt"),                       # barras sobrando nao quebram o topico
    (config_com(namespace="uav/cam"), "/uav/cam/instances"),
    (config_com(topic="boxes", namespace="/uav/cam/"), "/uav/cam/boxes"),
])
def test_topico_instancias_da_configuracao(cfg, esperado):
    assert cd.topico_instancias(cfg) == esperado


def test_a_constante_do_contrato_e_o_padrao_da_funcao():
    assert cd.topico_instancias({}) == cd.TOPICO_INSTANCIAS == "/drone/camera/instances"


@pytest.mark.parametrize("perfil", ["c01", "c02"])
def test_o_sim_yaml_efetivo_resolve_para_o_topico_do_contrato(perfil):
    bruto = yaml.safe_load(SIM_YAML.read_text(encoding="utf-8"))
    bruto["scenario"]["profile"] = perfil
    assert cd.topico_instancias(gt.aplicar_perfil(bruto)) == cd.TOPICO_INSTANCIAS


@pytest.mark.parametrize("topic,namespace", [(None, None), ("gt", None), (None, "uav/cam"), ("boxes", "uav/cam")])
def test_escritor_e_leitores_resolvem_o_mesmo_topico(topic, namespace):
    """O topico em que o anotador PUBLICA (`setup_instancias`) e o que gravador/verificador ASSINAM (a mesma funcao
    sobre a mesma configuracao) coincidem para qualquer `instances.topic`/`namespace`."""
    from anotador_instancias import setup_instancias

    cfg = config_com(topic, namespace)
    anotador = setup_instancias(cfg, "/World/quadrotor/camera")
    assert anotador is not None and anotador._topic == cd.topico_instancias(cfg)


def test_anotador_desligado_nao_e_criado_e_a_funcao_continua_total():
    from anotador_instancias import setup_instancias

    cfg = config_com(topic="gt", enabled=False)
    assert setup_instancias(cfg, "/World/quadrotor/camera") is None and cd.topico_instancias(cfg) == "/drone/camera/gt"
    assert setup_instancias(copy.deepcopy(cfg) | {"sensors": {"camera": {"enabled": False}}}, "/cam") is None


def _literais_de_topico(caminho: Path) -> list[tuple[int, str]]:
    return [(n.lineno, n.value) for n in ast.walk(ast.parse(caminho.read_text(encoding="utf-8")))
            if isinstance(n, ast.Constant) and isinstance(n.value, str) and n.value.endswith("camera/instances")]


@pytest.mark.parametrize("arquivo", [
    "ros2_ws/src/v2_vlm_drone/v2_vlm_drone/v2_run_recorder.py",
    "ros2_ws/src/v2_vlm_drone/v2_vlm_drone/ros_tools.py",
    "scripts/v2_gt_dinamico_check.py",
    "apps/isaac_app/standalone/anotador_instancias.py",
    "apps/isaac_app/standalone/main.py",
])
def test_nenhum_leitor_nem_escritor_fixa_o_topico_em_literal(arquivo):
    """Regressao do achado 3: so `cena_dinamica` conhece o padrao do topico (docstrings falam dele, o codigo nao o repete)."""
    codigo = [(ln, v) for ln, v in _literais_de_topico(ROOT / arquivo) if len(v) < 80]      # docstring tem > 80 caracteres
    assert codigo == []


@pytest.mark.parametrize("arquivo,usa", [
    ("ros2_ws/src/v2_vlm_drone/v2_vlm_drone/v2_run_recorder.py", "topico_instancias"),
    ("scripts/v2_gt_dinamico_check.py", "topico_instancias"),
    ("apps/isaac_app/standalone/anotador_instancias.py", "topico_instancias"),
])
def test_leitores_e_escritor_chamam_a_funcao_do_contrato(arquivo, usa):
    nomes = {n.attr for n in ast.walk(ast.parse((ROOT / arquivo).read_text(encoding="utf-8"))) if isinstance(n, ast.Attribute)}
    assert usa in nomes, f"{arquivo} nao usa cena_dinamica.{usa}"


def test_main_usa_as_constantes_de_classe_do_contrato_e_nao_literais():
    fonte = (ROOT / "apps" / "isaac_app" / "standalone" / "main.py").read_text(encoding="utf-8")
    literais = {n.value for n in ast.walk(ast.parse(fonte)) if isinstance(n, ast.Constant) and isinstance(n.value, str)}
    assert not {cd.CLASSE_VITIMA, cd.CLASSE_PEDESTRE, cd.CLASSE_PESSOA_ESTATICA} & literais
    assert {"CLASSE_VITIMA", "CLASSE_PEDESTRE", "CLASSE_PESSOA_ESTATICA"} <= {
        n.attr for n in ast.walk(ast.parse(fonte)) if isinstance(n, ast.Attribute)}
