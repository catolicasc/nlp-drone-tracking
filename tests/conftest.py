"""Bootstrap unico do sys.path dos testes (issue #58, achado 7 do guardiao).

O pacote ROS `v2_vlm_drone` e os modulos do app Isaac (`scenario_people`, `config_loader`, `sim_timing`, ...)
sao importados pelo nome, como no runtime: o `main.py` poe o proprio diretorio e o pacote no `sys.path`, e o
codigo de producao nao mexe no `sys.path`. Os testes que ainda inserem o caminho por conta propria continuam validos.
"""
import sys
from pathlib import Path

_RAIZ = Path(__file__).resolve().parents[1]
for _caminho in (_RAIZ / "ros2_ws" / "src" / "v2_vlm_drone", _RAIZ / "apps" / "isaac_app" / "standalone"):
    if str(_caminho) not in sys.path:
        sys.path.insert(0, str(_caminho))


import pytest  # noqa: E402


@pytest.fixture
def politica_classificador(monkeypatch):
    """Politica (b) `classificador` dos bracos sem VLM (#111): os testes da MECANICA do classificador de caixa
    (`por_yolo` pela postura) a fixam; o default do repositorio (`POLITICA_POSTURA_SEM_VLM`) e coberto em
    `test_postura_politica.py`."""
    from v2_vlm_drone import confirmacao_instancia as ci
    from v2_vlm_drone.tool_defs import POLITICA_POSTURA_CLASSIFICADOR

    monkeypatch.setattr(ci, "POLITICA_POSTURA_SEM_VLM", POLITICA_POSTURA_CLASSIFICADOR)
