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
