import sys
from pathlib import Path
import yaml


def find_project_root(start: Path | None = None) -> Path:
    """
    Sobe diretórios até encontrar config/sim.yaml.
    Assim funciona quer o âncora seja .../standalone, .../standalone/main.py, etc.
    """
    d = (start or Path(__file__)).resolve()
    if d.is_file():
        d = d.parent
    for current in [d, *d.parents]:
        if (current / "config" / "sim.yaml").is_file():
            return current
    raise FileNotFoundError(
        f"Não encontrei config/sim.yaml acima de {d} (verifique se está a correr dentro do repo meu-projeto)."
    )


def load_config(here: Path | None = None):
    root = find_project_root(here)
    config_path = root / "config" / "sim.yaml"
    with open(config_path, "r", encoding="utf-8") as f:
        bruto = yaml.safe_load(f)
    return _perfil_aplicado(bruto, root), root


def _perfil_aplicado(bruto: dict, root: Path) -> dict:
    """sim.yaml EFETIVO: `scenario.profile` (padrao c01) mesclado por cima do arquivo (issue #93). A regra e do
    contrato `v2_vlm_drone.ground_truth.aplicar_perfil`, a MESMA que o recorder usa (importado local: o caminho do
    pacote so e conhecido aqui, pela raiz do projeto)."""
    pkg = str(root / "ros2_ws" / "src" / "v2_vlm_drone")
    if pkg not in sys.path:
        sys.path.insert(0, pkg)
    from v2_vlm_drone import ground_truth as gt

    return gt.aplicar_perfil(bruto)


def resolve_usd_path(project_root: Path, usd_path: str) -> str:
    return str((project_root / usd_path).resolve())
