"""Le uma chave do config/sim.yaml EFETIVO (perfil `scenario.profile` aplicado): simcfg.py scenario.profile
(atalho `raio_voo_m` = raio de voo como float)

Imprime o valor (listas/dicts em JSON) e sai com 0; chave ausente = saida 1 sem saida; perfil invalido = saida 2
(mensagem em stderr). Usado pelos scripts do WSL (`v2_agent.sh`, `v2_baseline.sh`) para derivar o raio de voo do
perfil, a mesma regra que o Isaac e o recorder usam (`v2_vlm_drone.ground_truth.aplicar_perfil`). Precisa de PyYAML
(WSL/ROS tem); o Git Bash do Windows nao e alvo.
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import yaml

RAIZ = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(RAIZ / "ros2_ws" / "src" / "v2_vlm_drone"))
from v2_vlm_drone import ground_truth as gt  # noqa: E402


def valor(cfg_efetivo: dict, chave: str):
    """`a.b.c` em dicts aninhados; `KeyError` se faltar."""
    atual = cfg_efetivo
    for parte in chave.split("."):
        atual = atual[parte]
    return atual


def main(argv: list[str]) -> int:
    if len(argv) != 2:
        print("uso: simcfg.py <chave.pontilhada>", file=sys.stderr)
        return 2
    cfg = yaml.safe_load((RAIZ / "config" / "sim.yaml").read_text(encoding="utf-8")) or {}
    try:
        efetivo = gt.aplicar_perfil(cfg)
    except ValueError as exc:
        print(f"simcfg: {exc}", file=sys.stderr)
        return 2
    if argv[1] == "raio_voo_m":   # atalho: SEMPRE float (o parametro ROS `max_radius_m` e double; "40" seria int)
        print(gt.raio_voo_m(efetivo))
        return 0
    try:
        v = valor(efetivo, argv[1])
    except (KeyError, TypeError):
        return 1
    print(v if isinstance(v, (str, int, float, bool)) else json.dumps(v, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
