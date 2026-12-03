#!/usr/bin/env bash
# Voo roteirizado do smoke do GT dinamico (#105): ./scripts/v2_voo_gt.sh --preset giro|postura [--alt 6] [--gt-json J]
# Rodar com Isaac em PLAY, PX4 e MAVROS ativos (a pose sem associacao so serve ao giro; ver v2_voo_gt.py).
set -euo pipefail
PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# shellcheck source=lib/env.sh
source "$PROJECT_ROOT/scripts/lib/env.sh"
v2_load_dotenv
v2_source_ros
exec python3 "$PROJECT_ROOT/scripts/v2_voo_gt.py" "$@"
