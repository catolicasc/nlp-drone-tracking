#!/usr/bin/env bash
# Smoke test da pilha (câmera → MAVROS → voo opcional). Rodar com Isaac em PLAY,
# PX4 e MAVROS ativos. Uso: ./scripts/v2_smoke_test.sh [--fly] [--alt 2.0]
set -euo pipefail

PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# shellcheck source=lib/env.sh
source "$PROJECT_ROOT/scripts/lib/env.sh"
v2_load_dotenv
v2_source_ros

echo "==> Oracle Vision V2: smoke test"
v2_print_ros_network
exec python3 "$PROJECT_ROOT/scripts/v2_smoke_test.py" "$@"
