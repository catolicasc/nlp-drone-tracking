#!/usr/bin/env bash
# Qualidade de voo em malha fechada (decola, pende, pousa; mede em tempo de simulacao).
# Rodar com Isaac em PLAY, PX4 e MAVROS ativos. Uso: ./scripts/v2_flight_check.sh [--alt 3] [--hover-s 40] [--tag nome]
set -euo pipefail

PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# shellcheck source=lib/env.sh
source "$PROJECT_ROOT/scripts/lib/env.sh"
v2_load_dotenv
v2_source_ros

exec python3 "$PROJECT_ROOT/scripts/v2_flight_check.py" "$@"
