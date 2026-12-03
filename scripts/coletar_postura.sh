#!/usr/bin/env bash
# Coleta o conjunto de validacao da postura durante um voo (#105/#111): ./scripts/coletar_postura.sh --saida runs/c02_smoke_gt/postura.jsonl [--yolo]
set -euo pipefail
PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# shellcheck source=lib/env.sh
source "$PROJECT_ROOT/scripts/lib/env.sh"
v2_load_dotenv
v2_source_ros
# shellcheck source=lib/yolo_env.sh
source "$PROJECT_ROOT/scripts/lib/yolo_env.sh"
exec python3 "$PROJECT_ROOT/scripts/coletar_postura.py" "$@"
