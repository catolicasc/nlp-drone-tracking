#!/usr/bin/env bash
# Fine-tune do YOLOv8s (#113): ./scripts/treinar_detector.sh --conjunto-sintetico DIR --seeds-treino ... --seeds-val ... --saida-pesos models/X.pt
set -euo pipefail
PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# shellcheck source=lib/env.sh
source "$PROJECT_ROOT/scripts/lib/env.sh"
v2_load_dotenv
v2_source_ros
# shellcheck source=lib/yolo_env.sh
source "$PROJECT_ROOT/scripts/lib/yolo_env.sh"
exec python3 "$PROJECT_ROOT/scripts/treinar_detector.py" "$@"
