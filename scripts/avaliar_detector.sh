#!/usr/bin/env bash
# Avalia um detector no conjunto do anotador (#113): ./scripts/avaliar_detector.sh --nome N --pesos P --imgsz S --conjunto DIR
set -euo pipefail
PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# shellcheck source=lib/env.sh
source "$PROJECT_ROOT/scripts/lib/env.sh"
v2_load_dotenv
v2_source_ros
# shellcheck source=lib/yolo_env.sh
source "$PROJECT_ROOT/scripts/lib/yolo_env.sh"
exec python3 "$PROJECT_ROOT/scripts/avaliar_detector.py" "$@"
