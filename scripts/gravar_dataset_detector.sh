#!/usr/bin/env bash
# Grava o conjunto de treino/avaliacao do detector durante um voo (#113): ./scripts/gravar_dataset_detector.sh --saida DIR --seed N --conjunto treino|aval --gt-json GT.json
set -euo pipefail
PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# shellcheck source=lib/env.sh
source "$PROJECT_ROOT/scripts/lib/env.sh"
v2_load_dotenv
v2_source_ros
# shellcheck source=lib/yolo_env.sh
source "$PROJECT_ROOT/scripts/lib/yolo_env.sh"
exec python3 "$PROJECT_ROOT/scripts/gravar_dataset_detector.py" "$@"
