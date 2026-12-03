#!/usr/bin/env bash
# Confere o GT dinamico do Isaac (issue #93): /drone/camera/instances e /people/poses por N s (padrao 20).
# Suba antes o Isaac com o perfil que liga os dois (`python3 scripts/lib/yamlset.py scenario.profile=c02`).
#   ./scripts/v2_gt_dinamico_check.sh [--segundos 20] [--exigir instances,poses]
set -euo pipefail
PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$PROJECT_ROOT/scripts/lib/env.sh"
v2_load_dotenv
v2_source_ros
exec python3 "$PROJECT_ROOT/scripts/v2_gt_dinamico_check.py" "$@"
