#!/usr/bin/env bash
# Baseline varredura_fixa (protocolo c01, issue #3): decola, grade fixa de yaw x altura
# com YOLO (sem VLM), pousa. Mesmos limites e mesmas tools do agente; publica em
# /v2/status, entao suba antes o gravador:
#   ./scripts/v2_recorder.sh <campanha> <seed> varredura_fixa
# Uso: ./scripts/v2_baseline.sh [--alturas 3 6 9] [--yaw-step 45] [--settle 1.0] [--task "..."]
set -euo pipefail
PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$PROJECT_ROOT/scripts/lib/env.sh"
v2_load_dotenv
v2_source_ros
source "$PROJECT_ROOT/scripts/lib/yolo_env.sh"
if ! ros2 pkg prefix v2_vlm_drone >/dev/null 2>&1; then
  echo "Erro: pacote v2_vlm_drone não encontrado. Compile: ./scripts/build_ros.sh" >&2
  exit 1
fi
export PERCEPTION_MODE=yolo_only
echo "==> Baseline varredura_fixa (YOLO ${YOLO_MODEL:-yolov8n.pt}, sem VLM)"
cd "$PROJECT_ROOT"
RAIO_VOO_M="$(python3 "$PROJECT_ROOT/scripts/lib/simcfg.py" raio_voo_m)" || { echo "Erro: scenario.flight_radius_m ilegivel no sim.yaml (perfil invalido?)" >&2; exit 1; }
PITCH_CAMERA_DEG="$(python3 "$PROJECT_ROOT/scripts/lib/simcfg.py" sensors.camera.pitch_down_deg)" || { echo "Erro: sensors.camera.pitch_down_deg ilegivel no sim.yaml" >&2; exit 1; }
exec python3 "$PROJECT_ROOT/scripts/baseline_varredura.py" --max-radius "$RAIO_VOO_M" --camera-pitch-down-deg "$PITCH_CAMERA_DEG" "$@"
