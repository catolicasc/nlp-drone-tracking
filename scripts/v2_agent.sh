#!/usr/bin/env bash
set -euo pipefail

PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# shellcheck source=lib/env.sh
source "$PROJECT_ROOT/scripts/lib/env.sh"
v2_load_dotenv
v2_source_ros

# shellcheck source=lib/yolo_env.sh
source "$PROJECT_ROOT/scripts/lib/yolo_env.sh"

if ! ros2 pkg prefix v2_vlm_drone >/dev/null 2>&1; then
  echo "Erro: pacote v2_vlm_drone não encontrado. Compile o workspace:" >&2
  echo "      ./scripts/build_ros.sh" >&2
  exit 1
fi

if [ -z "${LVLM_API_KEY:-${OPENAI_API_KEY:-}}" ]; then
  echo "Erro: configure LVLM_API_KEY no .env antes de iniciar o agente V2."
  echo "      A V2 não possui fallback heurístico."
  exit 1
fi

echo "==> Oracle Vision V2: agente VLM-only"
echo "    Task topic: /v2/task"
echo "    Status:     /v2/status"
echo "    Model:      ${LVLM_MODEL:-gpt-4o-mini}"
echo "    Percepção:  ${PERCEPTION_MODE:-hybrid} (hybrid | yolo_only | vlm_only; ou -p perception_mode:=...)"
v2_print_ros_network
v2_print_clock_status

# use_sim_time:=false de proposito: o /clock e lido EXPLICITAMENTE (ros_tools.py) para os orcamentos
# (mission_deadline_s, search_timeout_sec). Com use_sim_time:=true os timers/sleeps do rclpy (setpoints
# a 20 Hz) parariam junto com o clock do Isaac e o teto de parede nunca dispararia.
# Raio de voo do perfil do sim.yaml (scenario.flight_radius_m: 15 no c01, 40 no c02; issue #93); um `-p max_radius_m:=...`
# em "$@" vem depois e prevalece.
RAIO_VOO_M="$(python3 "$PROJECT_ROOT/scripts/lib/simcfg.py" raio_voo_m)" || { echo "Erro: scenario.flight_radius_m ilegivel no sim.yaml (perfil invalido?)" >&2; exit 1; }
echo "    Raio de voo: ${RAIO_VOO_M} m (perfil do sim.yaml)"
# Inclinacao da camera do sim.yaml: a geometria da postura dos bracos sem VLM (#111) a exige; `-p camera_pitch_down_deg:=...` em "$@" prevalece.
PITCH_CAMERA_DEG="$(python3 "$PROJECT_ROOT/scripts/lib/simcfg.py" sensors.camera.pitch_down_deg)" || { echo "Erro: sensors.camera.pitch_down_deg ilegivel no sim.yaml" >&2; exit 1; }
exec ros2 run v2_vlm_drone v2_vlm_agent --ros-args -p use_sim_time:=false -p max_radius_m:="$RAIO_VOO_M" -p camera_pitch_down_deg:="$PITCH_CAMERA_DEG" "$@"
