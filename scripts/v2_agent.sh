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
exec ros2 run v2_vlm_drone v2_vlm_agent --ros-args -p use_sim_time:=false "$@"
