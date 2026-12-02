#!/usr/bin/env bash
set -euo pipefail

PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# shellcheck source=lib/env.sh
source "$PROJECT_ROOT/scripts/lib/env.sh"
v2_load_dotenv

# Link MAVLink "onboard" do PX4 SITL (instância 0): PX4 envia para 14540 e
# escuta em 14580 — é o link padrão para MAVROS/MAVSDK e não disputa o link GCS
# (18570/14550) com o QGroundControl. MAVROS roda na mesma máquina que o PX4
# (Linux nativo ou WSL), então é sempre loopback.
FCU_URL="${1:-${MAVROS_FCU_URL:-udp://:14540@127.0.0.1:14580}}"

echo "==> Oracle Vision V2: MAVROS"
echo "    FCU_URL=${FCU_URL}"
exec "$PROJECT_ROOT/scripts/run_mavros_px4.sh" "$FCU_URL"
