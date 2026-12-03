#!/usr/bin/env bash
set -euo pipefail

PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# shellcheck source=lib/env.sh
source "$PROJECT_ROOT/scripts/lib/env.sh"
v2_source_ros

# MAVROS exige o geoid do GeographicLib (egm96-5). Sem ele o nó morre com
# "UAS: GeographicLib exception: File not readable egm96-5.pgm".
# Preferência: instalação do sistema (/usr/share/GeographicLib); senão a
# instalação de usuário feita com:
#   geographiclib-get-geoids -p ~/.local/share/GeographicLib egm96-5
if [ -z "${GEOGRAPHICLIB_DATA:-}" ]; then
  if [ -f /usr/share/GeographicLib/geoids/egm96-5.pgm ]; then
    export GEOGRAPHICLIB_DATA=/usr/share/GeographicLib
  elif [ -f "$HOME/.local/share/GeographicLib/geoids/egm96-5.pgm" ]; then
    export GEOGRAPHICLIB_DATA="$HOME/.local/share/GeographicLib"
  else
    echo "ERRO: dataset geoid egm96-5 do GeographicLib não encontrado." >&2
    echo "  Rode: geographiclib-get-geoids -p ~/.local/share/GeographicLib egm96-5" >&2
    echo "  (ou com sudo: geographiclib-get-geoids egm96-5)" >&2
    exit 1
  fi
fi

FCU_URL=${1:-"udp://:14540@127.0.0.1:14580"}
GCS_URL=${2:-""}
# Base de tempo do MAVROS (#106): false (padrao) = carimba pose/state em tempo de PAREDE; true = em tempo de
# SIMULACAO (le /clock do Isaac). So o MAVROS: agente, recorder e baseline seguem em use_sim_time:=false e leem o
# /clock explicitamente. Medicao e decisao: docs/gravacao_runs.md ("Base de tempo da pose").
# ATENCAO: o `px4.launch` do pacote mavros NAO tem o argumento `use_sim_time` (e `ros2 launch` o ignora em silencio); por isso
# o launch proprio config/mavros_px4.launch, que o repassa ao no.
MAVROS_USE_SIM_TIME=${MAVROS_USE_SIM_TIME:-false}
case "$MAVROS_USE_SIM_TIME" in
  true|false) ;;
  *) echo "ERRO: MAVROS_USE_SIM_TIME deve ser 'true' ou 'false' (veio '$MAVROS_USE_SIM_TIME')" >&2; exit 2 ;;
esac
echo "    MAVROS use_sim_time:=${MAVROS_USE_SIM_TIME}"

v2_print_ros_network

if [[ -n "${GCS_URL}" ]]; then
  exec ros2 launch "$PROJECT_ROOT/config/mavros_px4.launch" fcu_url:=${FCU_URL} gcs_url:=${GCS_URL} use_sim_time:=${MAVROS_USE_SIM_TIME}
else
  exec ros2 launch "$PROJECT_ROOT/config/mavros_px4.launch" fcu_url:=${FCU_URL} use_sim_time:=${MAVROS_USE_SIM_TIME}
fi
