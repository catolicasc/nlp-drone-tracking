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

v2_print_ros_network

if [[ -n "${GCS_URL}" ]]; then
  exec ros2 launch mavros px4.launch fcu_url:=${FCU_URL} gcs_url:=${GCS_URL} use_sim_time:=false
else
  exec ros2 launch mavros px4.launch fcu_url:=${FCU_URL} use_sim_time:=false
fi
