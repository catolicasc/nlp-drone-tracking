#!/usr/bin/env bash
# Sobe o Isaac Sim + Pegasus (cena, drone, câmera ROS 2).
#
# Linux nativo: roda apps/isaac_app/standalone/main.py no python do Isaac
#   (PX4 é lançado pelo próprio app se config/sim.yaml tiver px4.autolaunch: true).
# WSL2: o Isaac Sim roda no Windows. Este script apenas despacha para
#   scripts/win/v2_start_sim.ps1 via interop (powershell.exe). O PX4 fica no
#   WSL: ./scripts/v2_start_px4.sh.
#
# Uso: ./scripts/v2_start_sim.sh [--headless] [--timeout SEG]
set -euo pipefail

PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# shellcheck source=lib/env.sh
source "$PROJECT_ROOT/scripts/lib/env.sh"
v2_load_dotenv

echo "==> Oracle Vision V2: Isaac Sim + Pegasus"

if v2_is_wsl; then
  PS1_PATH="$PROJECT_ROOT/scripts/win/v2_start_sim.ps1"
  if ! command -v powershell.exe >/dev/null 2>&1; then
    echo "Erro: powershell.exe não acessível pelo WSL (interop desabilitado?)." >&2
    exit 1
  fi
  if ! v2_on_drvfs; then
    echo "Erro: no WSL o repo precisa estar num drive do Windows (/mnt/c/...) para o Isaac Sim ler os arquivos." >&2
    echo "      PROJECT_ROOT=$PROJECT_ROOT" >&2
    exit 1
  fi
  PS1_WIN="$(wslpath -w "$PS1_PATH")"
  echo "    (WSL) delegando para o Windows: $PS1_WIN"
  exec powershell.exe -NoProfile -ExecutionPolicy Bypass -File "$PS1_WIN" "$@"
fi

# ---- Linux nativo ----
for arg in "$@"; do
  case "$arg" in
    --headless) export HEADLESS=1 ;;
  esac
done
exec "$PROJECT_ROOT/scripts/run_isaac.sh" "$@"
