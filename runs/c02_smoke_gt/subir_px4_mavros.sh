#!/usr/bin/env bash
# PX4 + MAVROS no WSL, desacoplados (nohup setsid) como em scripts/win/campanha.sh. Uso: subir_px4_mavros.sh <true|false> [nome]
# MAVROS_USE_SIM_TIME (#106) = $1. Logs no WSL: /tmp/smoke_<nome>_{px4,mavros}.log. Sai 0 quando o MAVROS recebe o heartbeat do PX4.
cd "$(dirname "$0")/../.." || exit 1
ROOT="$PWD"; WSL_ROOT="/mnt/c${ROOT#/c}"; N="${2:-smoke}"
wsl -d Ubuntu-24.04 -e bash -lc "cd $WSL_ROOT && nohup setsid ./scripts/v2_start_px4.sh > /tmp/${N}_px4.log 2>&1 < /dev/null & disown; sleep 25; cd $WSL_ROOT && MAVROS_USE_SIM_TIME=$1 nohup setsid ./scripts/v2_start_mavros.sh > /tmp/${N}_mavros.log 2>&1 < /dev/null & disown; for i in \$(seq 1 40); do grep -q 'Got HEARTBEAT' /tmp/${N}_mavros.log 2>/dev/null && { echo MAVROS_HEARTBEAT_OK; exit 0; }; sleep 3; done; echo MAVROS_SEM_HEARTBEAT; exit 1"
