#!/usr/bin/env bash
# Sobe o Isaac headless do detector da #113 (log em runs/c02_detector/logs/<nome>.log); imprime o PID de bash e espera o boot.
# Uso: subir_isaac.sh <nome-do-log> [timeout_s]
cd "$(dirname "$0")/../.." || exit 1
ROOT="$PWD"
source scripts/lib/isaac_boot.sh
L="$ROOT/runs/c02_detector/logs/$1.log"
lancar_em_log "$L" bash -c 'cd "$1" && RATE_LOG_S=20 PEOPLE_DIAG_S=0 HEADLESS=1 exec powershell -NoProfile -ExecutionPolicy Bypass -File scripts/win/v2_start_sim.ps1 --headless --timeout '"${2:-3600}" _ "$ROOT" || exit 1
if esperar_boot_isaac "$L" "$ISAAC_BOOT_PID" 120 3; then echo "ISAAC PRONTO ($L)"; else echo "ISAAC FALHOU: $ISAAC_BOOT_MOTIVO"; exit 1; fi
