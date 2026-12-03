#!/usr/bin/env bash
# Gravador de execucoes (issue #4): runs/<campanha>/run_NNN_<seed>/{manifest.json,pose.csv,range_down.csv,status.log}
#
# Uso:
#   ./scripts/v2_recorder.sh <campanha> <seed> <condicao> [args extras do ros2 run]
#   ./scripts/v2_recorder.sh c00_piloto 7 hibrido
#
# Suba antes do agente (ou em paralelo): ele so comeca a gravar no evento
# `started` de /v2/status e fecha o run em `finished`/`error`. O ground truth
# das pessoas vem de runs/ground_truth/ground_truth_<cenario>_<seed>.json, gravado pelo
# app Isaac ao montar o cenario (apps/isaac_app/standalone/main.py) e RELIDO E VALIDADO
# (seed, terreno, boot completo) pelo recorder em cada `started`; sem ele a run sai invalida.
set -euo pipefail
PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$PROJECT_ROOT/scripts/lib/env.sh"
v2_load_dotenv
v2_source_ros

CAMPANHA="${1:?uso: v2_recorder.sh <campanha> <seed> <condicao>}"
SEED="${2:?seed}"
CONDICAO="${3:?condicao (yolo_only|vlm_only|hibrido|varredura_fixa)}"
shift 3

if ! ros2 pkg prefix v2_vlm_drone >/dev/null 2>&1; then
  echo "Erro: pacote v2_vlm_drone não encontrado. Compile: ./scripts/build_ros.sh" >&2
  exit 1
fi

GT_DIR="${V2_GROUND_TRUTH_DIR:-$PROJECT_ROOT/runs/ground_truth}"
ls "$GT_DIR"/ground_truth_*_"${SEED}".json >/dev/null 2>&1 || {
  echo "Aviso: nenhum ground_truth_*_${SEED}.json em $GT_DIR (suba o Isaac com people.victims.seed=$SEED / people.seed=$SEED); a run sairá inválida sem ele." >&2
}

echo "==> v2_run_recorder: campanha=$CAMPANHA seed=$SEED condicao=$CONDICAO"
echo "    runs em $PROJECT_ROOT/runs/$CAMPANHA"
v2_print_clock_status
cd "$PROJECT_ROOT"
export V2_PROJECT_ROOT="$PROJECT_ROOT"
# use_sim_time:=false: /clock e lido explicitamente (t_missao_sim_s, sim_rate); ver docs/gravacao_runs.md.
exec ros2 run v2_vlm_drone v2_run_recorder --ros-args -p use_sim_time:=false \
  -p "campanha:=$CAMPANHA" -p "seed:=$SEED" -p "condicao:=$CONDICAO" "$@"
