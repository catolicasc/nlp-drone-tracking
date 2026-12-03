#!/usr/bin/env bash
# Uma missao com gravador no WSL (padrao de scripts/win/campanha.sh): missao.sh <baseline|hybrid|yolo_only> <condicao> [timeout_s]
# Espera /mavros/state armed:false antes; recorder em /tmp/smoke_rec.log, agente/baseline em /tmp/smoke_agent.log.
# Imprime a linha 'run fechado' do recorder. Campanha: c02_smoke_gt, seed 1.
cd "$(dirname "$0")/../.." || exit 1
ROOT="$PWD"; WSL_ROOT="/mnt/c${ROOT#/c}"; MODO="$1"; COND="$2"; TMO="${3:-900}"
TASK="Decole ate 5 metros e procure uma pessoa deitada no chao, possivelmente ferida, com roupas claras, na area do deslizamento. Quando confirmar a pessoa, pouse."
W="wsl -d Ubuntu-24.04 -e bash -lc"
$W "cd $WSL_ROOT; export PROJECT_ROOT=\$PWD; source scripts/lib/env.sh; v2_load_dotenv; v2_source_ros; for i in \$(seq 1 60); do st=\$(timeout 15 ros2 topic echo /mavros/state --once 2>/dev/null | grep -E '^armed:'); echo \"\$st\" | grep -q 'armed: false' && exit 0; sleep 5; done; exit 1" || echo "AVISO: nao desarmou em 5 min"
$W "cd $WSL_ROOT; pkill -f 'v2_run_recorde[r]'; pkill -f 'v2_vlm_agen[t]'; sleep 2; nohup setsid ./scripts/v2_recorder.sh c02_smoke_gt 1 $COND > /tmp/smoke_rec.log 2>&1 < /dev/null & disown; for i in \$(seq 1 30); do grep -q 'Gravador pronto' /tmp/smoke_rec.log 2>/dev/null && break; sleep 2; done; sleep 8" >/dev/null 2>&1
if [ "$MODO" = "baseline" ]; then
  $W "cd $WSL_ROOT && timeout $TMO ./scripts/v2_baseline.sh --alturas 3 6 --yaw-step 90 --task \"$TASK\" > /tmp/smoke_agent.log 2>&1; sleep 8" >/dev/null 2>&1
else
  $W "cd $WSL_ROOT; PERCEPTION_MODE=$MODO nohup setsid ./scripts/v2_agent.sh > /tmp/smoke_agent.log 2>&1 < /dev/null & disown; for i in \$(seq 1 40); do grep -q 'aguardando tarefas' /tmp/smoke_agent.log 2>/dev/null && break; sleep 3; done; sleep 5; cd $WSL_ROOT && ./scripts/v2_send_task.sh \"$TASK\" >/dev/null 2>&1; for i in \$(seq 1 $((TMO / 5))); do grep -q '\"event\": \"finished\"\|\"event\": \"error\"' /tmp/smoke_agent.log 2>/dev/null && break; sleep 5; done; sleep 8" >/dev/null 2>&1
fi
$W "grep 'run fechado' /tmp/smoke_rec.log | tail -1 | sed 's/.*run fechado: //'"
