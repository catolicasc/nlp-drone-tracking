#!/usr/bin/env bash
# Driver de campanha sem operador (Windows Git Bash -> Isaac headless no Windows,
# PX4/MAVROS/recorder/agente no WSL). Issue #51 do repo pai.
#
# Uso:
#   scripts/win/campanha.sh <campanha> --seeds "1 2 3" [--condicoes hibrido,yolo_only,vlm_only,varredura_fixa]
#                           [--task "..."] [--retomar] [--timeout-missao 900] [--parar-apos-infra 2] [--dry]
#
# Por seed: grava victims.seed=people.seed=S no sim.yaml, sobe o Isaac headless (ground
# truth novo por seed/sessao), PX4 e MAVROS; roda as condicoes em ordem embaralhada
# (bloco por seed, protocolo c01 §4), cada uma com o recorder certo; espera o drone
# desarmar entre missoes; derruba tudo no fim da seed. --retomar pula (seed, condicao)
# que ja tem run VALIDA em runs/<campanha>/ (run invalida, ex. `infra: vlm indisponivel`, NAO conta: o par e repetido).
# Log: runs/<campanha>/campanha.log.
# PARADA POR INFRA DO VLM (#123): apos `--parar-apos-infra N` (padrao 2; 0 desliga) missoes CONSECUTIVAS cujo manifest recem-gravado
# diz `infra: vlm indisponivel` (quota/chave/rede do VLM fora do ar), o driver derruba a pilha, avisa no log e no `diario.md`
# (secao "Paradas do driver") e sai com codigo 3, em vez de gastar as seeds seguintes. A varredura fixa (sem VLM) nao conta. Regra
# pura em scripts/lib/campanha_infra.py.
# Licao do lote de fumaca (seed 1): o recorder precisa estar 'pronto' + ~8 s de descoberta DDS
# antes do baseline publicar `started`, senao o evento vira orfao e nao ha run.
#
# Ambiente da campanha (#116): se existir `runs/<campanha>/ambiente.env` (formato e chaves em scripts/lib/campanha_ambiente.sh),
# o driver (a) exporta ao WSL, inline em cada comando, o detector (YOLO_MODEL/IMGSZ/CONF/DEVICE/TILING), YOLO_CONFIRM_VLM e
# MAVROS_USE_SIM_TIME (e PERCEPTION_MODE por condicao; precedencia #118: export do driver > ambiente.env > .env, ver scripts/lib/env.sh);
# (b) troca `scenario.profile` do sim.yaml (CAMPANHA_PERFIL); (c) passa `-p yolo_conf_min:=` ao gravador; (d) fixa o teto de
# parede por missao. Sem o arquivo (c01) nada disso acontece. O driver faz copia do config/sim.yaml antes de edita-lo
# e o RESTAURA ao sair; a copia efetiva de cada seed fica em logs/sim_seed<S>.yaml.
set -uo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
WSL_ROOT="/mnt/c${ROOT#/c}"
WSL="wsl -d ${WSL_DISTRO:-Ubuntu-24.04} -e bash -lc"
CAMPANHA="${1:?uso: campanha.sh <campanha> --seeds \"1 2\" [--condicoes a,b] [--retomar]}"; shift
DIR="$ROOT/runs/$CAMPANHA"
# shellcheck source=../lib/campanha_ambiente.sh
source "$ROOT/scripts/lib/campanha_ambiente.sh"
AMB_WSL=""; PERFIL=""; CONF_MIN=""; TIMEOUT_MISSAO=900
if [ -f "$DIR/ambiente.env" ]; then
  AMB_WSL="$(ambiente_campanha_exports "$DIR/ambiente.env")" || exit 2
  PERFIL="$(ambiente_campanha_valor "$DIR/ambiente.env" CAMPANHA_PERFIL)" || exit 2
  CONF_MIN="$(ambiente_campanha_valor "$DIR/ambiente.env" CAMPANHA_YOLO_CONF_MIN)" || exit 2
  TIMEOUT_MISSAO="$(ambiente_campanha_valor "$DIR/ambiente.env" CAMPANHA_TIMEOUT_MISSAO_S)" || exit 2
  TIMEOUT_MISSAO="${TIMEOUT_MISSAO:-900}"
fi
ARGS_RECORDER=""; [ -n "$CONF_MIN" ] && ARGS_RECORDER="-p yolo_conf_min:=$CONF_MIN"
SEEDS=""; CONDS="hibrido,yolo_only,vlm_only,varredura_fixa"; RETOMAR=0; DRY=0; PARAR_APOS_INFRA=2
TASK="Decole ate 5 metros e procure uma pessoa deitada no chao, possivelmente ferida, com roupas claras, na area do deslizamento. Quando confirmar a pessoa, pouse."
while [ $# -gt 0 ]; do
  case "$1" in
    --seeds) SEEDS="$2"; shift 2 ;;
    --condicoes) CONDS="$2"; shift 2 ;;
    --task) TASK="$2"; shift 2 ;;
    --retomar) RETOMAR=1; shift ;;
    --dry) DRY=1; shift ;;
    --timeout-missao) TIMEOUT_MISSAO="$2"; shift 2 ;;
    --parar-apos-infra) PARAR_APOS_INFRA="$2"; shift 2 ;;
    *) echo "argumento desconhecido: $1" >&2; exit 2 ;;
  esac
done
[ -n "$SEEDS" ] || { echo "--seeds obrigatorio" >&2; exit 2; }
case "$PARAR_APOS_INFRA" in ''|*[!0-9]*) echo "--parar-apos-infra exige um inteiro >= 0 (0 desliga)" >&2; exit 2 ;; esac
mkdir -p "$DIR"
LOG="$DIR/campanha.log"; ISAAC_LOG_DIR="$DIR/logs"; mkdir -p "$ISAAC_LOG_DIR"
# shellcheck source=../lib/isaac_boot.sh
source "$ROOT/scripts/lib/isaac_boot.sh"
log() { printf '%s %s\n' "$(date +%FT%T)" "$*" | tee -a "$LOG"; }

# config/sim.yaml e editado por seed (e pelo perfil): guarda-se a copia deste inicio e ela volta ao sair (EXIT/INT/TERM), para o
# repositorio nao ficar com a seed/perfil da campanha. (Um kill -9 do driver deixa o arquivo editado: `git diff config/sim.yaml`.)
SIM_YAML="$ROOT/config/sim.yaml"; SIM_YAML_ORIGINAL="$(mktemp)" || exit 1
cp "$SIM_YAML" "$SIM_YAML_ORIGINAL" || exit 1
restaurar_sim_yaml() { cp "$SIM_YAML_ORIGINAL" "$SIM_YAML" && rm -f "$SIM_YAML_ORIGINAL"; }

# (seed, condicao) ja tem run valida? -> 0
tem_run_valida() {
  python -I -X utf8 - "$DIR" "$1" "$2" <<'EOF'
import json, sys
from pathlib import Path
d, seed, cond = Path(sys.argv[1]), int(sys.argv[2]), sys.argv[3]
for m in d.glob("run_*/manifest.json"):
    try:
        j = json.loads(m.read_text(encoding="utf-8"))
    except Exception:
        continue
    if int(j.get("seed", -1)) == seed and j.get("condicao") == cond and j.get("valida"):
        sys.exit(0)
sys.exit(1)
EOF
}

derrubar_tudo() {
  taskkill //F //IM kit.exe >/dev/null 2>&1
  $WSL 'pkill -f "v2_run_recorde[r]"; pkill -f "v2_vlm_agen[t]"; pkill -f "baseline_varredur[a]"; pkill -9 -f "px[4]"; pkill -9 -f "mavro[s]"; pkill -9 -f "ros2 launc[h]"; sleep 1' >/dev/null 2>&1
}

subir_isaac() {  # $1 = seed; falha rapido se o app aborta (saida fatal no log) ou o processo termina (issue #59)
  local L="$ISAAC_LOG_DIR/isaac_seed$1.log"
  # lancar_em_log trunca o log no processo pai ANTES de lancar e abre o filho em append: a espera nunca le a tentativa anterior (#64)
  lancar_em_log "$L" bash -c 'cd "$1" && RATE_LOG_S=60 PEOPLE_DIAG_S=0 HEADLESS=1 exec powershell -NoProfile -ExecutionPolicy Bypass -File scripts/win/v2_start_sim.ps1 --headless --timeout 14400' _ "$ROOT" \
    || { log "ERRO: nao consegui truncar $L"; return 1; }
  esperar_boot_isaac "$L" "$ISAAC_BOOT_PID" 120 3 && return 0
  log "ERRO: Isaac nao ficou pronto (seed $1): $ISAAC_BOOT_MOTIVO; ver $L"; return 1
}

subir_px4_mavros() {
  $WSL "${AMB_WSL}cd $WSL_ROOT && nohup setsid ./scripts/v2_start_px4.sh > /tmp/campanha_px4.log 2>&1 < /dev/null & disown; sleep 25; cd $WSL_ROOT && nohup setsid ./scripts/v2_start_mavros.sh > /tmp/campanha_mavros.log 2>&1 < /dev/null & disown; for i in \$(seq 1 40); do grep -q 'Got HEARTBEAT' /tmp/campanha_mavros.log 2>/dev/null && exit 0; sleep 3; done; exit 1"
}

esperar_desarme() {
  $WSL "cd $WSL_ROOT; export PROJECT_ROOT=\$PWD; source scripts/lib/env.sh; v2_load_dotenv; v2_source_ros; for i in \$(seq 1 60); do st=\$(timeout 15 ros2 topic echo /mavros/state --once 2>/dev/null | grep -E '^armed:'); echo \"\$st\" | grep -q 'armed: false' && exit 0; sleep 5; done; exit 1"
}

rodar_condicao() {  # $1 = seed, $2 = condicao  -> imprime a linha 'run fechado' do recorder
  local seed="$1" cond="$2" modo
  case "$cond" in hibrido) modo=hybrid ;; yolo_only) modo=yolo_only ;; vlm_only) modo=vlm_only ;; varredura_fixa) modo=yolo_only ;; *) log "condicao desconhecida: $cond"; return 1 ;; esac
  $WSL "${AMB_WSL}cd $WSL_ROOT; pkill -f 'v2_run_recorde[r]'; pkill -f 'v2_vlm_agen[t]'; sleep 2; nohup setsid ./scripts/v2_recorder.sh $CAMPANHA $seed $cond $ARGS_RECORDER > /tmp/campanha_rec.log 2>&1 < /dev/null & disown; for i in \$(seq 1 30); do grep -q 'Gravador pronto' /tmp/campanha_rec.log 2>/dev/null && break; sleep 2; done; sleep 8" >/dev/null 2>&1
  if [ "$cond" = "varredura_fixa" ]; then
    $WSL "${AMB_WSL}cd $WSL_ROOT && timeout $TIMEOUT_MISSAO ./scripts/v2_baseline.sh --task \"$TASK\" > /tmp/campanha_baseline.log 2>&1; sleep 8" >/dev/null 2>&1
  else
    $WSL "${AMB_WSL}cd $WSL_ROOT; PERCEPTION_MODE=$modo nohup setsid ./scripts/v2_agent.sh > /tmp/campanha_agent.log 2>&1 < /dev/null & disown; for i in \$(seq 1 40); do grep -q 'aguardando tarefas' /tmp/campanha_agent.log 2>/dev/null && break; sleep 3; done; sleep 5; cd $WSL_ROOT && ./scripts/v2_send_task.sh \"$TASK\" >/dev/null 2>&1; for i in \$(seq 1 $((TIMEOUT_MISSAO / 5))); do grep -q '\"event\": \"finished\"\|\"event\": \"error\"' /tmp/campanha_agent.log 2>/dev/null && break; sleep 5; done; sleep 8" >/dev/null 2>&1
  fi
  $WSL "grep 'run fechado' /tmp/campanha_rec.log | tail -1 | sed 's/.*run fechado: //'"
}

log "=== campanha $CAMPANHA | seeds: $SEEDS | condicoes: $CONDS | retomar=$RETOMAR dry=$DRY | parar_apos_infra=$PARAR_APOS_INFRA"
log "ambiente: $(ambiente_campanha_log_seguro "${AMB_WSL:-(nenhum; sem $DIR/ambiente.env)}") | perfil=${PERFIL:-(do sim.yaml)} | yolo_conf_min=${CONF_MIN:-(padrao do gravador)} | timeout_missao=${TIMEOUT_MISSAO}s"
trap 'log "interrompida; derrubando a pilha"; derrubar_tudo; exit 130' INT TERM
trap 'restaurar_sim_yaml' EXIT
infra_seguidas=0; infra_runs=""   # missoes consecutivas com infra do VLM (persiste entre as seeds)
for seed in $SEEDS; do
  # ordem embaralhada por bloco de seed (determinada pela seed: reproduzivel)
  ordem=$(python -I -X utf8 -c "import random,sys; c=sys.argv[1].split(','); random.Random(int(sys.argv[2])).shuffle(c); print(' '.join(c))" "$CONDS" "$seed")
  pend=""
  for cond in $ordem; do
    if [ "$RETOMAR" = 1 ] && tem_run_valida "$seed" "$cond"; then log "seed $seed $cond: ja tem run valida, pulando"; else pend="$pend $cond"; fi
  done
  [ -z "$pend" ] && continue
  log "--- seed $seed: ordem $pend"
  [ "$DRY" = 1 ] && continue
  derrubar_tudo
  python -I -X utf8 "$ROOT/scripts/lib/yamlset.py" "people.victims.seed=$seed" "people.seed=$seed" >/dev/null
  if [ -n "$PERFIL" ]; then python -I -X utf8 "$ROOT/scripts/lib/yamlset.py" "scenario.profile=$PERFIL" >/dev/null || { log "ERRO: nao consegui gravar scenario.profile=$PERFIL"; continue; }; fi
  cp "$SIM_YAML" "$ISAAC_LOG_DIR/sim_seed$seed.yaml"
  subir_isaac "$seed" || { derrubar_tudo; continue; }
  subir_px4_mavros || { log "ERRO: PX4/MAVROS nao conectaram (seed $seed)"; derrubar_tudo; continue; }
  for cond in $pend; do
    esperar_desarme || log "AVISO: drone nao desarmou em 5 min antes de $cond (seed $seed)"
    res=$(rodar_condicao "$seed" "$cond")
    log "seed $seed $cond: ${res:-SEM RUN FECHADO (ver /tmp/campanha_*.log no WSL)}"
    if [ "$PARAR_APOS_INFRA" -gt 0 ] && [ -n "$res" ]; then   # #123: o manifest recem-gravado diz se o VLM estava fora do ar
      run_nome="${res%% *}"
      anterior="$infra_seguidas"
      novas=$(python -I -X utf8 "$ROOT/scripts/lib/campanha_infra.py" contar "$DIR" "$run_nome" "$cond" "$anterior") || novas="$anterior"
      if [ "$novas" -gt "$anterior" ]; then infra_runs="$infra_runs $run_nome"; elif [ "$novas" -lt "$anterior" ]; then infra_runs=""; fi
      infra_seguidas="$novas"
      if [ "$infra_seguidas" -ge "$PARAR_APOS_INFRA" ]; then
        log "PARADA: $infra_seguidas missoes consecutivas com infra do VLM (${infra_runs# }); quota/chave/rede do VLM fora do ar. Derrubando a pilha; nada mais sera executado. Corrija a causa e relance com --retomar (repete so os pares invalidos e os ausentes). Registrado em $DIR/diario.md"
        python -I -X utf8 "$ROOT/scripts/lib/campanha_infra.py" parada "$DIR" "$seed" "$cond" "$PARAR_APOS_INFRA" ${infra_runs} >/dev/null
        derrubar_tudo
        exit 3
      fi
    fi
  done
  derrubar_tudo
done
log "=== fim; resumo: python ../.zcode/skills/analise-resultados/scripts/agregar_runs.py runs/$CAMPANHA --validar${PERFIL:+ --protocolo $PERFIL}"
