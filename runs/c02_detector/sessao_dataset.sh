#!/usr/bin/env bash
# Uma sessao de gravacao do conjunto do detector (#113): sessao_dataset.sh <seed> <treino|aval> [timeout_voo_s]
# Sobe Isaac (perfil c02, seed), PX4, MAVROS (use_sim_time), grava quadros durante o voo roteirizado `--preset dataset`, derruba tudo.
# Saida: runs/c02_detector/dados/<conjunto>/{images,labels,indice.jsonl}; logs em runs/c02_detector/logs/seed<seed>_*.
# Seeds 1-12 sao da c02: o script recusa.
cd "$(dirname "$0")/../.." || exit 1
ROOT="$PWD"; WSL_ROOT="/mnt/c${ROOT#/c}"; SEED="$1"; CONJ="$2"; TMO="${3:-2400}"
[ "$SEED" -ge 13 ] || { echo "RECUSADO: seed $SEED e da c02 (1-12)"; exit 2; }
D=runs/c02_detector; mkdir -p $D/logs
W="wsl -d Ubuntu-24.04 -e bash -lc"
bash $D/derrubar_tudo.sh >/dev/null 2>&1
python -I -X utf8 scripts/lib/yamlset.py scenario.profile=c02 "people.victims.seed=$SEED" "people.seed=$SEED" >/dev/null || exit 1
GT0="runs/ground_truth/ground_truth_cenario_deslizamento_${SEED}.json"; rm -f "$GT0"
bash $D/subir_isaac.sh "seed${SEED}_isaac" 7200 || { bash $D/derrubar_tudo.sh; exit 1; }
bash $D/subir_px4_mavros.sh true "det${SEED}" || { bash $D/derrubar_tudo.sh; exit 1; }
GT="runs/ground_truth/ground_truth_cenario_deslizamento_${SEED}.json"
[ -f "$GT" ] || { echo "SEM GT $GT"; bash $D/derrubar_tudo.sh; exit 1; }
$W "cd $WSL_ROOT && nohup setsid ./scripts/gravar_dataset_detector.sh --saida $D/dados/$CONJ --seed $SEED --conjunto $CONJ --gt-json $GT > /tmp/det${SEED}_grav.log 2>&1 < /dev/null & disown; for i in \$(seq 1 30); do grep -q 'gravando em' /tmp/det${SEED}_grav.log 2>/dev/null && break; sleep 2; done; sleep 8; cat /tmp/det${SEED}_grav.log"
$W "cd $WSL_ROOT && timeout $TMO ./scripts/v2_voo_gt.sh --preset dataset --tempo-max-s 60 --gt-json $GT > /tmp/det${SEED}_voo.log 2>&1; echo voo_rc=\$?; tail -5 /tmp/det${SEED}_voo.log"
$W "pkill -INT -f 'gravar_dataset_detecto[r]'; sleep 4; cat /tmp/det${SEED}_grav.log; cp /tmp/det${SEED}_voo.log $WSL_ROOT/$D/logs/seed${SEED}_voo.log; cp /tmp/det${SEED}_grav.log $WSL_ROOT/$D/logs/seed${SEED}_grav.log"
bash $D/derrubar_tudo.sh
