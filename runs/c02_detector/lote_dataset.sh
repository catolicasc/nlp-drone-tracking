#!/usr/bin/env bash
# Lote de sessoes do detector (#113): aval = 112 (a 111 ja foi gravada); treino = 101..110. Repete uma vez a sessao que falhar.
cd "$(dirname "$0")/../.." || exit 1
D=runs/c02_detector
for item in "112 aval" "101 treino" "102 treino" "103 treino" "104 treino" "105 treino" "106 treino" "107 treino" "108 treino" "109 treino" "110 treino"; do
  set -- $item
  for tent in 1 2; do
    bash $D/sessao_dataset.sh "$1" "$2" 2400 > $D/logs/sessao_$1.out 2>&1
    if grep -q "quadros gravados" $D/logs/sessao_$1.out; then echo "seed $1 ok (tentativa $tent): $(grep 'quadros gravados' $D/logs/sessao_$1.out | tail -1)"; break; else echo "seed $1 FALHOU (tentativa $tent)"; rm -f $D/dados/$2/*/s$1_* ; fi
  done
done
echo LOTE_FIM
