#!/usr/bin/env bash
# Espera o boot do Isaac headless (usado por scripts/win/campanha.sh; issue #59 do repo pai).
#
# esperar_boot_isaac <log> <pid> [tentativas=120] [intervalo_s=3]
#   0 = linha "aguardando PX4 externo" apareceu no log (boot pronto).
#   1 = falha RAPIDA: o app gravou saida fatal no log OU o processo <pid> terminou antes da linha de
#       prontidao; o motivo fica em ISAAC_BOOT_MOTIVO (a funcao nao imprime nada).
#   1 tambem ao esgotar as tentativas (motivo "tempo esgotado").
# A prontidao e testada ANTES da falha, para que um app pronto e depois encerrado nao conte como aborto.
# Saidas fatais do app (main.py): "ERRO FATAL" (marcador da sessao do GT), "ERRO DE CONFIGURACAO" (people.seed
# no cenario B), SessaoGtErro e o ValueError de people.asset_exclude. Sem Traceback generico: o Isaac imprime
# varios nao fatais; excecao nao tratada derruba o processo e cai no teste do pid.
ISAAC_BOOT_MOTIVO=""
ISAAC_BOOT_FATAL_RE='ERRO FATAL|ERRO DE CONFIGURACAO|SessaoGtErro|ValueError: people\.asset_exclude'

esperar_boot_isaac() {
  local log="$1" pid="$2" max="${3:-120}" gap="${4:-3}" i rc linha
  ISAAC_BOOT_MOTIVO=""
  for i in $(seq 1 "$max"); do
    grep -aq "aguardando PX4 externo" "$log" 2>/dev/null && return 0
    linha=$(grep -aE "$ISAAC_BOOT_FATAL_RE" "$log" 2>/dev/null | head -n 1 | tr -d '\r' | cut -c1-200)
    if [ -n "$linha" ]; then
      ISAAC_BOOT_MOTIVO="saida fatal do app no log: $linha"
      return 1
    fi
    if ! kill -0 "$pid" 2>/dev/null; then
      wait "$pid" 2>/dev/null; rc=$?
      grep -aq "aguardando PX4 externo" "$log" 2>/dev/null && return 0   # gravou a linha no ultimo instante
      ISAAC_BOOT_MOTIVO="processo do Isaac terminou antes do PLAY (codigo $rc); ultima linha: $(grep -av '^[[:space:]]*$' "$log" 2>/dev/null | tail -n 1 | tr -d '\r' | cut -c1-200)"
      return 1
    fi
    sleep "$gap"
  done
  ISAAC_BOOT_MOTIVO="tempo esgotado: ${max} esperas de ${gap} s sem 'aguardando PX4 externo'"
  return 1
}
