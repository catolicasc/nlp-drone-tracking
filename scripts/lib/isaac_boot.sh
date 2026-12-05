#!/usr/bin/env bash
# Espera o boot do Isaac headless (usado por scripts/win/campanha.sh; issue #59 do repo pai).
#
# esperar_boot_isaac <log> <pid> [tentativas=120] [intervalo_s=3]
#   0 = o marcador de pronto do app (`[boot] PRONTO`) apareceu no log.
#   1 = falha RAPIDA: o app gravou o marcador fatal (`[boot] FATAL: <motivo>`) no log OU o processo <pid> terminou
#       antes do marcador de pronto; o motivo fica em ISAAC_BOOT_MOTIVO (a funcao nao imprime nada).
#   1 tambem ao esgotar as tentativas (motivo "tempo esgotado").
# A prontidao e testada ANTES da falha, para que um app pronto e depois encerrado nao conte como aborto.
# O contrato e declarado em apps/isaac_app/standalone/boot_markers.py (MARCADOR_PRONTO, MARCADOR_FATAL; issue #66):
# as duas variaveis abaixo sao a copia shell e tests/test_isaac_boot.py garante que sao iguais as constantes.
# Todo abortar do app passa por `boot_markers.fatal()`; sem Traceback generico (o Isaac imprime varios nao
# fatais): excecao nao tratada derruba o processo e cai no teste do pid.
#
# preparar_log_isaac <log>
#   Trunca (ou cria) o log NO PROCESSO PAI, antes de lancar o Isaac. Sem isso a abertura com truncamento
#   acontece no filho em segundo plano, e na retomada `esperar_boot_isaac` pode ler erro fatal ou prontidao da
#   tentativa anterior (corrida apontada na rodada 4 do Codex em #41; issue #64). O filho deve abrir o log em
#   modo append (`>>`), para nao truncar de novo. Devolve 1 se nao conseguir truncar.
#
# caminho_sem_sobrescrever <caminho>
#   Imprime <caminho> se ele NAO existe; se existe, imprime um nome NOVO que tambem nao existe: <base>.<AAAAMMDDTHHMMSS>[.n]<ext>
#   (`isaac_seed1.log` -> `isaac_seed1.20261205T031500.log`). Nunca devolve um caminho existente. Existe para a re-execucao de uma seed (Emenda 2,
#   #130, rodada 2): `preparar_log_isaac` TRUNCA o log, e o log de boot de uma execucao anterior (fora do Git, a campanha original nao volta) e
#   evidencia insubstituivel. O driver passa a `preparar_log_isaac`/`cp` so caminhos devolvidos por esta funcao.
#
# lancar_em_log <log> <cmd...>
#   Prepara o log (`preparar_log_isaac`) no pai e lanca <cmd...> em segundo plano com stdout/stderr em APPEND
#   (`>>`); o PID fica em ISAAC_BOOT_PID para `esperar_boot_isaac`. Devolve 1 se nao conseguir truncar o log.
#   E o que `subir_isaac` (scripts/win/campanha.sh) usa; testado com comando sintetico em tests/test_isaac_boot.py.
ISAAC_BOOT_MOTIVO=""
ISAAC_BOOT_PID=""
ISAAC_BOOT_MARCADOR_PRONTO='[boot] PRONTO'
ISAAC_BOOT_MARCADOR_FATAL='[boot] FATAL'

caminho_sem_sobrescrever() {
  local c="$1" ext base stamp cand n=1
  if [ ! -e "$c" ]; then printf '%s' "$c"; return 0; fi
  case "${c##*/}" in *.*) ext=".${c##*.}"; base="${c%"$ext"}" ;; *) ext=""; base="$c" ;; esac
  stamp="$(date +%Y%m%dT%H%M%S)"
  cand="$base.$stamp$ext"
  while [ -e "$cand" ]; do n=$((n + 1)); cand="$base.$stamp.$n$ext"; done
  printf '%s' "$cand"
}

preparar_log_isaac() {
  : > "$1" 2>/dev/null
}

lancar_em_log() {
  local log="$1"; shift
  preparar_log_isaac "$log" || return 1
  ( exec "$@" >> "$log" 2>&1 ) &
  ISAAC_BOOT_PID=$!
}

esperar_boot_isaac() {
  local log="$1" pid="$2" max="${3:-120}" gap="${4:-3}" i rc linha
  ISAAC_BOOT_MOTIVO=""
  for i in $(seq 1 "$max"); do
    grep -aqF "$ISAAC_BOOT_MARCADOR_PRONTO" "$log" 2>/dev/null && return 0
    linha=$(grep -aF "$ISAAC_BOOT_MARCADOR_FATAL" "$log" 2>/dev/null | head -n 1 | tr -d '\r' | cut -c1-200)
    if [ -n "$linha" ]; then
      ISAAC_BOOT_MOTIVO="saida fatal do app no log: $linha"
      return 1
    fi
    if ! kill -0 "$pid" 2>/dev/null; then
      wait "$pid" 2>/dev/null; rc=$?
      grep -aqF "$ISAAC_BOOT_MARCADOR_PRONTO" "$log" 2>/dev/null && return 0   # gravou o marcador no ultimo instante
      ISAAC_BOOT_MOTIVO="processo do Isaac terminou antes do marcador de pronto (codigo $rc); ultima linha: $(grep -av '^[[:space:]]*$' "$log" 2>/dev/null | tail -n 1 | tr -d '\r' | cut -c1-200)"
      return 1
    fi
    sleep "$gap"
  done
  ISAAC_BOOT_MOTIVO="tempo esgotado: ${max} esperas de ${gap} s sem '${ISAAC_BOOT_MARCADOR_PRONTO}'"
  return 1
}
