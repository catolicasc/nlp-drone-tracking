# shellcheck shell=bash
# Ambiente DECLARATIVO de uma campanha (#116): `runs/<campanha>/ambiente.env`, lido por scripts/win/campanha.sh.
#
# Por que existe: o driver roda no Git Bash do Windows e o agente/recorder/MAVROS no WSL, e `wsl -e bash -lc` NAO herda o
# ambiente do Git Bash; cada comando do WSL precisa receber as variaveis inline. Um arquivo versionado ao lado do protocolo
# diz, num lugar so, qual detector, qual base de tempo do MAVROS e qual perfil do cenario a campanha usa (e o teste
# tests/test_campanha_ambiente.py o confere contra o protocolo). Sem o arquivo (c01), nada muda.
#
# Formato: `CHAVE=valor`, uma por linha; `#` comenta; linha vazia ignorada. Sem aspas, sem expansao, sem segredos: so as
# chaves da lista abaixo e valores simples (letras, digitos e `_ . / : @ + -`). Qualquer outra coisa = erro (saida 1).
#   - exportadas ao WSL:   YOLO_MODEL YOLO_IMGSZ YOLO_CONF YOLO_DEVICE YOLO_TILING YOLO_CONFIRM_VLM MAVROS_USE_SIM_TIME
#                          LVLM_MODEL LVLM_API_BASE OPENAI_MODEL OPENAI_API_BASE LVLM_FALLBACKS LVLM_EXTRA_BODY  (VLM primario e fallback do
#                          protocolo, #121: so MODELO e URL, nunca chave; as chaves seguem vindo do `.env`; `LVLM_FALLBACKS=` vazio desliga o
#                          fallback em JSON; `LVLM_EXTRA_BODY=` vazio (errata 7, #122) desliga o JSON extra do corpo da requisicao)
#                          (valor vazio vale: `YOLO_TILING=` exporta `YOLO_TILING=''`, i.e. quadro inteiro, e NAO "ausente")
#   - por condicao, no driver (nao vai no arquivo): PERCEPTION_MODE (hybrid | yolo_only | vlm_only), exportado inline no agente/baseline
#   - so do driver:        CAMPANHA_PERFIL (scenario.profile do sim.yaml), CAMPANHA_YOLO_CONF_MIN (`-p yolo_conf_min:=` do
#                          gravador), CAMPANHA_TIMEOUT_MISSAO_S (teto de PAREDE por missao, s), CAMPANHA_BASELINE_REGRA_PARADA (regra de
#                          parada EFETIVA da `varredura_fixa`, `grade_completa` | `primeira_deteccao`; Emenda 2, #130: o driver a passa ao
#                          baseline e so considera concluido o par (seed, varredura_fixa) cuja run valida tem essa regra em
#                          `config.amostragem.baseline_regra_parada`; ausente = campanha sem regra declarada, a c01: o par basta ser valido)
# PRECEDENCIA (#118): export do driver (estas chaves + PERCEPTION_MODE) > este arquivo > `.env`. Vale porque `v2_load_dotenv`
# (scripts/lib/env.sh) NUNCA sobrescreve variavel ja exportada: o `.env` so preenche o que falta (segredos, caminhos).

AMBIENTE_CAMPANHA_CHAVES_WSL="YOLO_MODEL YOLO_IMGSZ YOLO_CONF YOLO_DEVICE YOLO_TILING YOLO_CONFIRM_VLM MAVROS_USE_SIM_TIME LVLM_MODEL LVLM_API_BASE OPENAI_MODEL OPENAI_API_BASE LVLM_FALLBACKS LVLM_EXTRA_BODY"
AMBIENTE_CAMPANHA_CHAVES_DRIVER="CAMPANHA_PERFIL CAMPANHA_YOLO_CONF_MIN CAMPANHA_TIMEOUT_MISSAO_S CAMPANHA_BASELINE_REGRA_PARADA"

# ambiente_campanha_pares <arquivo>: imprime `CHAVE=valor` (uma por linha, na ordem do arquivo) das linhas validas; erro -> stderr e saida 1.
ambiente_campanha_pares() {
  local arq="$1" linha chave valor n=0 permitidas=" $AMBIENTE_CAMPANHA_CHAVES_WSL $AMBIENTE_CAMPANHA_CHAVES_DRIVER " vistas=" "
  [ -f "$arq" ] || { echo "ambiente_campanha: arquivo inexistente: $arq" >&2; return 1; }
  while IFS= read -r linha || [ -n "$linha" ]; do
    n=$((n + 1))
    linha="${linha%$'\r'}"
    case "$linha" in ''|'#'*) continue ;; esac
    if [[ ! "$linha" =~ ^([A-Z_0-9]+)=([A-Za-z0-9_./:@+-]*)$ ]]; then
      # NUNCA reproduz o valor (pode ser um JSON de LVLM_EXTRA_BODY ou um segredo colado por engano): so o nome da chave, quando ha um
      chave="${linha%%=*}"; [[ "$chave" =~ ^[A-Z_0-9]+$ && "$linha" == *=* ]] || chave="(sem nome de chave valido)"
      echo "ambiente_campanha: $arq:$n: linha invalida para $chave (esperado CHAVE=valor simples; valor omitido)" >&2; return 1
    fi
    chave="${BASH_REMATCH[1]}"; valor="${BASH_REMATCH[2]}"
    case "$permitidas" in *" $chave "*) ;; *) echo "ambiente_campanha: $arq:$n: chave nao permitida: $chave" >&2; return 1 ;; esac
    # errata 7 (#122): `LVLM_EXTRA_BODY` so existe aqui para ser exportado VAZIO (o protocolo proibe campo extra no corpo da requisicao);
    # valor nao vazio e recusado sem reproduzi-lo na mensagem
    if [ "$chave" = "LVLM_EXTRA_BODY" ] && [ -n "$valor" ]; then
      echo "ambiente_campanha: $arq:$n: LVLM_EXTRA_BODY so pode ser vazio (errata 7 do protocolo: nenhum campo extra no corpo da requisicao); valor omitido" >&2; return 1
    fi
    case "$vistas" in *" $chave "*) echo "ambiente_campanha: $arq:$n: chave repetida: $chave" >&2; return 1 ;; esac
    vistas="$vistas$chave "
    printf '%s=%s\n' "$chave" "$valor"
  done < "$arq"
}

# ambiente_campanha_exports <arquivo>: imprime `export K='V'; ...` (so as chaves do WSL), para prefixar um comando do WSL.
ambiente_campanha_exports() {
  local pares par chave out=""
  pares="$(ambiente_campanha_pares "$1")" || return 1
  while IFS= read -r par; do
    [ -n "$par" ] || continue
    chave="${par%%=*}"
    case " $AMBIENTE_CAMPANHA_CHAVES_WSL " in *" $chave "*) out="${out}export ${chave}='${par#*=}'; " ;; esac
  done <<< "$pares"
  printf '%s' "$out"
}

# ambiente_campanha_log_seguro <string de exports>: a mesma string, com o valor NAO vazio de LVLM_EXTRA_BODY trocado por `[omitido]`. O parser
# ja recusa valor nao vazio (#122); isto e a segunda barreira para o log do driver (`campanha.sh` registra o ambiente inteiro) nunca imprimir o corpo extra.
ambiente_campanha_log_seguro() {
  printf '%s' "$1" | sed -E "s/(export LVLM_EXTRA_BODY=)'[^']+'/\1'[omitido]'/g"
}

# ambiente_campanha_valor <arquivo> <CHAVE>: imprime o valor (vazio e saida 0 se a chave nao esta no arquivo; saida 1 se o arquivo e invalido).
ambiente_campanha_valor() {
  local pares par
  pares="$(ambiente_campanha_pares "$1")" || return 1
  while IFS= read -r par; do
    [ "${par%%=*}" = "$2" ] && { printf '%s' "${par#*=}"; return 0; }
  done <<< "$pares"
  return 0
}
