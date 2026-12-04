#!/usr/bin/env bash
# Lancador destacado da campanha c02 (issue #116; modelo: runs/c01_deslizamento/lancar.sh). Log do driver: runs/c02_deslizamento/campanha.log
#
#   bash runs/c02_deslizamento/lancar.sh            # as 12 seeds de seeds.txt (--retomar: pula (seed, condicao) ja valida)
#   bash runs/c02_deslizamento/lancar.sh "1"        # so a seed 1 (lote de fumaca)
#   bash runs/c02_deslizamento/lancar.sh "3 6"      # re-execucao de pares invalidos por infraestrutura
#
# O ambiente da campanha (detector, base de tempo do MAVROS, perfil do cenario, piso do YOLO, teto de parede) esta em
# `runs/c02_deslizamento/ambiente.env` (congelado com o protocolo) e e lido pelo driver, que o repassa ao WSL comando a
# comando: YOLO_MODEL=models/c02_yolov8s_person.pt YOLO_IMGSZ=960 YOLO_CONF=0.5 YOLO_DEVICE=cpu YOLO_TILING= (vazio) YOLO_CONFIRM_VLM=true
# MAVROS_USE_SIM_TIME=true, mais PERCEPTION_MODE por condicao, scenario.profile=c02 e `-p yolo_conf_min:=0.5` no gravador. Precedencia
# (errata 2, #118): export do driver > ambiente.env > .env (v2_load_dotenv nunca sobrescreve variavel exportada). Chave de API: so no .env.
cd /c/projs/msc/npl-drone-mestrado/npl-drone-tracking || exit 1
SEEDS="${1:-$(tr '\n' ' ' < runs/c02_deslizamento/seeds.txt)}"
SAIDA=runs/c02_deslizamento/driver.out
[ -n "${1:-}" ] && SAIDA="runs/c02_deslizamento/driver_seeds_$(echo "$1" | tr ' ' '_').out"
exec bash scripts/win/campanha.sh c02_deslizamento --seeds "$SEEDS" --retomar > "$SAIDA" 2>&1
