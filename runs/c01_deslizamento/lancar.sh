#!/usr/bin/env bash
# Lancador destacado da campanha c01 (issue #51). Log do driver: runs/c01_deslizamento/campanha.log
cd /c/projs/msc/npl-drone-mestrado/npl-drone-tracking || exit 1
exec bash scripts/win/campanha.sh c01_deslizamento --seeds "1 2 3 4 5 6 7 8 9 10 11 12" --retomar > runs/c01_deslizamento/driver.out 2>&1
