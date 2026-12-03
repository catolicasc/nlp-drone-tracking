#!/usr/bin/env bash
# Executa um comando no WSL com o ambiente ROS do projeto: runs/c02_smoke_gt/wsl.sh '<comando>'
exec wsl -d Ubuntu-24.04 -e bash -lc "cd /mnt/c/projs/msc/npl-drone-mestrado/npl-drone-tracking; export PROJECT_ROOT=\$PWD; source scripts/lib/env.sh; v2_load_dotenv >/dev/null 2>&1; v2_source_ros >/dev/null 2>&1; $1"
