#!/usr/bin/env bash
# Derruba Isaac (kit.exe), PX4, MAVROS e nos do projeto (padrao [x] dos pkill: nao casa com o proprio shell).
taskkill //F //IM kit.exe >/dev/null 2>&1
wsl -d Ubuntu-24.04 -e bash -lc 'pkill -f "v2_run_recorde[r]"; pkill -f "v2_vlm_agen[t]"; pkill -f "baseline_varredur[a]"; pkill -f "v2_voo_g[t]"; pkill -f "coletar_postur[a]"; pkill -f "gravar_dataset_detecto[r]"; pkill -f "v2_gt_dinamico_chec[k]"; pkill -9 -f "px[4]"; pkill -9 -f "mavro[s]"; pkill -9 -f "ros2 launc[h]"; sleep 1; ps aux | grep -E "px4|mavros|ros2|v2_|coletar" | grep -v grep | wc -l' 2>&1 | tail -1
tasklist | grep -ci kit
