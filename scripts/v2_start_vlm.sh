#!/usr/bin/env bash
# Sobe o VLM local (vLLM, API OpenAI em http://127.0.0.1:8000/v1) para o agente.
# Default: thinkingmachines/Inkling-2-Mini (multimodal, 26B MoE / 3,4B ativos,
# ~20 GB). Pressupõe a venv do vLLM nightly em $VLM_VENV (ver docs/vlm-local.md).
#
# Uso: ./scripts/v2_start_vlm.sh [args extras do vllm serve]
# .env / ambiente:
#   VLM_VENV=~/inkling/.venv      venv com vllm >= 0.35 nightly
#   VLM_MODEL=thinkingmachines/Inkling-2-Mini
#   VLM_PORT=8000
#   VLM_GPU_UTIL=0.80             fração da VRAM (modelo+ativações+grafos ≈ 22 GB; sobra ~6 GB p/ Isaac)
#   VLM_MAX_LEN=8192              contexto máximo (cada imagem 960x540 ≈ 1-2k tokens)
set -euo pipefail

PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# shellcheck source=lib/env.sh
source "$PROJECT_ROOT/scripts/lib/env.sh"
v2_load_dotenv

VLM_VENV="${VLM_VENV:-$HOME/inkling/.venv}"
VLM_MODEL="${VLM_MODEL:-thinkingmachines/Inkling-2-Mini}"
VLM_PORT="${VLM_PORT:-8000}"
VLM_GPU_UTIL="${VLM_GPU_UTIL:-0.80}"
VLM_MAX_LEN="${VLM_MAX_LEN:-8192}"

if [ ! -x "$VLM_VENV/bin/vllm" ]; then
  echo "vllm não encontrado em $VLM_VENV (defina VLM_VENV ou instale: docs/vlm-local.md)" >&2
  exit 1
fi

echo "==> VLM local: $VLM_MODEL em http://127.0.0.1:$VLM_PORT/v1 (GPU ${VLM_GPU_UTIL}, ctx ${VLM_MAX_LEN})"
echo "    no .env: LVLM_API_BASE=http://127.0.0.1:$VLM_PORT/v1  LVLM_API_KEY=local  LVLM_MODEL=$VLM_MODEL"

EXTRA=()
case "$VLM_MODEL" in
  *Inkling*)
    EXTRA+=(--reasoning-parser inkling --enable-auto-tool-choice --tool-call-parser inkling --kv-cache-dtype fp8)
    # Decodificação especulativa (dspark/MTP) acelera ~1,5x mas custa ~1,5 GB de
    # VRAM; ligue com VLM_SPECULATIVE=1 se a GPU não estiver dividida com o Isaac.
    if [ "${VLM_SPECULATIVE:-0}" = "1" ]; then
      EXTRA+=(--speculative-config '{"method":"dspark","num_speculative_tokens":7,"draft_sample_method":"probabilistic"}')
    fi
    ;;
esac

exec "$VLM_VENV/bin/vllm" serve "$VLM_MODEL" \
  --host 127.0.0.1 --port "$VLM_PORT" \
  --max-model-len "$VLM_MAX_LEN" \
  --gpu-memory-utilization "$VLM_GPU_UTIL" \
  --max-num-seqs "${VLM_MAX_SEQS:-2}" \
  "${EXTRA[@]}" "$@"
