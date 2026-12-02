# VLM local: vLLM + Inkling-2-Mini (WSL)

Validado em 2026-12-01 nesta máquina (RTX 5090 32 GB, Windows 11 + WSL2):
missão completa "decole a 4 m e procure uma pessoa de camisa branca" com
Isaac Sim, PX4, MAVROS, agente, YOLO (CPU) e o VLM local, terminando com
`success: true` e evidência em `runs/search_evidence/`.

## Modelo

`thinkingmachines/Inkling-2-Mini` (HF): multimodal nativo (texto + imagem),
26,4 B parâmetros MoE com 3,4 B ativos, ~20 GB em disco, raciocínio com
`reasoning_effort`. Servido pelo **vLLM nightly** (≥ 0.35) que já traz
`--reasoning-parser inkling` e `--tool-call-parser inkling`, então o agente usa
**tool calling nativo** (não precisa do fallback `tool_mode=json`).

Pesos em `~/.cache/huggingface/hub/models--thinkingmachines--Inkling-2-Mini`,
venv do vLLM em `~/inkling/.venv` (criada por `~/inkling/setup_wsl.sh`:
`uv venv --python 3.12` + `uv pip install -U vllm --torch-backend=auto
--extra-index-url https://wheels.vllm.ai/nightly`).

## Subir e configurar

```bash
./scripts/v2_start_vlm.sh          # WSL; ~60 s até "Application startup complete"
curl -s http://127.0.0.1:8000/v1/models
```

`.env`:

```bash
LVLM_API_BASE=http://127.0.0.1:8000/v1
LVLM_API_KEY=local
LVLM_MODEL=thinkingmachines/Inkling-2-Mini
LVLM_EXTRA_BODY='{"chat_template_kwargs": {"reasoning_effort": "low"}}'
LVLM_MAX_TOKENS=1200
LVLM_TIMEOUT_S=180
YOLO_DEVICE=cpu
```

- `LVLM_EXTRA_BODY` (novo): JSON mesclado em cada requisição; aqui limita o
  raciocínio do Inkling (latência). `minimal` é ainda mais rápido, `medium`
  melhora decisões em missões longas.
- `LVLM_MAX_TOKENS` (novo): teto de saída; sem ele o modelo pode gastar o
  contexto raciocinando.
- `YOLO_DEVICE=cpu` (novo): a GPU fica com o vLLM (~24 GB) e o Isaac (~5 GB);
  yolov8n na CPU dá ~30 ms/frame, suficiente.

## Orçamento de VRAM (32 GB)

| Processo | VRAM |
|---|---|
| vLLM (`VLM_GPU_UTIL=0.80`, ctx 8k, 2 seqs, sem especulativa) | ~24 GB |
| Isaac Sim 6.2 headless (cena IRA + câmera 960×540) | ~5 GB |
| Desktop / Windows | ~2–3 GB |

Fica no limite (31,5 GB usados). Regras: feche o Blender antes; não ligue
`VLM_SPECULATIVE=1` junto com o Isaac; se o Isaac precisar de mais (GUI, RTX
mais pesado), baixe `VLM_GPU_UTIL=0.74` e `VLM_MAX_LEN=4096`. Com a GPU só
para o VLM (`VLM_SPECULATIVE=1`, `VLM_GPU_UTIL=0.88`, ctx 32k) o modelo faz
~280 tok/s.

## Latência medida (effort low, sem especulativa)

| Passo | Tempo |
|---|---|
| `get_drone_status` / `hover` / `land` (só texto) | 1,5–7 s |
| `takeoff` (1º passo com histórico longo) | ~23 s |
| `inspect_camera` (1 imagem 960×540) | 3–9 s |
| `search_for_target` (varredura 2 voltas, 16 passos, YOLO + confirmação VLM) | ~2 min |

Ordem de subida: `v2_start_vlm.sh` → Isaac → PX4 → MAVROS → `v2_agent.sh`.
Alternativas sem mudar código: OpenAI (`LVLM_API_BASE=https://api.openai.com/v1`)
ou Ollama (`http://127.0.0.1:11434/v1`, `qwen2.5vl`), ver `docs/v2_quickstart.md`.
