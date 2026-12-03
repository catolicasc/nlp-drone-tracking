# Oracle Vision V2

Pipeline VLM-only para controlar um drone no Isaac Sim/Pegasus/PX4 via ROS 2 e MAVROS.
[![Assistir ao vídeo](https://img.youtube.com/vi/PeGO8oLBkxs/maxresdefault.jpg)](https://youtu.be/PeGO8oLBkxs)
## Estrutura

- `apps/isaac_app/standalone`: simulação Isaac/Pegasus e publicação da câmera.
- `config/sim.yaml`: mundo, drone, câmera e pessoas da simulação.
- `ros2_ws/src/v2_vlm_drone`: agente V2 VLM-only.
- `scripts/v2_*.sh`: wrappers operacionais da V2.
- `docs/v2_*.md`: documentação da V2.

## Quickstart

Configure `.env` a partir de `.env.example`, depois siga:

```bash
docs/v2_quickstart.md
```

Fluxo principal (Linux nativo ou WSL2 — ver `docs/setup-windows-wsl.md`):
- `docs/gravacao_runs.md`: gravação de execuções (`v2_run_recorder`, `manifest.json`, ground truth das pessoas) para as campanhas experimentais.
- `docs/reproducao_c01.md`: reprodução da campanha c01 (seeds, commits, versões, comandos do driver, do agregador e da re-pontuação, pacote de evidências).

```bash
./scripts/v2_start_sim.sh        # Isaac Sim + Pegasus (no WSL, despacha para o Windows)
./scripts/v2_start_px4.sh        # só se config/sim.yaml tiver px4.autolaunch: false
./scripts/v2_start_mavros.sh
./scripts/v2_agent.sh
./scripts/v2_status.sh doctor
./scripts/v2_send_task.sh "decole 1 metro, procure pessoas e me avise quando encontrar"
```

Topologias suportadas:

- **Linux nativo** (Isaac, PX4 e ROS 2 na mesma máquina): `docs/setup-maquina-nova.md`.
- **Windows 11 + WSL2** (Isaac Sim no Windows; PX4, ROS 2, MAVROS e agente no WSL): `docs/setup-windows-wsl.md`.
- **VLM local** (vLLM + Inkling-2-Mini no WSL, tool calling nativo): `docs/vlm-local.md`.
- **Sensores de obstáculos** (profundidade, LiDAR RTX, range para baixo): `docs/sensores_obstaculos.md`.
- **Terrenos com relevo** (Blender → USD, Poly Haven CC0; `world.terrain` no `sim.yaml`): `docs/terrenos.md`.

## Documentação

- `docs/requisitos.md` — requisitos funcionais e não funcionais do sistema
- `docs/setup-windows-wsl.md` — topologia Windows + WSL2 (atual)
- `docs/setup-maquina-nova.md` — setup Linux nativo
- `docs/v2_architecture.md`
- `docs/v2_camera.md`
- `docs/v2_commands.md`
- `docs/v2_quickstart.md`

## Ferramentas de desenvolvimento (grafos do código)

- **graphify** (`uv tool install graphifyy`): `/graphify` no Claude Code gera
  `graphify-out/` (grafo AST + docs, ignorado no git).
- **Understand-Anything** (plugin do Claude Code, `claude plugin marketplace add
  Egonex-AI/Understand-Anything` + `claude plugin install understand-anything`):
  `/understand` analisa o repo e grava `.ua/knowledge-graph.json` (versionado;
  `.ua/intermediate/` ignorado); depois `/understand-dashboard` (viewer local),
  `/understand-explain <arquivo>`, `/understand-diff`, `/understand-onboard`.
  A primeira análise gasta bastante token; `/understand apps/isaac_app` limita o escopo.
