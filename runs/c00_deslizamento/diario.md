# Campanha piloto c00 — cenário de deslizamento (2026-12-03)

Objetivo (issues #17 e #43/A4): validar a pilha completa de ponta a ponta no
cenário B (`cenario_deslizamento`, 10 pedestres IRA + 4 vítimas deitadas dentro
do raio de voo de 15 m), com gravação (manifest, ground truth com sessão,
pose.csv, range_down.csv, status.log) e as quatro condições do protocolo c01,
1 seed (7). Não é a campanha: é o teste do pipeline.

Pilha: Isaac Sim 6.2 headless (Windows, RTX 5090) → PX4 1.14.4 SITL lockstep
(WSL2) → MAVROS → `v2_recorder.sh` → `v2_agent.sh` (`gemini-2.5-flash`
hospedado via API OpenAI-compatível, pool com fallback `gpt-5-mini`, YOLOv8n
em CPU no WSL). Tarefa igual em todas as condições:

> Decole ate 5 metros e procure uma pessoa deitada no chao, possivelmente
> ferida, com roupas claras, na area do deslizamento. Quando confirmar a
> pessoa, pouse.

| run | condição | válida | sucesso | término | passos | TTD (s parede) | VLM (plan/visão) | FP | obs. |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| run_001_7 | hibrido | sim | sim | complete_task | 5 | 40,1 | 5 / 3 | 0 | confirmação verdadeira a 9,9 m da vítima; evidência `search_evidence/search_20261203_040532/target_step_014.png` |
| run_002_7 | yolo_only | sim | sim | complete_task | 5 | 30,7 | 5 / 0 | 0 | sem chamada de visão ao VLM (isolamento ok) |
| run_003_7 | vlm_only | sim | não | land_seguranca | 4 | — | 4 / 1 | 0 | **erro de operação**: tarefa enviada com o drone ainda em AUTO.LAND da run anterior; `safe_abort` por estado MAVROS desatualizado. Repetida como run_004 |
| run_004_7 | vlm_only | sim | sim | complete_task | 5 | 49,1 | 5 / 9 | 0 | |
| run_005_7 | varredura_fixa | sim | sim | complete_task | 6 | 29,7 | 0 / 0 | 0 | YOLO no passo 6 (z = 3 m, yaw 225°) |
| run_006_7 | hibrido | **não** | — | complete_task | 5 | 16,3 (sim) | 5 / 3 | 0 | validação do `/clock` após #44/#45: `relogio: sim`, `sim_rate` 0,56, missão 21 s sim / 38 s parede; **inválida de propósito** pelo piso `YOLO_CONF` 0,35 < 0,5 (sem `-p yolo_conf_min:=0.0`); `.env` passou a `YOLO_CONF=0.5` |

Taxa de simulação nas runs 001–005: 0,21× (log `[rate]`; ver #44); tempos
delas em parede, sem `/clock` (#45). Após #44/#45 (run_006): 0,56–0,65× em voo e
tempos em simulação.

## Lições operacionais (vão para docs/setup-windows-wsl.md)

- Processos do WSL lançados por `wsl -e bash -lc "... &"` morrem quando a
  sessão fecha: usar `nohup setsid <cmd> > log 2>&1 < /dev/null & disown`.
- `pkill -f v2_run_recorder` mata o próprio shell que contém a string: usar
  `pkill -f "v2_run_recorde[r]"`.
- Entre missões, esperar `/mavros/state` com `armed: false` (o pouso da run
  anterior leva ~1 min de parede a 0,2×); senão a run seguinte nasce em
  AUTO.LAND e aborta (run_003).
- Ordem obrigatória após reiniciar o Isaac: PX4 → MAVROS (lockstep); se o PX4
  cair, o Isaac fica bloqueado no `recv` do lockstep e precisa reiniciar.
- `v2_send_task.sh` espera 5 s por assinante: subir o agente e aguardar
  "aguardando tarefas" no log antes de enviar.

## Fragilidades do protocolo vistas aqui

- A pontuação usa a distância do drone à vítima mais próxima; com as vítimas
  dentro do raio de voo, uma confirmação pairando na origem conta como
  verdadeira mesmo que o VLM olhe para outra pessoa (#46: projetar o alvo).
- Em `hibrido`, o bbox do YOLO era o pedestre em pé e o VLM confirmou a vítima
  deitada no mesmo frame: a confirmação é por frame, não por bbox.
