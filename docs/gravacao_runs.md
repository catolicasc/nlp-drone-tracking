# Gravação de execuções (`runs/<campanha>/run_NNN_<seed>/`)

Cada missão do agente vira um diretório com evidência persistida, no schema de
`.zcode/skills/experimentos/references/manifest-schema.md` (repositório pai).
É a base das campanhas experimentais (protocolo c01) e do `agregar_runs.py`.

## Componentes

| Peça | Onde | Papel |
| --- | --- | --- |
| `v2_run_recorder` | `ros2_ws/src/v2_vlm_drone/v2_vlm_drone/v2_run_recorder.py` | Nó observador: assina `/v2/status`, `/mavros/local_position/pose`, `/drone/range_down` e `/clock` (se houver). Abre o run no evento `started`, fecha em `finished`/`error`. |
| `run_manifest.py` | mesmo pacote | Lógica pura (sem ROS) que monta o `manifest.json`; testada em `tests/test_run_manifest.py`. |
| ground truth | `apps/isaac_app/standalone/main.py` + `v2_vlm_drone/ground_truth.py` → `runs/ground_truth/ground_truth_<cenario>_<seed>.json` | Posições dos prims **efetivamente criados** (`/World/Victims/*`, `/World/People/*`), com `session_id`, `terrain`, `seed` efetiva e `spawn` (pedidas × criadas). Pessoas animadas (IRA) só entram como contagem (ver "Escopo de pontuação"). |
| `run_recorder_core.py` | mesmo pacote | Ciclo de vida de um run sem ROS (abrir/fechar/invalidar); o nó `v2_run_recorder` é só a casca ROS. |
| instrumentação do agente | `vlm_client.py` (chamadas/latências), `ros_tools.py` (`setpoints_clamped`), `v2_vlm_agent_node.py` (`started` com limites/modelo; `mission_stats` antes de `finished`) | Telemetria que o manifest consome. |
| `scripts/v2_recorder.sh` | — | Launcher: `./scripts/v2_recorder.sh <campanha> <seed> <condicao>`. |

## Fluxo de uma execução

1. Isaac sobe com `people.victims.seed = S` (deslizamento) ou `people.seed = S`
   (plano) → grava `runs/ground_truth/ground_truth_<cenario>_S.json`
   (`<cenario>` = `world.terrain` ou `plano`; A e B com a mesma seed não colidem).
2. PX4 → MAVROS → `./scripts/v2_recorder.sh c01_percepcao_hibrida S hibrido`.
3. `./scripts/v2_agent.sh` e a tarefa em `/v2/task`.
4. Ao `finished`/`error`: `runs/c01_percepcao_hibrida/run_NNN_S/` com
   `manifest.json`, `pose.csv` (5 Hz), `range_down.csv`, `status.log`
   (todos os eventos de `/v2/status`, um JSON por linha).
5. Validar: `python3 ../.zcode/skills/analise-resultados/scripts/agregar_runs.py runs/c01_percepcao_hibrida --validar`.

## Ground truth: proveniência (issue #32)

- **Seed efetiva**: com vítimas configuradas vale `people.victims.seed` (default **7**,
  o mesmo do RNG); senão `people.seed`. Sem nenhuma, o arquivo é `..._semseed.json` e o
  recorder o recusa (defina a seed no `sim.yaml`).
- **Sessão**: o app grava um marcador `completo=false` no *início* do boot e o snapshot
  final (`completo=true`, `session_id`) no fim, com escrita atômica (tmp + rename). Um
  snapshot de boot anterior com a mesma configuração é sobrescrito antes do spawn; um
  boot que quebra no meio fica `completo=false`. Spawn com menos pessoas que o pedido
  grava `spawn.incompleto=true` e `spawn.diagnostico`.
- **Diretório** (igual nos dois processos): env `V2_GROUND_TRUTH_DIR` >
  `world.ground_truth_dir` (relativo à raiz do projeto) > `runs/ground_truth`. Use
  caminhos que o Windows (Isaac) e o WSL (recorder) enxerguem como o mesmo arquivo; ou
  passe `-p ground_truth:=<arquivo>` ao recorder.
- O recorder **relê e valida o arquivo em cada `started`** (seed, terreno, `completo`,
  spawn). Falha de qualquer um → `valida=false`, `motivo_invalida="ground_truth: ..."`,
  `sucesso=false` (falha de infraestrutura: excluída da c01, nunca pontuada pelo
  autorrelato). O snapshot usado é copiado para `ground_truth.json` no run e a
  proveniência vai em `config.ground_truth` (`session_id`, `seed`, `terrain`, `arquivo`).
- Falha ao gravar o arquivo no app imprime `[ground_truth] ERRO` explícito (não derruba o
  simulador); o recorder então invalida as runs por GT ausente.

## O que o manifest decide

- **`resultado.sucesso`** segue o critério do protocolo c01: alguma confirmação
  positiva (`search_for_target`/`scan_for_people`/`detect_person_in_frame`
  com `found=true`) com o drone a ≤ `fp_raio_m` (15 m) de uma pessoa real
  **e** término por `complete_task`. `sucesso_agente` guarda o que o VLM
  declarou, para medir a divergência.
- **Falso positivo** = confirmação a > 15 m de qualquer pessoa do ground
  truth. Sem ground truth a run é inválida (ver acima), não cai no autorrelato.
- **`termino`**: `complete_task` | `land_seguranca` (safe_abort) | `falha_decolagem` |
  `timeout_passos` | `sem_tool_call` | `timeout_tempo` | `erro`.
- **Tempo**: parede sempre; se `/clock` publica, `t_missao_s` e
  `t_primeira_deteccao_s` passam a tempo de simulação e `config.sim_rate`
  registra a razão sim/parede.
- **Segurança**: `agl_min_m` do range (ignora leituras < 0,3 m, antes da
  decolagem); `setpoints_clampados` (limites aplicados por projeção);
  `obst_min_m`/`colisoes` ficam `null` até o guard de obstáculos (RF-20).

## Limitações conhecidas

- A posição usada no erro é a **do drone** no momento da confirmação, não a
  da pessoa na imagem (sem estimativa de profundidade na tool). O raio de
  15 m cobre o alcance útil da câmera a 25° de pitch.
- Uma execução por missão: um segundo `started` sem `finished` fecha o
  anterior como `erro`.
- O recorder encerrado (Ctrl-C) com run aberto grava manifest parcial com
  `valida=false`.

## Modo de percepção (`perception_mode`, issue #2)

Parâmetro ROS do `v2_vlm_agent` (ou env `PERCEPTION_MODE`), fixado pelo
operador por execução e registrado em `started`/`manifest.config.perception_mode`:

| Modo | `detect_person_in_frame` / `scan_for_people` / `search_for_target` | Chamadas ao VLM |
| --- | --- | --- |
| `hybrid` (padrão) | YOLO em todo frame; com candidato, VLM confirma contra a descrição do alvo (`confirm_vlm` pode desligar por chamada) | só nos candidatos |
| `yolo_only` | YOLO em todo frame; `found` = detecção com conf ≥ `YOLO_CONF`; VLM nunca é chamado | 0 |
| `vlm_only` | YOLO desligado; VLM julga todo frame contra a descrição | 1 por frame |

Implementação: `V2RosTools._perceive_person` (`ros_tools.py`); testes em
`tests/test_perception_mode.py`. Exemplo: `./scripts/v2_agent.sh -p perception_mode:=vlm_only`.

## Baseline `varredura_fixa` (issue #3)

`scripts/baseline_varredura.py` (launcher `scripts/v2_baseline.sh`) é a
condição não-agente do protocolo c01: decola, percorre uma grade fixa
(padrão 8 yaws × 45° em 3 alturas = 24 pontos), roda o YOLO em cada ponto,
para na primeira detecção, pousa (`land force=true`) e termina com
`complete_task`. Não há VLM nem decisão em laço.

Reusa as mesmas tools do agente (`V2RosTools` em `perception_mode=yolo_only`):
mesmos limites de voo, mesma recusa sem autopiloto, mesmo YOLO, mesmos
eventos em `/v2/status`. O gravador funciona sem adaptação:

```bash
./scripts/v2_recorder.sh c01_percepcao_hibrida 7 varredura_fixa   # terminal 1
./scripts/v2_baseline.sh --alturas 3 6 9 --yaw-step 45             # terminal 2
```

Grade em `v2_vlm_drone/baseline.py` (testes em `tests/test_baseline.py`).
Validado sem MAVROS: falha limpa na decolagem com `termino=falha_decolagem`
gravado pelo recorder.
