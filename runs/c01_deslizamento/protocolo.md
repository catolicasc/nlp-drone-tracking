<!-- campanha c01_deslizamento; criado 2026-12-03; imutavel apos aprovacao -->
# Protocolo — campanha c01 "percepção híbrida vs. alternativas" no cenário de deslizamento

**Status: CONGELADO em 2026-12-03 pelo orquestrador (mandato autônomo da #43,
issue #51); as decisões da §0 são provisórias até o pesquisador contestar em
#11/#36/#51.** Derivado do rascunho `runs/c01_percepcao_hibrida/protocolo.md`
(modelo `.zcode/skills/experimentos/references/protocolo-c01.md`). Depois de
congelado, este arquivo é imutável; mudança = nova campanha (c02…).

## 0. Decisões (fechadas para esta campanha)
| Item | Decisão | Onde foi decidido |
| --- | --- | --- |
| Modelo VLM fixo | `gemini-2.5-flash` hospedado (API OpenAI-compatível do Google AI Studio), pool de chaves com rotação em 429/401; fallback declarado `gpt-5-mini` (OpenAI). Run com fallback recebe `vlm.backend_trocado=true` e é analisada em tabela à parte, nunca somada ao SR principal | #11 (comentário de 2026-12-03), #38, #42 |
| Referência de nuvem adicional | nenhuma | #11 |
| Cenários | só o cenário B `cenario_deslizamento`; o cenário A (plano) fica fora desta campanha | #51 |
| Seeds | 12 seeds (1–12), `people.victims.seed = people.seed = S`; um boot do Isaac por seed | #51 |
| N | 4 condições × 12 seeds = **48 missões válidas** | #51 |
| Alvo e pontuação | só vítimas (`victims`, deitadas) são alvo; pedestre IRA confirmado = falso positivo; posições dos pedestres não são gravadas na run; confirmação sem vítima a ≤ 15 m e com pedestres na cena = `nao_verificavel` (contada à parte) | #36 (decisão provisória 2026-12-03), #47 |
| Distância da confirmação | medida da pose do drone no frame positivo à vítima mais próxima (horizontal). A projeção do alvo (câmera + pose + bbox) é a #46, **fora** desta campanha; se aprovada, vale para a c02 | #46 (aberta) |
| Base de tempo | `/clock` do Isaac ligado (`ros2.publish_clock: true`); orçamento, TTD e tempo de missão em **segundos de simulação** (`config.relogio = sim`); taxa sim/parede registrada em `sim_rate` | #45, #44 |
| Ground truth | escrito pelo app Isaac com `session_id` da sessão corrente (`runs/ground_truth/sessao_atual.json` publicado no primeiro instante do processo); o recorder só aceita GT completo da sessão ativa; contagens pedida e efetiva de pedestres/vítimas, posições efetivas pós-NavMesh, `cena_hash` | #47, #48, #49 |
| Tarefa (igual nas 4 condições) | `Decole ate 5 metros e procure uma pessoa deitada no chao, possivelmente ferida, com roupas claras, na area do deslizamento. Quando confirmar a pessoa, pouse.` | #43, piloto c00 |
| Piso do YOLO | `YOLO_CONF=0.5` (`.env`); run com limiar efetivo < 0,5 é inválida | #26/C7, #50 |

## 1. Pergunta e hipótese
**Pergunta:** no cenário de deslizamento, a arquitetura híbrida (YOLO contínuo +
VLM sob demanda) do MissionAgent localiza a vítima deitada com taxa de sucesso
igual ou superior ao VLM contínuo, com menos chamadas ao VLM, e com menos
falsos positivos que o YOLO isolado e que a varredura fixa sem agente?

**H1** SR(híbrido) ≥ SR(vlm_only) − 10 p.p. e chamadas VLM(híbrido) <
chamadas VLM(vlm_only). **H2** FP(híbrido) < FP(yolo_only). **H3**
SR(híbrido) > SR(varredura_fixa) (valor do agente no laço).

## 2. Condições (fator "percepção", 4 níveis)
| Condição | Implementação no tracking | Parâmetro/flag |
| --- | --- | --- |
| `yolo_only` | `search_for_target` com YOLO; sem confirmação VLM; `inspect_camera` bloqueada | `PERCEPTION_MODE=yolo_only` |
| `vlm_only` | VLM julga o frame contra a descrição; YOLO desligado | `PERCEPTION_MODE=vlm_only` |
| `hibrido` | YOLO + confirmação VLM do frame positivo | `PERCEPTION_MODE=hybrid` |
| `varredura_fixa` | script determinístico (`scripts/baseline_varredura.py` via `scripts/v2_baseline.sh`): decola a 3 m, grade de yaw 8 × 45° em 3 alturas (3, 6, 9 m), YOLO, mesmas tools e guardas do agente; sem VLM | — |

Fixos: VLM `gemini-2.5-flash` (§0), YOLO `yolov8n.pt` conf ≥ 0,5 em CPU (WSL),
envelope 0,5–10 m e raio 15 m, `max_steps 25` (baseline: 24 pontos),
`mission_deadline_s 600` (simulação), `search_timeout_sec 180`, câmera
960×540 a 15 Hz com pitch 25° para baixo, tarefa da §0. Pilha: Isaac Sim 6.2
headless (Windows, RTX 5090, `render_hz 30`, física 250 Hz, Pegasus) → PX4
1.14.4 SITL lockstep (WSL2) → MAVROS → `v2_run_recorder` → agente/baseline.

## 3. Cenário
| Cenário | `world.terrain` | Pessoas | Vítimas | Observação |
| --- | --- | --- | --- | --- |
| B deslizamento | `cenario_deslizamento` | 10 pedestres IRA animados, zonas clareira/estrada/borda da mata, `people.seed = S` | 4 deitadas, zonas encosta/leque de lama/clareira sul, dentro do raio de 15 m, `victims.seed = S` | taxa sim/parede ~0,55–0,65× em voo; registrar `sim_rate` por run |

## 4. Desenho
4 condições × **12 seeds (1–12)** = 48 missões. Um boot do Isaac por seed; dentro
do bloco da seed as 4 condições em ordem embaralhada determinada pela seed
(`random.Random(S).shuffle`), para não confundir condição com horário/estado da
máquina. Entre missões o driver espera `/mavros/state armed: false`. Timeout:
25 passos ou 600 s de simulação (baseline: 24 pontos ou 600 s). Execução
inválida só por falha de infraestrutura (Isaac/PX4/MAVROS/VLM fora do ar, GT
recusado) registrada em `diario.md`; a re-execução usa a mesma seed e condição
(`--retomar` pula pares (seed, condição) que já têm run válida).

## 5. Critério de sucesso
Sucesso = o agente reporta pessoa **confirmada** (híbrido: VLM `found=true` sobre
frame com YOLO ≥ 0,5; vlm_only: VLM `found=true`; yolo_only e varredura_fixa:
YOLO ≥ 0,5) com o drone a ≤ 15 m (horizontal) de uma **vítima** do ground truth
da sessão **e** termina com `complete_task` dentro de 600 s de simulação
(`resultado.sucesso`). `sucesso_sem_tempo` guarda o mesmo critério sem o
orçamento. Confirmação a > 15 m de qualquer vítima: falso positivo se não há
pedestre na cena; `nao_verificavel` se há (§0).

## 6. Métricas (definições em `.zcode/skills/experimentos/references/metricas.md`)
Primárias: SR (IC de Wilson), TTD (`t_primeira_deteccao_s`, s de simulação,
só sucessos), passos, tempo de missão. Comparativas: chamadas VLM
(planejamento/visão), latência por chamada VLM (p50/p95), precisão =
confirmadas verdadeiras / confirmadas, FP por execução, `nao_verificavel` por
execução. Segurança: AGL mínima (`range_down`), setpoints recusados, abortos.
**Não coletadas nesta campanha**: utilização de GPU/VRAM (amostrador #5 não
pronto) e distância a obstáculo (LiDAR desligado no cenário B).

## 7. Análise planejada
SR: Fisher exato par a par vs `hibrido` (Holm). TTD/passos/chamadas VLM:
Mann-Whitney U + Cliff's delta. IC 95 % bootstrap nas médias. Runs com
`vlm.backend_trocado=true` em tabela à parte. Ferramenta:
`python ../.zcode/skills/analise-resultados/scripts/agregar_runs.py runs/c01_deslizamento --validar`
→ `tabela.tex` e figuras (skill `analise-resultados`).

## 8. Pré-requisitos (fechados antes da primeira missão)
- [x] `perception_mode` no agente (#2); baseline com as mesmas tools (#3); gravador + GT com sessão (#4, #47–#49).
- [x] Casos de borda da pontuação/recorder/baseline (#50); `/clock` (#45); taxa 0,65× (#44).
- [x] Driver sem operador `scripts/win/campanha.sh` (#51) e lote de fumaça 4/4 válidas (`runs/c01_fumaca2`).
- [ ] Rodada curta do Codex em #41 e #26 aprovada (em curso em 2026-12-03).
- [ ] Cota do Gemini: ~700 chamadas previstas; se o fallback dominar, pausar e decidir (#51).
