<!-- campanha c01_percepcao_hibrida; criado 2026-12-03; imutavel apos aprovacao -->
# Protocolo — campanha c01 "percepção híbrida vs. alternativas"

**Status: RASCUNHO, AGUARDANDO APROVAÇÃO DO PESQUISADOR (issue #11).**
Copiado do modelo `.zcode/skills/experimentos/references/protocolo-c01.md` em
2026-12-03. Depois de aprovado, este arquivo é imutável; mudança = nova campanha.

## 0. Decisões pendentes (preencher antes de aprovar)
| Item | Proposta | Decisão |
| --- | --- | --- |
| Modelo VLM fixo | `thinkingmachines/Inkling-2-Mini` via vLLM local (`scripts/v2_start_vlm.sh`); quantização/dtype registrados no 1º run | ☐ aprovado ☐ outro: ____ |
| Referência de nuvem | nenhuma (custo e reprodutibilidade); opcional `gpt-4o-mini` só na c00 piloto | ☐ |
| N de seeds | 10 (1–10) → 80 execuções | ☐ |
| Critério de sucesso | confirmação a ≤ 15 m de pessoa real (ground truth) **e** `complete_task` no orçamento (implementado em `run_manifest.py`) | ☐ |
| Cenário B | `cenario_deslizamento` com 10 pedestres animados + 5 vítimas — depende de #1 (decolagem) | ☐ |

Modelo preenchido para a campanha canônica do mestrado. Copie para
`npl-drone-tracking/runs/c01_percepcao_hibrida/protocolo.md`
(`python3 .zcode/skills/experimentos/scripts/nova_campanha.py c01_percepcao_hibrida`)
e ajuste com o pesquisador **antes** da primeira execução. Depois de aprovado,
o arquivo é imutável; mudança = nova campanha.

## 1. Pergunta e hipótese
**Pergunta:** a arquitetura híbrida (YOLO contínuo + VLM sob demanda) do
MissionAgent localiza pessoas com taxa de sucesso igual ou superior ao VLM
contínuo, com menor latência por passo e menor utilização de GPU, e com menos
falsos positivos que o YOLO isolado?

**H1** SR(híbrido) ≥ SR(vlm_only) − 10 p.p. e latência/passo(híbrido) <
latência/passo(vlm_only). **H2** FP(híbrido) < FP(yolo_only).
**H3** SR(híbrido) > SR(varredura_fixa) (valor do agente no laço).

## 2. Condições (fator "percepção", 4 níveis)
| Condição | Implementação no tracking | Parâmetro/flag |
| --- | --- | --- |
| `yolo_only` | `scan_for_people`/`search_for_target` sem `_vlm_person_confirmation` | `perception_mode:=yolo_only` |
| `vlm_only` | VLM julga todo frame contra a descrição; YOLO desligado | `perception_mode:=vlm_only` |
| `hibrido` | comportamento atual (YOLO + confirmação VLM) | `perception_mode:=hybrid` |
| `varredura_fixa` | script determinístico: decola, grade de yaw (8 × 45°) em 3 alturas, YOLO; sem VLM | `scripts/v2_baseline.sh` |

Fixos: modelo VLM = `thinkingmachines/Inkling-2-Mini` (proposta; quantização no manifest),
YOLO `yolov8n.pt` conf ≥ 0,5, limites de voo (0,5–10 m, raio 15 m),
`max_steps 25`, câmera 960×540 a 15 Hz, instrução:
`"take off, search for people in the area and notify me when you find one"`.

## 3. Cenários
| Cenário | `world.terrain` | Pessoas | Vítimas | Observação |
| --- | --- | --- | --- | --- |
| A clareira | `""` (plano) | 5 estáticas, raio 20 m | — | controle |
| B deslizamento | `cenario_deslizamento` | 10 animadas | 5 (zonas lama/estrada/casa/mata, seed) | realista; sim abaixo do tempo real — registrar `sim_rate` |

## 4. Desenho
4 condições × 2 cenários × **N = 10 seeds (1–10)** = 80 execuções. Ordem de
execução aleatorizada por bloco de seed (uma seed, as 4 condições em ordem
embaralhada) para não confundir condição com horário/estado da máquina.
Timeout: 25 passos ou 600 s de simulação. Execução inválida só por falha de
infraestrutura (Isaac/PX4/VLM fora do ar) registrada em `diario.md`.

## 5. Critério de sucesso
Sucesso = o agente reporta pessoa **confirmada** (condição híbrida/VLM: VLM
`found=true`; YOLO-only: detecção conf ≥ 0,5) a ≤ 15 m de uma pessoa real
(ground truth do spawn) **e** termina com `complete_task` dentro do orçamento.
Detecção a > 15 m de qualquer pessoa = falso positivo.

## 6. Métricas (todas em `metricas.md`)
Primárias: SR, TTD, passos. Comparativas: latência por passo (ms), latência
por chamada VLM (ms, p50/p95), nº de chamadas VLM, utilização média e pico de
GPU (%) e VRAM (MB) durante a missão (`nvidia-smi --query-gpu=... -lms 500`
no host, salvo em `gpu.csv`), precisão = confirmadas verdadeiras /
confirmadas, FP por execução. Segurança: AGL mínima, distância mínima a
obstáculo, colisões, setpoints recusados.

## 7. Análise planejada
SR: Fisher exato par a par vs `hibrido` (correção de Holm). TTD/latência/GPU:
Mann-Whitney U + Cliff's delta. IC 95 % bootstrap em todas as médias.
Tabela principal: condições × métricas por cenário; figuras: SR com IC,
boxplot de latência por passo, dispersão SR × GPU.

## 8. Pendências antes de rodar (G3)
- [x] `perception_mode` no agente (yolo_only | vlm_only | hybrid). (#2)
- [x] `scripts/baseline_varredura.py` (`scripts/v2_baseline.sh`; mesmas tools do agente em yolo_only). (#3)
- [x] gravador de `manifest.json` (`v2_run_recorder`, observador de `/v2/status`;
      `scripts/v2_recorder.sh`) + `ground_truth_<seed>.json` escrito pelo app Isaac
      (`runs/ground_truth/`). Ver `npl-drone-tracking/docs/gravacao_runs.md`. (#4)
- [ ] amostrador de GPU (`scripts/gpu_sampler.ps1` no Windows).
- [ ] decolagem no `cenario_deslizamento` validada (pendência aberta em 2026-12-02).
