# Diário — c02_deslizamento

Protocolo: `protocolo.md` (**congelado em 2026-12-04**, commit `e7515c6`; cabeçalho marcado em `21fcf85`). Driver: `lancar.sh` → `scripts/win/campanha.sh c02_deslizamento --seeds "<seeds>" --retomar`;
ambiente (detector, `MAVROS_USE_SIM_TIME`, perfil, piso do YOLO, teto de parede): `ambiente.env`. Comando exato e versões: `docs/reproducao_c02.md`.
Toda re-execução, falha de infraestrutura e intervenção manual entra aqui com data, run e ação.

| data | run | evento | ação |
| --- | --- | --- | --- |
| 2026-12-04 (antes do lote) | — | antes do lote: conferido que o `.env` fixa `YOLO_MODEL=yolov8n.pt` e que `v2_load_dotenv` o relia **depois** do que o driver exporta, o que teria rodado a c02 com o detector da c01 sem erro algum (o manifest teria registrado `yolov8n.pt`). Nenhuma run foi gravada assim | `v2_load_dotenv` passou a deixar o export do chamador prevalecer para `YOLO_MODEL/IMGSZ/CONF/DEVICE/TILING` (`e7515c6`; teste em `tests/test_campanha_ambiente.py`); o `.env` não foi editado |
| 2026-12-04 02:07 | — | **lote de fumaça disparado**: `bash runs/c02_deslizamento/lancar.sh "1"` (seed 1 × 4 condições), tracking `21fcf85`, `build_ros.sh` antes (nada a recompilar), nenhum processo vivo antes (`tasklist`, `pgrep`); driver em `driver_seeds_1.out`, log em `campanha.log`. Ordem da seed 1: `varredura_fixa`, `hibrido`, `vlm_only`, `yolo_only` | aguardar |
| 2026-12-04 02:09 | run_001_1 (`varredura_fixa`) | válida; confirmação 26,5 s de parede / 15,2 s de simulação (`t_primeira_deteccao_s` 15,23); caixa sobre **pedestre** (`pedestrians_3`, IoU 0,919) → **falso positivo** (política (a) confirma qualquer pessoa); `associacao=origem`, Δt 0 s; `gt_por_frame` 1/1 casado; sim/parede 0,569 | — |
| 2026-12-04 02:11 | run_002_1 (`hibrido`) | válida, **sucesso**: passo 5, TTD 16,99 s de simulação, caixa do YOLO sobre `victim_2` (IoU 0,953, classe `vitima`, `criterio_classe=instancia`); 7 chamadas ao Gemini (5 planejamento, 2 visão), 1 abstenção; `origem`, Δt 0 s; `gt_por_frame` 5/5; sim/parede 0,566 | — |
| 2026-12-04 02:14 | run_003_1 (`vlm_only`) | válida, **sem sucesso**: `termino=land_seguranca` aos 82,7 s de simulação (140,4 s de parede), 4 passos, 28 chamadas (4 planejamento, 24 visão), **20 abstenções**, nenhuma confirmação (`detector: null`, esperado sem YOLO); `gt_por_frame` 24/24; sim/parede 0,589 | — |
| 2026-12-04 02:16 | run_004_1 (`yolo_only`) | válida; confirmação a 13,25 s de simulação, caixa sobre **pedestre** (`pedestrians_0`, IoU 0,943) → **falso positivo**; `origem`, Δt 0,004 s; `gt_por_frame` 2/2; 5 chamadas de planejamento, 0 de visão; sim/parede 0,576 | — |
| 2026-12-04 02:16 | — | fim do lote (≈ 9 min, ≈ 2 min por missão com o boot); `agregar_runs.py runs/c02_deslizamento --validar`: **4 execuções válidas, 0 problemas**; Isaac/PX4/MAVROS/agente/gravador derrubados pelo driver (conferido: nenhum `kit.exe`, `px4`, `mavros`, `v2_*`); `config/sim.yaml` restaurado (`git diff` vazio) | conferência dos manifests abaixo |

## Conferência dos 4 manifests (lote de fumaça, seed 1)

| Item | `varredura_fixa` 001 | `hibrido` 002 | `vlm_only` 003 | `yolo_only` 004 |
| --- | --- | --- | --- | --- |
| `valida` / `reinicios` / `anomalias.recuo_clock` | true / 0 / `[]` | true / 0 / `[]` | true / 0 / `[]` | true / 0 / `[]` |
| `config.detector.sha256` | `2331d7a2…0a5b` | `2331d7a2…0a5b` | `null` (sem detector) | `2331d7a2…0a5b` |
| `config.detector` `imgsz` / `conf` / `device` / tiling | 960 / 0,5 / cpu / — | 960 / 0,5 / cpu / — | — | 960 / 0,5 / cpu / — |
| `config.yolo_conf` / `yolo_conf_min` / `yolo_model` | 0,5 / 0,5 / `models/c02_yolov8s_person.pt` | idem | idem | idem |
| `config.amostragem.politica_postura_sem_vlm` | `qualquer_pessoa` | `qualquer_pessoa` | `qualquer_pessoa` | `qualquer_pessoa` |
| `config.perfil_cenario` / raio / vítimas | c02 / 40 m / 5 | idem | idem | idem |
| confirmação: `classe` / `classe_instancia` / IoU | falso_positivo / pedestre / 0,919 | verdadeira / vitima / 0,953 | — | falso_positivo / pedestre / 0,943 |
| `associacao` / `base_origem` / `pose_dt_s` | origem / simulacao / 0,0 | origem / simulacao / 0,0 | — | origem / simulacao / 0,0039 |
| `gt_por_frame` (analisados / casados / expirados / perdidos) | 1 / 1 / 0 / 0 | 5 / 5 / 0 / 0 | 24 / 24 / 0 / 0 | 2 / 2 / 0 / 0 |
| `resultado.criterio` | por instância (IoU ≥ 0,5) | por instância (IoU ≥ 0,5) | por instância ou projeção do pé (fallback declarado; sem confirmação) | por instância (IoU ≥ 0,5) |
| `config.sim_rate` / `config.clock.regressoes` | 0,569 / 0 | 0,566 / 0 | 0,589 / 0 | 0,576 / 0 |
| chamadas ao VLM (planejamento / visão) | 0 | 7 (5 / 2) | 28 (4 / 24) | 5 (5 / 0) |

Nenhuma divergência: nenhum item exigiu corrigir e repetir o lote. Observações (não são divergências do protocolo):

- n = 1 por condição: **não é resultado**, só conferência de pipeline. Que `varredura_fixa` e `yolo_only` confirmem pedestres (falso positivo) é o comportamento esperado da política (a); `vlm_only` terminou por `land_seguranca` com 20 abstenções.
- `resultado.resumo_agente` da `varredura_fixa` ainda diz "postura pela razão largura/altura" (texto do `complete_task` em `scripts/baseline_varredura.py:265`); a política efetiva está certa (`config.amostragem`) e o texto não entra em nenhuma métrica. Não alterado, para não mudar o código depois do lote.
- A confirmação do `yolo_only` ocorreu num quadro de `frame_t_sim` 268 s, enquanto `t_primeira_deteccao_s` é 13,25 s: são relógios diferentes (`frame_t_sim` é o carimbo absoluto do `/clock` do Isaac desde o boot, que acumula as missões anteriores do mesmo boot e a decolagem; `t_primeira_deteccao_s` conta desde o início da missão); sem recuo nem reinício.
- O lote de fumaça conta como o **bloco da seed 1** da campanha (protocolo §4): `lancar.sh` com `--retomar` não o repete. Se o pesquisador preferir descartá-lo, apagar os diretórios `run_001_1`…`run_004_1` inteiros (nunca o manifest) antes de disparar a campanha.
- Evidências dos 3 quadros confirmados (PNG + JSON) em `evidencias_fumaca/`; o `isaac_seed1.log` fica na máquina (`*.log` é ignorado).
