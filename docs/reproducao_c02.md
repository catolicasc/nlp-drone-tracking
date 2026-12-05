# Reprodução da campanha c02 (`c02_deslizamento`)

Roteiro para refazer a **campanha** c02 (com a máquina de simulação) e a **análise** (a partir do repositório). Modelo: `docs/reproducao_c01.md`.
Protocolo **congelado em 2026-12-04** (`runs/c02_deslizamento/protocolo.md`, conteúdo no commit `e7515c6`); diário e lote de fumaça:
`runs/c02_deslizamento/diario.md`; formato dos dados: `docs/gravacao_runs.md`; detector: `docs/detector_historico.md`. Issues: #116 (refs #91, #94, #105, #106, #111, #113, #114).

## 1. O que está versionado e o que não está

| Dado | Versionado? | Onde |
| --- | --- | --- |
| Protocolo, diário, ambiente (`ambiente.env`), lançador (`lancar.sh`), `seeds.txt`, saída do driver (`driver*.out`) | sim | `runs/c02_deslizamento/` |
| Pesos do detector `c02_yolov8s_person.pt` (22,5 MB) e sidecar de treino | sim | `models/` |
| `manifest.json`, `ground_truth.json`, `gt_frames.jsonl`, `pose.csv`, `range_down.csv`, `pedestres.csv` de cada run | sim | `runs/c02_deslizamento/run_NNN_S/` |
| Quadros confirmados do lote de fumaça (PNG + JSON) | sim | `runs/c02_deslizamento/evidencias_fumaca/` |
| `sim_seed<S>.yaml` (o `config/sim.yaml` efetivo de cada seed) | sim | `runs/c02_deslizamento/logs/` |
| `status.log` por run, `isaac_seed<S>.log`, `runs/search_evidence/` | **não** (`*.log` é ignorado; os originais ficam na máquina da campanha) | — |

## 2. Seeds e desenho

- 12 seeds, `1 … 12` (`runs/c02_deslizamento/seeds.txt`); em cada boot, `people.victims.seed = people.seed = S` (gravado em `config/sim.yaml` por
  `scripts/lib/yamlset.py`) e `scenario.profile = c02` (5 vítimas a 18–35 m, raio de voo 40 m, anotador de instâncias, pedestres a 2 Hz). Um boot do Isaac por seed.
- 4 condições por seed (`hibrido`, `yolo_only`, `vlm_only`, `varredura_fixa`) em ordem embaralhada por `random.Random(S).shuffle` → 48 missões válidas.
  Seed 1: `varredura_fixa`, `hibrido`, `vlm_only`, `yolo_only`.
- Tarefa (igual nas 4 condições): `Decole ate 5 metros e procure uma pessoa deitada no chao, possivelmente ferida, com roupas claras, na area do deslizamento. Quando confirmar a pessoa, pouse.`
- Orçamento: 600 s de simulação, `max_steps 25`, envelope 0,5–10 m e raio 40 m.

## 3. Versões e ambiente

| Componente | Versão / valor |
| --- | --- |
| Isaac Sim | 6.2.0 (`C:\projs\isaac`), headless, RTX 5090, Windows 11; Pegasus PR #144 (`isaac6`) com `scripts/patches/pegasus-fast-step.patch` |
| PX4 SITL / MAVROS / ROS 2 | PX4 v1.14.4 (lockstep); `ros-jazzy-mavros 2.14.0-1noble.20260615.151804`; ROS 2 Jazzy, WSL Ubuntu 24.04 |
| Simulação | `world.physics_hz 250`, `world.render_hz 30`, câmera 960×540 a 15 Hz, pitch 25°, `/clock` ligado |
| **Detector** | YOLOv8s fine-tune `models/c02_yolov8s_person.pt`, **sha256 `2331d7a25b6ec377e4ac014110a3bdd00bae91a307af19a556cfd20eaf1f0a5b`**; `YOLO_IMGSZ=960`, `YOLO_CONF=0.5`, sem tiling, NMS 0,7, CPU; `ultralytics 8.4.224`, `torch 2.15.0` (venv do WSL, `scripts/install_yolo_deps.sh`); treino e avaliação: `docs/detector_historico.md`, sidecar `models/c02_yolov8s_person.pt.treino.json` |
| **Base de tempo do MAVROS** | `MAVROS_USE_SIM_TIME=true` (launch `config/mavros_px4.launch`); agente, recorder e baseline em `use_sim_time:=false` |
| Postura nos braços sem VLM | política (a) `qualquer_pessoa` (`POLITICA_POSTURA_SEM_VLM`); gravada em `config.amostragem.politica_postura_sem_vlm` |
| Regra de parada da `varredura_fixa` | **Emenda 2** (#130; vigência 2026-12-05T00:00:00-03:00): percorre a grade inteira (24 pontos, 3/6/9 m) e registra cada confirmação; antes parava na primeira (12 runs pré-emenda, válidas). Gravada em `config.amostragem.baseline_regra_parada`; a grade efetiva e **quantos dos 24 pontos foram percorridos** em `config.amostragem.baseline_grade` (rodada 4 da #130; o validador exige o campo na pós-emenda e o agregador o reporta por missão e em resumo). Rodar o braço pós-emenda com `bash runs/c02_deslizamento/lancar.sh` (**com** `--retomar`, sempre: o driver considera seed, condição e **regra efetiva**, `CAMPANHA_BASELINE_REGRA_PARADA=grade_completa` no `ambiente.env`; as 12 pré-emenda não satisfazem a regra nova e uma pós-emenda já válida é pulada); o agregador o rotula `varredura_fixa[emenda2]` (fora de H3 e da família k = 4; entra só na família própria **H3e2**, k = 1). A pré-emenda é a **lista fechada** das 12 `varredura_fixa` já gravadas (`VARREDURA_PRE_EMENDA_C02`); `inicio` ausente, nulo, ilegível ou sem fuso reprova no validador |
| VLM | `gemini-2.5-flash` (API OpenAI-compatível do Google AI Studio), fallback declarado **`glm-4.6v`** (Z.ai, `https://api.z.ai/api/paas/v4`, API OpenAI-compatível) desde a **Emenda 1** (#124; vigência 2026-12-04T09:29:00-03:00; antes: `gpt-5-mini`/OpenAI, 429 por billing); `config.vlm_pool` de cada run lista backend e modelo, sem chaves |
| Análise | Python 3.12, só stdlib no agregador (matplotlib opcional para `--figuras`) |

Esses valores NÃO ficam no `.env` (o `.env` do repositório ainda tem `YOLO_MODEL=yolov8n.pt` da c01): estão em `runs/c02_deslizamento/ambiente.env` e o driver os repassa ao WSL
comando a comando. Confira sempre `config.detector.sha256` no primeiro manifest.

### Precedência do ambiente (errata 2, #118)

**export do driver > `ambiente.env` > `.env`.** `v2_load_dotenv` (`scripts/lib/env.sh`) **nunca sobrescreve variável já exportada**: o `.env` só preenche o que falta
(as chaves do VLM, caminhos e o que o protocolo não fixa). Antes da #118 só cinco `YOLO_*` prevaleciam, e um `.env` com `PERCEPTION_MODE`, `MAVROS_USE_SIM_TIME` ou `YOLO_CONFIRM_VLM`
trocava o braço, a base de tempo da pose ou a confirmação do híbrido em silêncio (Codex, #116). Quem exporta o quê:

| Variável | Quem exporta | Valor na c02 |
| --- | --- | --- |
| `YOLO_MODEL`, `YOLO_IMGSZ`, `YOLO_CONF`, `YOLO_DEVICE` | `ambiente.env` → driver | `models/c02_yolov8s_person.pt`, `960`, `0.5`, `cpu` |
| `YOLO_TILING` | `ambiente.env` → driver | **vazio** = quadro inteiro (`export YOLO_TILING=''`; um `.env` com `2x2@0.2` não o liga) |
| `YOLO_CONFIRM_VLM` | `ambiente.env` → driver | `true` (só o híbrido a lê; as outras condições ignoram) |
| `MAVROS_USE_SIM_TIME` | `ambiente.env` → driver (PX4/MAVROS e agente/baseline herdam) | `true` |
| `PERCEPTION_MODE` | driver, por condição (`rodar_condicao`) | `hibrido→hybrid`, `yolo_only→yolo_only`, `vlm_only→vlm_only`, `varredura_fixa→yolo_only` (o baseline o fixa de novo) |
| perfil do cenário | driver grava `scenario.profile=c02` em `config/sim.yaml` (`CAMPANHA_PERFIL`) | `c02`; `config.perfil_cenario` no manifest |
| `LVLM_MODEL`, `LVLM_API_BASE`, `OPENAI_MODEL`, `OPENAI_API_BASE`, `LVLM_FALLBACKS`, `LVLM_EXTRA_BODY` | `ambiente.env` → driver (errata 5, #121; `LVLM_EXTRA_BODY` na errata 7, #122) | `gemini-2.5-flash`, URL do Google AI Studio, `glm-4.6v`, `https://api.z.ai/api/paas/v4` (Emenda 1, #124; antes `gpt-5-mini` e `https://api.openai.com/v1`), **vazio** (sem fallback em JSON), **vazio** (nenhum JSON extra no corpo da requisição; `vlm_client.py` recusa a chave `model` em qualquer `extra_body`) |
| chaves do VLM (`LVLM_API_KEY[S_EXTRA]`, `OPENAI_API_KEY`), demais `LVLM_*`/`OPENAI_*`, caminhos | só o `.env` | — (nunca em arquivo versionado) |

O que o `.env` ainda decide (segredos, caminhos…) não muda o tratamento; o **modelo** do VLM primário e do fallback não é mais dele (errata 5, #121): um `.env` com `LVLM_MODEL=gpt-4o-mini` é ignorado na c02. Uma variável só de shell (não exportada) não conta como "já exportada".
**Conferência por run:** `agregar_runs.py … --validar --protocolo c02` reprova manifest cujo `condicao` difere do `config.perception_mode` efetivo, com `config.detector.tiling` ≠ `null`,
com `config.perfil_cenario` ≠ `c02`, híbrido com `config.yolo_confirm_vlm` ≠ `true`, `hibrido`/`yolo_only`/`vlm_only` (os três braços com agente; só a `varredura_fixa` não chama o VLM) com `config.amostragem.vlm_model` ausente ou ≠ `gemini-2.5-flash` (e `vlm_pool` com fallback ≠ `glm-4.6v`; errata 5, #121; `gpt-5-mini` só é aceito em run com `inicio` anterior à vigência da Emenda 1, `EMENDA1_VIGENCIA` no agregador; errata 7, #122: modelo de fallback em `vlm.modelos_usados` com `vlm.backend_trocado` ≠ `true` reprova, e `vlm_pool[].model_corpo` ≠ `model` ou `extra_body_chaves` não vazio também; `model_corpo` não é exigido: manifest anterior à errata 7 não o traz e é aceito), e dá **aviso forte** (sem invalidar) para confirmação com caixa e `associacao` ≠ `origem`
(sintoma de `MAVROS_USE_SIM_TIME` errado). A seed 1 (lote de fumaça) foi conferida e permanece válida (4/4, `tiling` null, `associacao=origem`).

## 4. Refazer a campanha (precisa de Isaac + WSL)

Pré-requisitos: `docs/setup-windows-wsl.md`; `.env` com `LVLM_API_KEY` (e `OPENAI_API_KEY` = chave da **Z.ai** para o fallback `glm-4.6v`, Emenda 1 / #124; antes era a da OpenAI para `gpt-5-mini`); modelos e URLs do VLM vêm do `ambiente.env` (errata 5) — **as chaves só no `.env`**, nunca em log, chat ou commit;
nenhum Isaac/PX4/MAVROS/nó vivo (`tasklist`, `pgrep`); `./scripts/build_ros.sh` no WSL. No Git Bash do Windows, na raiz do tracking:

```bash
# lote de fumaça (seed 1 x 4 condicoes), o que rodou em 2026-12-04 (~9 min)
bash runs/c02_deslizamento/lancar.sh "1"
#   = bash scripts/win/campanha.sh c02_deslizamento --seeds "1" --retomar > runs/c02_deslizamento/driver_seeds_1.out 2>&1

# a campanha inteira (12 seeds x 4 condicoes; --retomar pula (seed, condicao) ja valida, inclusive o lote de fumaca)
bash runs/c02_deslizamento/lancar.sh
#   = bash scripts/win/campanha.sh c02_deslizamento --seeds "1 2 3 4 5 6 7 8 9 10 11 12" --retomar > runs/c02_deslizamento/driver.out 2>&1

# pares invalidos por infraestrutura (protocolo §4): reexecutar so as seeds afetadas
bash runs/c02_deslizamento/lancar.sh "3 6"

# BRACO POS-EMENDA (Emenda 2, #130): as 12 `varredura_fixa` que faltam. E o MESMO comando da campanha inteira, com --retomar: as 36 missoes
# ja validas e as 12 pre-emenda (sem `baseline_regra_parada`) nao contam como a regra nova, entao o pendente e so a `varredura_fixa` x 12 seeds.
# Depois de uma falha parcial relance o MESMO comando: as pos-emenda ja validas sao puladas (nao duplica). NAO rode sem --retomar.
bash runs/c02_deslizamento/lancar.sh
```

**Evidencia de boot da execucao anterior nunca e sobrescrita.** `logs/isaac_seed<S>.log` e `logs/sim_seed<S>.yaml` das 12 seeds ja existem na maquina da campanha (os `*.log` estao fora do Git).
O driver nao os trunca nem os reescreve: o boot do braco novo grava em `isaac_seed<S>.<AAAAMMDDTHHMMSS>.log` e a copia efetiva do `sim.yaml` em `sim_seed<S>.<AAAAMMDDTHHMMSS>.yaml`
(aviso no `campanha.log`). Antes do primeiro boot confira `ls runs/c02_deslizamento/logs/` e **nao apague nem mova** os originais. `repontuar_projecao.py` **nao escolhe o boot pelo nome**: casa o log com a run pela sessao do ground truth
(`ground_truth.json:session_id` x a linha `[ground_truth] sessao <8 hex> publicada` de cada `isaac_seed<S>[.<carimbo>].log`) e **recusa**
(`erro:`, saida 2, nenhum CSV) quando nao ha casamento inequivoco, inclusive uma run pos-emenda com so o log pre-emenda.
Das 48 runs validas ja gravadas, 13 nao tem o boot no log da seed (o driver antigo truncava o log a cada boot): ver o `diario.md`, rodada 3.

Se a espera de `armed: false` entre missoes expira (5 min), a missao seguinte **nao roda**: o driver registra `ERRO`, derruba a pilha, deixa o resto da seed pendente e sai com codigo 4 (relance com `--retomar`).

O driver lê `ambiente.env` e registra no `campanha.log` o ambiente efetivo (`ambiente: export YOLO_MODEL='models/c02_yolov8s_person.pt'; … | perfil=c02 | yolo_conf_min=0.5 | timeout_missao=1800s`).
Por seed: grava as seeds e `scenario.profile=c02` no `config/sim.yaml` (cópia efetiva em `runs/c02_deslizamento/logs/sim_seed<S>.yaml`), sobe o Isaac headless, PX4 e MAVROS
(`MAVROS_USE_SIM_TIME=true`), roda as condições em ordem embaralhada — cada uma com um `v2_run_recorder` novo (`./scripts/v2_recorder.sh c02_deslizamento <seed> <condicao> -p yolo_conf_min:=0.5`),
o agente (`PERCEPTION_MODE=<hybrid|yolo_only|vlm_only> ./scripts/v2_agent.sh` + `./scripts/v2_send_task.sh`) ou a varredura (`./scripts/v2_baseline.sh`) — espera `armed: false` entre missões e derruba tudo ao fim da seed.
Ao sair (inclusive por Ctrl+C/`SIGTERM`), o driver **restaura** o `config/sim.yaml` original. Tempo observado: ≈ 1,5 min de boot + 0,5–2,5 min por missão no lote (razão sim/parede 0,566–0,589×);
na #105 a razão com PX4 + agente ficou em 0,40–0,45×, então as missões longas (600 s de simulação) podem levar até ≈ 25 min de parede (teto do driver: 1800 s por missão).
A reexecução **não** reproduz os números bit a bit: o VLM hospedado não é determinístico e o PhysX/RTX varia entre execuções; reproduzível é a análise dos dados gravados.

## 5. Refazer a análise (a partir do repositório)

Da raiz do repositório pai:

```bash
# 1. validar os manifests (schema 1 + campos aditivos; avisa FORTE se o sha256 do detector difere entre as runs;
#    --protocolo c02: rótulo x modo efetivo, sem tiling, perfil c02, híbrido com confirmação do VLM; #118)
python -X utf8 .zcode/skills/analise-resultados/scripts/agregar_runs.py npl-drone-tracking/runs/c02_deslizamento --validar --protocolo c02

# 2. tabelas, CSV, figuras e a análise pré-registrada (errata 3; subseção abaixo)
python -X utf8 .zcode/skills/analise-resultados/scripts/agregar_runs.py npl-drone-tracking/runs/c02_deslizamento \
  --protocolo c02 --saida npl-drone-artigo/results/c02_deslizamento --latex --csv --figuras
```

O comando antigo (`--baseline varredura_fixa vlm_only yolo_only --condicao hibrido --familia`, o mesmo da c01) **não** é a análise da c02: roda Fisher bicaudal sem pares nem margem e usa uma família sem visão, FP nem abstenções; fica só como exploração e o agregador avisa quando é usado numa campanha c02.

### Análise pré-registrada (erratas 3 e 4, #119, #120)

Regra completa e justificativas: `runs/c02_deslizamento/protocolo.md` §8.1. Antes de analisar, confira as 48 células (12 seeds × 4 braços, uma run válida por célula; o `--validar` só confere o schema do que existe) — o relatório informa as seeds com os 4 braços e lista as que ficaram fora dos pares.

Comando: o do passo 2 do §5 (da raiz do repositório pai).

| O que sai | Onde |
| --- | --- |
| duas famílias em seções separadas: **confirmatória** (H1a, H1b, H2, H3; Holm fechada, k = 4) com hipótese, teste, n de pares, diferença, IC 95 % bootstrap, p bruto e p ajustado, vereditos de H1 (H1a e H1b), H2 e H3 e a tabela de resolução da H1a para k = 4; **exploratória** (S1–S7; p bruto, sem ajuste e sem decisão) | stdout e `plano_c02.csv` (coluna `familia`; `p_holm` e `k_familia` só na confirmatória) |
| tabela por condição (SR com Wilson; TTD pela primeira confirmação **verdadeira** só das runs que a alcançaram, com `k/n`) | `tabela.tex`, `resumo.csv` (métrica `ttd_verdadeira_evento_s`) |
| figuras de SR, TTD (verdadeira, `k/n` nos rótulos) e passos | `c02_deslizamento_sr.pdf`, `..._ttd_verdadeira_evento_s.pdf`, `..._passos.pdf` |
| **análise secundária exploratória** (#129; só com `--reescoragem-y`, fora das famílias): IoU de cada confirmação com `box_origem = vlm` recalculado com **y/10** (x intacto), ao lado do IoU como veio; **nunca** substitui o critério pré-registrado nem entra em `resumo.csv`, `runs.csv` ou H1–H3/S1–S7 | `reescoragem_y.csv` (cabeçalho `#` com o rótulo exploratório) |

Pontos que o texto do artigo deve declarar:

1. **H1 = H1a e H1b**, e só é "suportada" com os dois p ajustados `< 0,05`; senão é "não demonstrada (inconclusiva)", nunca "equivalente".
2. Com 12 pares, a margem de −10 p.p. só é demonstrável se o híbrido superar o `vlm_only` (tudo concordante, como 12/12 contra 12/12, dá p = 0,28).
3. O TTD é restrito a 600 s (sem confirmação verdadeira = censurada em 600 s); a média e a mediana da tabela são descritivas.
4. S1–S7 são **exploratórios** (errata 4): p bruto, sem ajuste e sem decisão, fora do Holm; a família confirmatória é só H1a, H1b, H2 e H3 (k = 4), decidida por p ajustado `< 0,05`.
5. Resolução da H1a com 12 pares e k = 4: sem derrotas (`n01 = 0`), bastam `n10 ≥ 2` se as outras três confirmatórias rejeitam e `n10 ≥ 4` no pior caso (tabela completa na §8.1 do protocolo).

Com **n < 6 pares** (por exemplo, só a seed 1 gravada), todos os contrastes saem "insuficientes", sem p.

Teste do que é puro (no repositório pai): `python3 -m pytest .zcode/skills/analise-resultados/scripts/test_agregar_runs.py -q`. Ele inclui a regressão byte a byte da c01 e a execução nos 4 manifests reais da seed 1.

## 6. Testes do que é puro

No WSL, em `npl-drone-tracking/`: `./scripts/build_ros.sh && source /opt/ros/jazzy/setup.bash && python3 -m pytest tests -q` e `python3 tests/test_arquitetura.py` (sem saída = sem violações).
`tests/test_campanha_ambiente.py` confere o `ambiente.env` contra os pesos (sha256), o `sim.yaml` e o protocolo, a precedência (toda variável exportada prevalece sobre o `.env`; um `.env` hostil com tiling,
modo, `MAVROS_USE_SIM_TIME` e `YOLO_CONFIRM_VLM` trocados não altera o ambiente efetivo das 4 condições, inclusive na cadeia real de `v2_agent.sh` e `v2_start_mavros.sh` com um `ros2` falso) e o driver em `--dry`.
