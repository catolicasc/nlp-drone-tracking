# Parecer de revisão de código — Issue #130, Rodada 2 (Emenda 2)

**Data:** 2026-12-05  
**Revisor:** Antigravity (`gemini-4-neon`), assumindo em definitivo por **contingência da #43** após **duas falhas consecutivas do revisor titular (Codex) por limite de uso do provedor**. A regra "quem escreve não revisa" permanece respeitada (este revisor revisou o manuscrito anteriormente, não escreveu este código).  
**Artefatos revisados:**
- `npl-drone-tracking`: branch `origin/exec/sonnet-emenda2-baseline-130`, `c0ab259` → **`b946477`** (`6447a37`, `abaa419`, `b946477`)
- Repositório pai (agregador): branch `origin/t3/baseline-grid-exploratory-rescore`, `1778711` → **`967129f`**
- Contexto lido: issues [#130](https://github.com/catolicasc/npl-drone-mestrado/issues/130) (com os 8 comentários) e [#129](https://github.com/catolicasc/npl-drone-mestrado/issues/129) (com os 2 comentários), além do parecer da rodada 1 do Codex (`reviews/codex-emenda2-130-2026-12-04.md`, branch `review/codex-emenda2-130`, `267fee8`).

---

## Veredito explícito

**REPROVAR para merge e campanha (devolver para rodada 3).**

- **Repositório pai (`967129f`) — REPROVADO (1 bloqueante, 1 menor):** o bloqueante específico reproduzido na rodada 1 (`inicio` sem fuso + regra ausente) fechou, mas o ataque de identidade e rótulo — começando exatamente no ponto onde o Codex parou — mostra que a separação pré/pós-emenda e o isolamento contra escape por rótulo **continuam parcialmente tapados caso a caso, não por política**. É possível passar `--validar --protocolo c02` com `rc=0` colocando a identidade exata de `VARREDURA_PRE_EMENDA_C02` (`run` + `mission_id`) em `varredura_fixa[emenda2]` (inclusive fabricando as 12 runs de `H3e2` ou sobrescrevendo `run_001_1` e movendo `H3` de 12 para 11 pares) ou em `yolo_only` (movendo `H2` e `S1` ou inflando `resumo.csv` para `n=13`). Além disso, a rede extra `duplicatas_validas_c02` não bloqueia a exportação (`--protocolo c02 --csv`, sem `--validar`), saindo `rc=0` com `plano_c02.csv` alterado nas quatro confirmatórias.
- **`npl-drone-tracking` (`b946477`) — APROVADO COM RESSALVAS no caminho de coleta, REPROVADO para merge sem ressalva registrada (1 grave, 3 menores, 2 observações):** os três graves operacionais da rodada 1 (preservação dos boot logs/YAML pré-emenda sob um Isaac por vez, retomada com `--retomar` pela regra efetiva `grade_completa`, aborto com código 4 sem executar a missão seguinte quando o desarme expira, e corte de 600 s no pouso) estão **corretos para ligar a GPU**. O defeito **grave** de proveniência em `scripts/repontuar_projecao.py` (criado pela própria correção dos boot logs) é de pós-processamento offline e **pode esperar o pós-campanha** antes de rodar a repontuação por projeção na c02 — **desde que** não se execute `repontuar_projecao.py` sobre runs pós-emenda antes de corrigi-lo. Como o pacote volta para rodada 3 por causa do bloqueante no agregador, recomenda-se aproveitar a rodada 3 para fechar também os três menores do `tracking` (`evidence.py`, `tem_run_valida` com `seed: null`, e atomicidade em `isaac_boot.sh`/`campanha.sh`).

### Separação do que bloqueia vs. o que pode esperar o pós-campanha

| Item | Severidade | Espera o pós-campanha? | Ação |
|---|---|---|---|
| **Achado 1:** Identidade/rótulo pré/pós-emenda e `duplicatas_validas_c02` em exportação (`agregar_runs.py`) | **Bloqueante** | **Não** (bloqueia merge; política de análise/validação) | Fechar por política na rodada 3 |
| **Achado 2:** `repontuar_projecao.py` abre `isaac_seed<S>.log` pré-emenda em silêncio e mistura eras em `resumo_projecao.csv` | **Grave** | **Sim** para a coleta das 12 missões; **Não** para rodar `repontuar_projecao.py` na c02 pós-emenda | Falhar alto sem casamento inequívoco do boot + separar pré/pós no resumo |
| **Achado 3:** `formatar_plano_c02` imprime `H3e2` dentro do bloco textual da família `k=4` | **Menor** | Não interfere no CSV/coleta; trivial fechar na rodada 3 | Filtrar `plano["hipoteses"]` no bloco `k=4` |
| **Achado 4:** Colisão de 1 s de parede em `save_search_evidence` (`evidence.py`) | **Menor** | **Sim** (probabilidade $\le 7 \times 10^{-9}$ nas 12 missões sob RTF 0,52–0,62; não toca a pontuação primária) | Ideal incluir na rodada 3 (correção trivial) |
| **Achado 5:** Corrida TOCTOU / `cp -n` rc=0 / symlink quebrado (`isaac_boot.sh`, `campanha.sh`) | **Menor** | **Sim** sob operação de um Isaac por vez | Fechar com `set -C` (noclobber) |
| **Achado 6:** `tem_run_valida` lança `TypeError` fora do `try` se houver manifest com `seed: null` | **Menor** | **Sim** nos 74 manifests atuais; recomendável antes de retomar após queda real | Mover `int(...)` para dentro do `try` |

---

## Prioridade 1 — Ataque ao critério de separação pré/pós-emenda (política vs. caso concreto)

### Achado 1 — **Bloqueante:** identidade da lista fechada aceita em outros braços/condições, escape `varredura_fixa` → `yolo_only` ainda aberto sem `baseline_regra_parada`, e `duplicatas_validas_c02` não impede exportação corrompida

**Arquivos e linhas (espelho `.claude` idêntico byte a byte):**
- `.zcode/skills/analise-resultados/scripts/agregar_runs.py:136–140` (`VARREDURA_PRE_EMENDA_C02`)
- `.zcode/skills/analise-resultados/scripts/agregar_runs.py:669–680` (`_identidade_pre_emenda`)
- `.zcode/skills/analise-resultados/scripts/agregar_runs.py:683–710` (`_validar_emenda2_c02`)
- `.zcode/skills/analise-resultados/scripts/agregar_runs.py:758–796` (`_validar_vlm_c02`)
- `.zcode/skills/analise-resultados/scripts/agregar_runs.py:848–877` (`validar_protocolo_c02`)
- `.zcode/skills/analise-resultados/scripts/agregar_runs.py:894–939` (`carregar`, `duplicatas_validas_c02`)
- `.zcode/skills/analise-resultados/scripts/agregar_runs.py:2269–2354` (`main`)

Todas as reproduções abaixo foram executadas sobre cópias em diretório temporário dos 74 manifests reais de `npl-drone-tracking/runs/c02_deslizamento` (dados originais intactos).

#### 1.1 Ponto onde o Codex parou — a mesma identidade (`run` + `mission_id` da lista fechada) em outro braço ou condição

`_identidade_pre_emenda(j, nome_dir)` só é chamada dentro do ramo `if cond == "varredura_fixa"` → `elif not posterior:` (`agregar_runs.py:705–706,873–875`). A lista fechada **não reserva** esses 12 pares `(run, mission_id)` na campanha:

1. **Identidade pré-emenda aparecendo em `varredura_fixa[emenda2]`:**
   - **Reprodução (a):** copie `run_001_1/manifest.json` para `run_101_1/manifest.json`, mantendo `run="run_001_1"`, `mission_id="01baa8d9c18c"` e `passos=1`; mude apenas `inicio="2026-12-05T01:00:00-03:00"` e `config.amostragem.baseline_regra_parada="grade_completa"`.
   - **Resultado:** `--validar --protocolo c02` sai **`rc=0` (`validacao: OK`)**. Repetindo para as 12 pré-emenda (`run_101_1`..`run_112_12`), o validador estrito sai **`rc=0`** e o plano exporta **`H3e2` (`confirmatoria_emenda2`, k=1) como `SUPORTADA` (`n_pares=12, p_bruto=0,0002, p_holm=0,0002`)** usando 12 clones que ainda carregam os `run` e `mission_id` literais das 12 pré-emenda.
   - **Reprodução (b):** sobrescreva o próprio `run_001_1/manifest.json` no diretório `run_001_1/` com `inicio="2026-12-05T01:00:00-03:00"` e `baseline_regra_parada="grade_completa"`, preservando `run="run_001_1"` e `mission_id="01baa8d9c18c"`.
   - **Resultado:** `--validar --protocolo c02` sai **`rc=0` (`validacao: OK`)**, e **`H3` cai de 12 para 11 pares** (`p_bruto` 0,0002 → 0,0005; **`p_holm` 0,0010 → 0,0015**).

2. **Identidade pré-emenda aparecendo em outra condição (`yolo_only`) — o escape da #130 rodada 1 sem `baseline_regra_parada`:**
   - As 12 runs pré-emenda **não têm** a chave `config.amostragem.baseline_regra_parada`, portanto a guarda da L849 (`if cond != "varredura_fixa" and "baseline_regra_parada" in am`) não dispara sobre elas. E `_validar_vlm_c02` (L758–796) não verifica se um braço com agente (`hibrido`, `yolo_only`, `vlm_only`) fez ao menos uma chamada ao VLM (`vlm.chamadas == 0`, `modelos_usados == []` passa com zero avisos), nem recusa `vlm.backend_trocado=True` com `modelos_usados=[]`.
   - **Reprodução (a — substituição na seed 6):** copie `run_021_6/manifest.json` (`varredura_fixa`, `run="run_021_6"`, `mission_id="7494e770bb6d"`, `vlm.chamadas=0`, `fp=1`, `sucesso=False`) sobre `run_023_6/manifest.json` (`yolo_only` da seed 6, originalmente `fp=0`, `sucesso=True`, `vlm.chamadas=5`), alterando só `condicao="yolo_only"` e `config.amostragem.vlm_model="gemini-2.5-flash"`.
     - **Resultado:** `--validar --protocolo c02` sai **`rc=0` (`validacao: OK`, 0 problemas, 0 avisos)**, mesmo havendo dois manifests na campanha com `run="run_021_6"` e `mission_id="7494e770bb6d"`. **`H2` muda** (`media_base` 0,6667 → 0,7500; `p_bruto` 0,0039 → 0,0020) e **`S1` muda** (`media_base` 0,3333 → 0,2500; `p_bruto` 0,0078 → 0,0039).
   - **Reprodução (b — adição pura com `vlm.backend_trocado=True`):** sem alterar nenhum dos 74 manifests, adicione `run_101_1/manifest.json` a partir de `run_001_1` (`run="run_001_1"`, `mission_id="01baa8d9c18c"`, `vlm.chamadas=0`), com `condicao="yolo_only"`, `config.amostragem.vlm_model="gemini-2.5-flash"` e `vlm.backend_trocado=True`.
     - **Resultado:** `--validar --protocolo c02` sai **`rc=0` (`validacao: OK`)** (`duplicatas_validas_c02` separa por `bool(backend_trocado(r))`).
   - **Reprodução (c — adição pura com `seed="1"` textual):** sem alterar nenhum dos 74 manifests, adicione `run_101_1/manifest.json` a partir de `run_001_1`, com `condicao="yolo_only"`, `config.amostragem.vlm_model="gemini-2.5-flash"` e `seed="1"` (string).
     - **Resultado:** `--validar --protocolo c02` sai **`rc=0` (`validacao: OK`)** (`("1", ...)` ≠ `(1, ...)` em `duplicatas_validas_c02`). Na exportação, **`resumo.csv` de `yolo_only` passa de `n=12, SR=33,3%, FP=0,6667` para `n=13, SR=30,8%, FP=0,6923`**.

#### 1.2 Matriz de ataques da Prioridade 1 (resultados observados)

| Ataque | Resultado observado | Situação |
|---|---|---|
| Cópia de `run_001_1` (`run` + `mission_id` corretos) em `run_101_1/` (pré-emenda) | `rc=1` (`esta no diretorio 'run_101_1' (copia)`) | **Fechado** (apenas no ramo `varredura_fixa` pré-emenda) |
| Inverso: `run="run_101_1"` (ou `run="run_007_2"` + `mid` da `007_2`) dentro do diretório `run_001_1/` (pré-emenda) | `rc=1` (`nao esta entre as 12 declaradas` / `esta no diretorio 'run_001_1' (copia)`) | **Fechado** (apenas no ramo pré-emenda) |
| Chamada direta `validar_protocolo_c02(j, "c02")` com `nome_dir=None` | `([], [])` (aceita sem conferir pasta; esperado pela assinatura opcional) | Observação de API |
| `mission_id` ausente ou `null` numa das 12 pré-emenda | `rc=1` (`mission_id=None difere do declarado`) | **Fechado** |
| **`mission_id` ausente, `null` ou duplicado em runs pós-emenda** (`run_101_1` sem chave, `run_102_2` com `null`, `run_103_3` e `run_104_4` com `mission_id="01baa8d9c18c"` e `run="run_001_1"`) | **`rc=0` (`validacao: OK`)** | **Aberto** — nem unicidade de `mission_id`, nem presença, nem `run == d.name` são conferidos fora das 12 pré-emenda |
| **Run pós-emenda cujo `run_id` colide com a lista fechada** (`run="run_001_1"` em `run_103_3/` ou em `run_001_1/`) | **`rc=0` (`validacao: OK`)** | **Aberto** |
| **Manifest reconstruído de uma das 12 (`scripts/reconstruir_manifest.py`)** | In-place (`run_001_1/`): preserva `mission_id="01baa8d9c18c"`, grava `run="run_001_1"` e `inicio` com fuso `-03:00` → **aceito** (`[]`, `[]`). Em cópia (`run_101_1/`): `run` vira `run_101_1` → **reprovado** como pré-emenda (`run='run_101_1' nao esta entre as 12 declaradas`). | **Ajuda na reconstrução legítima**, mas o `mission_id` preservado não é impedido de aparecer em outro braço |
| **Limites de data** (`EMENDA2_VIGENCIA = 2026-12-05T00:00:00-03:00`) | Exato (`-03:00`, `03:00:00Z`, `03:00:00+00:00`, `05:00:00+02:00`, `21:00:00-06:00`) = pós-emenda (exige `grade_completa`); 1 s e 1 µs antes (`23:59:59-03:00`, `23:59:59.999999-03:00`, `02:59:59+00:00`, `04:59:59+02:00`, `20:59:59-06:00`, `00:00:00Z`) = pré-emenda (reprova `grade_completa`, exige lista fechada); sem fuso, `null`, `"lixo"`, espaços nas pontas, `z` minúsculo = indeterminável (**reprova sempre**). | **Fechado** |
| **Rede extra `duplicatas_validas_c02`** (`agregar_runs.py:924–939`) | 1) Em `--validar --protocolo c02`: reprova duplicata com mesmo tipo de `seed` (`rc=1`). 2) **Em modo de exportação (`--protocolo c02 --csv --saida ...`, sem `--validar`)**: imprime `!`, **mantém ambas as runs em `runs`**, sai **`rc=0`** e grava `plano_c02.csv` com **todas as 4 confirmatórias caindo de 12 → 11 pares** (reproduzido copiando `run_002_1` para `run_102_1`: H1a p Holm 0,0010 → 0,0020; H1b 0,0039 → 0,0078; H2 0,0039 → 0,0078; H3 0,0010 → 0,0020). 3) **Em `--validar` sem `--protocolo c02` (modo perfil):** `duplicatas_validas_c02` **não roda** (`rc=0`). 4) **`seed="1"` vs `1`:** passa (`rc=0`). | **Não fecha de verdade** |

#### 1.3 Veredito direto: política ou caso concreto tapado?

**A correção temporal virou política; o fechamento de identidade, rótulo e duplicatas continua sendo caso concreto tapado.**

- O uso de `_instante_absoluto` em `_validar_emenda2_c02` (`agregar_runs.py:637–645,693–698`) implementa de fato uma política limpa ("indeterminável nunca é anterior").
- Já a lista fechada `VARREDURA_PRE_EMENDA_C02`, a exigência `nome_dir == run`, a negação de `baseline_regra_parada` em outras condições e a rede `duplicatas_validas_c02` foram colocadas apenas nos caminhos específicos reproduzidos na rodada 1. Em consequência, o padrão recorrente da #117 e da #122 voltou: basta sair do ramo `cond == "varredura_fixa" and not posterior` (mudando para `varredura_fixa[emenda2]` ou `yolo_only` sem `baseline_regra_parada`) ou rodar sem `--validar` para a proteção desaparecer.
- **Para fechar por política na rodada 3:** (i) invariante de campanha na c02: `j["run"] == d.name` para toda run, `mission_id` textual não vazio e único em toda a campanha, e reserva exclusiva dos 12 `run` e 12 `mission_id` de `VARREDURA_PRE_EMENDA_C02` exclusivamente para `varredura_fixa` pré-emenda; (ii) invariante simétrica à #122: run válida de braço com agente (`hibrido`, `yolo_only`, `vlm_only`) exige evidência coerente de execução de agente (`vlm.chamadas >= 1` ou `config.vlm_pool` não vazio) e `vlm.backend_trocado=True` exige modelo de fallback em `vlm.modelos_usados`; (iii) `duplicatas_validas_c02` rodando também no reconhecimento por perfil, validando `seed` inteiro e `valida` booleano, e impedindo exportação silenciosa com `rc=0` quando `--protocolo c02` encontra `problemas`.

---

## Prioridade 2 — Dois defeitos cuja severidade mudou com a Emenda 2

### Achado 2 — **Grave:** `repontuar_projecao.py` lê `isaac_seed<seed>.log` por nome fixo (certifica runs pós-emenda contra o boot pré-emenda em silêncio) e mistura as duas eras em `resumo_projecao.csv`

**Arquivos e linhas:**
- `npl-drone-tracking/scripts/repontuar_projecao.py:106` (`ARQ_LOG_ISAAC = "isaac_seed{seed}.log"`)
- `npl-drone-tracking/scripts/repontuar_projecao.py:313–342,375–386` (`LogsIsaac`, `_calibracao_da_run`)
- `npl-drone-tracking/scripts/repontuar_projecao.py:499–505` (`resumir`)
- `npl-drone-tracking/ros2_ws/src/v2_vlm_drone/v2_vlm_drone/ground_truth.py:131–142` (`cena_hash`)
- `npl-drone-tracking/docs/reproducao_c02.md:91–92` e `runs/c02_deslizamento/protocolo.md` item (xi) (documentam a leitura do arquivo errado como comportamento esperado)

**Evidência e análise:**
- **Concordo plenamente com o orquestrador:** trata-se de defeito de **proveniência** criado diretamente pela correção dos boot logs da rodada 2. `LogsIsaac.config(seed)` abre sempre `logs/isaac_seed<seed>.log` e guarda o resultado em cache por `seed`. Após a campanha pós-emenda, cada seed terá `isaac_seed<S>.log` (pré-emenda) e `isaac_seed<S>.<AAAAMMDDTHHMMSS>.log` (pós-emenda).
- O argumento registrado em `protocolo.md` item (xi) ("mesma cena e mesma `Config carregada`") não salva a proveniência: `LogsIsaac` existe exatamente para provar qual calibração o Isaac aplicou naquele boot (`#86 item 7`). Como `gtm.cena_hash()` (`ground_truth.py:131–142`) faz hash apenas de `people`, `heightmap` e `perfil` — **não** de `sensors.camera` —, qualquer divergência de câmera (`pitch_down_deg`, intrínsecos, `orientation_mode`) no boot pós-emenda seria **silenciosamente certificada como válida** contra o log pré-emenda. Falhar alto (ou marcar `calibracao_divergente`/`nao_verificavel` quando existirem múltiplos `isaac_seed<seed>*.log` sem casamento inequívoco com a run) é estritamente preferível a escolher o arquivo errado em silêncio.
- **Defeito colateral no mesmo script:** `resumir()` (`repontuar_projecao.py:499–505`) agrupa estritamente por `m.get("condicao")` (`"varredura_fixa"`), misturando runs pré e pós-emenda em `resumo_projecao.csv`. (Já `agregar_runs.py --projecao`, via `carregar_projecao` L1275–1284, casa por `run` e sobrescreve `condicao` pelo rótulo já separado, então `tabela_projecao.tex` não mistura.)
- **Severidade e janela:** **Grave.** Porém, como `repontuar_projecao.py` é script offline de pós-processamento e o driver preserva ambos os pares (`isaac_seed<S>.log` + `isaac_seed<S>.<stamp>.log` e `sim_seed<S>.yaml` + `sim_seed<S>.<stamp>.yaml`, além de registrar o nome no `campanha.log`), a evidência em disco não se perde durante a coleta; este ajuste pode aguardar o pós-campanha, **desde que** seja corrigido antes de rodar `repontuar_projecao.py` sobre a c02 com runs pós-emenda.

---

### Achado 4 — **Menor (não bloqueante):** colisão de 1 s de parede em `save_search_evidence`

**Arquivos e linhas:**
- `npl-drone-tracking/ros2_ws/src/v2_vlm_drone/v2_vlm_drone/evidence.py:112–121` (`stamp = time.strftime("%Y%m%d_%H%M%S")`)
- `npl-drone-tracking/ros2_ws/src/v2_vlm_drone/v2_vlm_drone/ros_tools.py:952–959,1012–1015`
- `npl-drone-tracking/scripts/baseline_varredura.py:246–253` e `ros2_ws/src/v2_vlm_drone/v2_vlm_drone/waits.py:17–43`

**Cálculo real da probabilidade em 12 missões (cadência de parede, não de simulação):**
- Medido diretamente nos `status.log` reais das 12 `varredura_fixa` históricas (35 intervalos consecutivos entre chamadas `detect_person_in_frame`):
  - Por `frame_t_wall` (medida do Codex, confirmada): mediana **1,924 s** (`1,9244 s`), mínimo **1,673 s**, máximo 6,930 s (`0/35 < 1,0 s`).
  - Por `_t` de parede do evento `tool_result` de `detect_person_in_frame` (que mede diretamente o intervalo entre execuções sucessivas de `save_search_evidence`): mediana **1,906 s** (`1,9064 s`), média **1,907 s**, DP **0,138 s**, mínimo **1,705 s**, máximo **2,193 s** (**0/35 < 1,0 s** e **0/35 < 1,70 s**).
- **Mecanismo físico:** entre dois pontos consecutivos, o laço executa `set_yaw`, `self._tools._wait(1.0)` (1,0 s em `/clock`, ou `time.sleep(1.0)` de parede se `/clock` cair — `waits.py:31–43`), inferência YOLO e serialização PNG+JSON. Nas 48 runs válidas da c02, `sim_rate` ficou entre **0,519× e 0,620×** (mediana 0,589×): só a espera de `1,0 s` simulado já impõe **1,61–1,93 s de parede**.
- **Condição de colisão:** `strftime("%Y%m%d_%H%M%S")` só colide quando $\lfloor T_{i+1} \rfloor = \lfloor T_i \rfloor$, o que exige estritamente **$\Delta t_{\text{parede}} < 1,0\text{ s}$** (ou um salto regressivo do relógio de parede por NTP/WSL). Sempre que $\Delta t_{\text{parede}} \ge 1,0\text{ s}$, a probabilidade de colisão é **exatamente 0**.
- Sob aproximação normal aos 35 intervalos de `_t` ($\mu = 1,907\text{ s}, \sigma = 0,138\text{ s}$), o limiar $1,0\text{ s}$ está a **$-6,57\sigma$**, dando $P(\Delta t_{\text{parede}} < 1,0\text{ s}) \approx 2,5 \times 10^{-11}$ por par. Mesmo no pior caso extremo de 24 confirmações em todas as 12 missões ($12 \times 23 = 276$ pares consecutivos), a cota da união é **$P(\ge 1\text{ colisão em 12 missões}) \le 7 \times 10^{-9}$**.
- **Correção factual sobre a pontuação:** a pontuação **primária** da c02 (`run_manifest.py:655–746` — IoU $\ge 0,5$ contra `gt_frames.jsonl`, `sucesso`, `H3e2`) **não lê** `search_evidence/*.{png,json}`; ela usa apenas `status.log` e `gt_frames.jsonl`. O que sofreria perda numa colisão é a **repontuação suplementar por projeção** (`repontuar_projecao.py`: `pareamento_divergente`/`colisao_evidencia`) e a **auditoria visual do PNG/JSON** da primeira confirmação (sobrescrita em disco).
- **Veredito:** **Menor, não bloqueante** para as 12 missões (a correção é trivial — microssegundos ou desempate no nome em `evidence.py:112–116` — e pode entrar na rodada 3 sem custo ou aguardar o pós-campanha).

---

## Prioridade 3 — Verificação dos demais itens da rodada 2

### Achado 3 — **Menor:** `formatar_plano_c02` vaza `H3e2` para o bloco textual da família confirmatória `k=4`

**Arquivo e linhas:** `.zcode/skills/analise-resultados/scripts/agregar_runs.py:2095,2189–2191,2200–2206` (espelho `.claude` idêntico).  
**Reprodução:** adicione 1 a 12 runs pós-emenda válidas em cópia da c02 e execute `agregar_runs.py <camp> --protocolo c02 --csv --saida <out>`.  
**Observado:** na saída textual (stdout), dentro de `-- FAMILIA CONFIRMATORIA (Holm fechada, k=4, alfa=0.05) --`, sob `hipoteses (decisao por p Holm < alfa; H1 = H1a E H1b):`, o código imprime `H3e2 (H3e2): SUPORTADA` (porque `plano["hipoteses"]` recebe `H3e2` na L2095 e a L2190 não filtra a família `k=4`), e depois imprime `H3e2: SUPORTADA` de novo na seção da família própria (L2206).

- **Invariância da família `k=4` (item xiv) — PROVADA no CSV e nos cálculos:** testado com 0, 1, 5, 6 e 12 runs pós-emenda (com SR 0%, 33% e 100%). Em todos os casos: `H1a`, `H1b`, `H2`, `H3` (`k_familia=4`, `p_bruto` e `p_holm`) e `S1`–`S7` ficaram **idênticos byte a byte** no `plano_c02.csv` (os primeiros bytes do CSV correspondem integralmente ao arquivo de referência sem runs pós-emenda, SHA-256 `bcf338282a8c2a4a...`). Apenas a 13ª linha (`H3e2,confirmatoria_emenda2,...,1`) é acrescentada quando há run `varredura_fixa[emenda2]`.
- **Assertiva alterada em `test_agregar_runs.py:2299–2305`:** trocar a igualdade do arquivo inteiro por `linhas1[:len(linhas0)] == linhas0` + `len(linhas1) == len(linhas0) + 1` + prefixo `H3e2,confirmatoria_emenda2,` é suficiente para o CSV (observação menor: `splitlines()` não compara CRLF vs. LF nem quebra final), mas faltou uma assertiva no texto de `formatar_plano_c02` para impedir o vazamento acima.

---

### Achado 5 — **Menor:** `caminho_sem_sobrescrever` / `cp -n` têm janela TOCTOU em concorrência, `cp -n` devolve `rc=0` no destino existente e symlink quebrado passa `[ ! -e ]`

**Arquivos e linhas:** `npl-drone-tracking/scripts/lib/isaac_boot.sh:36–48`; `npl-drone-tracking/scripts/win/campanha.sh:119–124,168–170`.  
**Reprodução direta em Git Bash (Windows, GNU coreutils 8.32) e WSL (Ubuntu 24.04, GNU coreutils 9.4):**
- **Casos que passam limpos (não sobrescrevem):** destino existente vazio (`: > empty.log` → gera `empty.<stamp>.log`), destino já com carimbo (`isaac_seed1.20261205T031500.log` → gera `isaac_seed1.20261205T031500.<stamp>.log`), diretório com ponto + arquivo sem extensão (`dir.v1/noext`), caminho longo de 294 caracteres no Windows (Git Bash `preparar_rc=0`; o caminho real da c02 tem ~111 caracteres), diretório somente leitura no WSL (`preparar_log_isaac` devolve `rc=1` e `subir_isaac` aborta sem tocar em nada).
- **Falhas encontradas:**
  1. **Corrida TOCTOU:** duas chamadas concorrentes no mesmo segundo recebem o mesmo caminho `$cand` e a segunda `preparar_log_isaac` (`: > "$1"` sem `set -C`) trunca a primeira (reproduzido em Git Bash e WSL; o arquivo pré-emenda original permanece intacto).
  2. **`cp -n` devolve `rc=0` quando o destino existe** tanto no Git Bash (coreutils 8.32) quanto no WSL (coreutils 9.4, que ainda emite aviso de depreciação de `-n`): a guarda `cp -n ... || { log "ERRO..."; }` em `campanha.sh:170` não detectaria uma colisão em corrida.
  3. **Symlink quebrado (WSL):** `[ ! -e "$c" ]` retorna verdadeiro em symlink pendente, devolvendo o próprio caminho do symlink.
- Como o pesquisador executa **um Isaac por vez**, a corrida não ocorre em operação normal (**Menor**, não bloqueante).

---

### Achado 6 — **Menor:** `tem_run_valida` lança `TypeError` fora do `try` diante de manifest com `seed: null`

**Arquivo e linhas:** `npl-drone-tracking/scripts/win/campanha.sh:89–110` (especificamente L97–102).  
**Verificação nos 74 manifests reais + bordas:**
- Sobre os 74 manifests reais de `runs/c02_deslizamento` com `CAMPANHA_BASELINE_REGRA_PARADA=grade_completa`, `tem_run_valida` marca exatamente **0 pendências** em `hibrido`, `yolo_only` e `vlm_only` (as 36 válidas são puladas) e exatamente as **12 seeds (`1..12`) pendentes** em `varredura_fixa` (as 12 pré-emenda sem o campo não satisfazem a regra nova). Runs pós-emenda válidas são puladas (inclusive após interrupção parcial) e runs pós-emenda com `valida=false` são repetidas.
- **Defeito reproduzido:** `int(j.get("seed", -1))` (L101) está fora do bloco `try/except` (L97–100). Se um manifest de queda parcial tiver `"seed": null` (JSON válido), `int(None)` levanta `TypeError`, encerra o Python com `rc=1` antes de varrer os demais manifests e faz o driver **re-executar e duplicar** uma seed que já tinha run pós-emenda válida.

---

### Demais verificações da Prioridade 3 (sem defeito bloqueante ou grave)

- **Desarme expirado (item xii — `scripts/win/campanha.sh:133–135,173–201`):** **confirmado.** Há apenas uma chamada a `rodar_condicao` no script (L180), imediatamente precedida por `if ! esperar_desarme; then ... desarme_falhou="$desarme_falhou $seed"; break; fi` (L174–179). **Nenhum caminho** executa a missão seguinte naquela seed após expiração: o laço interno dá `break`, a L196 executa `derrubar_tudo`, o restante da seed fica pendente para `--retomar`, o laço externo segue para a próxima seed (boot novo, conforme `protocolo.md` item (xii)), e o driver sai com **código 4** (L198–201). Reproduzido também com falha antes da 1ª missão da seed (`v2_recorder.sh` = 0, `v2_baseline.sh` = 0, `rc=4`). *Observação:* se uma seed posterior disparar a parada por infra do VLM (`exit 3`, L192), o código `3` prevalece sobre o `4` (não aplicável ao lote só de `varredura_fixa`).
- **Corte de 600 s no pouso (item xiii — `scripts/baseline_varredura.py:253–293`):**
  - **Vencendo durante o `land` (`land ok=True`):** reproduzido em WSL (`rc=4`, sem `complete_task`, `termino=timeout_tempo`, `criterio_tempo=fora_do_orcamento`, `sucesso=False`, `valida=True`, `grade_pontos=24`, `grade_pontos_percorridos=24`, `grade_confirmacoes=24`). **Fechado.**
  - **Vencendo entre `deadline_exceeded()` (L280) e a recepção de `finished` pelo gravador (L290):** **Observação.** Reproduzido (`deadline_exceeded() -> False`, `t1_sim=600,05 s`): sai `rc=0`, `termino=complete_task`, `criterio_tempo=fora_do_orcamento`, `sucesso_sem_tempo=True`, `sucesso=False`, `valida=True`. É uma janela residual inerente à leitura de `/clock` em dois processos (encolhida dos ~2–10 s do `land` para poucos milissegundos de transporte DDS); o gravador preserva `sucesso=False`.
  - **Com `land` falhando (`ok=False`) e prazo vencido:** reproduzido (`rc=2`, chama `safe_abort` uma vez sem repetir `land`, `valida=False`, `motivo="infra: pouso recusado: ..."`, `termino=land_seguranca`, preserva `grade_pontos_percorridos=24` e `grade_confirmacoes=24`). Consistente com a regra C8 (pouso recusado é falha de infraestrutura, não fracasso válido por tempo).
  - **Vencendo durante `detect_person_in_frame` positivo (L254):** **Observação.** Reproduzido: `rc=4`, `termino=timeout_tempo`, `valida=True`, `sucesso=False`; `finished` grava `grade_pontos_percorridos=0, grade_confirmacoes=0` (aceitas pela guarda, conforme docstring L152–153), enquanto `manifest.deteccao.confirmacoes` registra `1` (do `tool_result` publicado na L253).
- **`--relogio separar` e `[fallback]` (`agregar_runs.py:2298–2300`):** **confirmado.** `separar_emenda2` agora roda antes de `separar_relogio` e `separar_backend_trocado`. Reproduzido em cópia da c02 com uma run pré e outra pós em `relogio="parede"`: `resumo.csv` separou em `varredura_fixa[parede]` (n=1) e `varredura_fixa[emenda2][parede]` (n=1), sem mistura. `varredura_fixa` com `vlm.backend_trocado=True` é reprovada por `_validar_sem_vlm_c02`.
- **Conta dos 600 s e filtro "19 agentes" (`runs/c02_deslizamento/diario.md:147`, `protocolo.md` item (iv)):** **confirmados.**
  - Soma: `21 + 3,7 + 22 × 1,09 + 2 × (4 + 5,5) + 10 = 77,68 s` (≈ 78 s; `600 / 77,68 = 7,72×` menor que o orçamento).
  - Recalculado nos `pose.csv` e manifests reais: 12 baselines (0,3 → 2,9 m) dão mediana 5,408 s (máx. 5,472 s); os três braços com agente válidos com ambos os cruzamentos (0,3 → 4,9 m) somam **n = 31** (12 `hibrido`, 12 `vlm_only`, 7 `yolo_only`), mediana **5,472 s**, máx. **5,664 s**; restringindo a `hibrido` + `yolo_only` dá **n = 19** com a mesma mediana (5,472 s) e máx. (5,664 s). As 3 baselines de 1 ponto têm `t_missao_sim_s` de 18,40 a 21,12 s; as 12 baselines vão de 18,40 a 25,79 s. Ambos os números e o filtro estão corretamente declarados no texto publicado.
- **Observações documentais/operacionais menores:**
  1. `runs/c02_deslizamento/diario.md:183` manteve os números de testes da rodada 1 (`1693 passed`, `195 passed`) na seção "Verificação antes e depois", sem refletir os números da rodada 2 (`1716 passed`, `221 passed`).
  2. `runs/c02_deslizamento/lancar.sh:17` redireciona `> "$SAIDA" 2>&1` truncando `runs/c02_deslizamento/driver.out` (que já existe na máquina real com 4.674 bytes); o log estruturado `campanha.log` continua em append (`tee -a`).

---

## Avaliação de risco residual (driver nunca exercitado em voo)

Os testes de `tests/test_campanha_infra.py` rodam apenas em Linux/WSL (`skipif(sys.platform == "win32")`) com stubs falsos de `wsl`, `powershell` e `taskkill`, e os de `tests/test_baseline_emenda2.py` usam `FakeTools`. Considerando a operação declarada (**um Isaac por vez**, aguardando `armed: false` entre missões):

1. **Ambiente real Windows Git Bash vs. testes no WSL (risco baixo-médio):** `campanha.sh` roda em **Git Bash no Windows** (MSYS2, coreutils 8.32, tradução `/c/...` → `powershell.exe` e `wsl.exe`), caminho nunca executado pelo `pytest`. Testamos `caminho_sem_sobrescrever` e `cp -n` diretamente no Git Bash (sem sobrescrita), mas a invocação real `lancar_em_log` → `powershell ... v2_start_sim.ps1` com o novo nome com carimbo ainda não rodou ao vivo.
2. **Voo físico inédito da baseline a 6 m e 9 m (risco médio):** nenhuma das 12 baselines históricas subiu acima de 3 m. A estimativa de 77,68 s (faixa 70–120 s) extrapola subidas 3→6→9 m e pouso de 9 m; embora 600 s sim / 1800 s parede dê margem ~5–8×, comportamento de `goto_position`, drift acumulado ao longo de 24 pontos, estabilidade de altitude e tempo real de pouso de 9 m no PX4/Isaac só serão conhecidos em voo.
3. **Espera de desarme `esperar_desarme` com 1 missão pendente por seed (risco baixo):** no lote pós-emenda só `varredura_fixa` está pendente por seed, então não haverá transição entre duas missões no mesmo boot. Ainda assim, `esperar_desarme` roda antes da 1ª missão; se `/mavros/state` não publicar durante o timeout, 60 iterações × (`timeout 15` + `sleep 5`) podem levar até ~20 min antes do aborto com código 4 (em vez de 5 min).
4. **Build ROS 2 no WSL e recuperação de queda brusca (risco baixo-médio):** `baseline_varredura.py` importa `regra_parada` e `resumo_varredura` de `v2_vlm_drone.baseline` (adicionados na rodada 1); confirmar que o install do WSL está sincronizado (`./scripts/build_ros.sh` usa `--symlink-install`). Em caso de queda brusca no meio de uma missão (ex.: `timeout 1800` ou crash do `kit.exe`), a limpeza de processos e a gravação íntegra do manifest dependem do `v2_run_recorder` real — se restar manifest corrompido com `seed: null`, o Achado 6 dispara na retomada.
5. **Mitigação recomendada ao liberar a campanha:** após a aprovação da rodada 3, iniciar com **1 seed de fumaça** (`bash runs/c02_deslizamento/lancar.sh "1"`), conferir preservação dos 12 originais em `logs/` + criação do par com carimbo, `grade_pontos_percorridos == 24`, `baseline_regra_parada == "grade_completa"` e `agregar_runs.py --validar --protocolo c02`, só então lançar as seeds `2..12`.

---

## Suítes de teste e verificação de espelhos

Executadas integralmente em checkout isolado dos commits `b946477` (`npl-drone-tracking`) e `967129f` (pai, com `npl-drone-artigo/results/c01_deslizamento` presente), sem alterar nenhum dado em `runs/c02_deslizamento`:

| Verificação | Ambiente | Resultado |
|---|---|---|
| `npl-drone-tracking`: `pytest -q -rs tests gui/tests` | WSL Ubuntu 24.04 + ROS Jazzy, Python 3.12.3 | **1716 passed, 3 skipped** em 77,22 s (3 pulados em `tests/test_scenario_people.py:538,738,756` por ausência de `pxr`) |
| Pai (`.zcode`): `pytest -q -rs .zcode/skills/analise-resultados/scripts/test_agregar_runs.py` | WSL Ubuntu 24.04 | **221 passed, 0 skipped** em 40,65 s |
| Pai (`.claude`): `pytest -q -rs .claude/skills/analise-resultados/scripts/test_agregar_runs.py` | WSL Ubuntu 24.04 | **221 passed, 0 skipped** em 40,64 s |
| Pai (`scripts`): `pytest -q -rs scripts` | WSL Ubuntu 24.04 | **7 passed** em 0,70 s |
| Espelhos: `python3 .zcode/sync-claude.py --check` + comparação byte a byte dos 4 arquivos alterados | WSL Ubuntu 24.04 + Python | **`sem drift`**, `rc=0`; os 4 arquivos alterados são idênticos byte a byte entre `.zcode` e `.claude` |
| Validador nos dados reais: `agregar_runs.py npl-drone-tracking/runs/c02_deslizamento --validar --protocolo c02` (nos dois espelhos, normalizado para LF) | Windows Python | **`rc=0`**, **2509 bytes**, SHA-256 `8a3d1325c52f8f60fd2fcef9e89250081144b29c2730e2950754a24cbcda44d3` (idêntico nos dois espelhos) |

---

## O que NÃO foi verificado

1. **Execução real de Isaac Sim, PX4 SITL, MAVROS, `v2_run_recorder`, `v2_baseline.sh` e `campanha.sh`/`lancar.sh` em voo** (conforme regra desta revisão): trajetória física a 3/6/9 m, duração real de 24 pontos, comportamento de `goto_position`/pouso a 9 m, disparo real de `esperar_desarme` contra `/mavros/state` e recuperação real após queda/interrupção do simulador permanecem não verificados em voo.
2. **Execução real de `scripts/repontuar_projecao.py` sobre runs pós-emenda gravadas** (não existem runs pós-emenda em disco): o diagnóstico do Achado 2 foi verificado por inspeção direta do código (`LogsIsaac`, `_calibracao_da_run`, `resumir`, `gtm.cena_hash`) e dos 12 pares `isaac_seed*.log`/`sim_seed*.yaml` históricos presentes na máquina da campanha.
3. **Testes dependentes de `pxr` (USD / Isaac Sim Python):** os 3 casos pulados em `tests/test_scenario_people.py:538,738,756` não rodam no Python do WSL.
4. **Retomada após falha de permissão por ACL do Windows (NTFS):** no Git Bash, `chmod 555` não restringe gravação no diretório; a falha limpa de `preparar_log_isaac` (`rc=1`) foi reproduzida no WSL (POSIX), não via ACL NTFS.
