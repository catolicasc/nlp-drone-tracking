# Parecer de revisão de código — Issue #130, Rodadas 3 e 4 (Emenda 2)

**Data:** 2026-12-05  
**Revisor:** Antigravity (`gemini-4-neon`), atuando por **contingência da #43** (após duas falhas consecutivas do revisor titular por limite de uso do provedor; regra "quem escreve não revisa" respeitada). Parecer anterior relido: `npl-drone-tracking/reviews/antigravity-emenda2-130-rodada2-2026-12-05.md` (`875d034`).  
**Artefatos revisados:**
- `npl-drone-tracking`: branch `origin/exec/sonnet-emenda2-baseline-130`, `b946477` → `4bf9593` → `495fe0f` → **`53a6452`**
- Repositório pai (agregador): branch `origin/t3/baseline-grid-exploratory-rescore`, `967129f` → `88eee55` → **`f2adfdb`**
- Contexto lido: issues [#130](https://github.com/catolicasc/npl-drone-mestrado/issues/130) (todos os comentários, incluindo rodadas 3 e 4) e [#129](https://github.com/catolicasc/npl-drone-mestrado/issues/129).

---

## Veredito explícito

**REPROVAR para merge e campanha (devolver para rodada 5 cirúrgica antes de ligar a GPU).**

O quadro é muito diferente da rodada 2 — e bem mais próximo do merge:

- **Todas as portas de integridade, identidade, duplicata, bloqueio de exportação e validação da grade das rodadas 3 e 4 estão APROVADAS (zero bloqueantes de falsificação ou escape).** Nenhuma porta fechada na rodada 2 ressuscita via CLI; os 12 clones reprovam por múltiplas portas independentes e o bloqueio de exportação (`analise_bloqueada_c02`) é real.
- **O caminho nominal de coleta (decolagem bem-sucedida e ≥ 1 ponto percorrido, inclusive corte por 600 s no laço ou no pouso) produz dado 100 % utilizável**, provado ponta a ponta passando `BaselineVarredura` → `RunRecorderCore` → disco → `agregar_runs.py` + `reconstruir_manifest.py` para 12 seeds sobre os 74 manifests reais (`86 execucoes validas, 0 problemas`, `validacao: OK`, `H1a`–`S7` idênticas byte a byte, `H3e2` e `grade_pontos_percorridos` no stdout e nos CSVs).
- **Por que reprovar antes de ligar a GPU (2 achados Graves no contrato de produção da própria rodada 4):** quando exercitamos o **caminho real de produção nos cenários de falha** que motivaram a Escolha 1 da rodada 4 (decolagem falhada e queda/kill sem `finished`), **o validador real reprova o que o gravador real escreve**, e num deles o `--retomar` pula a seed:
  1. **Achado 1 (Grave — NÃO espera o pós-campanha):** em `scripts/baseline_varredura.py:329–333`, a falha de decolagem envia `finished` com `grade_pontos_percorridos: 0` **sem `"infra"`**, fazendo `run_manifest.build_manifest` gravar **`valida: true`** (`motivo_invalida: ""`, `termino: "falha_decolagem"`, `pontos_percorridos: 0`) — contradizendo diretamente `diario.md:187` e a fixture sintética `valida=False` em `test_agregar_runs.py:3371–3377`. Se uma única seed falhar a decolagem durante as 3 h de GPU, `campanha.sh --retomar` **pula a seed** (vê `valida=true` + `grade_completa`), `agregar_runs --protocolo c02` **bloqueia a exportação da campanha inteira (`rc=1`, `BLOQUEADA`)** por `pontos_percorridos=0 numa run valida`, e `reconstruir_manifest.py` **não consegue consertar depois** porque `status.log` não tem `"infra"` — forçando apagar ou editar o manifest à mão. O mesmo ocorre se `timeout_tempo` ou `bateria`/`abort` disparar antes do 1º ponto.
  2. **Achado 2 (Grave — pode tecnicamente esperar o pós-campanha para a coleta na GPU, mas NÃO para exportar uma campanha com queda sem `finished`; recomenda-se fechar junto na rodada 5):** numa queda brusca / kill / `timeout 1800` sem `finished`, `RunRecorderCore.shutdown()` grava `valida: false` + `vlm.telemetria_ausente: true` + `vlm.chamadas: null`; `_validar_grade_c02` aceita, mas `_validar_sem_vlm_c02` (`agregar_runs.py:891–896`) **não isenta `valida: false`** e em `--protocolo c02` (estrito, obrigatório para gerar `plano_c02.csv`) emite 2 problemas que acionam `analise_bloqueada_c02` (`rc=1`, `BLOQUEADA`). A garantia que justificou a Escolha 1 ("não obrigar a apagar evidência de run inválida para conseguir exportar") **continua quebrada** para qualquer `varredura_fixa` morta sem `finished`.

Os dois ajustes são cirúrgicos (~2 linhas de produção em cada repo + 2 testes ponta a ponta sem forjar `valida=False`), não reabrem nenhuma porta fechada e evitam descobrir bloqueio de exportação ou seed pulada depois de 3 h de GPU.

### Separação do que precisa entrar antes da GPU vs. o que espera o pós-campanha

| Item | Severidade | Espera o pós-campanha? | Ação |
|---|---|---|---|
| **Achado 1:** Falha de decolagem em `baseline_varredura.py:331` grava `valida: true` + `pontos_percorridos: 0`, fazendo `--retomar` pular a seed e `--protocolo c02` bloquear exportação | **Grave** | **Não** (afeta o `status.log`/`manifest.json` gravado na GPU e a retomada automática) | Fechar na rodada 5: marcar `"infra"` na falha de decolagem (e alinhar 0 pontos pré-ponto-1) + teste real `BaselineVarredura` → `build_manifest` → `agregar_runs` |
| **Achado 2:** Queda/kill/`timeout 1800` sem `finished` (`RunRecorderCore.shutdown()`) grava `valida: false` + `vlm.telemetria_ausente: true`, que `_validar_sem_vlm_c02` bloqueia em `--protocolo c02` | **Grave** | **Sim** para a coleta na GPU (offline; não corrompe dados nem `--retomar`); **Não** para exportar campanha com queda | Fechar junto na rodada 5 em `_validar_sem_vlm_c02` (em `valida is False`, ausência de telemetria/contadores não reprova; **evidência positiva de uso do VLM segue reprovando sempre**) |
| **Achado 3:** Ausência de teste cruzado amarrando `GRADE_PROTOCOLO_C02` / `CAMPO_BASELINE_GRADE` aos defaults de `baseline_varredura.py` e `run_manifest.py` | **Menor** | **Sim** (issue de acompanhamento) | Espelhar o padrão de `tests/test_run_manifest.py:905` |
| **Achado 4:** `_validar_baseline_grade` aceita `alturas_m` com duplicatas (`[3.0, 3.0, 6.0, 9.0]`) em campanhas fora da c02 | **Menor** | **Sim** (na c02 já reprova por `GRADE_PROTOCOLO_C02`) | Exigir `len(set(alt)) == len(alt)` em `_validar_baseline_grade` |
| **Achado 5:** `_validar_grade_c02` aceita `baseline_grade` válido (`24/24`) ou `null` injetado numa das 12 `varredura_fixa` pré-emenda | **Menor** | **Sim** (não toca `plano_c02`/`grade_e2`, só `runs.csv`/`resumo.csv` sob `varredura_fixa`) | Opcional: recusar `CAMPO_BASELINE_GRADE in am` nas 12 pré-emenda |
| **Observações residuais** (`mission_id` com espaço nas pontas, `validar_protocolo_c02(..., nome_dir=None)`, `yolo_only` forjado à mão com `vlm.chamadas == 0`, `not j.get("valida")` em `tem_run_valida`, comentário em `campanha.sh:22`, acoplamento privado em `test_condicao_com_agente_nao_ganha_baseline_grade`) | **Observação** | **Sim** | Higiene em acompanhamento |
| **Pendências já deferidas da rodada 3** (`repontuar_projecao.py`: `cena_hash` x `sensors.camera`, `resumir()` separando pré/pós-emenda, 13 runs sem boot casável; `lancar.sh` truncando `driver.out`) | Já registradas | **Sim** (já com trava ativa no `repontuar_projecao.py`) | Pós-campanha |

---

## Prioridade 1 — Ataque ao portão da grade, interação com identidade e caminho de produção

### 1.1 Achado 1 — **Grave:** falha de decolagem grava `valida: true` com `pontos_percorridos: 0` (contradiz `diario.md` e trava `--retomar` e `--protocolo c02`)

**Arquivos e linhas:**
- `npl-drone-tracking/scripts/baseline_varredura.py:329–333` (`run`, ramo `if not tk.get("ok"):`)
- `npl-drone-tracking/ros2_ws/src/v2_vlm_drone/v2_vlm_drone/run_manifest.py:510–511, 824–854` (`_termino`, `_motivos_de_invalidez`)
- `.zcode/skills/analise-resultados/scripts/agregar_runs.py:783, 798–800, 2480–2488` (espelho `.claude` idêntico)
- `npl-drone-tracking/scripts/win/campanha.sh:104–110` (`tem_run_valida`)
- `npl-drone-tracking/runs/c02_deslizamento/diario.md:187` e `.zcode/skills/analise-resultados/scripts/test_agregar_runs.py:3371–3379` (premissa falsa documentada/forjada no teste)
- `npl-drone-tracking/tests/test_baseline_emenda2.py:251–257` (não confere `manifest["valida"]` nem chama `agregar_runs`)

**Reprodução ponta a ponta (código real da rodada 4):**
Executando `BaselineVarredura.run()` com `FakeTools(respostas={"takeoff": {"ok": False, "error": "sem OFFBOARD"}})` → `run_manifest.build_manifest(...)` → gravado em `run_201_1/manifest.json` junto dos 74 manifests reais da c02:
1. O manifest real produzido traz:
   - `valida = True`, `motivo_invalida = ""`, `resultado.termino = "falha_decolagem"`
   - `config.amostragem.baseline_regra_parada = "grade_completa"`
   - `config.amostragem.baseline_grade = {'alturas_m': [3.0, 6.0, 9.0], 'yaw_step_deg': 45.0, 'pontos': 24, 'pontos_percorridos': 0}`
2. **`agregar_runs.py <camp> --protocolo c02 --csv --saida <out>`** sai com **`rc=1`**, imprime:
   - `! run_201_1: c02: config.amostragem.baseline_grade.pontos_percorridos=0 numa run valida: uma varredura valida percorre ao menos um ponto (sem nenhum, a missao nao rodou: invalidar e re-executar)`
   - `analise/exportacao BLOQUEADA: 1 problema(s) de validacao numa campanha da c02 ... nenhum arquivo foi escrito` (`out` não é criado).
3. **`campanha.sh --retomar` (`tem_run_valida`)** consulta `run_201_1/manifest.json` para `(seed=1, cond='varredura_fixa', regra='grade_completa')`, encontra `valida == True` e `baseline_regra_parada == 'grade_completa'`, e **devolve `0` (pula a seed 1 como se já estivesse concluída)**.
4. Mesmo re-executando a seed 1 sem `--retomar`, `run_201_1/manifest.json` segue `valida=true` em disco (e `reconstruir_manifest.py` o mantém `valida=true`, pois `status.log` não contém `"infra"` no `finished`), mantendo a exportação bloqueada tanto por `pontos_percorridos=0 numa run valida` quanto por `duplicatas_validas_c02`.

**Mesma classe em outros dois cortes antes do 1º ponto (também reproduzidos):**
- `TIMEOUT_BEFORE_PT1` (`voo_ok()` vencendo por `"tempo"` antes de concluir o ponto 1, com `land ok=True`): gera `valida=True, termino='timeout_tempo', pontos_percorridos=0` → reprovado pelo mesmo motivo.
- `SAFETY_NON_INFRA_BEFORE_PT1` (`voo_ok()` retornando categoria `"bateria"` ou `"abort"`, `ros_tools.py:_safety_status`, antes do ponto 1): gera `valida=True, termino='land_seguranca', pontos_percorridos=0` → reprovado pelo mesmo motivo.
- Apenas um aborto explícito com categoria `"infra"` (reproduzido com `set_yaw` falhando no ponto 1) gera `valida=False, motivo='infra: set_yaw recusado/falhou: ...', pontos_percorridos=0` e passa limpo (`val_c02=[]`).

**Por que escapou aos testes da rodada 4:** `test_baseline_emenda2.py:251–257` conferiu apenas `_grade_do_manifest(node) == {**GRADE_24, "pontos_percorridos": 0}` sem checar `manifest["valida"]` nem validar no `agregar_runs`; no outro lado, `test_agregar_runs.py:3376` setou manualmente `r.update(valida=False, motivo_invalida="infra: decolagem falhou")`, assumindo um comportamento que `baseline_varredura.py:331` não implementa. Note que no próprio `baseline_varredura.py`, todas as demais falhas de infraestrutura (`goto_position` L354, `set_yaw` L362, percepção L374, `land` L389) já chamam `_abortar(..., "infra", ...)` e gravam `"infra"` no `finished` — só a falha de decolagem (L331) ficou fora.

---

### 1.2 Achado 2 — **Grave:** queda brusca / `timeout 1800` sem `finished` gera `valida: false` + `vlm.telemetria_ausente: true`, que `_validar_sem_vlm_c02` bloqueia em `--protocolo c02`

**Arquivos e linhas:**
- `.zcode/skills/analise-resultados/scripts/agregar_runs.py:878–899` (`_validar_sem_vlm_c02`), `L983–984` (`nao_verificavel`), `L1023–1025`, `L2480–2488` (`analise_bloqueada_c02`) (espelho `.claude` idêntico)
- `npl-drone-tracking/ros2_ws/src/v2_vlm_drone/v2_vlm_drone/run_recorder_core.py` (`shutdown` → `_encerrar_sintetico`)
- `npl-drone-tracking/scripts/baseline_varredura.py:253–258` (`_finish` publica `mission_stats` e `finished` juntos no fim)

**Reprodução ponta a ponta (via `RunRecorderCore.shutdown()` real):**
1. Abrimos uma run pós-emenda `varredura_fixa` no `RunRecorderCore` real (`started` com `baseline_regra_parada="grade_completa"` e `baseline_grade={alturas_m:[3,6,9], yaw_step_deg:45, pontos:24}` + `tool_result(takeoff, ok=true)`), e invocamos `core.shutdown()` simulando `timeout 1800`, `kill` ou crash antes de `_finish()`.
2. O manifest gravado em disco (`run_087_1/manifest.json`) contém:
   - `valida = False`, `motivo_invalida = "recorder encerrado antes de finished; sequencia: sem mission_stats (telemetria de VLM/setpoints ausente)"`
   - `config.amostragem.baseline_grade = {'alturas_m': [3.0, 6.0, 9.0], 'yaw_step_deg': 45.0, 'pontos': 24}` (**sem `pontos_percorridos`** — confirmado que o gravador **nunca inventa 0**)
   - `vlm.telemetria_ausente = True`, `vlm.chamadas = None`, `vlm.chamadas_planejamento = None`, `vlm.chamadas_visao = None`
3. Rodando `agregar_runs.py` sobre a campanha (74 reais + 12 pós-emenda válidas + `run_087_1`):
   - `--validar` (modo perfil): **`rc=0`** (`validacao: OK`, só avisos fortes).
   - `--validar --protocolo c02`: **`rc=1`** (`validacao: FALHOU`), com **2 problemas em `_validar_sem_vlm_c02`**:
     - `run_087_1: c02: vlm.telemetria_ausente=true numa varredura_fixa (sem mission_stats: nao e verificavel que a baseline nao chamou o VLM)`
     - `run_087_1: c02: vlm.chamadas, vlm.chamadas_planejamento, vlm.chamadas_visao ausente, nulo ou malformado (esperado inteiro >= 0) numa varredura_fixa: contador nao verificavel ...`
   - `--protocolo c02 --csv --saida <out>` (único modo que gera o plano pré-registrado `plano_c02.csv`): **`rc=1`**, **`analise/exportacao BLOQUEADA: 2 problema(s) de validacao`**, nenhum arquivo escrito.

**Avaliação:** `_validar_grade_c02` funcionou exatamente como projetado (`0` problemas de grade em `run_087_1`), mas `_validar_sem_vlm_c02` (da #122) não isenta `valida: false` de ausência de telemetria (`mission_stats`), anulando na prática a proteção que motivou a Escolha 1 quando a baseline cai sem `finished`. Na correção, basta que `valida is False` em `_validar_sem_vlm_c02` trate telemetria/contadores ausentes como aviso (não problema), **mantendo a reprovação incondicional caso haja qualquer evidência positiva de uso do VLM** (`usos` não vazio). (Nas 26 inválidas atuais da c02 isso não apareceu porque todas eram braços com agente que terminaram via `event="error"` após publicar `mission_stats`.)

---

### 1.3 Matriz de ataques ao portão da grade (`_validar_baseline_grade` e `_validar_grade_c02`)

Todos os casos foram executados diretamente contra `f2adfdb` (`validar_aditivos` + `validar_protocolo_c02`, nos modos `--protocolo c02` e perfil `None`):

| Ataque | `validar_aditivos` | c02 (`--protocolo c02` / perfil) | Situação |
|---|---|---|---|
| Grade coerente fora do protocolo (`[3,6]` 16 pts; `[3,6,9,12]` × 60° = 24 pts; `[300,600,900]` cm; `yaw=90°` 12 pts; `yaw=30°` 36 pts) | 0 | **Reprovado** (`difere da grade do protocolo`) | **Fechado na c02** |
| `alturas_m` fora de ordem (`[9,6,3]`, `[3,9,6]`) | 0 | **Reprovado** (`difere da grade do protocolo`) | **Fechado na c02** |
| `alturas_m` com duplicatas (`[3,3,6,9]`, `pontos=24`) ou quase-duplicata (`[3.0, 3.0000001]`, `pontos=16`) | **0 (passa!)** | **Reprovado na c02** (`difere da grade do protocolo`) | **Achado 4 (Menor)** fora da c02 |
| `alturas_m` como string (`["3.0","6.0","9.0"]`, `"3,6,9"`), com `bool`, `NaN`, `Inf`, negativo ou `[]` (mesmo com `pontos=24`) | **Reprovado** | **Reprovado** | **Fechado** |
| `yaw_step_deg` que não divide 360 (`110` com 12 pts; `50` com 24 pts) | 0 (coerente com `grade_varredura`) | **Reprovado** (`difere da grade do protocolo`) | **Fechado na c02** |
| `yaw_step_deg` `bool`, `NaN`, `0`, `"45"` | **Reprovado** | **Reprovado** | **Fechado** |
| `pontos` `24.0`, `"24"`, `0`, `True` | **Reprovado** | **Reprovado** | **Fechado** |
| `pontos_percorridos` `0` (run válida), `-1`, `25`, `1000`, `24.0`, `1.5`, `-0.0`, `"24"`, `True`, `False`, `[24]`, `None`, ausente, `10**400` | **Reprovado** (exceto `0`/ausente, barrados na c02) | **Reprovado** | **Fechado** |
| `baseline_grade` em `hibrido`, `yolo_only` ou `vlm_only` (válido, inválido, `null`, inclusive com `valida: false`) | 0 (se válido) | **Reprovado** (`a grade e so da varredura_fixa`) | **Fechado** |
| `baseline_grade` válido (`24/24`) ou `null` injetado numa das 12 `varredura_fixa` pré-emenda (`run_001_1`) | 0 | **0 (passa!)** | **Achado 5 (Menor)** |
| `baseline_grade` inválido (`0`, ausente `pontos_percorridos`, `25`, `[3,6]`) numa das 12 pré-emenda | 0 ou 1 | **Reprovado** | **Fechado** |
| `valida: false` pós-emenda com `pontos_percorridos` `-1`, `25`, `0.0`, `False` ou grade `[3,6]` | **Reprovado** (exceto `[3,6]`, barrado na c02) | **Reprovado** | **Fechado** |
| Inteiros `[3, 6, 9]` / `45` e chave extra desconhecida em `baseline_grade` | 0 | 0 (aditivo; em JSON/Python `3 == 3.0`) | Observação |

#### Achado 4 — **Menor:** `_validar_baseline_grade` aceita `alturas_m` com duplicatas fora da c02
- **Arquivo e linha:** `.zcode/skills/analise-resultados/scripts/agregar_runs.py:462` (espelho `.claude` idêntico).
- **Detalhe:** `pontos != len(set(alt)) * _passos_de_yaw(passo)` aceita `alturas_m=[3.0, 3.0, 6.0, 9.0]` com `pontos=24` em campanhas que não rodam `_validar_grade_c02`, embora `baseline.descricao_grade` (`baseline.py:109`) nunca emita duplicatas (`dict.fromkeys`). Na c02 não passa porque `declarada != GRADE_PROTOCOLO_C02` barra.

#### Achado 5 — **Menor:** `_validar_grade_c02` permite injetar `baseline_grade` válido (`24/24`) ou `null` nas 12 pré-emenda
- **Arquivo e linhas:** `.zcode/skills/analise-resultados/scripts/agregar_runs.py:765–766, 784–800`.
- **Detalhe:** nas 12 pré-emenda (`exigir=False`), o campo é dispensado, mas se alguém injetar `baseline_grade` coerente (`24/24`) em `run_001_1`, o validador aceita (`0 problemas`), fazendo `runs.csv` e `resumo.csv` passarem a reportar `grade_pontos_percorridos` sob `varredura_fixa` (pré-emenda), embora a run histórica tenha parado no passo 1. `plano_c02` e `grade_e2` não são afetados (filtram `COND_E2_C02`).

### 1.4 Interação com a identidade da rodada 3 e demais comportamentos do caminho de produção

- **Dá para usar `baseline_grade` para ressuscitar alguma porta fechada na rodada 2?** **Não.** Confirmado via CLI e funções do `agregar_runs.py`: clones com `run`/`mission_id` da lista fechada + `baseline_grade(24)` seguem reprovando por `run != diretorio`, `identidade RESERVADA` e `mission_id repetido`; sobrescrita de `run_001_1/` como pós-emenda com `baseline_grade(24)` segue reprovando por `identidade RESERVADA`; duplicata válida com identidade própria (inclusive com `backend_trocado=true` ou `seed="1"`) reprova no estrito, no modo perfil e bloqueia a exportação (`rc=1`, `BLOQUEADA`).
- **Observações residuais (não ressuscitam as portas da rodada 2 via CLI):**
  1. `mission_id` com espaço nas pontas (`"01baa8d9c18c "`) passa em `mid.strip()` mas escapa de `mid in MISSION_IDS_PRE_EMENDA_C02` e `ids_c02` (`agregar_runs.py:839–842, 1066–1067`) — equivalente a editar um dígito para forjar novo ID (dentro do limite declarado de procedência), fácil de fechar com `mid != mid.strip()`.
  2. Chamada direta à API Python `validar_protocolo_c02(j, "c02", nome_dir=None)` pula `_validar_identidade_c02` inteira (`L994–995`); via `carregar`/CLI `d.name` é sempre passado.
  3. Um manifest de `yolo_only` **forjado à mão** (com `run=diretorio` e `mission_id` novo, substituindo `run_023_6`) ainda passa com `vlm.chamadas == 0` e `modelos_usados == []` (`_validar_vlm_c02` não exige ≥ 1 chamada ao VLM em run válida de braço com agente) — dentro do limite declarado de procedência.
- **Run válida cujo `finished` chegue incompleto (sem `grade_pontos_percorridos`):** reproduzido via `BaselineVarredura` → `build_manifest` → `agregar_runs`. O gravador (`run_manifest.py:545–551`) **não inventa `0`** e grava `baseline_grade = {'alturas_m': [3.0, 6.0, 9.0], 'yaw_step_deg': 45.0, 'pontos': 24}` sem `pontos_percorridos`; o validador **reprova alto** (`pontos_percorridos ausente numa run valida`, `rc=1`, nos modos `--protocolo c02` e perfil) e bloqueia a exportação. **Correto.**
- **Exceção não tratada em `BaselineVarredura.main()` (`baseline_varredura.py:452–453`):** grava `valida=True, termino='erro'` sem `pontos_percorridos`; o validador reprova pelas duas portas (`resultado.termino='erro' com valida=true` e `pontos_percorridos ausente numa run valida`). **Correto.**

---

## Prioridade 2 — Avaliação das duas escolhas do executor

### Escolha 1: run `valida: false` não travada por campo ausente ou zero (só por valor incoerente)
- **Concordo com o princípio:** bloquear a exportação por ausência ou zero em run `valida: false` (que já é excluída de `resumo.csv`, `plano_c02.csv` e `resumo_grade_baseline`) realmente criaria o incentivo errado de apagar evidência de run inválida para conseguir exportar.
- **Porém, a implementação atual não cumpre a própria justificativa nos dois casos concretos citados pelo executor:**
  - na **decolagem falhada**, a run real sai `valida: true` (Achado 1), então a exceção nem se aplica;
  - na **queda sem `finished`**, a run real sai `valida: false` + `vlm.telemetria_ausente: true`, e `_validar_sem_vlm_c02` bloqueia a exportação `--protocolo c02` mesmo com `_validar_grade_c02` liberando (Achado 2).
- Uma vez corrigidos os Achados 1 e 2 na rodada 5, a escolha passa a funcionar coerentemente de ponta a ponta.

### Escolha 2: grade pinada ao protocolo (`GRADE_PROTOCOLO_C02`) sem teste cruzado
- **Concordo em pinar a grade ao protocolo** (`{"alturas_m": [3.0, 6.0, 9.0], "yaw_step_deg": 45.0, "pontos": 24}`): como demonstrado na matriz da §1.3, sem pinar, grades internamente coerentes mas alheias ao §2 (`[3,6]` 16 pts, `[300,600,900]` cm, `yaw=90°`) passariam na c02.
- **Achado 3 — Menor (NÃO bloqueante; pode virar issue de acompanhamento):** a falta de teste cruzado amarrando `GRADE_PROTOCOLO_C02` e `CAMPO_BASELINE_GRADE` aos defaults de `baseline_varredura.criar_parser()` e a `run_manifest.CAMPO_BASELINE_GRADE` **não bloqueia merge nem campanha**, porque a grade da c02 é congelada no §2 e verificamos diretamente que os valores batem hoje (`[3.0, 6.0, 9.0]`, `45.0`, `24`). Como o projeto já mantém esse exato padrão em `npl-drone-tracking/tests/test_run_manifest.py:905` (`test_agregador_espelha_os_vocabularios_do_escritor`), basta abrir uma issue de acompanhamento (ou incluir na rodada 5 por ser trivial).

---

## Prioridade 3 — A campanha produzirá dado utilizável? (Coerência ponta a ponta)

### 3.1 Tabela de nomes e tipos exatos entre escritor e validador/agregador

| Etapa / Campo | Escritor (`npl-drone-tracking`) | Validador / Agregador (pai) | Coerência |
|---|---|---|---|
| Chave no manifest | `run_manifest.CAMPO_BASELINE_GRADE = "baseline_grade"` em `config.amostragem` (`run_manifest.py:524,545–551`) | `agregar_runs.CAMPO_BASELINE_GRADE = "baseline_grade"` (`agregar_runs.py:151,430,781`) | **Exata** |
| Grade declarada | `baseline.descricao_grade(grade, yaw_step)` → `{"alturas_m": [3.0, 6.0, 9.0], "yaw_step_deg": 45.0, "pontos": 24}` (`baseline.py:109`; defaults em `baseline_varredura.py:414–415`) | `GRADE_PROTOCOLO_C02 = {"alturas_m": [3.0, 6.0, 9.0], "yaw_step_deg": 45.0, "pontos": 24}` (`agregar_runs.py:152,791–792`) | **Exata** |
| Pontos percorridos | `finished["grade_pontos_percorridos"]` (`int`) → `config.amostragem.baseline_grade["pontos_percorridos"]` (`run_manifest.py:549–550`) | `METRICAS_GRADE["grade_pontos_percorridos"] = (("config","amostragem","baseline_grade","pontos_percorridos"), "pontos", False)`; `_inteiro(perc)` (`agregar_runs.py:99,466,794–800`) | **Exata** |
| Regra de parada | `started.amostragem.baseline_regra_parada = "grade_completa"` (`baseline_varredura.py:312`, `ambiente.env:49`) | `REGRA_PARADA_GRADE_COMPLETA = "grade_completa"` (`agregar_runs.py:129,751`) | **Exata** |
| Identidade e data | `run = run_dir.name`, `mission_id = uuid4().hex[:12]`, `seed = int(seed)`, `inicio = iso_local(t0_wall)` (`-03:00` no WSL) | `run == nome_dir`, `mission_id` texto não vazio único, `seed` int, `_instante_absoluto(inicio) >= 2026-12-05T00:00:00-03:00` | **Exata** |
| Reconstrução | `scripts/reconstruir_manifest.py` passa `antigo["config"]` + `status.log` para `build_manifest` | `baseline_grade` preservado idêntico (testado em `run_075_1` 24/24 e `run_086_12` 17/24) | **Exata** |
| **Falha de decolagem** | `baseline_varredura.py:331` + `run_manifest.py` → **`valida: True`**, `termino: "falha_decolagem"`, `pontos_percorridos: 0` | `_validar_grade_c02:798` exige **`valida: False`** para `pontos_percorridos == 0`; `campanha.sh:104` pula a seed | **DIVERGÊNCIA (Achado 1)** |
| **Crash / kill sem `finished`** | `RunRecorderCore.shutdown()` → `valida: False`, `baseline_grade` sem `pontos_percorridos`, **`vlm.telemetria_ausente: True`, `chamadas: None`** | `_validar_grade_c02` aceita, mas **`_validar_sem_vlm_c02:891–896` reprova** sob `--protocolo c02` | **DIVERGÊNCIA (Achado 2)** |

### 3.2 Prova ponta a ponta no caminho nominal (12 seeds reais via `RunRecorderCore`)

Simulamos 12 missões completas passando `BaselineVarredura.run()` (11 completas 24/24 + seed 12 com corte por tempo em 17/24) pelo **`RunRecorderCore` real** gravando `run_075_1`..`run_086_12` sobre cópia dos 74 manifests reais da c02:
- `agregar_runs.py <camp> --validar --protocolo c02`: **`rc=0`**, `86 execucoes validas, 0 problemas`, `validacao: OK` (idem em `--validar` sem a flag).
- `agregar_runs.py <camp> --protocolo c02 --csv --latex --saida <out>`: **`rc=0`**:
  - `plano_c02.csv`: as 11 linhas originais (`H1a`, `H1b`, `H2`, `H3`, `S1`–`S7`) saíram **idênticas byte a byte** à referência de 74 runs; apenas a 12ª linha `H3e2,confirmatoria_emenda2,...,12,...,1` entrou.
  - `resumo.csv`: ganhou a linha `varredura_fixa[emenda2],...,grade_pontos_percorridos,12,23.4167,2.0207,24.0000,...,pontos,...`.
  - `runs.csv`: ganhou a coluna `grade_pontos_percorridos` com `24` nas 11 completas, `17` na `run_086_12` e vazio nas demais condições.
  - `stdout`: bloco próprio da família `k=1` e `grade da baseline pos-Emenda 2: 12 run(s) valida(s) / pontos percorridos/24: min 17, mediana 24.0, max 24; grade completa em 11 de 12 run(s) com o campo / por missao: run_075_1=24, ..., run_086_12=17`.
- `reconstruir_manifest.reconstruir()` em `run_075_1` e `run_086_12`: preservou `baseline_grade` idêntico (`24` e `17`).

**Conclusão da Prioridade 3:** no caminho nominal (sem falha de decolagem nem queda sem `finished`), a campanha produz dado 100 % utilizável. Nos dois caminhos de falha operacional (Achados 1 e 2), há divergência real entre escritor e validador/driver — razão do pedido de rodada 5 cirúrgica antes da GPU.

---

## Prioridade 4 — Verificação dos resíduos

1. **As 13 runs sem boot casável (`protocolo.md` item (xvi) e `diario.md` rodada 4) — APROVADO (honesto e suficiente):**
   - Verificado diretamente nos 74 manifests reais e nos 12 `logs/isaac_seed*.log` de `C:\projs\msc\npl-drone-mestrado\npl-drone-tracking\runs\c02_deslizamento`:
     - **48 runs válidas**, **46 confirmações** (`hibrido`: 12, `varredura_fixa`: 12, `yolo_only`: 12, `vlm_only`: 10), **46/46 (100 %)** pontuadas por `criterio_classe = "instancia"` e **0** por `"projecao"`.
     - `LogsIsaac.config()` (`scripts/repontuar_projecao.py:345–371`) casa **35** das 48 válidas e recusa exatamente as **13** declaradas no `protocolo.md` item (xv): `run_013_4`, `run_014_4`, `run_015_4`, `run_019_5`, `run_021_6`, `run_023_6`, `run_025_7`, `run_031_8`, `run_035_9`, `run_036_10`, `run_043_11`, `run_047_12`, `run_063_10` (9 `varredura_fixa`, 2 `vlm_only`, 1 `hibrido`, 1 `yolo_only`).
   - O texto no item (xvi) e no `diario.md` é honesto, completo e proporcional: não esconde a lacuna, explica o truncamento do driver anterior, demonstra que SR/FP/TTD não são tocados, recusa validação substituta pelo `sim_seed<S>.yaml` e mantém a trava do `repontuar_projecao.py` ativa.

2. **`save_search_evidence` (`evidence.py:103–136`) — APROVADO:**
   - `diretorio_novo_da_evidencia` usa `run_dir.mkdir()` (`exist_ok=False`) atômico com sufixos `search_<stamp>`, `search_<stamp>_2`, …, capturando apenas `FileExistsError` (sem mascarar erro de permissão). Coberto por `tests/test_evidencia_colisao_130.py` (5 testes, incluindo 24 confirmações no mesmo segundo e 16 threads concorrentes).

3. **`criar_arquivo_novo` (`scripts/lib/isaac_boot.sh:43–64`, `scripts/win/campanha.sh:123,172–174`) — APROVADO:**
   - `_existe()` (`[ -e "$1" ] || [ -L "$1" ]`) conta symlink quebrado como existente; `( set -C; : > "$cand" )` cria o arquivo atomicamente em subshell sem vazar `noclobber`; retorna `1` imediatamente quando `! _existe "$cand"` (diretório ausente/sem permissão); `cp -n` e `caminho_sem_sobrescrever` saíram do código do driver.
   - Além dos 5 testes no WSL (`tests/test_isaac_boot.py`), este revisor testou `criar_arquivo_novo` **diretamente no Windows Git Bash** (`C:\Program Files\Git\bin\bash.exe`): 12 lançamentos concorrentes no mesmo segundo geraram 12 arquivos distintos (`count=12, uniq=12`), preservaram `isaac_seed1.log` intacto (`orig=boot pre-emenda`) e devolveram `rc=1` para diretório inexistente.
   - *Observação cosmética:* o comentário de cabeçalho em `scripts/win/campanha.sh:22` ainda menciona `caminho_sem_sobrescrever` em vez de `criar_arquivo_novo`.

4. **`tem_run_valida` (`scripts/win/campanha.sh:89–113`) — APROVADO (com observação menor e ressalva do Achado 1):**
   - `s = j.get("seed")` e `if isinstance(s, bool) or not isinstance(s, int): continue` estão dentro do `try/except`, protegendo também contra JSON não-objeto (`[1, 2]`, `null`).
   - *Observação menor:* a linha 104 usa `not j.get("valida")`, que trataria uma string não-vazia (`"false"`) em manifest corrompido como verdadeira; `j.get("valida") is not True` seria mais estrito. E, pelo Achado 1, uma falha de decolagem produz `valida=True` legítimo, enganando `tem_run_valida`.

5. **Mudança no teste `test_reproducao_do_orquestrador_nos_dados_reais_reprova_e_nao_move_h3_nem_h2` (`test_agregar_runs.py:2502–2529`) — APROVADO:**
   - Confirmado: **não houve perda de cobertura — houve correção do bug da rodada 2**. O teste continua validando a exportação íntegra de referência (`plano_ref`, `n_ref["varredura_fixa"] == 12`) e a invariância de `H3` (`n_pares=12, p_holm=0.0009667431`) e `H2` (`n_pares=12, p_holm=0.00390625`) via `ar.carregar` + `ar.plano_c02`, mas agora exige que a CLI de exportação diante das duas cópias reprovadas saia `rc=1` com `"BLOQUEADA"` e sem criar arquivos — com comentário explícito (`L2516–2518`) explicando por que a expectativa mudou.

6. **Limite declarado de procedência — APROVADO:**
   - Declarado nos lugares certos: `runs/c02_deslizamento/protocolo.md` itens (xv) e (xvi), `runs/c02_deslizamento/diario.md` rodadas 3 e 4, e `.zcode`/`.claude/skills/analise-resultados/SKILL.md:78` ("O agregador prova coerência de identidade, não procedência").

---

## Suítes de teste, regressão dos 19 testes novos e integridade dos dados reais

Executadas em checkout isolado no WSL (`/tmp/rev130_r34/pai_r4`, com `53a6452` montado como `npl-drone-tracking`, cópias isoladas de `runs/c01_deslizamento`, `results/c01_deslizamento` e `runs/c02_deslizamento` sem tocar o checkout real):

| Verificação | Ambiente | Resultado |
|---|---|---|
| `npl-drone-tracking` (`53a6452`): `pytest -q -rs tests gui/tests` | WSL Ubuntu 24.04 + ROS Jazzy, Python 3.12.3 | **1749 passed, 3 skipped** em 49,06 s (3 pulados em `tests/test_scenario_people.py:538,738,756` por ausência de `pxr`) |
| `npl-drone-tracking`: `pytest -q tests/test_arquitetura.py` | WSL Ubuntu 24.04 | **2 passed** (`rc=0`) |
| Pai (`f2adfdb`, `.zcode`): `pytest -q -rs .zcode/skills/analise-resultados/scripts/test_agregar_runs.py` | WSL Ubuntu 24.04 | **249 passed, 0 skipped** em 25,41 s |
| Pai (`f2adfdb`, `.claude`): `pytest -q -rs .claude/skills/analise-resultados/scripts/test_agregar_runs.py` | WSL Ubuntu 24.04 | **249 passed, 0 skipped** em 24,80 s |
| Pai (`scripts`): `pytest -q -rs scripts` | WSL Ubuntu 24.04 | **7 passed** em 0,42 s |
| Espelhos: `python3 .zcode/sync-claude.py --check` + `cmp` dos 4 arquivos alterados | WSL Ubuntu 24.04 | **`sem drift`** (`rc=0`); os 4 arquivos são idênticos byte a byte entre `.zcode` e `.claude` |
| Dados reais (`runs/c02_deslizamento` real): `agregar_runs.py --validar --protocolo c02` (ambos os espelhos, LF) | WSL Ubuntu 24.04 | **`rc=0`**, **2509 bytes**, SHA-256 `8a3d1325c52f8f60fd2fcef9e89250081144b29c2730e2950754a24cbcda44d3` |
| Mudanças em `runs/c02_deslizamento` (`git diff --name-only b946477..53a6452`) | Git | **Apenas `protocolo.md` e `diario.md`** (desde `db2b912`: `ambiente.env`, `diario.md`, `protocolo.md`; working tree real limpo) |

### Verificação dos 19 testes novos da rodada 4 contra o código da rodada 3 (`495fe0f` e `88eee55`)

- **Todos os 19 falham (8/8 no tracking, 11/11 no pai)** — confirmado diretamente:
  - **Tracking (8 testes em `tests/test_baseline_emenda2.py`):** 6 falham por comportamento real (`KeyError: 'baseline_grade'`, `AssertionError: None == {...}`, `KeyError: 'grade_pontos'`), e **2** (não apenas 1) falham por **assinatura de função** (`TypeError: _campo_amostragem() takes 2 positional arguments but 3 were given`):
    1. `test_gravador_nao_inventa_pontos_percorridos_sem_finished_e_preserva_a_reconstrucao` (`L265`): **não é teste fraco** — é um teste unitário legítimo de um parâmetro novo com 6 asserções comportamentais fortes (omissão sem `finished`, imutabilidade de `started`, preservação na reconstrução, precedência do `finished`), acompanhado pelos testes ponta a ponta via `_manifest`.
    2. `test_condicao_com_agente_nao_ganha_baseline_grade` (`L281`): **observação de acoplamento** — chama a função privada `_campo_amostragem` diretamente; seria mais resiliente contra refatoração se passasse por `rm.build_manifest(...)` (com `started` de agente + `finished` com `grade_pontos_percorridos`), caso em que também falharia por comportamento se a proteção quebrasse.
  - **Pai (11 testes em `GradeBaselineRodada4_130`):** 10 falham por comportamento real (`AssertionError` / `KeyError` / `IndexError`); 1 (`test_resumo_grade_baseline_conta_so_validas_da_condicao_pos_emenda`, `L3387`) falha por `AttributeError` (`resumo_grade_baseline` não existia na rodada 3), o que é natural para teste unitário de função nova (e o comportamento equivalente ponta a ponta já é testado em `test_plano_traz_a_medida_por_missao_e_em_resumo_so_com_run_pos_emenda` e `test_csv_ganha_a_coluna_e_a_linha_do_resumo_so_com_o_campo`).
  - **Onde realmente houve fraqueza de teste na rodada 4:** em `test_manifest_da_falha_de_decolagem_registra_zero_pontos_nao_ausencia` (`test_baseline_emenda2.py:251–257`) e `test_run_invalida_sem_campo_ou_com_zero_ponto_nao_trava_a_campanha_mas_valor_incoerente_sim` (`test_agregar_runs.py:3370–3380`), que testaram cada lado com premissas desconectadas (sem passar o manifest real de falha de decolagem pelo `agregar_runs`), deixando escapar o **Achado 1**.

---

## Reavaliação do risco residual do driver (sem exercício em voo)

Sob a operação declarada (**um Isaac por vez**, aguardando `armed: false` entre missões):
- **Riscos reduzidos desde a rodada 2:**
  - `criar_arquivo_novo` agora foi validado também no **Windows Git Bash** (12 lançamentos concorrentes no mesmo segundo sem sobrescrever `isaac_seed1.log`);
  - `save_search_evidence` eliminou a colisão de 1 s de parede;
  - `tem_run_valida` não cai mais em manifest com `seed` nula/malformada nem JSON não-objeto.
- **Riscos que permanecem:**
  1. **Achado 1 em falha de decolagem (risco médio-alto até a rodada 5):** se PX4 recusar OFFBOARD em qualquer uma das 12 seeds, o código atual grava `valida: true` + `0/24`, o `--retomar` pula a seed e `--protocolo c02` trava a exportação. **Deve ser fechado antes da GPU.**
  2. **Voo físico inédito da baseline a 6 m e 9 m (risco médio):** nenhuma das 12 baselines históricas subiu acima de 3 m; tempo real de subida/pouso de 9 m, drift acumulado em 24 pontos e estabilidade no PX4/Isaac seguem sem exercício em voo.
  3. **Ambiente Windows Git Bash → `powershell` → `v2_start_sim.ps1` com nome carimbado e build ROS 2 no WSL (risco baixo-médio):** `lancar_em_log` com o caminho carimbado não rodou ao vivo contra o `powershell.exe` real; confirmar antes da campanha que `ros2_ws/install` no WSL reflete `53a6452` (e o commit da rodada 5), incluindo `v2_vlm_drone.baseline.descricao_grade` e `run_manifest._campo_amostragem`.
  4. **Mitigação ao liberar após a rodada 5:** rodar **1 seed de fumaça** (`bash runs/c02_deslizamento/lancar.sh "1"`), conferir preservação dos 12 pares originais em `logs/`, criação do par carimbado, `valida: true`, `baseline_regra_parada == "grade_completa"`, `baseline_grade.pontos_percorridos` e `agregar_runs.py --validar --protocolo c02` em verde antes de disparar as seeds `2..12`.

---

## O que NÃO foi verificado

1. **Execução real de Isaac Sim, PX4 SITL, MAVROS, `v2_run_recorder`, `v2_baseline.sh` e `campanha.sh`/`lancar.sh` em voo** (conforme regra desta revisão): trajetória física a 3/6/9 m, duração real dos 24 pontos, disparo real de `esperar_desarme` contra `/mavros/state` e invocação real `lancar_em_log` → `powershell.exe` → `v2_start_sim.ps1` permanecem não verificados em voo.
2. **Testes dependentes de `pxr` (USD / Isaac Sim Python):** os 3 casos pulados em `tests/test_scenario_people.py:538,738,756`.
3. **Execução de `scripts/repontuar_projecao.py` sobre runs pós-emenda reais gravadas pelo simulador** (inexistentes em disco; a trava `LogsIsaac` foi verificada por testes sintéticos e contra os 12 logs reais das 48 runs válidas da c02).
4. **Symlink quebrado em `criar_arquivo_novo` no NTFS/Git Bash:** verificado no WSL (POSIX, via `tests/test_isaac_boot.py`); no Windows Git Bash foram verificados criação livre, concorrência de 12 processos no mesmo segundo e diretório inexistente.
