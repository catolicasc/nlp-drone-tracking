# Parecer de revisão de código — Issue #130, Rodada 5 (Emenda 2)

**Data:** 2026-12-05  
**Revisor:** Antigravity (`gemini-4-neon`), atuando por **contingência da #43** (regra "quem escreve não revisa" respeitada). Parecer anterior relido: `npl-drone-tracking/reviews/antigravity-emenda2-130-rodadas34-2026-12-05.md` (`a5b72df`).  
**Artefatos revisados:**
- `npl-drone-tracking`: branch `origin/exec/sonnet-emenda2-baseline-130`, `53a6452` → `7c868c5` → **`3d2f750`**
- Repositório pai (agregador): branch `origin/t3/baseline-grid-exploratory-rescore`, `f2adfdb` → **`ab1a301`**
- *Nota:* integridade dos dados reais (`--validar --protocolo c02`, 2509 bytes LF, `sha256 8a3d1325...`) e igualdade das saídas R4 vs. R5 já foram reconferidas pelo orquestrador e não foram repetidas.

---

## Veredito explícito

**APROVAR para merge e campanha.**

- **Zero achados Críticos ou Graves pendentes.** Os dois **Graves** da rodada 4 (falha antes do 1º ponto gravando `valida: true` com 0 pontos e queda sem `finished` bloqueando `--protocolo c02` via `_validar_sem_vlm_c02`) foram fechados no código de produção e validados de ponta a ponta **pelo gravador real (`RunRecorderCore`)** contra o CLI do `agregar_runs.py`, o `reconstruir_manifest.py` e o `campanha.sh --retomar` real.
- **Os três Menores (3, 4 e 5) da rodada 4 foram fechados** e verificados (incluindo mutação nos dois lados do teste cruzado da grade).
- **A lacuna não exercitada pelo executor** (queda de braço com agente sem `finished`) foi exercitada e **fechada por este revisor pelo gravador real** nas três condições (`hibrido`, `yolo_only`, `vlm_only`).
- **A regra dos 0 pontos está estritamente confinada a `scripts/baseline_varredura.py`** (`L159, 164–165, 184–185, 230`): nenhum arquivo sob `ros2_ws/src/v2_vlm_drone/` foi alterado na rodada 5 e os braços com agente não foram tocados.
- Os itens residuais encontrados abaixo são todos **Menor / Observação** (higiene pós-campanha, nada bloqueia merge nem GPU).

### Tabela resumo — itens da rodada 5 e acompanhamento pós-campanha

| Item | Severidade | Situação | Espera pós-campanha? |
|---|---|---|---|
| **Grave 1 (R4):** falha de decolagem e abortos antes do 1º ponto (`scripts/baseline_varredura.py:159,164–165,184–185,230`) | Resolvido | **APROVADO** (14 cenários reais via `RunRecorderCore` + reconstrução + `--retomar`) | — |
| **Grave 2 (R4):** `_validar_sem_vlm_c02` em `valida: false` (`agregar_runs.py:903–922`) | Resolvido | **APROVADO** (41 ataques adversários em `--protocolo c02` + queda real) | — |
| **Menores 3, 4 e 5 (R4):** teste cruzado da grade, `alturas_m` repetidas, `baseline_grade` nas 12 pré-emenda | Resolvidos | **APROVADOS** (mutação nos 2 lados do Menor 3 confirmada) | — |
| **Lacuna R5 (braço com agente sem `finished`)** | Fechada na revisão | **APROVADO** (`hibrido`, `yolo_only`, `vlm_only` via `RunRecorderCore.shutdown()`) | — |
| **R5-1:** condição com 0 runs válidas (só inválida pós-emenda) emite linha com `nan` em `resumo.csv` e `nan [nan, nan]` em `tabela.tex` (`agregar_runs.py:1366,1543`) | **Menor** | Pré-existente; não toca `plano_c02.csv` e some com ≥ 1 run válida | **Sim** (acompanhamento) |
| **R5-2:** `docs/gravacao_runs.md:835–836, 844` ainda descreve `termino=falha_decolagem` na baseline e `timeout_tempo` sem a qualificação de 0 pontos | **Observação** | Documentação defasada (nenhum código depende) | **Sim** (acompanhamento) |
| **R5-3:** grade com `len(grade) < max_falhas_percepcao` onde todo `detect_person_in_frame` falha (`baseline_varredura.py:268–304`) sai `valida=true` com `pontos_percorridos=0` | **Observação** | **Inalcançável na c02** (`24 >= 3`) | **Sim** (acompanhamento) |
| **R5-4:** em `_validar_sem_vlm_c02:910–919`, modo perfil (`--validar` sem `--protocolo c02`) rebaixa 12 incoerências em `valida=false` a `AVISO FORTE`, e `valida=true` aceita `telemetria_ausente` falsy não booleano (`""`, `0`, `[]`) | **Observação** | Padrão histórico da #122 (`nao_verificavel`); `--protocolo c02` barra 41/41 | **Sim** (acompanhamento) |

---

## Prioridade 1 — Os dois Graves, pelo caminho real

### 1.1 Grave 1 — Falha de decolagem e abortos antes do 1º ponto (**APROVADO**)

**Arquivos verificados:** `npl-drone-tracking/scripts/baseline_varredura.py:150–187, 227–304`, `ros2_ws/src/v2_vlm_drone/v2_vlm_drone/run_manifest.py:495–520, 824–854`, `ros2_ws/src/v2_vlm_drone/v2_vlm_drone/ros_tools.py:1114–1152, 1344–1380, 1449–1500`.

**Confirmação de confinamento:** `git diff --name-only 53a6452..3d2f750` em `npl-drone-tracking` altera **apenas** `scripts/baseline_varredura.py` em código de produção (além de 4 arquivos em `tests/` e `diario.md`/`protocolo.md`). Nenhum arquivo de agente ou do pacote `v2_vlm_drone` foi alterado.

**Reprodução ponta a ponta pelo gravador real** (`BaselineVarredura.run()` → `RunRecorderCore` → disco sobre cópia dos 74 manifests reais → `agregar_runs.py` estrito/perfil/exportação + `reconstruir_manifest.reconstruir()` + `campanha.sh --retomar --dry`):

| Cenário antes do 1º ponto (`pontos=0`) | `rc` nó | `valida` | `termino` | `pts` | `--validar --protocolo c02` | `--validar` | Exportação | `--retomar` | `reconstruir` |
|---|---|---|---|---|---|---|---|---|---|
| `takeoff` falha + `safe_abort` confirmado | 2 | `False` | `land_seguranca` | 0 | `rc=0` | `rc=0` | `rc=0` | **refaz** | preserva `False`/0 |
| `takeoff` falha + `safe_abort` aceito s/ conf. | 2 | `False` | `abort_nao_confirmado` | 0 | `rc=0` | `rc=0` | `rc=0` | **refaz** | preserva `False`/0 |
| `takeoff` falha + `safe_abort` recusado (s/ MAVROS) | 2 | `False` | `abort_recusado` | 0 | `rc=0` | `rc=0` | `rc=0` | **refaz** | preserva `False`/0 |
| `timeout` pré-ponto 1 (`land` aceito) | 4 | `False` | `timeout_tempo` | 0 | `rc=0` | `rc=0` | `rc=0` | **refaz** | preserva `False`/0 |
| `timeout` pré-ponto 1 (`land` recusado) | 4 | `False` | `land_seguranca` | 0 | `rc=0` | `rc=0` | `rc=0` | **refaz** | preserva `False`/0 |
| `timeout` pós-`settle` e pós-`detect` (ponto 1) | 4 | `False` | `timeout_tempo` | 0 | `rc=0` | `rc=0` | `rc=0` | **refaz** | preserva `False`/0 |
| `bateria` antes do ponto 1 | 2 | `False` | `land_seguranca` | 0 | `rc=0` | `rc=0` | `rc=0` | **refaz** | preserva `False`/0 |
| `abort` antes do ponto 1 | 2 | `False` | `land_seguranca` | 0 | `rc=0` | `rc=0` | `rc=0` | **refaz** | preserva `False`/0 |
| `infra` (`drone desarmado`) antes do ponto 1 | 2 | `False` | `land_seguranca` | 0 | `rc=0` | `rc=0` | `rc=0` | **refaz** | preserva `False`/0 |
| Categoria inesperada (`qualquer_outra`) em `pontos=0` | 2 | `False` | `land_seguranca` | 0 | `rc=0` | `rc=0` | `rc=0` | **refaz** | preserva `False`/0 |
| `set_yaw` recusado no ponto 1 | 2 | `False` | `land_seguranca` | 0 | `rc=0` | `rc=0` | `rc=0` | **refaz** | preserva `False`/0 |
| 3 falhas seguidas de percepção (pontos 1–3) | 2 | `False` | `land_seguranca` | 0 | `rc=0` | `rc=0` | `rc=0` | **refaz** | preserva `False`/0 |
| 2 falhas de percepção + `timeout` no ponto 3 | 4 | `False` | `timeout_tempo` | 0 | `rc=0` | `rc=0` | `rc=0` | **refaz** | preserva `False`/0 |

**Contraprovas pós-ponto 1 (`pontos=1`) também verificadas pelo gravador real:**
- `timeout` com `land` aceito → `rc=4, valida=True, termino=timeout_tempo, pontos_percorridos=1`, `--validar --protocolo c02` `rc=0`;
- `timeout` com `land` recusado → `rc=4, valida=False, termino=land_seguranca, pontos_percorridos=1`, `rc=0`;
- `bateria` e `abort` após o ponto 1 → `rc=2, valida=True, termino=land_seguranca, pontos_percorridos=1`, `rc=0`.

**Tentativa de achar aborto antes do 1º ponto que ainda saia `valida=true` (Observação R5-3, não bloqueante):**
1. **`scripts/baseline_varredura.py:268–304`:** se `len(self._grade) < a.max_falhas_percepcao` (ex.: grade de 2 pontos `--alturas 3 --yaw-step 180` com default `max_falhas_percepcao=3`, ou `--max-falhas-percepcao 30` em grade de 24 pontos) e **todas** as chamadas a `detect_person_in_frame` retornarem `ok=False`, o laço termina por esgotamento sem atingir o limite de falhas e sai com `rc=0, valida=True, termino=complete_task, pontos_percorridos=0` (reproduzido). **Não é alcançável na c02**, onde a grade tem 24 pontos e `max_falhas_percepcao=3` (aborta com `infra` no 3º ponto).
2. **`scripts/baseline_varredura.py:349–351`:** exceção Python não tratada em `run()` envia `event="error"` sem `infra` → `valida=True, termino=erro` sem `pontos_percorridos`, que `--protocolo c02` reprova alto como bug de código (comportamento intencional desde a #123, idêntico ao agente).
3. Verificado em `ros_tools.py:1114–1152` que nenhum ramo de `_safety_status(..., "infra")` emite `motivo=""` (todos têm texto não vazio), e que todos os 9 chamadores de `_abortar` em `baseline_varredura.py` passam `pontos=` explicitamente.

---

### 1.2 Grave 2 — `_validar_sem_vlm_c02` para `valida: false` (**APROVADO**)

**Arquivo verificado:** `.zcode/skills/analise-resultados/scripts/agregar_runs.py:889–923` (espelho `.claude` idêntico byte a byte).

**Reprodução pelo gravador real + ataque adversário (41 casos):**
- **Ausência legítima em `valida=False` (6 casos: queda real via `RunRecorderCore.shutdown()`, chave `vlm` ausente, `vlm=None`, `vlm={}`, `telemetria_ausente=False` com contadores `None`, `telemetria_ausente=True` com contadores `0`):** todos devolvem `0 problemas` tanto no estrito (`--protocolo c02`) quanto no perfil (`protocolo=None`).
- **Ataques em `valida=False` (41 casos):** **41/41 reprovados em `--protocolo c02`** (e bloqueando exportação):
  - `vlm` não-objeto (`[]`, `""`, `0`, `False`);
  - `telemetria_ausente` não-booleano (`"sim"`, `""`, `1`, `0`, `[]`);
  - contadores malformados ou negativos (`"0"`, `""`, `False`, `True`, `0.0`, `-1`, `NaN`, `[0]`, `{}`) em `chamadas`, `chamadas_planejamento` e `chamadas_visao`, mais `10**400`;
  - tentativa de disparar a isenção com `valida` não booleano (`0`, `"false"`, `None`): bloqueada por `j.get("valida") is False` (`L903`) e por `_validar_tipos_pareamento_c02`;
  - **todos os 15 campos de `CAMPOS_USO_VLM`** com evidência positiva de uso do VLM, mesmo combinados com `valida=False`, `telemetria_ausente=True` e demais contadores `None` — todos caem em `usos` (`L920–922`) e reprovam incondicionalmente (`prob.append`, inclusive no modo perfil!).
- **Run `valida=True`:** segue reprovando para toda forma de ausência (`vlm` ausente/nulo/`{}`, contador nulo, `telemetria_ausente=True`).
- **Impossibilidade de esconder uso do VLM via isenção:** mesmo que um atacante forjasse `valida=False` numa `varredura_fixa` com evidência de uso, `usos` reprova sempre; e se removesse o bloco `vlm` inteiro com `valida=False`, a run fica **fora** de todas as métricas, do `plano_c02.csv`, de `H3`/`H3e2` e de `tem_run_valida` (e em `varredura_fixa` pré-emenda ou relabel de `yolo_only` ainda bateria em `_validar_emenda2_c02` / `_validar_identidade_c02`).

**Observações (R5-4, não bloqueantes, acompanhamento pós-campanha):**
1. No modo **perfil** (`--validar` **sem** `--protocolo c02`), 12 casos de valor incoerente em `valida=False` (`telemetria_ausente` não booleano e contadores malformados em `chamadas_planejamento`/`chamadas_visao` ou `chamadas=-1`) vão para `nao_verificavel(...)` (`L911, L918`) e viram `AVISO FORTE` em vez de `prob` — mesma convenção da #122 para contadores malformados no modo perfil; no modo `--protocolo c02` (obrigatório para o plano pré-registrado) todos os 41/41 reprovam e bloqueiam exportação.
2. Assimetria menor em `L910–913`: para `valida=True`, `telemetria_ausente` com valor falsy não booleano (`""`, `0`, `[]`) passa sem erro (comportamento anterior à rodada 5), enquanto para `valida=False` reprova. Não afrouxa nada; em acompanhamento basta unificar a checagem de tipo de `telemetria_ausente` para `valida=True` e `False`.

---

## Prioridade 2 — Mudança de código de saída (1 → 2) e término (`falha_decolagem` → `land_seguranca` / `abort_*`)

**Resultado: APROVADO (com observação documental R5-2).**

Confirmado por busca exaustiva (`git grep`) nos dois repositórios: **nenhum script de driver, lançador, utilitário ou validador consome o código de saída 1 da baseline nem depende de `termino == "falha_decolagem"`**:
- `scripts/win/campanha.sh:145`: chama `timeout $TIMEOUT_MISSAO ./scripts/v2_baseline.sh ...; sleep 8` (descarta o código de saída; a decisão vem do manifest gravado via `run fechado` e `tem_run_valida`).
- `runs/c02_deslizamento/lancar.sh:17`: apenas `exec bash scripts/win/campanha.sh ...`.
- `scripts/v2_baseline.sh:22`: `exec python3 scripts/baseline_varredura.py ...` (não interpreta o código).
- `runs/c02_smoke_gt/missao.sh:12`: também descarta o código de saída (`; sleep 8`).
- `scripts/lib/campanha_infra.py`: inspeciona `valida` e `motivo_invalida` (e ignora `varredura_fixa`), nunca `termino` nem exit code.
- `agregar_runs.py:192`: `TERMINOS` inclui `land_seguranca`, `abort_nao_confirmado`, `abort_recusado` e `falha_decolagem`; nenhuma regra trata `falha_decolagem` de modo especial.
- `run_manifest.py:510–511` e `tests/test_run_manifest.py:201`: `TERMINO_FALHA_DECOLAGEM` segue íntegro para braços com agente que terminem sem `safe_abort` e para reconstrução de logs legados.

**Ganho operacional real:** em `ros_tools.py:1358–1368`, `takeoff()` tenta `OFFBOARD` e em seguida chama `_arm()` mesmo se `OFFBOARD` falhou — antes, um `takeoff` que armasse fora de `OFFBOARD` devolvia `ok=False` e o script encerrava sem chamar `safe_abort` (deixando setpoints/armado ativos). Chamar `_abortar(..., "infra")` desliga o stream de setpoints e comanda RTL/LAND; sem MAVROS conectado, `safe_abort` falha rápido (~3 s: 2× `wait_for_service(1.0)` + `_wait(1.0)`) e grava `termino="abort_recusado"` com `valida=False` e `motivo_invalida="infra: decolagem falhou: ..."`.

**Observação R5-2 (não bloqueante):** `docs/gravacao_runs.md:835–836, 844` ainda registra `termino=falha_decolagem` para a baseline sem MAVROS e a frase genérica sobre `timeout_tempo` sem mencionar o caso de 0 pontos. Atualizar em acompanhamento.

---

## Prioridade 3 — Qualificação do §4 no item (xvii) da Emenda 2

Avaliação de `npl-drone-tracking/runs/c02_deslizamento/protocolo.md:99` (item (xvii)) frente ao §4 (`L60–65`):

- **(a) Correção e delimitação:** **concordo integralmente com a leitura do orquestrador.** A fronteira `pontos_percorridos == 0` vs. `≥ 1` é objetiva, binária, independente de qualquer desfecho de detecção (não introduz viés de seleção pós-hoc), restrita exclusivamente à `varredura_fixa` (`baseline_varredura.py`) e necessária para coerência interna com `_validar_grade_c02` (que desde a rodada 4 já rejeitava `pontos_percorridos == 0` em run válida). Com orçamento de 600 s (~7,7× sobre os ≈78 s estimados; na c02 real, missões de 1 ponto duraram 18,4–21,1 s totais), estourar 600 s sem executar o detector em um único ponto caracteriza não-execução por infraestrutura, não fracasso de busca.
- **(b) Clareza sobre o que mudou e o que não mudou:** **adequado.** O texto do item (xvii) explicita que a qualificação ao §4 vale **somente** para 0 pontos na baseline, que timeout após o 1º ponto segue run válida (`pontos_percorridos = k`), que a isenção em queda sem `finished` cobre apenas ausência de telemetria (não incoerência nem uso do VLM) e que nenhuma das 74 runs gravadas muda. Mantém o padrão do protocolo de não editar o texto congelado do §4, registrando a qualificação na tabela da §8.
- **(c) Impacto nas 48 runs válidas já coletadas:** **zero (0/48 afetadas; idem nas 26 inválidas).** Conferido diretamente nos 74 `manifest.json` e `status.log` reais de `runs/c02_deslizamento`:
  - Todas as **12 `varredura_fixa` pré-emenda** concluíram com `termino=complete_task` (0 timeouts), duração simulada de `18,40–25,79 s`, e percorreram entre **1 e 7 pontos** com detector `ok=true` (`run_001_1`: 1, `run_007_2`: 7, `run_009_3`: 1, `run_015_4`: 7, `run_019_5`: 5, `run_021_6`: 3, `run_025_7`: 5, `run_031_8`: 3, `run_035_9`: 6, `run_036_10`: 4, `run_043_11`: 4, `run_047_12`: 1).
  - As outras 36 válidas são braços com agente (não tocados) e as 26 inválidas já são `valida=false` por infra do VLM.
- **(d) Risco de re-execução indefinida de uma seed:** **não abre loop infinito nem viés de seleção.** Dentro de uma execução de `campanha.sh`, cada seed do `--seeds` roda **no máximo uma vez** (`L158–201`); em relançamentos manuais com `--retomar`, a seed pendente é tentada novamente da mesma forma que já ocorre para qualquer outra infra da baseline (`goto_position`, `set_yaw`, `percepcao`, `land`, queda sem `finished`). (Como antes, `campanha_infra.py` faz circuito disjuntor só para infra do VLM — não da baseline —, mas o teto de tentativas por comando é finito e igual ao número de seeds passadas, mitigado pelo smoke da seed 1.) Assim que 1 ponto for percorrido, a run é `valida=true` (mesmo sem detecção ou com timeout no ponto 2) e `--retomar` não a repete.

---

## Prioridade 4 — Os dois testes legados alterados

**Resultado: APROVADO (concordo com o orquestrador; zero perda de cobertura).**

Verificado em `npl-drone-tracking/tests/test_baseline.py:257–265, 321–339`:
1. `test_baseline_orcamento_esgotado_pousa_e_vira_timeout_tempo_sem_ser_infra` (`L257–265`): antes cortava na 2ª checagem do ponto 1 (`percorridos=0`); agora corta após as 3 checagens do ponto 1 (`[(True, "", "")] * 3`, `percorridos=1`), preservando integralmente o contrato testado (`land(force=True)`, sem `safe_abort`, `rc=4`, `termino="timeout_tempo"`, sem `"infra"`). Traz comentário explicativo na `L258`.
2. `test_baseline_land_recusado_no_timeout_invalida_a_run_com_motivo` (`L321–339`): mesma mudança (`apos_o_ponto_1 = [(True, "", "")] * 3`, comentário na `L324`). **Observação técnica:** mover o corte para após o 1º ponto era inclusive **necessário para manter o poder diagnóstico do teste** — com 0 pontos, a run já sairia `valida=False` mesmo sem recusa do `land`, mascarando o defeito que o teste protege, e a contraprova na `L338` (`land` aceito → `valida is True`) passaria a testar o caso que virou exceção.
3. O caso de 0 pontos (timeout, bateria, abort e falha de decolagem) está agora coberto pelo caminho real completo em `tests/test_campanha_caminho_real_130.py:144–180`.

---

## Prioridade 5 — Lacuna do gravador em braço com agente, `resumo.csv` com 0 válidas e itens deferidos

1. **Lacuna fechada por este revisor — queda de braço com agente sem `finished` pelo gravador real (`APROVADO`):**
   - Exercitamos **todos os três braços com agente** (`hibrido`, `yolo_only`, `vlm_only`) por dois caminhos reais, ambos fechados via **`RunRecorderCore.shutdown()`** (sem `mission_stats` nem `finished`) sobre cópia dos 74 manifests reais da c02:
     - *(i) Eventos `started` reais pós-Emenda 1* (`run_072_12`, `run_073_12`, `run_074_12`) + `vlm_step 1` → `core.shutdown()`;
     - *(ii) `V2VlmAgentNode._run_task()` real (`3d2f750`)* com `VlmClient` configurado conforme c02 (`gemini-2.5-flash` + fallback `glm-4.6v`, incluindo metadados da errata 7) cortado antes de `mission_stats`/`finished` → `core.shutdown()`.
   - Em **6 de 6 execuções**, o manifest gravado em disco saiu `valida=False, termino="erro", vlm.telemetria_ausente=True, vlm.chamadas=None, vlm.modelos_usados=[]`, e obteve:
     - `agregar_runs.py --validar --protocolo c02`: **`rc=0`** (`validacao: OK`);
     - `agregar_runs.py --validar` (perfil): **`rc=0`**;
     - `agregar_runs.py --protocolo c02 --csv --saida`: **`rc=0`** (não bloqueia exportação);
     - `reconstruir_manifest.reconstruir()`: preserva `valida=False`;
     - `campanha.sh --retomar --dry`: recoloca a condição como pendente (`['hibrido']`, `['vlm_only']`, `['yolo_only']`).
   - Confirmado pelo caminho real (sem fixture forjada).

2. **Grupo `varredura_fixa[emenda2]` com 0 runs válidas (`resumo.csv`, `vlm.csv`, `tabela.tex`) — Severidade: Menor (acompanhamento pós-campanha, NÃO bloqueante):**
   - **Arquivos e linhas:** `.zcode/skills/analise-resultados/scripts/agregar_runs.py:1364–1380` (`agregar`) e `L1542–1551` (`tabela_latex`).
   - **Reprodução:** adicionando 1 falha de decolagem pós-emenda real (`valida=False`, 0 válidas pós-emenda) aos 74 manifests reais e rodando `--protocolo c02 --csv --latex --saida`:
     - `plano_c02.csv`: **idêntico byte a byte** (0 alteração; `H3e2` e `grade_e2` não entram);
     - `resumo.csv`: acrescenta `varredura_fixa[emenda2],0,0,nan,nan,nan,,,,,,,,,,`;
     - `vlm.csv`: acrescenta `varredura_fixa[emenda2],0,0,0,0,0,,,,,,,,,,`;
     - `tabela.tex`: acrescenta `Fixed sweep[emenda2] & 0 & nan [nan, nan] & -- & -- & -- & -- \\` (pois `wilson(0, 0)` devolve `nan` e `tabela_latex:1543` não usa `fmt()`).
   - **Julgamento:** **Menor / não bloqueante.** É comportamento pré-existente do `agregar()` para qualquer grupo que possua apenas runs inválidas, não afeta o plano pré-registrado e desaparece automaticamente assim que existir ≥ 1 run válida da Emenda 2 (na campanha completa serão 12). Recomenda-se corrigir em issue de acompanhamento pós-campanha (pular `n == 0` ou formatar `--` no LaTeX).

3. **Itens já deferidos para pós-campanha:** `repontuar_projecao.py` (`cena_hash` × `sensors.camera`), `resumir()` separando pré/pós-emenda, `lancar.sh` truncando `driver.out`, observações residuais da rodada 4 (`mission_id` com espaço, `nome_dir=None`, `yolo_only` forjado à mão, `not j.get("valida")` em `tem_run_valida`, comentário em `campanha.sh:22`) — todos permanecem apropriadamente deferidos para acompanhamento.

---

## Prioridade 6 — Menores 3, 4 e 5 fechados

Todos os três foram confirmados diretamente no código e nos testes:

1. **Menor 3 (teste cruzado da grade) — CONFIRMADO:**
   - `npl-drone-tracking/tests/test_baseline_emenda2.py:283–292` (`test_os_padroes_da_cli_sao_a_grade_do_protocolo_que_o_agregador_exige`) amarra os defaults reais de `baseline_varredura.criar_parser().parse_args([])` + `bl.grade_varredura` + `bl.descricao_grade` + `bl.regra_parada` a `ar.GRADE_PROTOCOLO_C02` e `ar.REGRA_PARADA_GRADE_COMPLETA`.
   - `npl-drone-tracking/tests/test_run_manifest.py:905–923` (`test_agregador_espelha_a_grade_da_baseline_e_o_campo_que_o_gravador_escreve`) amarra `CAMPO_BASELINE_GRADE`, `REGRA_PARADA_*`, `GRADE_PROTOCOLO_C02`, `rm._campo_amostragem`, `METRICAS_GRADE` e `ar.validar_aditivos`.
   - **Verificado por mutação nos dois lados (em cópia isolada):** alterar `default=[3.0, 6.0, 9.0]` → `[3.0, 6.0]` em `baseline_varredura.py` faz o teste da CLI falhar (`{'pontos': 16} != {'pontos': 24}`); alterar `GRADE_PROTOCOLO_C02` (`45.0/24` → `90.0/12`) em `agregar_runs.py` faz **ambos** os testes falharem.
2. **Menor 4 (`alturas_m` com altura repetida) — CONFIRMADO:**
   - `agregar_runs.py:458–460` (`elif len(set(alt)) != len(alt):`) em `_validar_baseline_grade` reprova `[3.0, 3.0, 6.0, 9.0]`, `[3, 3.0, 6.0, 9.0]`, `[3.0, 6.0, 6.0]` e `[3.0, 3.0]` em qualquer campanha (`validar_aditivos`), mantendo alturas distintas fora de ordem (`[9.0, 3.0, 6.0]`) válidas fora da c02.
3. **Menor 5 (`baseline_grade` nas 12 pré-emenda) — CONFIRMADO:**
   - `agregar_runs.py:788–794` (`if not exigir: if isinstance(am, dict) and CAMPO_BASELINE_GRADE in am:`) reprova qualquer presença da chave (`24/24`, `1/24`, `0/24`, `None`, `{}`, `123`) nas 12 pré-emenda, tanto no modo estrito quanto no modo perfil, e bloqueia a exportação (`rc=1`, `BLOQUEADA`).

---

## Suítes completas, drift e regressão dos testes novos contra a rodada 4

Executadas em checkouts isolados no WSL Ubuntu 24.04 + ROS Jazzy (Python 3.12.3, `/tmp/rev130_r5/pai_r5` com `ab1a301` + `3d2f750` e cópias isoladas de `runs/c01_deslizamento`, `results/c01_deslizamento` e `runs/c02_deslizamento`, sem tocar o checkout real):

| Verificação | Resultado |
|---|---|
| `npl-drone-tracking` (`3d2f750`): `pytest -q -rs tests gui/tests` | **1767 passed, 3 skipped** em 71,12 s (`test_scenario_people.py:538,738,756`, `pxr` ausente) |
| `npl-drone-tracking`: `pytest -q tests/test_arquitetura.py` | **2 passed** (`rc=0`) |
| Pai `.zcode` (`ab1a301`): `pytest -q -rs .zcode/skills/analise-resultados/scripts/test_agregar_runs.py` | **261 passed, 0 skipped** em 27,59 s |
| Pai `.claude` (`ab1a301`): `pytest -q -rs .claude/skills/analise-resultados/scripts/test_agregar_runs.py` | **261 passed, 0 skipped** em 27,53 s |
| Pai `scripts`: `pytest -q -rs scripts` | **7 passed** em 0,42 s |
| Espelhos: `python3 .zcode/sync-claude.py --check` + `cmp` nos 4 arquivos alterados | **`sem drift`** (`rc=0`); os 4 arquivos são **idênticos byte a byte** entre `.zcode` e `.claude` |
| Mudanças em `runs/c02_deslizamento` (`git diff --name-only 53a6452..3d2f750`) | **Apenas `protocolo.md` e `diario.md`** (desde `db2b912`: `ambiente.env`, `diario.md`, `protocolo.md`) |

### Regressão dos testes novos da rodada 5 contra o código da rodada 4 (`53a6452` + `f2adfdb`)

Copiados **apenas** os arquivos de teste da rodada 5 sobre o código de produção da rodada 4 (`/tmp/rev130_r5/r4_with_r5_tests`):
- **Tracking (19 testes selecionados: 16 em `test_campanha_caminho_real_130.py`, 2 em `test_baseline_emenda2.py`, 1 em `test_run_manifest.py`):** **13 failed, 6 passed** — **todas as 13 falhas são `AssertionError` comportamentais reais** (`valida` `True is False`, `rc 1 == 2`, `validacao: FALHOU` pelos 2 problemas de VLM no `f2adfdb`):
  - 12 falhas em `test_campanha_caminho_real_130.py` (os 8 casos parametrizados de corte antes do 1º ponto — validação e `--retomar` —, `test_falha_de_decolagem_chama_o_aborto_...`, `test_queda_sem_finished_...`, `test_queda_com_valor_incoerente_...` na restauração e `test_campanha_de_12_seeds_com_falha_de_decolagem_refeita_...`);
  - 1 falha no teste reescrito `test_manifest_da_falha_de_decolagem_registra_zero_pontos_e_e_invalida_por_infra`;
  - os 6 que passam nos dois lados são 2 referências nominais, 1 contraprova pós-ponto-1, 1 `--retomar` em queda sem `finished` (que já era `valida=False` na R4) e os 2 testes cruzados do Menor 3 (já verificados por mutação nos dois lados).
- **Agregador (12 testes novos em `VlmDaRunInvalidaRodada5_130`, `QuedaSemFinishedCliRodada5_130`, `GradeRodada5_130`):** **7 failed, 5 passed** — **todas as 7 falhas são `AssertionError` comportamentais reais**; os 5 que passam nos dois lados são contraprovas/invariantes, e **3 delas foram confirmadas falhando sob mutação** (`if invalida: return` em `_validar_sem_vlm_c02`: `test_evidencia_de_uso_do_vlm_reprova_em_run_invalida`, `test_valor_incoerente_no_vlm_reprova_inclusive_em_run_invalida` e `test_a_queda_com_valor_incoerente_no_vlm_bloqueia_a_exportacao`).

---

## Recomendação operacional antes de ligar a GPU (checklist de liberação)

1. Após o merge, confirmar no WSL que **`ros2_ws/install`** foi recompilado/atualizado com o commit final de `npl-drone-tracking` (`./scripts/build_ros.sh`), garantindo que `v2_vlm_drone.baseline.descricao_grade` e `run_manifest._campo_amostragem` estejam ativos no ambiente instalado.
2. Rodar **1 seed de fumaça** (`bash runs/c02_deslizamento/lancar.sh "1"`), conferir preservação dos 12 pares originais em `logs/`, criação do par carimbado, `valida: true`, `baseline_regra_parada == "grade_completa"`, `baseline_grade.pontos_percorridos` e `agregar_runs.py runs/c02_deslizamento --validar --protocolo c02` em verde antes de disparar as seeds `2..12`.

---

## O que NÃO foi verificado

1. **Execução real de Isaac Sim, PX4 SITL, MAVROS, `v2_run_recorder`, `v2_baseline.sh` e `campanha.sh`/`lancar.sh` em voo** (conforme regra desta revisão): comportamento físico da baseline a 6 m e 9 m, duração real dos 24 pontos, disparo real de `safe_abort` em falha de decolagem no PX4, `esperar_desarme` contra `/mavros/state` e invocação real de `v2_start_sim.ps1` permanecem não verificados em voo.
2. **Testes dependentes de `pxr` (USD / Isaac Sim Python):** os 3 casos pulados em `tests/test_scenario_people.py:538,738,756`.
3. **Execução de `scripts/repontuar_projecao.py` sobre runs pós-emenda reais gravadas pelo simulador** (inexistentes em disco).
4. **Symlink quebrado em `criar_arquivo_novo` no NTFS/Git Bash** (já verificado no WSL POSIX na rodada anterior).
