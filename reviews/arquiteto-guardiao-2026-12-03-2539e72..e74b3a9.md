Parecer de arquitetura — npl-drone-tracking `2539e72..e74b3a9` (#71, #73, #58, #74, #75, #77, #78) + pai `b2fbf26..59ad888 -- .zcode/skills/{analise-resultados,experimentos,_shared}` (#76, validadores #73/#75, schema), 2026-12-03
Guard: ok (0 violações; Windows `python -X utf8 tests/test_arquitetura.py` sem saída; WSL `pytest tests/test_arquitetura.py -q` 2 passed; suíte WSL 511 passed, 3 skipped) | Allowlist: 0 entradas (vazia desde a #58)

Com a allowlist vazia, rodar o guard "sem allowlist" dá o mesmo resultado: 0 violações. A #58 baixou `build_manifest` de 278 para 116 linhas, `setup_sensors` de 260 para 36, `search_for_target` de 132 para 74, o `main` do `v2_flight_check` de 138 para 12 e trocou `_todas_as_tools` (275 linhas) por uma tabela. Nenhuma função do tracking passa de 120 linhas. As linhas citadas são de e74b3a9 (tracking) e 59ad888 (pai). O 4º parecer (`a1beea3`) está dentro do intervalo, mas não foi julgado como código.

## Respostas diretas às perguntas

- **O desenho continua dentro das regras?** Sim, e melhor do que no 4º parecer. Não há violação de camada nem contrato divergente hoje. Toda lógica de pontuação continua no núcleo, e o relógio da missão foi para o núcleo (`relogio_missao.py`). Das 13 dívidas que o 4º parecer abriu, 11 foram pagas por inteiro.
- **O que estas entregas acrescentam de dívida?** Nenhum bloqueante. São três `importante`s e doze `menor`es:
  - o schema promete um aviso do agregador que não existe (achado 1);
  - a busca ainda conta o relógio à mão na casca (achado 2);
  - a guarda "armado em OFFBOARD" está escrita quatro vezes, e a #58 mexeu nela sem uni-la (achado 3);
  - os menores são vocabulário por literal, nomes e parâmetros das extrações, a regra escrita que se afastou do guard e um formato de arquivo.

### (a) Situação de todos os achados dos quatro pareceres anteriores

**1º parecer (22b8219..1930cd5)**
| # | Situação |
| --- | --- |
| 1-5 | pagos antes |
| 6 (`build_manifest` cresce) | **pago** (#58: 116 linhas, etapas nomeadas). Resíduo de parâmetros no achado 9 |
| 7 (`_gt_mod` com `sys.path`) | **pago** (#58, 62380e5): import direto em `scenario_people.py`:38, bootstrap único em `tests/conftest.py` |
| 8 → 2º/11 (`str \| bool`) | **pago**: `rig_path_under(...) -> str \| None` (`scenario_people.py`:453) e `_rig_do_personagem` tipado em `main.py`:1023 |
| 9 (baseline `getattr`/default) | **pago** (f75575d): `ESPERA_ASSINANTE_S_PADRAO` e `_sem_assinante` como atributo de classe |
| 10 (`z` antes do arredondamento) | **pago**: `scenario_people.py`:280 arredonda e :283 valida o `z` final |
| 11 (seeds/`GROUND_TRUTH_SCHEMA`) | **metade paga**: `GROUND_TRUTH_SCHEMA` saiu. `seed_pedestres_plano` (`ground_truth.py`:78-82) continua usando `SEED_PADRAO_VITIMAS` como padrão do plano. Fica para a #58 |
| 12 (`"/Isaac/People/Characters"`) | **pago** (`main.py`:1053 usa `sp.CHARACTERS_PREFIX`) |
| 13 (granularidade da allowlist) | **aberto**, com proposta pronta na seção (d) |
| 14 (`clock.py` classificado duas vezes) | **pago** (b96d0ea). Mas a mesma tabela agora não tem `relogio_missao.py` (achado 12) |
| 15 (`waits.esperar_condicao`) | **aberto** (informativa; `baseline_varredura.py` e `v2_vlm_agent_node` ainda esperam com laço local) |

**2º parecer (1930cd5..a0710d2)**
| # | Situação |
| --- | --- |
| 1-7, 9, 10, 12, 13 | pagos antes |
| 8 (entrada `main.py R5` obsoleta) | **pago** (allowlist vazia). A classe do defeito continua possível, e a seção (d) propõe `test_allowlist_sem_entrada_obsoleta` |
| 11 | **pago** (ver 1º/8) |

**3º parecer (a0710d2..090f3d2)**
| # | Situação |
| --- | --- |
| 1, 3, 4, 5, 7, 10 | pagos antes |
| 2 (relógio da missão na casca) | **pago** (#71). `RelogioMissao` é puro (`relogio_missao.py`), tem teste sem ROS (`tests/test_relogio_missao.py`), está em `NUCLEO_PURO` e tem uma fórmula só para `decorrido`/`excedido`/`restante`. Em `ros_tools`, `mission_elapsed`, `deadline_exceeded` e `deadline_remaining` viraram uma linha cada (:246, :250, :255). O cliente vê o prazo por `PrazoMissao` (`vlm_client.py`:102), um Protocol do núcleo, sem conhecer `V2RosTools`; o adaptador `_PrazoDaMissao` (`ros_tools.py`:76) fica na casca, que é o lugar dele. **Resíduos**: o relógio da **busca** (`_mark_search`/`_search_elapsed`, :257-271) e o limiar de vida do `/clock` (:234) seguem na casca, e repetem a fórmula de `decorrido` (achado 2); o teto de parede 3600 tem cinco padrões (achado 8) |
| 6 (`finished` em um ponto) | evolução opcional, sem dívida |
| 8 (`ira_first_asset`) | **pago** (f150f16) |
| 9 (teste do driver por grafia) | **pago** (dc38dda): `lancar_em_log` testado com comando sintético (`test_isaac_boot.py`), e `campanha.sh`:67 o chama |
| 11 | informativa |

**4º parecer (090f3d2..2539e72)**
| # | Situação |
| --- | --- |
| 1 (`safe_abort` sem constante) | **pago** (#74): `ABORT_CAMPO_*`/`ABORT_CAMPOS_ACEITO` (`tool_defs.py`:61-64), escritor (`ros_tools.py`:1307-1312) e leitor (`run_manifest.py`:393) importam essas constantes, e há um teste de efeito que passa o resultado real por `build_manifest` (`test_perception_mode.py`:559-578). A linha nova está em `regras-arquitetura.md`:41. O mesmo defeito continua no evento `finished` (achado 6) |
| 2 (`TERMINO_*`) | **pago**: constantes (`run_manifest.py`:75-85) e teste por ramo com `== TERMINOS` (`test_run_manifest.py`:737) |
| 3 (chaves de `config.clock`) | **pago** (2d04c84) |
| 4 (separador dentro do motivo) | **pago**: `PREFIXO_PROBLEMA_SPAWN` e diagnósticos unidos por `", "` (`ground_truth.py`:435, 448) |
| 5 (sessão ativa com duas portas) | **pago**: `ENV_GT_DIR`, `dir_gt_ativo(..., environ=)` e as duas derivadas (`ground_truth.py`:185-204), usadas por `main.py`:68/513 e `v2_run_recorder.py`:142. Resíduo informativo: `scripts/v2_recorder.sh`:29 tem uma cópia shell da política (env > padrão) que ignora o `sim.yaml`. Ela só gera um aviso, mas pode dar um falso alarme |
| 6 (mapeamento do detector duplicado) | **pago**: `classificar_falha_detector` em `yolo_detector.py`:41. Isso exige ajustar a linha "Detector" das regras (achado 12) |
| 7 (`stdout` capturado) | **pago**: `formatar_contrastes` puro, com teste |
| 8 (`agregar_runs.main` > 120) | **pago**: 72 linhas, `_exportar` e `_contrastes_pedidos`, mais o teste de tamanho AST na própria skill |
| 9 (três padrões de rótulos) | **pago** (`ROTULOS_PADRAO`) |
| 10 (`config.reconstrucao` sem schema) | **metade paga**: `ORIGEM_*`/`ORIGENS` no script e a linha no schema estão feitos. Mas o schema diz que o agregador avisa em `--validar`, e isso não existe (achado 1) |
| 11 (redação recursiva na casca) | **aberto e maior**: com a #77/#78, a política de redação de evento cresceu na casca (achado 4) |
| 12 (`_por_seed` descarta sem avisar) | **pago** no texto. O valor `seeds_fora` não chega ao `contrastes.csv` (achado 13) |
| 13 | informativa |

### (b) As extrações da #58: coesão ou fatiamento?

| Alvo | Veredito | Observação |
| --- | --- | --- |
| `build_manifest` | **coesão real** | As etapas têm nome honesto e uma responsabilidade cada: `_relogios_da_run`, `_classificar_confirmacoes`, `_motivos_de_invalidez` (com `_motivos_gt`/`_yolo_conf`/`_isolamento`), `_criterio_de_sucesso`, `_bloco_vlm`, `_bloco_deteccao`. Os resultados intermediários são `NamedTuple` (`_Relogios`, `_Confirmacoes`). Os testes continuam pelo efeito (`build_manifest`), não pelos helpers. **Mas** o contexto da run viaja aos pedaços: `_motivos_de_invalidez` recebe 11 argumentos, dois deles derivados de outros (`pessoas` de `ground_truth`; `started`/`finished`/`stats` de `eventos`). Ver achado 9 |
| `setup_sensors` | **coesão real, a melhor das quatro** | `_camera_graph_spec` + `_publisher_nodes` trocaram ~130 linhas de listas paralelas por uma tabela de publicadores. A especificação do grafo agora é **dado puro**, testável sem Isaac (informativa 16). Ficou pendente o fallback silencioso de `_camera_position` (achado 15) |
| `search_for_target` | **fatiou mais do que organizou** | `_precondicao_busca`, `_alvo_confirmado` e `_varredura_esgotada` são extrações literais. As três (e `_busca_interrompida`, que já existia) recebem de novo a mesma tripla `(description, observations, candidates_checked)`. `_alvo_confirmado` tem nome de predicado e grava na memória. A precondição "armado em OFFBOARD" continua copiada (achados 3 e 10) |
| `v2_flight_check` | **coesão razoável** | `_FlightCheck` com etapas nomeadas. `decolar_e_pairar` também voa a perna, `relatorio` decide aprovado/reprovado, e `spin(..., publish: bool)` é um parâmetro booleano (achado 11). É script, então fica em `menor` |
| `tool_defs._TOOLS` | **coesão real** | Virou tabela de dados com `_tool`/`_num`/`_str`. É o lugar natural para `NOMES_TOOLS` (achado 5) |

### (c) `CAMPOS_IDENTIFICACAO` / `CAMPOS_VOCABULARIO_LOCAL` / `TOOL_DESCONHECIDA` e a redação por estrutura

| Item | Camada | Fonte única | Observação |
| --- | --- | --- | --- |
| `TOOL_DESCONHECIDA` | **certa** (`status_events`: é um valor do campo `tool` do evento) | **sim** | — |
| `CAMPOS_IDENTIFICACAO`, `CAMPOS_VOCABULARIO_LOCAL` | **certa** (núcleo, sobre o formato de `/v2/status`) | **não**. São listas de *nomes de campo* cujos vocabulários vivem em cinco módulos (`DESFECHO_*` em `vlm_client`, `TERMINOS` em `run_manifest`, `ERROS_PERCEPCAO` em `tool_defs`, `BASE_*` em `relogio_missao`, `"tempo"` literal). Nada amarra um campo novo de vocabulário fechado a estas listas. Os testes (`test_status_events.py`:32-38) conferem subconjuntos escritos à mão | A divisão entre as duas listas segue **onde** a regra vale (topo × qualquer profundidade), não **o que** o campo é. `base` está nas duas, e `tipo`/`erro_tipo`/`vlm_tipo`/`terminal_tool`/`mission_elapsed_base` são vocabulário, não identificadores. Por isso `mission_stats.vlm_eventos_pool[].tipo` não é preservado (achado 4) |
| redação por estrutura (`_sem_segredos`, `_redigir_resultado_json`) | **errada em parte** | **não** | A regra "como redigir um evento" é pura, mas está metade na casca (`v2_vlm_agent_node.py`:101-121) e metade no núcleo (`VlmClient.redigir_valores`). Os testes dela exigem `rclpy` (`test_agent_node.py`:15). O **ponto de aplicação** (`_publish_status`) continua certo |
| `_NOMES_TOOLS` (validação do nome publicável) | aceitável na casca (o efeito na memória é da casca) | **não**. O vocabulário de tools existe em `_TOOLS`, em `_build_handlers` e em `_NOMES_TOOLS` (derivado de `"hybrid"` por convenção), sem teste de igualdade | Achado 5 |

| # | Severidade | Onde | Regra | Resumo |
| --- | --- | --- | --- | --- |
| 1 | importante | `manifest-schema.md`:101; `agregar_runs.py` (sem ocorrência); `reconstruir_manifest.py`:87-98 | §2 manifest ("campo novo = teste + doc + validador do agregador") | O schema diz que o agregador avisa sobre `config.reconstrucao` em `--validar`. Isso não existe, e `ORIGENS` não tem espelho nem validação |
| 2 | importante | `ros_tools.py`:233-234, 257-271 | §3 ("relógio no núcleo puro"), §4 linha 1, §2 vocabulário | O relógio da busca repete à mão a fórmula de `RelogioMissao.decorrido`, com o limiar de vida do `/clock` e as bases como literais na casca |
| 3 | importante | `ros_tools.py`:848, 1080, 1189, 1204 | §4 "Copiar bloco de tool" (guarda de segurança duplicada) | O predicado "armado em OFFBOARD" está em quatro lugares. A #58 moveu uma cópia para `_precondicao_busca` sem criar o `_guard_*` comum |
| 4 | menor | `status_events.py`:1-7, 19-31; `v2_vlm_agent_node.py`:101-121; `test_status_events.py`:32-38 | §2 (fonte única), §3 (testável sem ROS), §4 "teste que repete a implementação" | Política de redação dividida entre casca e núcleo; listas classificadas por profundidade; `tipo` aninhado sem proteção; testes por subconjunto literal |
| 5 | menor | `tool_defs.py`:136; `ros_tools.py`:189-205; `v2_vlm_agent_node.py`:23 | §2 (vocabulário em constante) | Nomes de tool em três lugares sem teste de igualdade |
| 6 | menor | `v2_vlm_agent_node.py`:250; `baseline_varredura.py`:149, 157, 164; `ros_tools.py`:1297-1300; `run_manifest.py`:403, 410, 417 | §2 ("nenhum lado inventa campo") | Campos do `finished` que o scorer lê (`timeout="tempo"`, `terminal_tool`, `aborted`, `abort_recusado`) são literais em três escritores. O baseline ainda grava um `abort_aceito` que ninguém lê |
| 7 | menor | `relogio_missao.py`:11-12; `waits.py`:30-40; `run_manifest.py`:298-300, 462-469, 485, 530-538, 637 | §2 (vocabulário, `classe` citado nominalmente) | `BASE_*` só são usados no módulo que os declara; `tempo_base` e `classe` continuam literais |
| 8 | menor | `relogio_missao.py`:20, 26; `ros_tools.py`:229; `v2_vlm_agent_node.py`:46; `baseline_varredura.py`:280 | §3 configuração única | O teto de parede 3600 s tem cinco padrões |
| 9 | menor | `run_manifest.py`:587-599, 755-765 | §3 coesão (parâmetros) | O contexto da run viaja aos pedaços para os helpers (11 kwargs, dois derivados) |
| 10 | menor | `ros_tools.py`:984, 1078, 1102, 1137 | §3 nomes e coesão | `_alvo_confirmado` tem nome de predicado e efeito na memória; os quatro construtores de resposta recebem de novo a mesma tripla |
| 11 | menor | `v2_flight_check.py`:75, 138-158, 167 | §3 (nome que mente, booleano) | `decolar_e_pairar` voa a perna, `relatorio` decide o resultado, `spin(publish: bool)` |
| 12 | menor | `regras-arquitetura.md`:19, 22, 39 × `test_arquitetura.py`:34-38 | cabeçalho de `regras-arquitetura.md` ("editar este arquivo **e** o guard no mesmo commit") | `relogio_missao.py` entrou no guard e não na tabela §1; a linha "Detector" não permite o núcleo que `yolo_detector` agora importa; §2 não cita as listas de redação |
| 13 | menor | `agregar_runs.py`:570, 620-622 | §3 coesão (texto × export) | `seeds_fora` sai no texto e não chega ao `contrastes.csv` |
| 14 | menor | `.zcode/skills/experimentos/references/manifest-schema.md` (commit f545e75) | §3 organização | O arquivo passou de LF para fim de linha misto (CRLF/CR/LF): diff de 383 linhas para acrescentar uma |
| 15 | menor | `sensors.py`:283-284, 306-307 (e mais 12 no app/núcleo, lista em (d)) | §3 "falha explícita… sem fallback heurístico" | Fallbacks silenciosos cujo corpo não é `pass` escapam do R6. A #58 marcou `_camera_position` com `noqa` em vez de avisar |
| 16 | informativa | `sensors.py`:375-449; `relogio_missao.py`; `ground_truth.py`:185-204 | §1, §3 | Boas extrações: a especificação do grafo da câmera é pura e testável sem Isaac (ainda sem teste); relógio e política do GT com entradas injetáveis |
| 17 | informativa | `npl-drone-tracking/.claude/worktrees/` (`agent-a3bb0fdc…`, `agent-a9edb32c…`) | — | Dois worktrees antigos dentro do submódulo, não rastreados. Eles poluem `grep -rn` com cópias velhas de `main.py`/`ros_tools.py` |

### 1 · importante — o schema promete um aviso que o agregador não dá
- **Onde**
  - `manifest-schema.md`:101: "… `yolo_conf_min_de` ∈ `argumento`, `manifest_anterior`, `padrao_protocolo`. O agregador **avisa** (não reprova) em `--validar`".
  - `grep -n reconstrucao agregar_runs.py`: nenhuma ocorrência (só `reconstruido_sem_telemetria`, :184).
  - Vocabulário: `ORIGENS` (`reconstruir_manifest.py`:94-98).
- **Antes**
  - A #75 fez a parte do escritor (`ORIGEM_*`, `ORIGENS`, teste do vocabulário contra o schema em `test_reconstruir_manifest.py`:219).
  - A linha do schema veio depois, em outro commit (f545e75, "ficou fora do commit do executor"), e já descreve o validador como existente.
  - É a mesma classe do 2º/3 (importante na época): um documento de contrato que promete um comportamento do agregador que não existe. Quem fizer a análise da c01 confiaria que `--validar` lista as runs reescritas.
- **Depois**
  - Em `agregar_runs.py`, espelhar `ORIGENS_RECONSTRUCAO = {"config_de": {...}, "clock_de": {...}, "gt_problema_de": {...}, "yolo_conf_min_de": {...}}`, com teste cruzado contra `reconstruir_manifest.ORIGENS` em `test_run_manifest.py`, como já se faz para `PROBLEMAS_CLOCK`/`TERMINOS` (:791).
  - Em `validar_aditivos`: se `config.reconstrucao` for dict, emitir o **aviso** `"config.reconstrucao: run reescrita por <script> em <em>"`, e um **problema** quando um `*_de` estiver fora de `ORIGENS_RECONSTRUCAO` (use `_fora_do_vocabulario`).
  - Teste em `test_agregar_runs.py` com um manifest reescrito: o aviso aparece e não reprova.
  - Se a decisão for não validar, então o passo mínimo é apagar a última frase da linha 101 do schema.
- **Por quê** §2: um campo novo exige teste, doc e validador do agregador. Hoje o doc afirma o validador e o código não o tem. É `importante`, e não `bloqueante`, porque o contrato do manifest em si não diverge: o campo é só informativo e nenhuma métrica depende dele.

### 2 · importante — a busca conta o relógio à mão, ao lado do `RelogioMissao`
- **Onde**
  - `ros_tools.py`:233-234: `return self._sim_now is not None and (time.monotonic() - self._sim_recv_wall) < 5.0`.
  - :257-262: `_mark_search` guarda `(t0, float(self._sim_now) if self._sim_clock_live() else None)`.
  - :264-271: `_search_elapsed` devolve `float(self._sim_now) - mark[1], "simulacao"` ou `time.monotonic() - search_started_monotonic, "parede"`.
- **Antes**
  - A #71 pagou o relógio da **missão**. O da **busca** (`search_timeout_sec`) tem a mesma regra: simulação se havia `/clock` no início e ele ainda está vivo, senão parede. Essa regra é exatamente `RelogioMissao.decorrido` (`relogio_missao.py`:35-41), reescrita à mão, com as bases como literais em vez de `BASE_SIMULACAO`/`BASE_PAREDE`.
  - O limiar "`/clock` vivo = recebido há menos de 5 s" é regra de relógio e mora na casca como número mágico.
  - Os testes da busca (`test_clock_sim.py`:152-175) precisam de `V2RosTools`.
  - Não é uma linha nova (vem de antes da #71), por isso não é bloqueante. Mas, com o núcleo pronto, manter as duas fórmulas é o cheiro §4 "lógica de relógio dentro de callback ROS".
- **Depois**
  - Em `relogio_missao.py`:
    - `SIM_VIVO_MAX_S = 5.0`;
    - `def sim_vivo(agora_mono: float, sim_now: float | None, ultimo_clock_mono: float, limite_s: float = SIM_VIVO_MAX_S) -> bool`.
  - Em `ros_tools`:
    - `_sim_clock_live` vira `return sim_vivo(time.monotonic(), self._sim_now, self._sim_recv_wall)`;
    - `_search_mark: tuple[float, RelogioMissao] | None`, e `_mark_search` faz `r = RelogioMissao(); r.iniciar(t0, self._sim_now if self._sim_clock_live() else None, None, math.inf)`;
    - `_search_elapsed` vira `return mark[1].decorrido(*self._leitura_relogio())` quando `mark[0] == search_started_monotonic`, e `(time.monotonic() - search_started_monotonic, BASE_PAREDE)` quando não.
  - Os testes de `test_clock_sim.py` continuam valendo, e `test_relogio_missao.py` ganha `sim_vivo`.
- **Por quê** §3 ("toda lógica de relógio fica no núcleo puro e tem teste sem ROS") e §4 linha 1. Duas fórmulas para a mesma base de tempo divergem na primeira correção feita só numa delas, como aconteceu com `deadline_remaining` no 3º parecer.

### 3 · importante — a guarda "armado em OFFBOARD" está em quatro cópias
- **Onde** `ros_tools.py`:
  - :848 (`scan_for_people`), `if not (self._have_state and self._state.armed and self._state.mode == "OFFBOARD"):`;
  - :1080 (`_precondicao_busca`), a mesma linha;
  - :1189 (`takeoff`), `ok = bool(self._have_state and self._state.armed and self._state.mode == "OFFBOARD")`;
  - :1204, `if not (self._have_state and self._state.armed and self._state.mode == "OFFBOARD"):`.
- **Antes**
  - A #58 extraiu o bloco de `search_for_target` para `_precondicao_busca`, mas `scan_for_people` (:848-856) continua com a cópia quase idêntica (só muda o nome da tool na mensagem).
  - As duas também repetem o parse de `step_deg`/`settle_sec`/`confirm_vlm` (:859-863 × :1021-1025).
  - É uma guarda de segurança: se uma tool passar a aceitar `POSCTL`, ou se a condição ganhar `_have_pose`, alguém vai lembrar de uma cópia só.
- **Depois**
  - Em `V2RosTools`:
    - `def _em_offboard_armado(self) -> bool`, com o predicado;
    - `def _guard_offboard(self, tool: str) -> str | None`, que devolve o JSON de erro com `diagnostics` (o texto de :852) ou `None`.
  - `scan_for_people`, `_precondicao_busca` e :1204 usam `_guard_offboard`; `takeoff` (:1189) usa `_em_offboard_armado()`.
  - Opcional, na mesma issue: `def _args_varredura(self, args, sweeps_padrao: int, sweeps_max: float) -> tuple[int, float, float, bool | None]`.
  - Teste em `test_perception_mode.py`: as quatro tools recusam com o mesmo `error` quando `mode="POSCTL"`.
- **Por quê** Tabela de severidades ("duplicação de guarda de segurança") e §4 "Copiar bloco de tool para criar outra → compor com helpers (`_guard_*`)". A dívida é anterior; a #58 tocou o bloco e não a pagou.

### 4 · menor — a política de redação está dividida, e as listas seguem a profundidade, não a natureza do campo
- **Onde**
  - `status_events.py`:19-21: `CAMPOS_IDENTIFICACAO = frozenset({"event", "tool", "mission_id", "step", "erro_tipo", "vlm_tipo", "terminal_tool", "base", "mission_elapsed_base", "tipo"})`.
  - :28-31: `CAMPOS_VOCABULARIO_LOCAL` (contém `base` de novo).
  - :6: o docstring do módulo ainda diz "aqui ficam os VALORES de campos enumerados".
  - `v2_vlm_agent_node.py`:101-121: `_sem_segredos` (topo: identificação intacta; `result` lido como JSON; o resto passa por `redigir_valores`).
  - `vlm_client.py`:240/244/355: `vlm_eventos_pool[]` é publicado aninhado em `mission_stats` com o campo `tipo`.
- **Antes**
  - A #77/#78 resolveram o problema certo, no ponto certo (`_publish_status`), e os testes de efeito do agente são bons (`test_agent_node.py`:399-463).
  - A forma tem três defeitos:
    - a regra "como redigir um evento" é pura, mas está metade na casca e só se testa com `rclpy`, o que já era a informativa 11 do 4º parecer e agora cresceu;
    - a divisão das listas segue a profundidade (topo × qualquer profundidade), e por isso `tipo` e `erro_tipo`, que são vocabulários fechados, ficam protegidos só no topo. Com uma chave configurada igual a `retentativa`, `mission_stats.vlm_eventos_pool[].tipo` seria reescrito;
    - nada liga um campo novo de vocabulário a estas listas, e o teste confere subconjuntos escritos à mão.
- **Depois**
  - Em `status_events.py`:
    - `CAMPOS_IDENTIFICACAO = {"event", "tool", "mission_id", "step"}` (identificadores, qualquer tipo, só no topo);
    - mover `erro_tipo`, `vlm_tipo`, `terminal_tool`, `mission_elapsed_base` e `tipo` para `CAMPOS_VOCABULARIO_LOCAL`, sem `base` duplicado;
    - função pura `def redigir_evento(payload: dict[str, Any], redigir_valores: Callable[[Any, frozenset[str]], Any], redigir_texto: Callable[[str], str]) -> dict[str, Any]`, com o corpo atual de `_sem_segredos` + `_redigir_resultado_json`;
    - `_publish_status` passa a chamar `redigir_evento(payload, self._vlm.redigir_valores, self._vlm.redigir)`.
  - Teste sem ROS em `test_status_events.py`: para cada valor de `TERMINOS`, `DESFECHO_*`, `ERROS_PERCEPCAO`, `BASE_*` e dos modos de percepção, um redator falso que troca esse valor por `[chave]` não altera um evento representativo (`mission_stats` com `vlm_attempts`/`vlm_eventos_pool`, `finished`, `tool_result`).
  - Atualizar o docstring do módulo e a linha de eventos do §2.
- **Por quê** §2 (fonte única do formato do evento), §3 (lógica testável sem ROS) e §4 (teste pelo efeito, não por lista copiada). Confirmar com o Codex se `vlm_eventos_pool[].tipo` precisa da correção funcional antes da c01 (ver "Fora do escopo").

### 5 · menor — o vocabulário de tools existe em três lugares
- **Onde**
  - `tool_defs.py`:136 (`_TOOLS`);
  - `ros_tools.py`:189-205 (`_build_handlers`, chaves literais);
  - `v2_vlm_agent_node.py`:23 (`_NOMES_TOOLS = frozenset(t["function"]["name"] for t in tool_schemas("hybrid"))`, que depende de `"hybrid"` ser o superconjunto).
- **Depois**
  - Em `tool_defs.py`: `NOMES_TOOLS = frozenset(t["function"]["name"] for t in _TOOLS)`. O agente importa essa constante.
  - Teste em `test_perception_mode.py`: `set(t._build_handlers()) == NOMES_TOOLS`.
- **Por quê** §2. Desde a #78, `_NOMES_TOOLS` decide o que sai em `/v2/status`. Uma tool nova com handler e sem schema (ou o contrário) seria publicada como `TOOL_DESCONHECIDA`, ou rejeitada, sem nenhum teste falhar.

### 6 · menor — o contrato do evento `finished` é feito de literais
- **Onde**
  - Escritores:
    - `v2_vlm_agent_node.py`:250 e `baseline_varredura.py`:149 escrevem `"timeout": "tempo"`;
    - `ros_tools.py`:1297-1300 e `baseline_varredura.py`:157/164 escrevem `"aborted"`, `"abort_recusado"` e `"terminal_tool": "safe_abort"`;
    - o baseline grava ainda `"abort_aceito"`, que ninguém lê (outro nome para o que a #74 chamou de `ABORT_CAMPO_*`).
  - Leitor: `run_manifest._termino` (:403, :410, :417).
- **Depois**
  - Em `status_events.py`:
    - `FINISHED_TIMEOUT = "timeout"` e `TIMEOUT_TEMPO = "tempo"`;
    - `FINISHED_TERMINAL_TOOL = "terminal_tool"`, `FINISHED_ABORTADO = "aborted"` e `FINISHED_ABORT_RECUSADO = "abort_recusado"`.
  - Os três escritores e `_termino` passam a usá-las.
  - Decidir se `abort_aceito` do baseline vira `ABORT_CAMPO_ACEITO_SERVICO` ou sai.
- **Por quê** §2. É o mesmo defeito do 4º/1, num evento vizinho. Hoje o efeito de uma divergência é pequeno: `_termino` cai em `TERMINO_TIMEOUT_TEMPO` por padrão, e `terminal_tool` ausente "não exige".

### 7 · menor — vocabulário de base de relógio e de `classe` por literal
- **Onde**
  - `relogio_missao.py`:11-12 declara `BASE_SIMULACAO`/`BASE_PAREDE`, mas `waits.py`:30-40, `ros_tools.py`:270-271 e os testes usam os literais.
  - `run_manifest.py`:298-300, 462, 467, 469, 485 e 637 usam `"simulacao(/clock)"`/`"indeterminado"`/`"parede"` (o `tempo_base`).
  - :525, 530, 534, 538 e 782 usam `"verdadeira"`/`"falso_positivo"`/`"nao_verificavel"`/`"sem_pose_medida"`/`"sem_ground_truth"`.
- **Depois**
  - `waits.py` importa `BASE_*` de `relogio_missao` (núcleo → núcleo).
  - `run_manifest.py` ganha `TEMPO_BASE_SIM = "simulacao(/clock)"`, `TEMPO_BASE_PAREDE`, `TEMPO_BASE_INDETERMINADO` e `CLASSE_*`/`CLASSES`.
  - Teste: `{c["classe"] for c in confirmacoes de um caso por ramo} <= rm.CLASSES`.
- **Por quê** §2 cita `classe` nominalmente como "vocabulário em constantes do módulo fonte". É dívida anterior; a #58 reorganizou o código em volta e a deixou à vista.

### 8 · menor — cinco padrões para o teto de parede
- **Onde** `relogio_missao.py`:20 (`wall_cap_s: float = 3600.0`) e :26 (padrão de `iniciar`), `ros_tools.py`:229 (`start_mission(..., wall_cap_s: float = 3600.0)`), `v2_vlm_agent_node.py`:46 (`declare_parameter("mission_wall_cap_s", 3600.0)`) e `baseline_varredura.py`:280 (`--wall-cap-s ... default=3600.0`).
- **Depois** `TETO_PAREDE_PADRAO_S = 3600.0` em `relogio_missao.py`, usado nos cinco pontos. Em `iniciar`, deixar `wall_cap_s` obrigatório (quem inicia sabe o teto).
- **Por quê** §3, configuração em um lugar só.

### 9 · menor — `build_manifest`: o contexto da run viaja aos pedaços
- **Onde** `run_manifest.py`:587-599 (`_motivos_de_invalidez(*, invalida_motivo, gt_problema, ground_truth, pessoas, eventos, started, finished, stats, perception_mode, problema_clock, yolo_conf_min)`) e :755-765, onde `build_manifest` extrai `started`/`finished`/`stats`/`passos`/`max_steps`/`perception_mode` de `eventos`.
- **Depois**
  - `class _EventosDaRun(NamedTuple): started, finished, stats, passos, max_steps, perception_mode`, montado por `def _ler_eventos(eventos, config) -> _EventosDaRun`.
  - `_motivos_de_invalidez(ev: _EventosDaRun, eventos, cls: _Confirmacoes, rel: _Relogios, *, invalida_motivo, gt_problema, ground_truth, yolo_conf_min)`. `pessoas` sai, porque vem de `cls`.
  - A assinatura pública de `build_manifest` (23 kwargs) é contrato com o recorder e a reconstrução, e fica como está.
- **Por quê** §3. A extração da #58 deu nome às etapas, mas cada etapa ainda recebe pedaços soltos, e o leitor não vê quais pedaços andam juntos.

### 10 · menor — `search_for_target`: nomes e parâmetros das respostas
- **Onde** `ros_tools.py`:1102 (`_alvo_confirmado(self, description, observation, idx, evidence, observations, candidates_checked)`, que chama `self._memory.confirm_target()` e `add_finding`), :1137 (`_varredura_esgotada(self, description, sweeps, max_steps, observations, candidates_checked)`) e :984 (`_busca_interrompida(self, description, reason, observations, candidates_checked)`).
- **Depois**
  - `@dataclass class _Busca: description: str; observations: list[dict]; candidates_checked: int = 0`, criado depois da precondição.
  - Os construtores de resposta recebem `busca: _Busca`.
  - Renomear `_alvo_confirmado` → `_registrar_e_responder_alvo_confirmado`, ou separar o registro na memória (`_registrar_alvo`) da resposta (`_resposta_alvo_confirmado`).
- **Por quê** §3, nomes e coesão: um nome de predicado com efeito colateral, como `_prazo_estourado` no 3º/6.

### 11 · menor — `v2_flight_check`: etapas com mais de um papel
- **Onde** `v2_flight_check.py`:
  - :154, `decolar_e_pairar` chama `leg = self.voar_perna() if args.leg_m > 0 else None`;
  - :167-189, `relatorio` imprime e decide `ok`;
  - :75, `def spin(self, cond, timeout_wall: float, publish: bool = False)`.
- **Depois**
  - `main` chama `voar_perna` depois de `decolar_e_pairar`.
  - `def aprovado(self, voo, landed) -> bool`, puro, separado de `imprimir_relatorio`.
  - Dois nomes no lugar do booleano: `spin_ate(cond, t)` e `spin_publicando_ate(cond, t)`.
- **Por quê** §3. É script, por isso `menor`.

### 12 · menor — a regra escrita se afastou do guard
- **Onde**
  - `test_arquitetura.py`:37 inclui `"relogio_missao.py"` em `NUCLEO_PURO`, mas `regras-arquitetura.md`:19 não o lista.
  - `regras-arquitetura.md`:22 (Detector: "Pode importar `ultralytics`, `cv2`, `numpy`"), enquanto `yolo_detector.py`:9-12 importa `sensor_msgs`, `image_utils` e, desde a #75, `tool_defs`.
  - :39 descreve `status_events.py` como "valores enumerados", sem as listas de redação.
- **Depois**
  - Acrescentar `relogio_missao.py` à linha 19.
  - Linha 22: "`ultralytics`, `cv2`, `numpy`, tipos de msg, adaptadores e núcleo puro (vocabulário `ERRO_*`)".
  - Linha 39: acrescentar "e as listas de campos preservados pela redação (`CAMPOS_*`)".
  - Para que isto não se repita, a regra R0 da seção (d).
- **Por quê** O cabeçalho de `regras-arquitetura.md` diz: "Mudança de regra = editar este arquivo **e** o guard no mesmo commit". A #71 editou só o guard.

### 13 · menor — `seeds_fora` não chega ao CSV
- **Onde** `agregar_runs.py`:570 (`"seeds_fora": fy + fx`) × :620-622 (`COLUNAS_CONTRASTES` sem `seeds_fora`).
- **Depois** Inserir `"seeds_fora"` depois de `"n_pares"` em `COLUNAS_CONTRASTES`, e acrescentar um assert em `test_agregar_runs.py` sobre o cabeçalho do `contrastes.csv`.
- **Por quê** §3. O número aparece no terminal e some do artefato que vai para o artigo.

### 14 · menor — fim de linha trocado no schema
- **Onde** f545e75: `manifest-schema.md` (LF em b2fbf26) agora tem "CRLF, CR, LF line terminators" (`file`). `git diff --stat` dá 383 linhas para uma linha nova (`--ignore-cr-at-eol`: 1).
- **Depois** Normalizar para LF num commit `build:` isolado e acrescentar `*.md text eol=lf` (ou `* text=auto`) ao `.gitattributes` do pai.
- **Por quê** §3, organização: um `blame` inútil e um diff ilegível no documento-fonte de um contrato §2.

### 15 · menor — fallbacks silenciosos que o R6 não enxerga
- **Onde**
  - `sensors.py`:306-307: `except Exception:  # noqa: BLE001 - posicao malformada cai no centro do mount` / `return (0.0, 0.0, 0.0)`;
  - :283-284: `except Exception:` / `return`;
  - outros 12 casos com o mesmo formato (lista na seção (d)).
- **Antes** O R6 só pega corpo composto só de `pass`. Por isso a allowlist "zerou", mas engolir exceção com `return`/atribuição continua legal para o guard. `_camera_position` com config malformada põe a câmera no centro do mount sem avisar. Isso é fallback heurístico (§3), e a #58 o oficializou com `noqa`.
- **Depois** `_camera_position` levanta `ValueError(f"sensors.camera.position invalida: {pos_cfg!r}")`, porque config errada deve parar o boot, como `config_loader` já faz. Os demais casos entram na regra R6b proposta em (d), com allowlist por símbolo e issue.
- **Por quê** §3, "Falha explícita… Sem fallback heurístico".

### 16 · informativa — extrações que melhoraram o desenho
- `_camera_graph_spec`/`_publisher_nodes` (`sensors.py`:375-449) devolvem listas puras e não importam `omni`. Um teste sem Isaac poderia afirmar os tópicos do espelho RealSense com `publish_depth` ligado e desligado.
- Também melhoraram o desenho: `RelogioMissao` + `PrazoMissao` (relógio injetável, Protocol no núcleo), `dir_gt_ativo(environ=)`, `classificar_falha_detector`, `ABORT_CAMPO_*` com teste de efeito e `rclpy.ok()` no lugar de `try/except: pass` (`main.py`:234, `sensors_obstacle.py`:162).

### 17 · informativa — worktrees antigos dentro do submódulo
- `git worktree list` mostra `.claude/worktrees/agent-a3bb0fdc7d6aa9b4a` (`exec/sonnet-docs-contratos-60`) e `agent-a9edb32c609dd2526` (`exec/sonnet-codex-26-residuais-55`). `git status` mostra `.claude/` como não rastreado.
- Sugestão: `git worktree prune` depois de remover os dois, e `.claude/` no `.gitignore` do tracking.

## (d) Guard: texto pronto para a #57

> **Proposta do 5º parecer do guardião (2539e72..e74b3a9) para `tests/test_arquitetura.py` e `regras-arquitetura.md` §5.** As mudanças entram juntas, num commit só, com a issue.
>
> **13 — allowlist por símbolo, com teto e sem entrada obsoleta.** Hoje a chave é `"arquivo regra"`. Com isso, uma entrada esconde qualquer violação nova da mesma regra no mesmo arquivo, e uma função listada pode crescer sem limite. Também a entrada pode ficar obsoleta sem aviso (casos 1º/13 e 2º/8). A troca:
>
> ```python
> # chave: "arquivo regra simbolo"; simbolo = funcao (R5/R6), "<modulo>" (R5 de modulo, R1-R4, R7).
> # valor: (issue, teto) - teto = medida maxima aceita (linhas para R5, ocorrencias para R6); None = sem medida.
> ALLOWLIST: dict[str, tuple[str, int | None]] = {}
>
> def _violacao(acc, p, linha, regra, detalhe, *, simbolo="<modulo>", medida=None):
>     chave = f"{_rel(p)} {regra} {simbolo}"
>     _VISTAS.add(chave)
>     entrada = ALLOWLIST.get(chave)
>     if entrada is not None and (entrada[1] is None or medida is None or medida <= entrada[1]):
>         return
>     extra = f" (cresceu: {medida} > teto {entrada[1]} da allowlist {entrada[0]})" if entrada else ""
>     acc.append(f"{_rel(p)}:{linha} {regra} {simbolo} — {detalhe}{extra}")
>
> def test_allowlist_sem_entrada_obsoleta():
>     _VISTAS.clear(); _checar()
>     obsoletas = sorted(set(ALLOWLIST) - _VISTAS)
>     assert not obsoletas, f"entradas da ALLOWLIST que nao cobrem mais nenhuma violacao (remova): {obsoletas}"
>
> def test_allowlist_so_com_issue():
>     for chave, (issue, teto) in ALLOWLIST.items():
>         assert re.fullmatch(r"#\d+", issue), f"ALLOWLIST[{chave!r}] precisa de issue (#N), veio {issue!r}"
>         assert teto is None or teto > 0
> ```
>
> No R5, `simbolo=n.name, medida=tam`. No R6, `simbolo` é a função que contém o `except` (mapa pai→filho do `ast.walk`, ou `"<modulo>"`). §5 de `regras-arquitetura.md`, item 3, passa a dizer: "Dívida aceita entra na allowlist **por símbolo, com issue e teto**. O guard reprova se ela crescer ou ficar obsoleta. A lista só encolhe."
>
> **R0 — a regra escrita e o guard dizem a mesma coisa.** `test_regras_e_guard_coincidem` lê `ROOT.parent / ".zcode/skills/_shared/regras-arquitetura.md"` (`pytest.skip` se o submódulo estiver fora do pai). Na tabela §1, pega os nomes entre crases da coluna "Arquivos" das linhas "Núcleo puro", "Adaptadores de msgs", "Casca ROS" e "App Isaac — puro", e afirma igualdade com `NUCLEO_PURO`, `ADAPTADOR_MSGS`, `CASCA_ROS` e `APP_PURO`. Teria pegado `relogio_missao.py` (achado 12 deste parecer) e o `clock.py` do 1º/14.
>
> **R6b — falha silenciosa sem `pass`.** Um `except` nu, `except Exception` ou `except BaseException` cujo corpo não contém chamada (`ast.Call`) nem `raise`, e não referencia o nome da exceção, é violação, mesmo terminando em `return …`, atribuição ou `continue`. O mínimo aceito é registrar (`print` no app/scripts, logger no pacote). Hoje são 14 ocorrências: `run_manifest.py`:106, `main.py`:387/434/765/786, `poc_ira_people.py`:85/93, `sensors.py`:52/167/191/270/283/306 e `spawn/visuals.py`:33. Elas entram na allowlist por símbolo, com uma issue nova de dívida, ou são corrigidas na mesma entrega.
>
> **R8 — ordem do boot do app declarada no guard, não em teste com `str.index`.** Hoje três testes fazem grep no fonte de `main.py`:
> - `test_ground_truth.py`:372-378 (`_publicar_sessao(False)` antes de `SimulationApp(`, de `_setup_ira_people(` e de `self._setup_world()`);
> - :497-498 (`_gt.erro_de_configuracao(` antes de `SimulationApp(`);
> - `test_scenario_people.py`:511-514 (RNG global proibido).
>
> Esses testes quebram com um comentário ou uma string que contenha o trecho, e não dizem que são regras de arquitetura. Proposta:
>
> ```python
> # R8 - ordem de boot do app (contrato da sessao do GT, issue #54): (antes, depois) por nome da chamada, 1a ocorrencia por AST.
> ORDEM_BOOT_MAIN = (
>     ("_publicar_sessao", "SimulationApp"), ("_gt.erro_de_configuracao", "SimulationApp"),
>     ("_publicar_sessao", "_setup_ira_people"), ("_publicar_sessao", "self._setup_world"),
> )
> # R9 - RNG global proibido no app Isaac e no nucleo: so `random.Random(seed)`.
> RNG_GLOBAL = {"seed", "random", "uniform", "randint", "choice", "shuffle", "gauss", "sample"}
>
> def _primeira_chamada(tree, nome: str) -> int | None:
>     linhas = [n.lineno for n in ast.walk(tree) if isinstance(n, ast.Call) and ast.unparse(n.func) == nome]
>     return min(linhas, default=None)
> ```
>
> `_checar` acrescenta, para `APP / "main.py"`: cada par cujo `antes` falte, ou venha depois do `depois`, gera `R8`. Toda `ast.Call` com `func` igual a `random.<x>`, `x ∈ RNG_GLOBAL`, em `APP` ou `NUCLEO_PURO`, gera `R9`. Os três testes citados saem de `test_ground_truth.py`/`test_scenario_people.py`, e a lista de pares passa a ser a documentação da ordem. `test_main_nao_usa_nome_indefinido` (`test_ground_truth.py`:99-106) também inspeciona o fonte, mas é verificação de nome indefinido. A recomendação é trocá-lo por `pyflakes` (F821) sobre `apps/` no mesmo guard, ou mantê-lo como está, com um comentário dizendo que é uma regressão do C1.
>
> Em `regras-arquitetura.md` §5, acrescentar: "Ordem de inicialização e proibições globais (RNG) são regras do guard (R8/R9), não testes de unidade que leem o fonte; teste de unidade mede efeito."

Dívida que esta entrega paga:
- relógio da missão no núcleo, com `PrazoMissao` (3º/2);
- allowlist zerada: R5 em 5 arquivos e R6 em 8 (#58), com extrações que deram nome às etapas;
- `sys.path` fora da produção, `rig_path_under -> str | None`, `z` validado arredondado, baseline sem `getattr`, `CHARACTERS_PREFIX` em `main.py` e `ira_first_asset` → `ira_eligible` (1º/7, 1º/8, 1º/9, 1º/10, 1º/12, 3º/8);
- `GROUND_TRUTH_SCHEMA` removido (metade de 1º/11) e `clock.py` classificado uma vez (1º/14);
- teste do driver por comando sintético (3º/9);
- todos os contratos residuais do 4º parecer: `ABORT_CAMPO_*`, `TERMINO_*`, chaves de `config.clock`, `PREFIXO_PROBLEMA_SPAWN`, `ENV_GT_DIR`/`dir_gt_ativo`, `classificar_falha_detector` e `ORIGEM_*` (4º/1-6, metade de 4º/10);
- forma do agregador: `formatar_contrastes`, `main` com 72 linhas e teste de tamanho, `ROTULOS_PADRAO`, `seeds_fora` (4º/7-9, 4º/12).

Dívida que esta entrega cria (ou deixa à vista):
- (1) validador de `config.reconstrucao` prometido e ausente → sub-issue da #75, "agregador: aviso de `config.reconstrucao` + `ORIGENS` espelhado";
- (2) relógio da busca e `sim_vivo` fora do núcleo → sub-issue da #71, "relógio da busca em `RelogioMissao`";
- (3) guarda OFFBOARD em quatro cópias → issue nova, "ros_tools: `_guard_offboard` comum (+ `_args_varredura`)";
- (4) e (5) política de redação pura em `status_events.redigir_evento`, listas por natureza, teste derivado dos vocabulários e `NOMES_TOOLS` → sub-issue da #78;
- (6), (7) e (8) contrato do `finished`, `BASE_*`/`TEMPO_BASE_*`/`CLASSE_*` e `TETO_PAREDE_PADRAO_S` → issue nova, "contratos residuais 2";
- (9), (10) e (11) parâmetros e nomes das extrações → anexar à #58 (forma, sem pressa);
- (12) e a seção (d) → #57;
- (13) e (14) → sub-issue da #76 (CSV) e um commit `build:` (fim de linha);
- (15) → #57 (R6b), com `_camera_position` corrigido na sub-issue;
- 16 e 17 informativas, sem issue.

Fora do escopo (funcional, para o Codex/`revisar-codigo`):
- se `mission_stats.vlm_eventos_pool[].tipo` (e `erro_tipo`/`terminal_tool` aninhados, se existirem) pode ser reescrito pela redação com uma chave curta configurada, e se isso afeta algum manifest da c01;
- se `RelogioMissao.iniciar` tratar `deadline_s=0` como "sem orçamento" (`float(deadline_s) if deadline_s else None`, `relogio_missao.py`:29) é o comportamento desejado;
- se `if not rclpy.ok(): rclpy.init()` (`main.py`:234, `sensors_obstacle.py`:162) tem corrida quando dois componentes do app iniciam ao mesmo tempo;
- se o padrão `tabela_latex(rotulos="en")`, antes `"pt"`, mudou alguma tabela já gerada para o artigo;
- se `scripts/v2_recorder.sh`:29, que ignora o `ground_truth_dir` do `sim.yaml`, gera falso aviso de GT ausente.

Veredito: **aprovado com dívida registrada** (issues a abrir: sub-issue da #75 para o achado 1, sub-issue da #71 para o 2, issue nova para o 3, sub-issue da #78 para o 4 e o 5, issue nova "contratos residuais 2" para o 6, o 7 e o 8, #58 para o 9, o 10 e o 11, #57 para o 12, o 15 e a seção (d), sub-issue da #76 para o 13, e um commit `build:` para o 14). Nenhum bloqueante: o guard está limpo com a allowlist vazia, as camadas e a direção das dependências foram respeitadas, não há contrato divergente hoje e o relógio da missão agora está no núcleo. Os três `importante`s são uma promessa de documentação sem código, uma fórmula de relógio anterior que ficou duplicada e uma guarda de segurança anterior que a #58 tocou sem unir.

Para o orquestrador: abrir para executores Sonnet, nesta ordem:
- (i) achado 1, só `agregar_runs.py` + teste + teste cruzado com `ORIGENS`, ou, se decidido, só a frase do schema;
- (ii) achado 3, `_guard_offboard` em `ros_tools` + teste das quatro tools;
- (iii) achado 2, `sim_vivo` + relógio da busca em `RelogioMissao` + `test_relogio_missao.py`/`test_clock_sim.py`;
- (iv) achados 4 e 5, `status_events.redigir_evento`, listas reclassificadas, `NOMES_TOOLS` e teste derivado dos vocabulários, sem `rclpy`;
- (v) achados 6, 7 e 8, constantes de `finished`, de base, de classe e do teto;
- (vi) seção (d) + achados 12 e 15 na #57, guard e `regras-arquitetura.md` no mesmo commit;
- (vii) achados 13 e 14 (CSV e fim de linha);
- (viii) achados 9, 10 e 11 anexados à #58, sem urgência.
