Parecer de arquitetura — npl-drone-tracking `090f3d2..2539e72` (#61, #66, #72, #60 item 4a, #68) + pai `61ddafb..b2fbf26 -- .zcode/skills/{analise-resultados,experimentos,_shared}` (#70, #67, validadores #66/#68), 2026-12-03
Guard: ok (0 violações fora da allowlist; Windows `python -X utf8 tests/test_arquitetura.py` sem saída; WSL `pytest tests/test_arquitetura.py -q` 2 passed; suíte WSL 469 passed, 3 skipped, na árvore de trabalho no início da revisão) | Allowlist: 13 entradas (issue #58), uma ainda obsoleta (`main.py R5`)

Também rodei o guard com a `ALLOWLIST` vazia sobre `git archive 090f3d2` e sobre 2539e72. São 13 violações nos dois, as mesmas. `build_manifest` caiu de 279 para 278 linhas porque `campos_de_validade` e `motivo_ttd_sim_nulo` foram extraídos, e nenhuma função do tracking passou do limite. A única função que cruzou 120 linhas está fora do alcance do guard: `agregar_runs.main`, que foi de 105 para 121 (achado 8). As linhas citadas referem-se a 2539e72 (tracking) e b2fbf26 (pai). O parecer anterior (`ecf0958`) está dentro do intervalo, mas não foi julgado como código. Durante a revisão, o `main` local do submódulo avançou para 49fa051 (merge da #71, `RelogioMissao` + `PrazoMissao`), que fica fora deste alvo e não foi revisado. Por isso o guard foi rodado de novo sobre `git archive 2539e72` (0 fora da allowlist, 13 sem ela), e todas as linhas foram conferidas nesse commit.

## Respostas diretas às perguntas

- **O desenho continua dentro das regras?** Sim. O guard está limpo, a direção das dependências foi respeitada em todos os módulos novos e não há lógica de pontuação fora do núcleo. As cinco entregas pagam a maior parte da dívida registrada nos três pareceres anteriores (ver a tabela de situação no fim).
- **O que acrescentam de dívida?** Um `importante` e nove `menor`es. O `importante` (achado 1) é o critério novo `abort_nao_confirmado`: ele lê do resultado de `safe_abort` três nomes de campo escritos como literais dos dois lados. Os menores são vocabulário que ficou metade em constante e metade em literal, constante declarada no lado errado da seta, a regra de "sessão ativa" com duas portas de entrada, um mapeamento duplicado de exceções do detector e três pontos de forma no agregador.
- **Os módulos pedidos estão na camada certa e com fonte única?**

| Item | Camada | Fonte única | Observação |
| --- | --- | --- | --- |
| `status_events.py` | **certa** (núcleo puro, listado em `NUCLEO_PURO` e em `regras-arquitetura.md` §1/§2) | **sim**. O agente e o `run_manifest` importam `ERRO_TIPO_INFRA_VLM` daqui, e `tests/test_status_events.py`:20-23 prova que o cliente HTTP não é mais o dono | — |
| `boot_markers.py` | **certa** (app puro: stdlib, sem Isaac; em `APP_PURO`) | **sim**. Os três abortos do boot (`main.py`:77, :83, :1070) passam por `fatal()`, e o "pronto" tem um ponto só (:1079). A cópia shell (`isaac_boot.sh`:21-22) é amarrada por `test_marcadores_do_shell_sao_os_do_app` | `print` + `SystemExit` num módulo puro é aceitável: o efeito é o contrato |
| `ler_*` em `run_recorder_core` | **certa** (núcleo puro, ao lado do escritor; a reconstrução importa) | **sim** para os CSV, o `status.log` e os carimbos `_t/_m/_ts` | resíduo no achado 3: as chaves de `config.clock` são declaradas no escritor e lidas como literais pelo scorer |
| `PROBLEMAS_CLOCK` | **certa** (`run_manifest`, que é quem decide) | **sim**. `test_todo_problema_de_clock_emitido_esta_em_problemas_clock` fecha o conjunto, e o espelho do agregador tem teste cruzado (`test_run_manifest.py`:749) | — |
| `TERMINOS` | **certa** | **metade**. Os três valores do aborto são constantes, os outros seis são literais em `_termino` e em `TERMINOS`, e o teste só cobre dois cenários (achado 2) | — |
| `VlmEncerraMissao` | **certa** (núcleo, `vlm_client.py`:89) | **sim**. `ros_tools.execute` (:288) e `_chat_for_next_tool` (:313) usam a base, e há teste de propagação em `test_perception_mode.py`:932-940 | paga o achado 5 anterior |
| redação em `_publish_status` | **certa** (casca, no ponto único de saída do tópico e do log, `v2_vlm_agent_node.py`:94) | **sim**. A regra está em `VlmClient.redigir` (:235), e os outros pontos (`ros_tools.py`:291 para a conversa com o VLM e a memória; `v2_vlm_agent_node.py`:278 e :282 para o logger) são **outras saídas**, não repetição | informativa 11: `_sem_segredos` é recursão pura que poderia ir para o núcleo |
| `caminho_sessao_ativa` | **certa** (contrato `ground_truth`) | **não totalmente**. O escritor (`main.py`:68) não a usa, o nome da variável de ambiente aparece em quatro lugares e o docstring diz "pura", mas a função lê `os.environ` (achado 5) | paga o item 4a da #60 |

| # | Severidade | Onde | Regra | Resumo |
| --- | --- | --- | --- | --- |
| 1 | importante | `ros_tools.py`:1272-1277; `run_manifest.py`:373-381; `tests/test_run_manifest.py`:679-688 | §2 ("nenhum lado inventa campo"; "os dois lados importam ou testam contra ele"), §4 "teste que só repete a implementação" | O critério `abort_nao_confirmado` decide o `termino` lendo `rtl_aceito`/`land_aceito`/`aceito_pelo_servico` como literais, e o escritor os grava como literais. Nenhum teste liga os dois |
| 2 | menor | `run_manifest.py`:73-76, 394-410 | §2 (vocabulário em constante) | `TERMINOS` está fechado e espelhado, mas `_termino` devolve seis valores como literais, e o teste não cobre todos os ramos |
| 3 | menor | `run_recorder_core.py`:25-26 × `run_manifest.py`:297-312 | §2, §1 (direção) | As chaves de `config.clock` são declaradas no escritor (`CLOCK_CAMPOS`), mas o scorer, que não pode importá-lo, as lê como literais |
| 4 | menor | `ground_truth.py`:427; `run_manifest.py`:52, 59 | §2, §4 "dois leitores… parsers diferentes" | O motivo `spawn incompleto` embute `"; "`, que é o `SEPARADOR_MOTIVOS`. `GT_PREFIXO_SPAWN` copia o texto de outro módulo |
| 5 | menor | `ground_truth.py`:180-188; `main.py`:68, 516; `v2_run_recorder.py`:143 | §2 GT (fonte única), §3 nomes, §4 configuração | `caminho_sessao_ativa` lê o ambiente (o docstring diz "pura"), o escritor não a usa e `"V2_GROUND_TRUTH_DIR"` aparece literal em quatro pontos |
| 6 | menor | `ros_tools.py`:567-573 × `yolo_person_node.py`:17-25 | §4 "copiar bloco…" | O mapeamento das exceções do detector para `erro_percepcao` está escrito duas vezes |
| 7 | menor | `agregar_runs.py`:596-605 | §3 coesão | `comparar` monta o texto redirecionando o `stdout` de `imprimir_contrastes` |
| 8 | menor | `agregar_runs.py`:705-825 | §3 (função ≤ 120) | `main` foi de 105 para 121 linhas nesta entrega. O guard não cobre a skill |
| 9 | menor | `agregar_runs.py`:503, 640, 721 | §3 configuração única | Há três padrões diferentes para `rotulos`: `tabela_latex="pt"`, `figuras="en"` e CLI `"en"` |
| 10 | menor | `scripts/reconstruir_manifest.py`:85, 115-119, 143-162; `manifest-schema.md`:93 | §2 manifest (campo novo = doc + validador) | `config.reconstrucao.*_de` tem vocabulário próprio, mas não tem linha no schema e só um valor é constante |
| 11 | informativa | `v2_vlm_agent_node.py`:98-106 | §3 (lógica testável sem ROS) | `_sem_segredos` é puro e mora na casca; os testes dele precisam de `rclpy` |
| 12 | informativa | `agregar_runs.py`:534-539 | §3 falha explícita | `_por_seed` descarta seeds repetidas sem dizer quantas |
| 13 | informativa | `boot_markers.py`, `status_events.py`, `run_recorder_core.ler_*`, `VlmEncerraMissao` | §1, §2 | Quatro contratos declarados no lugar certo, cada um com teste pelo efeito. Bom movimento |

### 1 · importante — o critério `abort_nao_confirmado` lê campos que ninguém declara
- **Onde**
  - Escritor, `ros_tools.py`:1272-1277: `"aceito_pelo_servico": bool(usado["aceito"]),` … `"rtl_aceito": rtl["aceito"],` … `"land_aceito": None if land is None else land["aceito"],`.
  - Leitor, `run_manifest.py`:380: `if any(r.get(k) is True for k in ("rtl_aceito", "land_aceito", "aceito_pelo_servico")):`.
  - Testes:
    - `tests/test_run_manifest.py`:679-688 monta os resultados de `safe_abort` **à mão**, com os mesmos literais;
    - `tests/test_perception_mode.py`:541 confere `r["rtl_aceito"]` do escritor, também como literal;
    - nenhum teste passa o resultado real de `V2RosTools.safe_abort` por `build_manifest`.
- **Antes**
  - A forma do que a #68 fez está certa: a decisão fica no scorer (núcleo) e o `termino` novo entrou em `TERMINOS`, no schema, no doc e no validador.
  - Só que o valor novo de `resultado.termino` (`abort_recusado` × `abort_nao_confirmado`) depende de três nomes de campo de um `tool_result`, escritos como literais nos dois lados.
  - Se o escritor renomear um campo (por exemplo, `aceito_pelo_servico` → `aceito`), todo aborto "aceito sem confirmação" passa a sair `abort_recusado`, e os dois testes continuam verdes, porque cada um testa contra a sua própria cópia do texto.
  - É a mesma classe de defeito que os pareceres anteriores fecharam para `erro_percepcao` e `motivo_ttd_sim_nulo`.
- **Depois**
  - Em `tool_defs.py`, onde já mora o vocabulário dos resultados de tool (`ERRO_*`):
    - `ABORT_CAMPO_ACEITO_SERVICO = "aceito_pelo_servico"`;
    - `ABORT_CAMPO_RTL_ACEITO = "rtl_aceito"`;
    - `ABORT_CAMPO_LAND_ACEITO = "land_aceito"`;
    - `ABORT_CAMPOS_ACEITO = (ABORT_CAMPO_RTL_ACEITO, ABORT_CAMPO_LAND_ACEITO, ABORT_CAMPO_ACEITO_SERVICO)`.
  - `ros_tools.safe_abort` passa a escrever com essas constantes e `run_manifest._abort_aceito` passa a ler `ABORT_CAMPOS_ACEITO`. As duas importações são núcleo → núcleo e casca → núcleo, então a direção está certa.
  - Teste de efeito em `test_perception_mode.py`, na tabela parametrizada de `test_safe_abort_so_e_ok_com_modo_observado_no_px4`:
    - empacotar `t.safe_abort(...)` como evento `tool_result` e passar por `rm.build_manifest`;
    - afirmar o `termino` esperado por linha: confirmado → `land_seguranca`; aceito sem confirmação → `abort_nao_confirmado`; nada aceito → `abort_recusado`.
  - Na tabela §2 de `regras-arquitetura.md`, acrescentar a linha "Resultado de `safe_abort` (`ok`, `*_aceito`, `*_confirmado_px4`) | `ros_tools.py` | `run_manifest.py` | `tool_defs.ABORT_CAMPO_*`".
- **Por quê** §2: o vocabulário vive em constantes do módulo-fonte e os dois lados importam essas constantes ou testam contra elas. Hoje cada lado testa contra a sua própria cópia. É `importante` e não `bloqueante` porque o contrato não diverge hoje: os textos são iguais e nenhuma run gravada tem aborto. Mas é a decisão de pontuação mais nova da entrega, e ela está sem amarra.

### 2 · menor — `TERMINOS` é metade constante e metade literal
- **Onde**
  - `run_manifest.py`:73-76: `TERMINOS = frozenset({"complete_task", TERMINO_LAND_SEGURANCA, …, "falha_decolagem", "timeout_passos", "timeout_tempo", "sem_tool_call", "erro"})`.
  - `_termino` (:394, 401, 403, 405, 407, 409, 410) devolve esses seis valores como literais.
  - `test_o_vocabulario_do_termino_cobre_o_que_o_builder_emite` (`test_run_manifest.py`:702-705) só exercita dois cenários.
- **Depois**
  - Criar `TERMINO_COMPLETE_TASK`, `TERMINO_FALHA_DECOLAGEM`, `TERMINO_TIMEOUT_TEMPO`, `TERMINO_TIMEOUT_PASSOS`, `TERMINO_SEM_TOOL_CALL` e `TERMINO_ERRO`, e usá-los em `_termino` e em `TERMINOS`.
  - Trocar o teste por um que percorra um caso por ramo e afirme `{termino de cada caso} == rm.TERMINOS`, como `test_todo_problema_de_clock_emitido_esta_em_problemas_clock` (:715-721) já faz para o clock.
- **Por quê** §2. Do jeito atual, um valor novo em `_termino` que não entre em `TERMINOS` só é descoberto quando o agregador reprova a run.

### 3 · menor — as chaves de `config.clock` são declaradas do lado errado da seta
- **Onde**
  - `run_recorder_core.py`:25-26 (`CLOCK_CAMPOS = ("mensagens", "regressoes", "congelado_s", "pausa_max_s")`, `CLOCK_SEM_MENSAGENS = {...}`).
  - `run_manifest.avaliar_clock` (:297 `clock.get("mensagens", 0)`, :302 `"regressoes"`, :307 `"congelado_s"`, :312 `"pausa_max_s"`).
- **Antes** O achado 6 anterior (formato da run) foi pago: há um parser só, ao lado do escritor. Mas `config.clock` é um formato do **manifest**, e quem o interpreta é o scorer. Como `run_recorder_core` importa `run_manifest` (:17), o scorer não pode importar a constante e continua com literais. A "fonte única" ficou com o escritor, e o leitor que decide a validade não a vê.
- **Depois**
  - Mover `CLOCK_CAMPOS` e `CLOCK_SEM_MENSAGENS` para `run_manifest.py`, ao lado de `PROBLEMAS_CLOCK` e `CLOCK_RECONSTRUIDO_SEM_TELEMETRIA`, com nomes por chave (`CLOCK_MENSAGENS = "mensagens"`, …), e usá-los em `avaliar_clock`.
  - `run_recorder_core` e `reconstruir_manifest.py` passam a importar de `run_manifest`. `tests/test_formato_run.py`:58-59 continua valendo.
- **Por quê** §2 e §1: a constante mora no módulo que todos podem importar.

### 4 · menor — um motivo contém o separador de motivos
- **Onde**
  - `ground_truth.py`:427 (`return "spawn incompleto: " + "; ".join(spawn.get("diagnostico") or [...])`).
  - `run_manifest.py`:52 (`SEPARADOR_MOTIVOS = "; "`) e :59 (`GT_PREFIXO_SPAWN = "spawn "`).
  - Os leitores que partem pelo separador: `reconstruir_manifest._gt_problema_legado` (:103) e `agregar_runs.reexecutar_infra_vlm` (:197).
- **Antes**
  - Com dois diagnósticos, `motivo_invalida` vira `"ground_truth: spawn incompleto: A; B; outro"`. Os dois parsers veem `B` como um motivo à parte.
  - Hoje o efeito é nulo: `B` não tem prefixo, e o caminho estruturado `config.ground_truth.problema` substituiu o parse.
  - Mesmo assim, `GT_PREFIXO_SPAWN` copia o começo de dois textos de `ground_truth.problema_de_spawn`. Um "Spawn" com maiúscula ou "spawn:" deixaria o motivo de ser recalculável, sem nenhum teste falhar.
- **Depois**
  - Em `ground_truth.py`, criar `PREFIXO_PROBLEMA_SPAWN = "spawn "` (usado nas duas linhas de `problema_de_spawn`) e juntar os diagnósticos com `", "`.
  - `run_manifest` passa a importar `PREFIXO_PROBLEMA_SPAWN` no lugar de `GT_PREFIXO_SPAWN`.
  - Teste: GT com dois diagnósticos de spawn → `len(m["motivo_invalida"].split(rm.SEPARADOR_MOTIVOS))` igual ao número de motivos.
- **Por quê** §2 ("nenhum lado inventa campo") e §4: um texto que é partido por dois leitores precisa de um separador que o escritor nunca produz dentro de um item.

### 5 · menor — a regra de "sessão ativa" tem duas portas de entrada
- **Onde**
  - `ground_truth.py`:180-188: `def caminho_sessao_ativa(cfg_dir, project_root, env_dir=None)`, com o docstring "Funcao pura usada pelo recorder" e `env_dir = os.environ.get("V2_GROUND_TRUTH_DIR")`.
  - O escritor, `main.py`:68, faz `_gt.caminho_sessao(os.environ.get("V2_GROUND_TRUTH_DIR"), …)`.
  - O mesmo literal de variável de ambiente aparece também em `main.py`:516 e `v2_run_recorder.py`:143.
- **Antes**
  - O item 4a foi pago: o teste agora é de efeito, e o recorder chama uma função do contrato.
  - Mas a função nova não é pura (lê o ambiente) e inverte a ordem dos parâmetros de `caminho_sessao` (`env_dir` vai para o fim).
  - O escritor do marcador continua montando a mesma regra à mão. Hoje os dois concordam porque `caminho_sessao_ativa` delega a `caminho_sessao`, mas a política "env > sim.yaml > padrão" tem quatro pontos que leem o ambiente.
- **Depois**
  - Em `ground_truth.py`: `ENV_GT_DIR = "V2_GROUND_TRUTH_DIR"` e `def dir_gt_ativo(cfg_dir: str | None, project_root: Path, *, environ: Mapping[str, str] = os.environ) -> Path`.
  - `caminho_sessao_ativa` e um novo `caminho_gt_ativo(cfg_dir, root, terrain, seed)` derivam de `dir_gt_ativo`.
  - `main.py`:68 e :516 e `v2_run_recorder.py`:143 passam a chamá-las.
  - Docstring: "lê `ENV_GT_DIR` de `environ` (injetável no teste)".
- **Por quê** §2 (o contrato do GT tem fonte única para escritor e leitor) e §3 ("nome que mente").

### 6 · menor — o mapeamento das falhas do detector está escrito duas vezes
- **Onde**
  - `ros_tools.py`:567-573: `except DetectorIndisponivel` → `ERRO_DETECTOR_INDISPONIVEL`; `except ImagemInvalida` → `ERRO_IMAGEM_INVALIDA`.
  - `yolo_person_node.py`:17-25: `classificar_falha_detector`, com os mesmos dois ramos.
- **Antes** A #72 fez certo ao tirar o vocabulário do detector (achado 3 do 1º parecer): o detector levanta exceções tipadas e a casca traduz. Mas a tradução ficou em duas cascas. Uma terceira exceção do detector exigiria lembrar dos dois lugares.
- **Depois** Mover `classificar_falha_detector(exc) -> dict | None` para `yolo_detector.py`, ao lado das exceções, importando `tool_defs.ERRO_*`. O detector importa o núcleo puro, que é a direção permitida. `ros_tools._run_yolo_detection` e o nó avulso passam a usar `except (ImagemInvalida, DetectorIndisponivel) as exc: return classificar_falha_detector(exc)`. O teste do nó (`test_yolo_person_node.py`) continua valendo.
- **Por quê** §4 ("copiar bloco… → compor com helpers").

### 7 · menor — o texto da comparação é montado capturando o `stdout`
- **Onde** `agregar_runs.py`:596-605 (`import contextlib`, `import io` … `with contextlib.redirect_stdout(buf): imprimir_contrastes(...)`).
- **Depois** Criar `formatar_contrastes(linhas: list[dict], familia: bool) -> str` (pura, devolve as linhas). `imprimir_contrastes` vira `print(formatar_contrastes(...))` e `comparar` devolve `formatar_contrastes(contrastes(...), False)`.
- **Por quê** §3 coesão. Formatar e escrever são duas responsabilidades, e capturar o `stdout` para obter um valor é dependência invertida, que quebra com qualquer `print` de diagnóstico dentro da função.

### 8 · menor — `agregar_runs.main` passou do limite nesta entrega
- **Onde** `agregar_runs.py`:705-825 (121 linhas; eram 105 em 61ddafb).
- **Depois**
  - Extrair o bloco `if a.saida:` (:783-823) para `_exportar(a, ag, runs, linhas_contr, nome) -> None`, e o laço das baselines (:789-799) para `_contrastes_pedidos(ag, condicao, baselines) -> list[dict]`.
  - Informativa: `test_agregar_runs.py` pode ganhar um teste de tamanho (AST, ≤ 120) para a skill, que o guard do submódulo não alcança.
- **Por quê** §3 ("Funções ≤ 120 linhas"). O agregador é o leitor do contrato §2, e a regra vale para ele mesmo fora do guard.

### 9 · menor — três padrões diferentes para os rótulos
- **Onde** `agregar_runs.py`:503 (`def tabela_latex(..., rotulos: str = "pt")`), :640 (`def figuras(..., rotulos: str = "en")`) e :721 (`--rotulos ... default="en"`).
- **Depois** Criar `ROTULOS_PADRAO = "en"` (ao lado de `MODOS_ROTULOS`) e usá-la nos três pontos, ou tornar `rotulos` um argumento nomeado obrigatório nas duas funções.
- **Por quê** §3 (configuração em um lugar só). Quem chamar `tabela_latex` direto (teste, notebook) recebe nomes em português, enquanto a figura do mesmo artigo sai em inglês.

### 10 · menor — `config.reconstrucao` tem vocabulário próprio sem schema
- **Onde**
  - `reconstruir_manifest.py`:154-162 grava `config.reconstrucao = {script, em, config_de, clock_de, gt_problema_de, yolo_conf_min_de}`.
  - Valores: `ORIGEM_GT_CONFIG` (:85) é constante; `"argumento"`, `"manifest_anterior"` e `"padrao_protocolo"` (:115-119) e `"sem_telemetria"`/`"manifest_anterior"` (:143, 147, 157) são literais.
  - `manifest-schema.md` só cita `config.reconstrucao.yolo_conf_min_de`, de passagem, em :93.
- **Depois**
  - Uma linha em `manifest-schema.md` ("Campos aditivos") para `config.reconstrucao`, com o vocabulário de cada `*_de`.
  - Constantes `ORIGEM_*` no script para todos os valores.
  - Em `validar_aditivos`, um aviso (não reprovação) quando `config.reconstrucao` existe, para a análise saber quais runs foram reescritas.
- **Por quê** §2 ("campo novo = teste + linha no doc + validador do agregador"). O bloco já chega aos manifests da c01 (`run_011_3`, `run_022_6`).

### 11 · informativa — redação recursiva na casca
- `_sem_segredos` (`v2_vlm_agent_node.py`:98-106) não depende do ROS. Como `vlm_client.redigir_estrutura(valor: Any, redigir: Callable[[str], str]) -> Any`, ela seria testada sem `rclpy`; hoje `test_agent_node.py` faz `importorskip("rclpy")`. O ponto de aplicação está certo.

### 12 · informativa — `_por_seed` descarta sem avisar
- `agregar_runs.py`:539 (`if s_ is not None and len(vs) == 1`): seeds repetidas na mesma condição saem do pareamento, e só `n_pares` denuncia. Sugestão: devolver também `descartadas: int` e imprimir "n_pares=… (k seeds repetidas fora)".

### 13 · informativa — contratos declarados
- `boot_markers.py` substituiu cinco regex de texto de log por dois marcadores declarados, com teste ponta a ponta em processo real (`test_fatal_real_do_modulo_e_reconhecido_pelo_driver`) e controle negativo (`test_mensagens_de_px4_ja_nao_sinalizam_pronto`).
- `status_events.py` tirou o vocabulário de evento do transporte HTTP.
- `ler_*` + `FormatoRunErro` acabaram com o `None` mudo da reconstrução.
- `VlmEncerraMissao` transformou uma lista repetida à mão numa hierarquia.
- `ira_selected_assets` recebe o listador injetado, e o app só adapta `omni.client`.

## Situação de todos os achados dos três pareceres anteriores

### 1º parecer (22b8219..1930cd5)
| # | Situação |
| --- | --- |
| 1 (docs de contrato) | **pago** (#60). O item 4a também: `test_ground_truth.py`:520 e :561 agora são testes de efeito |
| 2 (registro único do frame) | **pago** (#61): `_last_image` virou propriedade derivada de `_frame_reg` (`ros_tools.py`:329-333) e `_image_recv_wall` sumiu |
| 3 (`erro_percepcao` sem fonte) | **pago** (#61, #72): `tool_defs.ERRO_*` e `ERROS_PERCEPCAO`, e o detector levanta exceções tipadas. Resíduo no achado 6 |
| 4 (testes por grep/AST) | **pago** nos dois testes citados. Restam verificações de **ordem** no fonte de `main.py` (`test_ground_truth.py`:375-378, :498), anteriores e fora do achado; candidatas a regra do guard |
| 5 (`round` antes de validar) | **pago** (#61): idade bruta comparada, arredondada só na saída (`ros_tools.py`:558, 655, 660) |
| 6 (`build_manifest` cresce) | **metade paga**: `campos_de_validade` e `motivo_ttd_sim_nulo` extraídos (278 linhas); continua na allowlist (#58) |
| 7 (`_gt_mod` com `sys.path`) | **aberto** (`scenario_people.py`:39-46) |
| 8 → 2º/11 (`str \| bool`) | **aberto** (`scenario_people.py`:461 `rig_path_under(...) -> str \| bool`) |
| 9 (baseline `getattr`/default duplicado) | **aberto** (`baseline_varredura.py`:101, 182, 273) |
| 10 (`z` antes do arredondamento) | **aberto** (`scenario_people.py`:291 valida `z`, :293 arredonda) |
| 11 (seeds/`GROUND_TRUTH_SCHEMA`) | **aberto** (`scenario_people.py`:36; `ground_truth.py`:75) |
| 12 (`"/Isaac/People/Characters"` literal) | **aberto** (`main.py`:1056) |
| 13 (granularidade da allowlist) | **aberto** |
| 14 (`clock.py` classificado duas vezes) | **metade paga**: entrou na linha "App Isaac — puro" (`regras-arquitetura.md`:24), mas continua também na linha "App Isaac" (:23). Tirar de :23 |
| 15 (`waits.esperar_condicao`) | **aberto** |

### 2º parecer (1930cd5..a0710d2)
| # | Situação |
| --- | --- |
| 1 (validade na reconstrução) | **pago**: o mínimo na #63 e na #68 (prefixo + `gt_motivo_recalculavel`) e o estrutural na #66 (`config.ground_truth.problema` e `config.yolo_conf_min` gravados e lidos, origem em `config.reconstrucao`) |
| 2 (boot por texto de log) | **pago** (#66, `boot_markers.py`) |
| 3 (re-executar, schema) | pago antes |
| 4 (`MOTIVOS_TTD_SIM_NULO` só no leitor) | **pago** (#61): constantes e `motivo_ttd_sim_nulo` no escritor, teste pela CLI do agregador (`test_run_manifest.py`:642) |
| 5 (vocabulário de evento no cliente HTTP) | **pago** (#66, `status_events.py`) |
| 6 (formato do diretório da run) | **pago** (#66, `ler_*`, `CARIMBO_*`, `*_CSV_CAMPOS`). Resíduo no achado 3 |
| 7 (condição/seed/`_num`) | **pago**: `seed_do_run` com erro explícito e `FormatoRunErro` no lugar do `None` mudo |
| 8 (allowlist `main.py R5` obsoleta) | **aberto**: com a allowlist vazia, `main.py` não tem nenhuma violação R5 |
| 9, 10 | pagos antes |
| 11 (`rig_path_under`) | **aberto** (ver 1º/8) |
| 12 (`build_manifest` crescendo) | **resolvido nesta entrega** (279 → 278) |
| 13 (catálogo de scripts) | **pago** (`arquitetura-v2.md`:95-108) |

### 3º parecer (a0710d2..090f3d2)
| # | Situação |
| --- | --- |
| 1 (semântica do aborto sem doc) | **pago** (#68): docstring (`ros_tools.py`:1238-1243), comentário do scorer, `gravacao_runs.md`:231-237 e :333, `manifest-schema.md`:109 e :125-128, `MODO_LAND` em `land` (:1222) e `ABORT_ACAO_*` nos testes. Acrescentou `abort_nao_confirmado` (resíduo no achado 1) |
| 2 (relógio da missão na casca, `RelogioMissao`) | **aberto (#71, não executado)**. Só o passo mínimo foi feito: `deadline_remaining` considera o teto de parede, com teste (`test_perception_mode.py`:972-983, que exige `rclpy`). O relógio continua em `V2RosTools`, a fórmula do teto de parede está repetida em `deadline_exceeded` (:235) e `deadline_remaining` (:246), e o núcleo passou a depender ainda mais do `restante` injetado (`vlm_client._timeout_da_requisicao`, :537-542). Não é bloqueante: a issue existe e a mudança é o passo mínimo que o parecer anterior autorizou. A partir daqui, qualquer outra linha de relógio em `ros_tools` fora da #71 é bloqueante. O commit 49fa051 (fora do alvo) diz pagar este achado; conferir no próximo parecer |
| 3 (`gt_problema` por prefixo largo, separador literal) | **pago** (#66/#68): `SEPARADOR_MOTIVOS`, `PREFIXO_MOTIVO_GT`, `GT_MOTIVOS_RECALCULAVEIS`, caminho estruturado e espelho com teste cruzado. Resíduo no achado 4 |
| 4 (`telemetria_ausente` sem schema, homônimo) | **pago** (#68): `reconstruido_sem_telemetria`, `PROBLEMAS_CLOCK`, schema, validador e teste cruzado |
| 5 (exceções terminais repetidas) | **pago** (#68, `VlmEncerraMissao` + teste em `ros_tools`) |
| 6 (`_prazo_estourado` com efeito) | **pago no passo mínimo** (`_encerrar_se_prazo_estourou`). A evolução opcional (`finished` num ponto só) segue aberta, sem dívida registrada |
| 7 (redação caso a caso) | **pago** (#68, `_publish_status` + `_sem_segredos`) |
| 8 (`ira_first_asset` reescreve a extensão) | **aberto** (`scenario_people.py`:140-141 ainda tem `in ("usd", "usda")`; `IRA_ASSET_EXT` em :118) |
| 9 (teste do driver por grafia) | **aberto** (`test_isaac_boot.py`:146-151 ainda parte o texto de `campanha.sh`). A parte "textos de log copiados" foi paga por `boot_markers` |
| 10 (vocabulário de `outcome`) | **pago** (#68, `DESFECHO_*` + `gravacao_runs.md`:188) |
| 11 | informativa, sem mudança |

Dívida que esta entrega paga:
- boot declarado (`boot_markers`) no lugar de cinco regex de log (2º/2);
- vocabulário de evento fora do cliente HTTP (`status_events`) (2º/5);
- formato da run com um parser só, erro de formato explícito, seed com erro explícito (2º/6, 2º/7);
- validade da reconstrução lida de campos estruturados (2º/1 estrutural, 3º/3);
- `MOTIVOS_TTD_SIM_NULO` com fonte no escritor (2º/4);
- `erro_percepcao` com fonte única, frame com estado único e idade bruta (1º/2, 1º/3, 1º/5);
- testes do GT por efeito (1º/4, item 4a da #60);
- semântica do aborto documentada (3º/1);
- `config.clock` renomeado, fechado e validado (3º/4);
- `VlmEncerraMissao` (3º/5), redação no ponto de saída (3º/7), `DESFECHO_*` (3º/10) e nome honesto em `_encerrar_se_prazo_estourou` (3º/6);
- catálogo de scripts em `arquitetura-v2.md` (2º/13);
- `deadline_remaining` coerente com o teto (passo mínimo de 3º/2).

Dívida que esta entrega cria:
- (1) campos de aceite do `safe_abort` sem constante nem teste que una escritor e leitor → sub-issue da #68, "contrato: `ABORT_CAMPO_*` em `tool_defs` + teste de efeito `safe_abort` → `termino`";
- (2)-(5) vocabulário e contratos residuais → sub-issue "contratos residuais", com:
  - `TERMINO_*` completo e teste por ramo;
  - chaves de `config.clock` em `run_manifest`;
  - `PREFIXO_PROBLEMA_SPAWN` e diagnósticos sem `"; "`;
  - `ENV_GT_DIR`/`dir_gt_ativo` e o escritor usando `caminho_sessao_ativa`;
- (6) mapeamento das falhas do detector duplicado → junto da sub-issue anterior, ou anexado à #72;
- (7)-(9) forma do agregador → sub-issue da #70, "agregador: `formatar_contrastes`, `_exportar`, `ROTULOS_PADRAO`";
- (10) `config.reconstrucao` no schema, com `ORIGEM_*` → junto da sub-issue anterior (é do pai e do tracking);
- 11-12 informativas, sem issue.

Fora do escopo (funcional, para o Codex/`revisar-codigo`):
- se imprimir `[boot] PRONTO` **antes** do `timeline.play()` muda o momento em que o driver sobe o PX4 em relação ao lockstep (antes o driver esperava a mensagem do Pegasus);
- se a redação por prefixo (`PREFIXO_CHAVE_MIN = 6`, `vlm_client.py`:248) apaga palavras comuns que por acaso são o começo de uma chave, e quanto custa o `re.sub` por token em cada `/v2/status`;
- se `_timeout_da_requisicao` na base `simulacao`, com o `/clock` mais lento que a parede, corta requisições que ainda caberiam no orçamento;
- se `_gt_problema_legado`, ao devolver só o **primeiro** motivo não recalculável, perde um segundo motivo do recorder;
- a correção estatística de `wilcoxon_pareado` (p exato até 25 pares), da continuidade em `mann_whitney` (`min(0.0, …)`) e do Holm com NaN.

Veredito: **aprovado com dívida registrada** (issues a abrir: sub-issue da #68 para o achado 1; sub-issue "contratos residuais" para 2-6 e 10; sub-issue da #70 para 7-9; #71 segue aberta para o 3º/2; #58 recebe 1º/7-13, 1º/15, 2º/8 e 3º/8-9). Nenhum bloqueante: o guard está limpo, as camadas e a direção das dependências foram respeitadas em todos os módulos novos, não há contrato divergente hoje, a lógica de pontuação continua no núcleo e o crescimento do relógio em `ros_tools` é o passo mínimo autorizado, com issue (#71).

Para o orquestrador: abrir para executores Sonnet, nesta ordem:
- (i) achado 1, sub-issue da #68, só `tool_defs`, `ros_tools.safe_abort`, `run_manifest._abort_aceito`, teste de efeito e a linha nova em `regras-arquitetura.md` §2;
- (ii) achados 2-6 e 10, sub-issue "contratos residuais" (núcleo + `main.py`:68/516 + `v2_run_recorder.py`:143 + `yolo_detector`/`yolo_person_node` + script + `manifest-schema.md`);
- (iii) achados 7-9, sub-issue da #70 (só o agregador e o teste dele);
- (iv) executar a #71 (`RelogioMissao` + `PrazoMissao`) antes de qualquer outra mudança de prazo;
- (v) anexar à #58: a entrada obsoleta `main.py R5`, a linha duplicada de `clock.py` em `regras-arquitetura.md`:23, `ira_first_asset`→`ira_eligible` e o teste de `campanha.sh` por grafia.
