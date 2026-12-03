Parecer de arquitetura — npl-drone-tracking `1930cd5..a0710d2` (#57 guard, #59, #60, #62; HEAD de revisão a0710d2), 2026-12-03
Guard: ok (0 violações fora da allowlist; Windows `python -X utf8 tests/test_arquitetura.py` sem saída; WSL `pytest tests/test_arquitetura.py -q` 2 passed) | Allowlist: 13 entradas (issue #58), uma delas já obsoleta (achado 8)

Também rodei o guard com a `ALLOWLIST` vazia sobre `git archive` de 1930cd5 e de a0710d2. Em 1930cd5 eram 14 violações e em a0710d2 são 13, nenhuma nova. `main.py::_setup_ira_people` caiu de 125 para menos de 120 linhas (dívida paga), mas `run_manifest.py::build_manifest` cresceu de novo, de 276 para 279 linhas (achado 12).

## Respostas diretas às perguntas

- **O achado 1 do parecer anterior foi pago pela #60?** Sim, exceto o item 4a, que continua pendente: `tests/test_ground_truth.py`:545 ainda verifica a grafia do código (`"_gt_explicito" not in ast.unparse(metodo)`), e :523 também (item 4b). Os três "> 10 s" sumiram (`gravacao_runs.md`:264 e :347 e `manifest-schema.md`:105 dizem "≥ 10 s, valor bruto"). `t_primeira_deteccao_sim_motivo_nulo` está nos dois docs e no validador. O vocabulário de `erro_percepcao` está em `gravacao_runs.md`:416-421. O GT (sessão fatal, `first_active_mesh`, rig, `asset_exclude` exato, colisão, `seed: null`, censo no fallback) e `sem_assinante_status` foram documentados.
- **A reconstrução reutiliza `build_manifest` ou duplica o recorder?** Ela reutiliza `build_manifest`, e não há pontuação duplicada. O que ficou duplicado é a **leitura do formato da run** (cabeçalhos CSV, chaves do `clock`, carimbos `_t/_m/_ts`), sem constante compartilhada com `run_recorder_core` (achado 6). O mais importante: a reconstrução **perde a validade decidida fora de `build_manifest`** (o `gt_problema` do recorder), porque essa decisão não fica gravada no disco (achado 1).
- **Os vocabulários novos estão em constantes e documentados?**
  - `erro_tipo`: sim. Está em `vlm_client.ERRO_TIPO_INFRA_VLM`, o agente e o manifest importam a mesma constante, e está documentado. O módulo onde mora não é o certo (achado 5).
  - Motivo de infra: sim. Está em `run_manifest.MOTIVO_INFRA_VLM` e documentado. Mas o doc e o comentário prometem um grupo "re-executar" que o agregador não tem, e `manifest-schema.md` não lista o motivo (achado 3).
  - `MOTIVOS_TTD_SIM_NULO`: existe **só no leitor** (agregador). O escritor ainda usa literais, e nenhum teste amarra os dois lados (achado 4).
- **`isaac_boot.sh` é a camada certa?** Sim. Ficou em `scripts/lib/`, é carregado pelo driver e testado sem Isaac (`tests/test_isaac_boot.py`). A espera é por condição observável e não por `sleep` fixo. O problema é o **contrato** com o app: ele é feito de trechos de texto de log, sem fonte única, e o marcador de "pronto" é um pedaço de duas mensagens que não foram feitas para isso (achado 2).

| # | Severidade | Onde | Regra | Resumo |
| --- | --- | --- | --- | --- |
| 1 | importante | `scripts/reconstruir_manifest.py`:100-151 (`invalida_motivo` :144; `gt_problema` ausente); `run_recorder_core.py`:198, 244 | §2 manifest (fonte única), §3 falha explícita, §3 "runs nunca editados à mão" | A reconstrução descarta o `ground_truth: …` do manifest anterior e assume `yolo_conf_min=0.5`. Uma run inválida por GT pode voltar válida sem aviso |
| 2 | importante | `scripts/lib/isaac_boot.sh`:14, 20, 28; `main.py`:76, 83, 635; `spawn/drone_spawner.py`:207 | §2 ("nenhum lado inventa campo"), §4 (esperar condição **declarada**) | O protocolo app→driver é feito de 5 textos de log copiados como regex. "Pronto" = trecho de duas mensagens de PX4 |
| 3 | importante | `docs/gravacao_runs.md`:301-302; `run_manifest.py`:31-32; `.zcode/skills/experimentos/references/manifest-schema.md`:166-171 | §2 manifest (doc + validador do agregador) | O doc diz que o agregador "filtra pelo prefixo … para o grupo re-executar", e isso não existe. O schema da skill não lista o motivo novo |
| 4 | importante | `run_manifest.py`:501; `.zcode/skills/analise-resultados/scripts/agregar_runs.py`:56-58 | §2 ("vocabulário em constantes do módulo fonte; os dois lados importam ou testam contra ele") | O vocabulário `motivo_nulo` vive como constante no leitor e como literal no escritor, sem teste que ligue os dois |
| 5 | menor | `vlm_client.py`:39-42, 494, 497; `run_manifest.py`:22 | §2 eventos (fonte `run_recorder_core`), §3 coesão | O vocabulário do evento `error` mora no cliente HTTP, e o scorer importa o módulo de transporte. `"timeout"`/`"url_error"` aparecem como constante e como literal |
| 6 | menor | `reconstruir_manifest.py`:40, 68-81, 84-97; `run_recorder_core.py`:101-116, 122-124, 206, 209, 226-227 | §2 ("nenhum lado inventa campo"), §4 "dois leitores…" | O formato do diretório da run (CSV, `clock`, `_t/_m/_ts`) é escrito num módulo e lido em outro, sem constantes comuns |
| 7 | menor | `reconstruir_manifest.py`:39, 61-65, 130; `scripts/win/campanha.sh`:83 | §3 configuração única; falha explícita | `CONDICAO_POR_MODO` inverte (sem `varredura_fixa`) o `case` do driver; a seed vem do nome do diretório; `_num` devolve `None` sem avisar |
| 8 | menor | `tests/test_arquitetura.py`:53 | §5 ("a lista só encolhe") | `"apps/isaac_app/standalone/main.py R5": "#58"` não cobre mais nenhuma violação e esconderia uma função longa nova em `main.py` |
| 9 | menor | `v2_vlm_agent_node.py`:198-199 × 243-247 | §4 "copiar bloco…" | `_finish_infra_vlm` repete à mão o par executar+publicar `tool_result` do laço |
| 10 | menor | `.env.example`:48; `docs/gravacao_runs.md`:147 | §3 configuração, §4 "chave em código" | `LVLM_INFRA_RETRIES`/`LVLM_INFRA_BACKOFF_S` não aparecem no `.env.example` nem na tabela de variáveis |
| 11 | menor | `scenario_people.py`:396, 420 | §3 nomes/tipos | O achado 8 anterior mudou de lugar: `rig_path_under(...) -> str \| bool` e `tem_personagem: Callable[[str], Any]` |
| 12 | informativa | `run_manifest.py`:329 (`build_manifest`, 279 linhas) | §3, §5 | Cresceu 3 linhas sob a allowlist por arquivo (o achado 13 anterior continua valendo) |
| 13 | informativa | `.zcode/skills/_shared/arquitetura-v2.md`:86-97 | — | `campanha.sh`, `isaac_boot.sh` e `reconstruir_manifest.py` não aparecem em "Scripts operacionais" |

### 1 · importante — a reconstrução perde a validade que não está no disco
- **Onde**
  - `scripts/reconstruir_manifest.py`:144 (`invalida_motivo=str(terminal.get("error") or "") if terminal.get("sintetico") else ""`);
  - a chamada a `build_manifest` (:133-151) não passa `gt_problema`;
  - :101 e :182: `yolo_conf_min` padrão `CONF_MIN_C01`.
  - No recorder, `gt_problema` vem de `_carregar_gt()` (`run_recorder_core.py`:198), que depende de `sessao_atual.json` **no instante do `started`**, e entra só como texto em `motivo_invalida` (`run_manifest.py`:418-419). `config.ground_truth` (`ground_truth.proveniencia`) não guarda o problema.
- **Antes** O docstring (:12-14) diz que "a pontuação e a validade vêm SEMPRE de `build_manifest`". Só que uma parte da validade (a sessão do GT e o piso `yolo_conf_min`, que é parâmetro do recorder e não campo do manifest) é decidida **antes** de `build_manifest` e não fica gravada como dado. Do manifest anterior, o script aproveita `config`, `seed`, `condicao` e `arquivos`, mas não `motivo_invalida`. Uma run marcada `ground_truth: sessão …` volta `valida=true` sem aviso, e um piloto c00 (piso 0,0) volta inválido se o operador esquecer `--yolo-conf-min 0`.
- **Depois**
  - Passo mínimo, ainda na #62, que está aberta: em `reconstruir()`, se `antigo["motivo_invalida"]` tiver algum motivo que `build_manifest` não recalcula (prefixo `ground_truth:`), levantar `ReconstrucaoErro("motivo não reproduzível a partir do disco: …")` ou repassá-lo como `gt_problema`. Teste com a fixture: manifest anterior com `motivo_invalida="ground_truth: sessao …"`, e a reconstrução não pode sair válida.
  - Estrutural, em issue nova: o recorder grava `config.ground_truth.problema` (str, `""` se ok) e `config.yolo_conf_min` como campos aditivos (doc + `validar_aditivos`), e o script lê os dois em vez de assumir valores.
- **Por quê** §2 diz que o manifest tem uma fonte, e §3 que as runs não se editam à mão porque o código as regrava. Uma ferramenta que reescreve manifests da c01 não pode mudar `valida` por perder uma entrada. Esta falha silenciosa é nova.

### 2 · importante — o contrato de boot entre o app e o driver é feito de texto de log copiado
- **Onde**
  - `scripts/lib/isaac_boot.sh`:14 (`ISAAC_BOOT_FATAL_RE='ERRO FATAL|ERRO DE CONFIGURACAO|SessaoGtErro|ValueError: people\.asset_exclude'`) e :20/:28 (`grep -aq "aguardando PX4 externo"`).
  - Os escritores: `main.py`:76 (`[ground_truth] ERRO FATAL`), :83 (`[config] ERRO DE CONFIGURACAO`) e `ValueError("people.asset_exclude: …")`. O "pronto" vem de duas mensagens diferentes: `main.py`:635 (`"PX4_PATH não definido; px4.autolaunch ignorado — aguardando PX4 externo."`) e `spawn/drone_spawner.py`:207 (`"[px4] autolaunch desativado: aguardando PX4 externo em "`).
  - `tests/test_isaac_boot.py` repete os mesmos literais.
- **Antes** A biblioteca está na camada certa e é testável. O contrato, porém, não tem fonte única: se alguém reescrever uma das mensagens de PX4 ou de erro no app, o driver passa a esperar 6 min (120 × 3 s) ou deixa de reconhecer a falha rápida, e o teste continua verde porque testa uma cópia do texto. "Pronto" também não significa "PLAY", embora a mensagem de motivo diga "antes do PLAY".
- **Depois**
  - Criar `apps/isaac_app/standalone/boot_markers.py` (módulo puro do app, entrada em `APP_PURO` no guard) com `MARCADOR_PRONTO = "[boot] PRONTO"`, `MARCADOR_FATAL = "[boot] FATAL"` e `def fatal(motivo: str, codigo: int = 2) -> NoReturn` (imprime `f"{MARCADOR_FATAL}: {motivo}"` e faz `SystemExit`).
  - `main.py` usa `fatal()` nos três caminhos e imprime `MARCADOR_PRONTO` num ponto único escolhido (depois do PLAY, se esse for o significado pretendido).
  - `isaac_boot.sh` procura só os dois marcadores.
  - `test_isaac_boot.py` importa as constantes de `boot_markers` e as injeta no log sintético, para que os dois lados sejam testados contra a mesma fonte.
- **Por quê** §2 ("nenhum lado inventa campo"; o vocabulário vive em constantes e os dois lados testam contra ele) e §4 (esperar condição observável, ou seja, um log "pronto" **declarado**, não o efeito colateral de uma mensagem de PX4).

### 3 · importante — #62: o doc promete um comportamento do agregador que não existe, e o schema da skill não tem o motivo novo
- **Onde**
  - `docs/gravacao_runs.md`:301-302 ("O agregador filtra pelo prefixo `infra: vlm indisponivel` para o grupo \"re-executar\".");
  - `run_manifest.py`:31-32 ("o agregador lista essas runs em \"re-executar\"").
  - `agregar_runs.py` não tem nenhuma ocorrência de `infra`, `re-executar` ou `MOTIVO_INFRA_VLM`. Hoje só passa `motivo_invalida` adiante como aviso genérico (:150-151).
  - `manifest-schema.md`:166-171 lista os motivos de `valida=false` e não inclui "VLM indisponível".
- **Antes** Quem escrever a Metodologia a partir do doc vai descrever um grupo que o agregador não gera. Na prática, quem reexecuta é `campanha.sh --retomar`, que olha `valida` (:43-56).
- **Depois** A #62 continua aberta e o título dela pede "agregador lista", então fechar dentro dela. Há dois caminhos:
  - (a) em `agregar_runs.py`, criar `PREFIXO_INFRA_VLM = "infra: vlm indisponivel"` (espelho, como `RELOGIOS`), uma seção "re-executar (infra)" na saída do `--validar` e um teste em `test_agregar_runs.py`, além de um teste cruzado em `tests/test_run_manifest.py` com `rm.MOTIVO_INFRA_VLM.startswith(...)` por meio de `_agregar`;
  - (b) apagar a frase de :301-302 e do comentário :31-32 e escrever "a reexecução é do driver (`--retomar`, `valida=false`)".
  - Nos dois casos, acrescentar a linha "VLM indisponível (#62): `infra: vlm indisponivel (<desfecho>)`" em `manifest-schema.md`:170.
- **Por quê** §2: o contrato do manifest é o código + `gravacao_runs.md` + o validador do agregador. Se o doc descreve um leitor que não existe, há divergência. Não chega a reprovar porque não muda nenhuma contagem (runs inválidas já ficam fora da agregação), mas a #62 não deve fechar assim.

### 4 · importante — `MOTIVOS_TTD_SIM_NULO` só existe no leitor
- **Onde** `run_manifest.py`:501 (`ttd_sim_motivo = "frame_sem_t_sim" if not isinstance(primeira.get("t_sim"), (int, float)) else "t0_sim_ausente"`); `agregar_runs.py`:56-58 ("Espelha as literais do run_manifest." / `MOTIVOS_TTD_SIM_NULO = {"frame_sem_t_sim", "t0_sim_ausente"}`).
- **Antes** O agregador ganhou a constante e o teste (`test_agregar_runs.py`:213-218), o que paga parte do achado 1 anterior. Mas o escritor continua com literais dentro de `build_manifest` (achado 6 anterior), e nenhum teste do tracking alimenta o agregador com um manifest cujo `motivo_nulo` não é nulo. Se o escritor mudar um valor, os dois testes continuam verdes.
- **Depois**
  - Em `run_manifest.py`: `MOTIVO_FRAME_SEM_T_SIM = "frame_sem_t_sim"`, `MOTIVO_T0_SIM_AUSENTE = "t0_sim_ausente"`, `MOTIVOS_TTD_SIM_NULO = frozenset({...})` e `def motivo_ttd_sim_nulo(primeira, usa_sim, t_sim_det) -> str | None` fora de `build_manifest`.
  - Em `tests/test_run_manifest.py`, um teste parametrizado por `rm.MOTIVOS_TTD_SIM_NULO` que grava o manifest e roda `_agregar(camp, "--validar")` (o padrão de `test_manifest_infra_vlm_valida_no_agregar_runs`, :574).
- **Por quê** Pelo §2, o vocabulário vive no módulo-fonte (o escritor) e o outro lado importa ou testa contra ele. O agregador é só stdlib e pode continuar espelhando a lista, desde que um teste cruzado amarre a cópia.

### 5 · menor — o vocabulário do evento `error` mora no cliente HTTP
- **Onde** `vlm_client.py`:41-42 (`ERRO_TIPO_INFRA_VLM = "infra_vlm"`, comentado como "vocabulário do campo `erro_tipo` do evento `error` de /v2/status"); `run_manifest.py`:22 (`from .vlm_client import ERRO_TIPO_INFRA_VLM, eh_desfecho_infra`); `vlm_client.py`:39 (`DESFECHOS_INFRA_FIXOS = ("timeout", "url_error")`), e mesmo assim :494 e :497 atribuem `outcome = "timeout"`/`"url_error"` como literais.
- **Depois**
  - Mover `ERRO_TIPO_INFRA_VLM` (e um `ERROS_TIPO = frozenset({...})`) para `run_recorder_core.py`, que é a fonte do §2 para eventos, ou para um `status_events.py` neutro. `vlm_client` não precisa dele, só o agente e o manifest.
  - `eh_desfecho_infra` fica onde está, porque `vlm_attempts[].outcome` é vocabulário do cliente.
  - Criar `DESFECHO_TIMEOUT = "timeout"` e `DESFECHO_URL_ERROR = "url_error"` e usá-los em :39, :494 e :497.
- **Por quê** §2 (eventos `/v2/status`: fonte em `run_recorder_core.py`) e §3 coesão: o scorer não deveria depender do módulo de transporte HTTP para ler um campo de evento. O guard não acusa porque os dois módulos são puros.

### 6 · menor — o formato do diretório da run não tem constantes compartilhadas
- **Onde**
  - Escritor: `run_recorder_core.py`:206 (`writerow(["t_s", "t_sim_s", "x", "y", "z"])`), :209 (`["t_s", "range_m"]`), :113 (chave de memória `"range"`), :122-124 (`_t`, `_m`, `_ts`) e :226-227 (chaves de `clock`).
  - Leitor: `reconstruir_manifest.py`:68-81 (mesmos nomes como literais), :40 (`CLOCK_SEM_TELEMETRIA = {"mensagens": 0, "regressoes": 0, "congelado_s": None, "pausa_max_s": 0.0}`) e :84-97.
- **Depois** Em `run_recorder_core.py`: `POSE_CSV_CAMPOS = ("t_s", "t_sim_s", "x", "y", "z")`, `RANGE_CSV_CAMPOS = ("t_s", "range_m")`, `CLOCK_CAMPOS = ("mensagens", "regressoes", "congelado_s", "pausa_max_s")` e as funções puras `ler_pose_csv(path)`, `ler_range_csv(path)` e `ler_status_log(path)`. O script de reconstrução passa a importar essas funções em vez de reimplementá-las, e o teste faz o round-trip (escreve com o core e lê com o core).
- **Por quê** §2 ("nenhum lado inventa campo") e §4 ("dois leitores do mesmo arquivo com parsers diferentes"). Hoje o leitor é um só, mas o parser fica longe do escritor.

### 7 · menor — mapeamento de condição invertido à mão, seed tirada do nome e conversão sem aviso
- **Onde**
  - `reconstruir_manifest.py`:39 (`CONDICAO_POR_MODO = {"vlm_only": "vlm_only", "hybrid": "hibrido", "yolo_only": "yolo_only"}`), que inverte `scripts/win/campanha.sh`:83. Lá `varredura_fixa` e `yolo_only` levam ao mesmo modo, então a inversão não é única.
  - :130 (`seed = int(run_dir.name.rsplit("_", 1)[-1])`), que reverte `run_manifest.proximo_run`.
  - :61-65 (`_num`: `except ValueError: return None`).
- **Depois**
  - Exigir `condicao` vinda do manifest anterior ou de `started`; se não houver, `ReconstrucaoErro`, sem adivinhar.
  - Criar `run_manifest.seed_do_run(nome) -> int`, ao lado de `proximo_run`.
  - Em `_num`, valor não vazio e inválido levanta `ReconstrucaoErro` com arquivo e linha.
- **Por quê** §3: configuração num lugar só e falha explícita.

### 8 · menor — entrada obsoleta na allowlist
- **Onde** `tests/test_arquitetura.py`:53 (`"apps/isaac_app/standalone/main.py R5": "#58",`). Com a allowlist vazia, `main.py` não tem mais violação R5 em a0710d2.
- **Depois** Remover a linha e registrar na #58 que `_setup_ira_people` foi paga pela #59.
- **Por quê** §5 ("a lista só encolhe"). Com a chave por arquivo, a entrada que sobrou deixaria passar sem aviso uma função nova de mais de 120 linhas em `main.py`.

### 9 · menor — executar e publicar uma tool, duplicado
- **Onde** `v2_vlm_agent_node.py`:198-199 (`result = self._tools.execute(name, args)` / `self._publish_status({"event": "tool_result", ...})`) e :243-247 (a mesma coisa para `safe_abort`, com o tratamento de exceção).
- **Depois** Criar `def _executar_tool(self, name: str, args: dict) -> str` (executa, publica `tool_result` e devolve o resultado), usado pelo laço e por `_finish_infra_vlm`. A exceção do aborto fica no chamador.
- **Por quê** §4 ("copiar bloco de tool", divergência futura no evento que o recorder conta).

### 10 · menor — parâmetro de ambiente sem lugar no `.env.example`
- **Onde** `vlm_client.py` (`from_env`: `LVLM_INFRA_RETRIES`, `LVLM_INFRA_BACKOFF_S`). `.env.example`:48 documenta só `LVLM_KEY_BACKOFF_S`, e a tabela de `gravacao_runs.md`:147 também não traz as variáveis novas (estão só na prosa, :160).
- **Depois** Acrescentar duas linhas comentadas ao `.env.example` e uma linha na tabela de :147.
- **Por quê** §3 (configuração declarada num lugar conhecido).

### 11 · menor — o tipo misto mudou de lugar
- **Onde** `scenario_people.py`:420 (`def rig_path_under(stage: Any, prim_path: str) -> str | bool:`) e :396 (`tem_personagem: Callable[[str], Any]`).
- **Depois** `-> str | None` e `rig_de: Callable[[str], str | None]` em `census_pedestrians`, removendo o ramo `isinstance(rig, str)`.
- **Por quê** §3. O nome novo é bom e paga metade do achado 8 anterior; falta o tipo.

### 12 · informativa — `build_manifest` continua crescendo
- `run_manifest.py`:329, de 276 para 279 linhas. A extração de `infra_vlm_tipo` (:285) foi o movimento certo, mas sobraram 3 linhas inline (:431-433). Vale a proposta de allowlist por símbolo com teto (achado 13 anterior).

### 13 · informativa — catálogo de scripts
- Acrescentar `scripts/win/campanha.sh` (driver da c01), `scripts/lib/isaac_boot.sh` e `scripts/reconstruir_manifest.py` em "Scripts operacionais" de `arquitetura-v2.md`.

## Situação dos achados do parecer anterior (22b8219..1930cd5)

| Anterior | Situação |
| --- | --- |
| 1 (docs de contrato) | **pago pela #60**, exceto o item 4a (e 4b), que segue pendente |
| 2, 3, 5 (percepção) | abertos, na #61, sem mudança neste intervalo (`ros_tools.py`:712 e :719 ainda com literais de `erro_percepcao`) |
| 4 (testes por inspeção de fonte) | aberto (`test_ground_truth.py`:523, :545) |
| 6 | metade paga (constante no agregador); o resto virou o achado 4 |
| 7, 9, 10, 11, 12, 14, 15 | abertos, sem mudança |
| 8 | metade paga (`rig_path_under`); o resto virou o achado 11 |
| 13 | aberto; o achado 12 mostra mais um caso |

Dívida que esta entrega paga:
- docs de contrato alinhados ao código de #53/#54/#55/#56 e validador `MOTIVOS_TTD_SIM_NULO` no agregador (achado 1 anterior, #60);
- `_setup_ira_people` voltou ao limite: `rig_path_under`, `census_rigs`, `count_moved`, `ira_character_root` e `ira_eligible` saíram do app para o módulo puro, com teste OpenUSD em memória;
- o diagnóstico lê os rigs do censo (uma identidade de pedestre só, em vez de percorrer o stage);
- espera de boot do driver extraída para uma função testável sem Isaac, com falha rápida por condição observável (processo morto ou marcador), no lugar do laço inline;
- classificação de falha de infraestrutura do VLM no núcleo (`eh_desfecho_infra`, `infra_vlm_tipo`), com exceção tipada (`VlmIndisponivelError`) e tratamento explícito no agente, sem fallback heurístico;
- regra nova de validade reaplicada por código (`reconstruir_manifest.py` → `build_manifest`), sem edição manual de `runs/`, com teste sobre uma run real;
- guard determinístico versionado (#57).

Dívida que esta entrega cria:
- validade não reproduzível na reconstrução (1): passo mínimo dentro da #62, que está aberta; estrutural em issue nova "manifest: persistir `config.ground_truth.problema` e `config.yolo_conf_min`";
- contrato de boot por texto de log (2): issue nova "app/driver: marcadores de boot declarados (`boot_markers.py`)";
- agregador "re-executar" prometido e ausente, e `manifest-schema.md` sem o motivo (3): dentro da #62, antes de fechar;
- `MOTIVOS_TTD_SIM_NULO` sem fonte no escritor (4): anexar à #61 ou à #58 (é a continuação do achado 6 anterior);
- menores 5-11: 5, 6 e 7 numa issue "contratos do diretório de run e de `/v2/status`"; 8 e 11 na #58; 9 e 10 na #62.

Fora do escopo (funcional, para o Codex/`revisar-codigo`):
- se "aguardando PX4 externo" sai antes ou depois do PLAY e se isso importa para o tempo de subida da campanha;
- se alguma run da c01 foi reconstruída a partir de um manifest com `motivo_invalida` de GT (o achado 1 diz que é possível, não que aconteceu);
- se o backoff de infraestrutura (até 2+4+8 s por chave, mais rotação) cabe no orçamento de 600 s simulados sem enviesar o `vlm_only`;
- se a heurística legada (última tentativa 5xx em `error` sem `erro_tipo`) classifica certo todas as runs antigas.

Veredito: aprovado com dívida registrada (issues a abrir para os achados 1-estrutural e 2; #62 para 1-mínimo, 3, 9 e 10; #61 ou #58 para 4; #58 para 8 e 11). Nenhum bloqueante: guard limpo, camadas respeitadas, reconstrução sem lógica de pontuação duplicada e contratos do achado 1 anterior alinhados.

Para o orquestrador: não fechar a #62 antes de um executor Sonnet aplicar o passo mínimo do achado 1 (recusar ou repassar o motivo de GT, com teste na fixture) e o achado 3 (agregador ou doc, mais `manifest-schema.md`). Abrir uma sub-issue "marcadores de boot declarados" (achado 2) para um executor Sonnet, só app puro + `isaac_boot.sh` + teste. Anexar o achado 4 à #61 e os achados 8 e 11 à #58.
