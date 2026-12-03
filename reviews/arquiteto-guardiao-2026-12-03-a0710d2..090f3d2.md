Parecer de arquitetura — npl-drone-tracking `a0710d2..090f3d2` (#63, #64) + pai `733c387..61ddafb -- .zcode` (agregador e manifest-schema), 2026-12-03
Guard: ok (0 violações fora da allowlist; Windows `python -X utf8 tests/test_arquitetura.py` sem saída; WSL `pytest tests/test_arquitetura.py -q` 2 passed) | Allowlist: 13 entradas (issue #58), uma ainda obsoleta (`main.py R5`, achado 8 anterior)

Também rodei o guard com a `ALLOWLIST` vazia sobre `git archive` de a0710d2 e de 090f3d2. São 13 violações nos dois, as mesmas. `build_manifest` continua com 279 linhas e nenhuma função nova passa do limite. O alvo inclui o commit de dados 8ee458a (50 runs da c01). Ele não foi julgado como código: os manifests reconstruídos (`run_011_3`, `run_022_6`) têm `manifest.anterior.json` e não houve edição à mão.

Linhas citadas referem-se a 090f3d2 (tracking) e 61ddafb (pai). Durante a revisão o `main` local do submódulo avançou para c052762 (merge da #61, fora deste alvo e não revisado aqui); ele pode ter pago o achado 4 anterior (`motivo_ttd_sim_nulo`).

## Respostas diretas às perguntas

- **Os achados 1-mínimo, 3, 9 e 10 do parecer anterior foram pagos?**
  - **3, 9 e 10: sim.**
    - 3: `agregar_runs.reexecutar_infra_vlm` + `PREFIXO_INFRA_VLM`, com teste no agregador e teste cruzado em `tests/test_run_manifest.py`:583, que passa pela CLI; a linha do motivo entrou em `manifest-schema.md`:170-172; a frase de `gravacao_runs.md` agora descreve o que existe.
    - 9: `_executar_tool` é o único caminho de execução + `tool_result`, usado pelo laço e por `_finish_infra_vlm`.
    - 10: `.env.example`:49-51 e a tabela de `gravacao_runs.md`:148.
  - **1-mínimo: pago com ressalva.** O motivo de GT agora é repassado como `gt_problema` e há teste. Só que o repasse lê texto livre com um prefixo (`"ground_truth: "`) que também cobre três motivos que o builder **recalcula**. Com isso, um motivo recalculável fica congelado na reescrita (achado 3). O 1-estrutural continua aberto.
- **As extrações no agente melhoraram a coesão ou só fatiaram?**
  - **Melhoraram.** `_run_task` caiu de 115 para 57 linhas e ficou com preparação + política de exceções. `_laco_da_missao` (33) cuida dos passos e `_despachar_tools` (25) das tools de um passo, e cada uma tem uma responsabilidade nomeada.
  - Ficaram dois defeitos de forma. `_prazo_estourado` tem nome de predicado, mas encerra a missão (publica `timeout_tempo` e `finished`). E o `finished` sai de quatro lugares, com o retorno `bool` fazendo as vezes de sinal "já encerrei" (achado 6).
- **`redigir_segredos` está na camada certa e tem fonte única?**
  - **Camada: aceitável.** Está no núcleo puro (`vlm_client.py`:48-56, stdlib `re`), e o cliente, que é o dono das chaves, também usa.
  - **Fonte única da regra: sim.** `VlmClient._redigir` (:218-225) troca primeiro as chaves configuradas e depois delega a `redigir_segredos`, e o agente importa a mesma função.
  - **Ponto de aplicação: não é único.** O agente redige em três chamadas avulsas, enquanto `tool_result` (`ros_tools.py`:282) e o log do aborto (`v2_vlm_agent_node.py`:273) saem sem redação. O lugar certo é o único ponto de saída, `_publish_status` (achado 7).
- **`guarda_prazo`/`prazo_restante` injetados respeitam a direção das dependências?**
  - **Sim.** O núcleo (`vlm_client`) declara só os tipos `Callable` e não importa nada da casca. A casca (agente) liga as funções de `ros_tools`. É inversão de dependência correta e segue o precedente de `on_event`.
  - O problema está **do outro lado da seta**. As duas funções injetadas derivam do mesmo orçamento, mas são escritas em separado na casca ROS e divergem: `deadline_remaining` ignora o teto de parede que `deadline_exceeded` aplica. E o relógio da missão, que inclui o `deadline_remaining` novo, vive em `ros_tools.py` e não tem teste sem ROS (achado 2).
  - Além disso, os dois atributos públicos soltos precisam ser ligados juntos e nunca são desligados. Um único objeto `PrazoMissao` resolve as duas coisas.

| # | Severidade | Onde | Regra | Resumo |
| --- | --- | --- | --- | --- |
| 1 | importante | `ros_tools.py`:1229-1231, 1222; `run_manifest.py`:320; `docs/gravacao_runs.md`:219-220; `manifest-schema.md`:122-124 | §2 manifest (código + doc + schema = contrato) | O significado de `safe_abort.ok` (e de `termino=land_seguranca`/`abort_recusado`) mudou de "aceito" para "confirmado no PX4", mas o docstring, o comentário do scorer e os dois documentos de contrato ainda dizem "aceito/recusados" |
| 2 | importante | `ros_tools.py`:216-240 (`deadline_remaining` :236); `vlm_client.py`:176-179, 227-242; `v2_vlm_agent_node.py`:154-155 | §3 ("relógio no núcleo puro, com teste sem ROS"); §1 | Lógica nova de relógio na casca ROS, sem teste. Os dois callbacks do mesmo orçamento divergem (o restante ignora o teto de parede) |
| 3 | importante | `scripts/reconstruir_manifest.py`:41, 138-139; `run_manifest.py`:424-433, 518; `agregar_runs.py`:162 | §2 (nenhum lado inventa campo), §4 "dois leitores… parsers diferentes" | `gt_problema` sai de texto livre por um prefixo que cobre quatro motivos do escritor (três recalculáveis). Separador `"; "` literal em três módulos |
| 4 | importante | `run_manifest.py`:34-37, 253, 536; `manifest-schema.md`:97, 105, 134 | §2 manifest (campo novo = doc + validador) | `config.clock.telemetria_ausente` (campo aditivo novo) e `problema="sem_telemetria"` não estão no schema nem no validador. Homônimo de `vlm.telemetria_ausente`, com outro significado |
| 5 | importante | `ros_tools.py`:279; `v2_vlm_agent_node.py`:171-174, 306 | §4 "copiar bloco…" (guarda de segurança duplicada), testabilidade | O conjunto "exceções que encerram a missão" é repetido à mão em três `except`. O lado de `ros_tools.execute` não tem teste |
| 6 | menor | `v2_vlm_agent_node.py`:215-220, 185, 207, 226, 232, 251 | §3 nomes ("nome que mente") e coesão | `_prazo_estourado()` parece predicado e encerra a missão. O `finished` é emitido em quatro lugares |
| 7 | menor | `v2_vlm_agent_node.py`:91-97, 176, 273, 275, 277; `ros_tools.py`:282 | §3 coesão (um ponto de saída), falha explícita | A redação é aplicada caso a caso, em vez de no `_publish_status` |
| 8 | menor | `scenario_people.py`:141 × :118-123 | §2 (vocabulário em constante), §4 duplicação | `ira_first_asset` redefine a extensão elegível em vez de usar `IRA_ASSET_EXT`/`ira_eligible` |
| 9 | menor | `tests/test_isaac_boot.py`:111-114 | §4 "teste que só repete a implementação" | O teste do driver confere a grafia de `campanha.sh` (`split`/`index` do texto) |
| 10 | menor | `vlm_client.py`:522, 529, 535; `docs/gravacao_runs.md`:180 | §2, §3 | `outcome="erro_inesperado"` é valor novo, literal e não documentado (continua o achado 5 anterior) |
| 11 | informativa | `scripts/lib/isaac_boot.sh`:14-24; `scripts/win/campanha.sh`:66-69 | §4 "sleep fixo" (respeitado) | `preparar_log_isaac` está na camada certa e troca uma corrida por uma ordem observável. Bom movimento |

### 1 · importante — o significado do aborto mudou, mas o contrato escrito não
- **Onde**
  - `ros_tools.py`:1229-1230: `land = None if rtl["confirmado_px4"] else self._set_mode_confirmado(MODO_LAND)` / `ok = bool(rtl["confirmado_px4"] or (land and land["confirmado_px4"]))  # ok = modo OBSERVADO no PX4`.
  - Os textos que ficaram no sentido antigo:
    - o docstring da mesma função, :1221-1222 ("`ok` so e verdadeiro se RTL ou LAND foi ACEITO; se os dois foram recusados…");
    - `run_manifest.py`:320 (`return "abort_recusado"  # safe_abort chamado/declarado, mas RTL e LAND nao foram aceitos`);
    - `docs/gravacao_runs.md`:219-220 (`abort_recusado` (RTL e LAND recusados));
    - `manifest-schema.md`:122-124 ("`null` se o LAND nem foi tentado porque o RTL foi aceito"; "`land_seguranca` (aceito) × `abort_recusado` (RTL e LAND recusados)").
  - Na mesma linha de assunto: a tool `land` ainda chama `self._set_mode_confirmado("AUTO.LAND")` (:1205), embora a constante `MODO_LAND` (:60) tenha sido criada neste diff.
- **Antes** O endurecimento de `#63` item 1 está correto em forma: vocabulário `ABORT_ACAO_*` em constantes, exceção do serviço virando dado (`erro_servico`), `aceito_pelo_servico` × `confirmado_px4` separados. Mas `termino=land_seguranca` agora quer dizer "modo observado", e `abort_recusado` passou a incluir "aceito sem confirmação". Quem escrever a Metodologia a partir de `gravacao_runs.md` ou de `manifest-schema.md` vai descrever o critério antigo. Na c01 isso não muda nada (os 50 manifests têm `termino` ∈ {`complete_task`, `erro`}, nenhum aborto), mas as campanhas seguintes medem outra coisa com o mesmo nome.
- **Depois**
  - (a) Reescrever as quatro passagens: "`land_seguranca` = `safe_abort` com o modo RTL ou LAND **confirmado** em `/mavros/state` (desde #63, `415877e`); `abort_recusado` = nenhum dos dois confirmado (recusado, exceção do serviço ou aceito sem confirmação)". Em `manifest-schema.md`:122, trocar "porque o RTL foi aceito" por "porque o RTL foi confirmado".
  - (b) `land` (:1205) passa a usar `MODO_LAND`.
  - (c) Nos testes, `test_safe_abort_so_e_ok_com_modo_observado_no_px4` passa a importar `ABORT_ACAO_*` em vez de repetir `"AUTO.LAND (fallback)"`.
  - O nome do valor `abort_recusado` fica como está (renomear quebra dados), e a mudança de semântica fica datada no doc.
- **Por quê** §2: o contrato do manifest é o código mais `gravacao_runs.md` e o schema da skill. Mudar o critério de um valor do vocabulário sem mudar o texto é divergência silenciosa entre escritor e documentação.

### 2 · importante — relógio da missão na casca ROS; os dois callbacks do prazo divergem
- **Onde**
  - `ros_tools.py`:236-240:
    ```python
    def deadline_remaining(self) -> float | None:
        ...
        return self._mission_deadline_s - self.mission_elapsed()[0]
    ```
  - O irmão é `deadline_exceeded` (:224-234), que também aplica `self._mission_wall_cap_s`.
  - A injeção: `v2_vlm_agent_node.py`:154-155. O uso: `vlm_client.py`:227-242 (`_checar_prazo`, `_dormir`).
  - O único teste de `deadline_remaining` é o dublê `ToolsFalsas.deadline_remaining` (`tests/test_agent_node.py`:88, `return 1.0`). `mission_elapsed`/`deadline_exceeded` só são testados com `rclpy` (`tests/test_perception_mode.py`:20-21 `importorskip`, :257-273).
- **Antes** A direção está certa: o núcleo recebe funções e não importa a casca. O que o diff acrescenta é **mais lógica de relógio dentro de `V2RosTools`**. Esse relógio da missão (`start_mission`, `mission_elapsed`, `deadline_exceeded`) já estava ali desde 90a9406, antes do guard (#57), e os pareceres anteriores não o registraram. Isso é falha do guardião, que este parecer corrige.
  - O efeito estrutural apareceu agora: duas funções do mesmo orçamento, escritas em separado, com regras diferentes. Com o `/clock` parado, `prazo_restante()` continua devolvendo o restante pela parede até 600 s, enquanto o teto de parede (`mission_wall_cap_s`) é ignorado. O cliente dorme com base num número que a guarda não usa.
  - Também são dois atributos públicos (`guarda_prazo`, `prazo_restante`) que precisam ser ligados juntos e nunca são desligados entre missões.
- **Depois**
  - Criar o módulo puro `v2_vlm_drone/relogio_missao.py`, com entrada em `NUCLEO_PURO` no guard e teste `tests/test_relogio_missao.py` sem ROS. Ele contém `@dataclass class RelogioMissao` com os métodos:
    - `iniciar(t0_mono, t0_sim, deadline_s, wall_cap_s)`;
    - `decorrido(agora_mono, sim_now, sim_vivo) -> tuple[float, str]`;
    - `excedido(...) -> tuple[bool, str]`;
    - `restante(...) -> float | None`, que é o mínimo entre o orçamento na base da missão e o teto de parede.
  - `V2RosTools` guarda um `RelogioMissao` e só fornece `agora_mono`/`sim_now`/`sim_vivo`.
  - Em `vlm_client.py`, um `class PrazoMissao(Protocol): def excedido(self) -> tuple[bool, str]: ...; def restante(self) -> float | None: ...` e `VlmClient.ligar_prazo(prazo: PrazoMissao | None)`, no lugar dos dois atributos. O agente liga o prazo no início da missão e desliga no `finally` de `_run_task`.
  - O passo mínimo, se a issue demorar: `deadline_remaining` passa a considerar o teto de parede, e um teste em `test_perception_mode.py` faz o par `excedido`/`restante` concordar nos três regimes (sim vivo, sim parado, sem orçamento).
- **Por quê** §3: "Toda lógica de pontuação, relógio, seeds e geometria fica no núcleo puro e tem teste em `tests/` sem ROS". Ficou `importante` e não `bloqueante` porque a lógica não **saiu** do núcleo: ela nunca esteve lá. A dívida é anterior ao guard e não estava registrada. A partir deste parecer ela fica registrada, e a próxima entrega que crescer `ros_tools` com relógio sem esta issue é bloqueante.

### 3 · importante — a reconstrução recupera a validade lendo texto livre
- **Onde**
  - `scripts/reconstruir_manifest.py`:41 (`PREFIXO_MOTIVO_GT = "ground_truth: "`) e :138-139 (`gt_problema = next((m[len(PREFIXO_MOTIVO_GT):] for m in str(antigo.get("motivo_invalida") or "").split("; ") if m.startswith(PREFIXO_MOTIVO_GT)), "")`).
  - O escritor produz **quatro** motivos com esse prefixo: `run_manifest.py`:425 (`gt_problema`, o único que o disco não guarda), :427 (`ausente`), :431 (spawn) e :433 (sem pessoas pontuáveis). Os três últimos o builder recalcula, mas só quando `gt_problema` está vazio, porque é um `if/elif`.
  - O separador `"; "` aparece em `run_manifest.py`:518 (`"; ".join`), no script (:138) e em `agregar_runs.py`:162 (`split(";")`), sempre como literal.
- **Antes** Se o manifest anterior tem `ground_truth: sem pessoas pontuaveis…` ou `ground_truth: ausente`, a reconstrução repassa esse texto como `gt_problema`, e o `elif` de :426-433 deixa de recalcular. O motivo fica congelado mesmo que o `ground_truth.json` e a regra tenham mudado, que é justamente o caso de uso de reconstruir. O achado 1 anterior pediu "repassar o motivo **que o builder não recalcula**", e o prefixo escolhido não separa esse motivo dos outros.
- **Depois**
  - Mínimo, na #63 ou numa sub-issue:
    - em `run_manifest.py`, criar `SEPARADOR_MOTIVOS = "; "` e `PREFIXO_MOTIVO_GT = "ground_truth: "`, e usá-los em :425-433 e :518;
    - em `reconstruir()`, montar primeiro sem `gt_problema` e repassar só os motivos `PREFIXO_MOTIVO_GT` do manifest anterior que **não** reaparecem no novo: `extras = [m for m in antigos if m.startswith(rm.PREFIXO_MOTIVO_GT) and m not in novos]`;
    - teste: o manifest anterior com `ground_truth: ausente` e o GT presente sai válido; com `ground_truth: sessao desatualizada` sai inválido (este já existe).
  - O agregador espelha `SEPARADOR_MOTIVOS`, como já faz com `PREFIXO_INFRA_VLM`.
  - Estrutural (issue nova, já proposta antes): o recorder grava `config.ground_truth.problema` e o script lê esse campo, sem fazer parse de `motivo_invalida`.
- **Por quê** §2 ("nenhum lado inventa campo") e §4 ("dois leitores do mesmo arquivo com parsers diferentes"). `motivo_invalida` é um texto para humanos e agora tem dois parsers (o script e o agregador) com regras próprias.

### 4 · importante — campo aditivo novo no manifest sem schema nem validador, e com nome repetido
- **Onde**
  - `run_manifest.py`:34-37 (`CLOCK_CHAVE_SEM_TELEMETRIA = "telemetria_ausente"`, `PROBLEMA_CLOCK_SEM_TELEMETRIA = "sem_telemetria"`).
  - O campo chega ao manifest por :536 (`"clock": {**(clock or {}), "problema": problema_clock}`).
  - `manifest-schema.md`:97 ainda descreve `config.clock` como `{mensagens, regressoes, congelado_s, problema}`, e :105 não lista `sem_telemetria` entre os `problema`.
  - `vlm.telemetria_ausente` (`manifest-schema.md`:134) já existe e quer dizer "não houve `mission_stats`".
  - `agregar_runs.validar_aditivos` não confere `config.clock.*`.
- **Antes** O doc do tracking (`gravacao_runs.md`:329-331) cobre o caso, e o teste cobre `problema`. Mas o campo booleano novo não está no schema da skill que a análise lê. O mesmo nome tem dois significados no mesmo manifest. E a ideia tem três grafias (`CLOCK_CHAVE_SEM_TELEMETRIA`/`telemetria_ausente`/`sem_telemetria`).
- **Depois**
  - Como nenhuma run gravada tem o campo ainda (as reconstruções da c01 tinham manifest anterior), renomear agora a chave para `reconstruido_sem_telemetria`, com a constante `CLOCK_RECONSTRUIDO_SEM_TELEMETRIA`.
  - Criar em `run_manifest.py` um `PROBLEMAS_CLOCK = frozenset({"", "regressivo", …, PROBLEMA_CLOCK_SEM_TELEMETRIA})` usado por `avaliar_clock`.
  - Acrescentar uma linha `config.clock.reconstruido_sem_telemetria` em `manifest-schema.md`:105 e `sem_telemetria` no vocabulário de `problema`.
  - Em `validar_aditivos`: tipo `bool` e `problema ∈ PROBLEMAS_CLOCK` (espelho com teste cruzado, como `PREFIXO_INFRA_VLM`).
- **Por quê** §2: "campo novo = teste + linha no doc + validador do agregador". Um nome igual para duas coisas convida o leitor a filtrar pelo campo errado.

### 5 · importante — "exceções que encerram a missão" repetidas à mão, e sem teste em `ros_tools`
- **Onde**
  - `ros_tools.py`:279 (`except (VlmIndisponivelError, PrazoMissaoExcedido):` / `raise`);
  - `v2_vlm_agent_node.py`:306 (a mesma tupla) e :171-174, que tratam as duas exceções em ramos separados;
  - nenhum teste em `tests/test_perception_mode.py` mostra `V2RosTools.execute` deixando `VlmIndisponivelError`/`PrazoMissaoExcedido` subirem. Os testes do agente usam `ToolsFalsas`.
- **Antes** As duas exceções derivam de `VlmClientError`, que vários `except` largos capturam. Para não virarem "tool falhou" (e a missão seguir depois do prazo), cada `except` precisa repetir a lista. Se aparecer uma terceira exceção terminal e alguém esquecer `ros_tools`, o drone continua voando depois do prazo, e nenhum teste fica vermelho.
- **Depois**
  - Em `vlm_client.py`: `class VlmEncerraMissao(VlmClientError)`, base de `VlmIndisponivelError` e `PrazoMissaoExcedido`. `ros_tools.execute` e `_chat_for_next_tool` usam `except VlmEncerraMissao: raise`.
  - Teste em `test_perception_mode.py`: uma tool visual com `VlmClient` dublê que levanta `PrazoMissaoExcedido`, e `t.execute(...)` deve propagar a exceção, sem devolver `{"ok": false}`.
- **Por quê** §4 (guarda de segurança duplicada: divergência futura) e teste pelo efeito observável no ponto que de fato decide.

### 6 · menor — `_prazo_estourado` tem nome de predicado e efeito colateral
- **Onde** `v2_vlm_agent_node.py`:215-220 (`def _prazo_estourado(self) -> bool:` … `self._encerrar_por_prazo(motivo)`). O `finished` sai de :207 (sem `complete_task`), :226 (prazo), :251 (tarefa feita) e dos `except` de `_run_task`.
- **Antes** `if self._prazo_estourado(): return` lê como uma consulta, mas publica `timeout_tempo` e `finished`. O `bool` devolvido por `_despachar_tools` quer dizer "já chamei `_finish`".
- **Depois**
  - Passo mínimo: renomear para `_encerrar_se_prazo_estourou() -> bool`.
  - Evolução (opcional): `_laco_da_missao` devolve um `dict` terminal (o payload do `finished`), e só `_run_task` chama `_finish`, num ponto único.
- **Por quê** §3 ("nomes que mentem: função `validar` que também grava").

### 7 · menor — a redação é aplicada em vários pontos, não no ponto de saída
- **Onde**
  - `v2_vlm_agent_node.py`:176, 275 e 277 (`redigir_segredos(str(exc))`);
  - sem redação: :273 (`self.get_logger().warning(f"safe_abort apos falha do VLM falhou: {abort_exc}")`) e `ros_tools.py`:282 (`{"ok": False, "error": str(exc)}`, que vira `tool_result`);
  - a saída única existe: `_publish_status` (:91-97) serializa e manda o mesmo `msg.data` para o tópico e para o logger.
- **Depois** Em `_publish_status`, aplicar `msg.data = redigir_segredos(json.dumps(payload, ensure_ascii=False))` e tirar as três chamadas avulsas. Usar `redigir_segredos` também no `warning` de :273. Teste: uma tool que levanta uma exceção com `AIza…` não deixa a chave em `tool_result`.
- **Por quê** §3 coesão: uma política, um ponto de aplicação. Do jeito atual, cada `publish` novo precisa lembrar de redigir.

### 8 · menor — `ira_first_asset` reescreve a regra de elegibilidade
- **Onde** `scenario_people.py`:140-141 (`ponto = nome.rfind(".")` / `if ponto != -1 and nome[ponto + 1:].lower() in ("usd", "usda"):`) × :118 (`IRA_ASSET_EXT = (".usd", ".usda")`) e :121-123 (`ira_eligible`).
- **Depois** `if not e_diretorio and ira_eligible(nome): return f"{base}/{nome}"`. É o mesmo resultado, com uma fonte só.
- **Por quê** §2: o vocabulário fica numa constante. Se a regra do IRA mudar (`.usdc`), hoje seriam dois lugares para editar. A colocação está certa: a política de seleção no módulo puro, o app só adapta `omni.client.ListEntry` para pares (`main.py`:1063-1069).

### 9 · menor — teste do driver por grafia
- **Onde** `tests/test_isaac_boot.py`:111-114 (`corpo = campanha.split("subir_isaac() {", 1)[1]…`; `assert '>> "$L"' in corpo and '> "$L"' not in corpo.replace('>> "$L"', "")`).
- **Antes** Os três testes de `_rodar_retomada` reproduzem a corrida pelo efeito, e isso é bom. O quarto confere o texto de `campanha.sh`: uma reformatação o quebra, e uma troca de `$L` por `$log` o deixa passar sem verificar nada. Os testes novos também copiam mais dois textos de log do app (`"[ground_truth] ERRO FATAL"`, `"[px4] aguardando PX4 externo"`), o que aumenta o achado 2 anterior.
- **Depois** Em `isaac_boot.sh`, criar `lancar_em_log <log> <cmd...>` (que faz `preparar_log_isaac`, `"$@" >> "$log" 2>&1 &` e deixa o pid em `ISAAC_BOOT_PID`). `subir_isaac` usa essa função, e o teste exercita `lancar_em_log` com um comando sintético em vez de ler o texto do driver.
- **Por quê** §4 ("teste que só repete a implementação").

### 10 · menor — o vocabulário de `outcome` cresce por literal
- **Onde** `vlm_client.py`:522 (`outcome = "erro_inesperado"  # \`ok\` so depois de validar a resposta (#63 item 5)`), :529 e :535 (`"resposta_nao_json"`, `"resposta_invalida"`). `docs/gravacao_runs.md`:180 lista os campos de `vlm_attempts`, mas não os valores de `outcome` fora dos de infra.
- **Depois** Junto do achado 5 anterior: `DESFECHO_OK`, `DESFECHO_ERRO_INESPERADO`, `DESFECHO_RESPOSTA_NAO_JSON`, `DESFECHO_RESPOSTA_INVALIDA`, `DESFECHO_TIMEOUT`, `DESFECHO_URL_ERROR` em `vlm_client.py`, e uma linha com o vocabulário em `gravacao_runs.md`:180.
- **Por quê** §2 (vocabulário em constantes do módulo-fonte).

### 11 · informativa — `preparar_log_isaac`
- A corrida da retomada foi resolvida com uma ordem observável: truncar no pai e só então lançar o filho em append, sem `sleep`. Ficou na biblioteca testável sem Isaac, com controle negativo (`test_sem_truncar_no_pai_a_corrida_reaparece`). Está na camada certa. O `: > "$1" 2>/dev/null` engole a mensagem do shell, mas o código de retorno chega ao chamador, que registra o erro (`campanha.sh`:67), então não é falha silenciosa.

## Situação dos achados do parecer anterior (1930cd5..a0710d2)

| Anterior | Situação |
| --- | --- |
| 1 (validade na reconstrução) | mínimo **pago com ressalva** (o prefixo é largo demais: achado 3); estrutural aberto |
| 2 (boot por texto de log) | aberto e **agravado** (mais duas cópias dos textos em `test_isaac_boot.py`) |
| 3 (re-executar, schema) | **pago** (#63 item 7, teste cruzado pela CLI) |
| 4 (`MOTIVOS_TTD_SIM_NULO` só no leitor) | aberto em 090f3d2 (`run_manifest.py`:507 com literais); c052762 (#61, fora do alvo) diz tratá-lo, a conferir no próximo parecer |
| 5 (vocabulário de evento no cliente HTTP) | aberto; mais um valor de `outcome` (achado 10) |
| 6 (formato do diretório da run) | aberto |
| 7 (condição/seed/`_num`) | condição **paga** (sem adivinhar, `--condicao`); seed pelo nome (:142) e `_num` (:63) abertos |
| 8 (allowlist `main.py R5` obsoleta) | aberto |
| 9 (`_executar_tool`) | **pago** |
| 10 (`LVLM_INFRA_*` no `.env.example`) | **pago** |
| 11 (`rig_path_under -> str \| bool`) | aberto (`scenario_people.py`:440, :416) |
| 12, 13 | sem mudança |

Dívida que esta entrega paga:
- `_run_task` caiu de 115 para 57 linhas, com etapas nomeadas (`_laco_da_missao`, `_despachar_tools`, `_encerrar_por_prazo`), e `_executar_tool` passou a ser o caminho único de execução + `tool_result` (achado 9 anterior);
- o grupo "re-executar" existe no agregador, o espelho tem teste cruzado pela CLI e o motivo está no schema (achado 3 anterior);
- `LVLM_INFRA_*` está declarado no `.env.example` e na tabela (achado 10 anterior);
- `condicao` deixou de ser adivinhada na reconstrução (metade do achado 7 anterior);
- protocolo × infra separados por **tipo** (`VlmRequisicaoError` 4xx), e não por texto da mensagem;
- prazo como exceção tipada (`PrazoMissaoExcedido`) em vez de estado implícito;
- vocabulário do aborto em constantes (`ABORT_ACAO_*`), e falha do serviço registrada como dado;
- seleção de assets do IRA reproduzida no módulo puro, com teste, e o app só adapta;
- corrida do log na retomada resolvida por ordem observável, com teste do efeito;
- `agl_min_m` com a mesma precisão nos dois caminhos (recorder e reconstrução).

Dívida que esta entrega cria:
- (1) semântica nova do aborto sem doc nem schema → sub-issue "contrato: `land_seguranca`/`abort_recusado` = modo confirmado (#63 item 1)", no mesmo commit que a troca de `"AUTO.LAND"` por `MODO_LAND`;
- (2) relógio da missão na casca, e `restante` × `excedido` divergentes → issue nova "núcleo: `RelogioMissao` puro + `PrazoMissao` no cliente" (registra também a dívida anterior a #57);
- (3) `gt_problema` por prefixo largo e separador literal → sub-issue da #63 (passo mínimo); estrutural junto à issue de `config.ground_truth.problema`;
- (4) `config.clock.telemetria_ausente` sem schema nem validador, e homônimo → sub-issue da #63 (renomear antes que alguma run grave o campo);
- (5) exceções terminais repetidas e sem teste em `ros_tools` → sub-issue da #63;
- menores 6-10: 6 e 7 numa sub-issue "agente: ponto único de encerramento e de redação"; 8 e 11-anterior na #58; 9 junto da issue de marcadores de boot (achado 2 anterior); 10 junto do achado 5 anterior.

Fora do escopo (funcional, para o Codex/`revisar-codigo`):
- se o regex genérico `\b[A-Za-z0-9_\-]{32,}` (`vlm_client.py`:49) redige identificadores legítimos (hash de commit, caminhos, ids de modelo) em `/v2/status` e no log;
- se `_dormir` limitado pelo prazo restante na base `simulacao`, com o `/clock` andando mais devagar que a parede, encurta o backoff mais do que o pretendido;
- se a reconfirmação do prazo antes de **cada** tool (`_despachar_tools`:232) pode cortar um `complete_task` que o VLM já devolveu dentro do prazo;
- se `deadline_exceeded` com a missão terminada e o guarda ainda ligado afeta alguma chamada VLM entre missões.

Veredito: aprovado com dívida registrada (issues a abrir: sub-issues da #63 para os achados 1, 3, 4, 5 e 6+7; issue nova "RelogioMissao" para o achado 2; #58 para o achado 8; os achados 9 e 10 entram nas issues já propostas para os achados 2 e 5 anteriores). Nenhum bloqueante: guard limpo, camadas e direção das dependências respeitadas (a injeção do prazo é inversão de dependência correta) e nenhuma lógica de pontuação fora do núcleo. O achado 2 deixa de ser tolerado na próxima entrega que crescer o relógio em `ros_tools` sem a issue.

Para o orquestrador: abrir sub-issues da #63 para um executor Sonnet, nesta ordem:
- (i) achado 1: doc, schema, comentário do scorer, docstring e `MODO_LAND`, num commit só de contrato;
- (ii) achados 3 e 4: `run_manifest` (`SEPARADOR_MOTIVOS`, `PREFIXO_MOTIVO_GT`, `PROBLEMAS_CLOCK`, rename da chave) + `reconstruir_manifest` + agregador + schema;
- (iii) achado 5: `VlmEncerraMissao` + teste em `test_perception_mode`;
- (iv) achados 6 e 7: renomear e redigir no `_publish_status`.

Abrir a issue "RelogioMissao puro + PrazoMissao" (achado 2) para um executor Sonnet, só núcleo + `ros_tools` + testes sem ROS. Anexar o achado 8 à #58.
