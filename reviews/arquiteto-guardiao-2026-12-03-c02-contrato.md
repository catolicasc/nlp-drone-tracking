Parecer de arquitetura — npl-drone-tracking `1b003b2..27b03f6` (#89, #92) + pai `29079d0..2857485 -- .zcode scripts/exportar_publico.py` (#95, agregador/schema/regras da #92), 2026-12-03
Guard: ok, 0 violações fora da allowlist (`py -3 tests/test_arquitetura.py` no Windows sem saída; WSL `pytest tests/test_arquitetura.py` 2 passed) | Allowlist: 0 entradas

Linhas conferidas em 27b03f6 (tracking) e 2857485 (pai). O Codex já reprovou a #92 com 7 achados funcionais (#96, em execução). Este parecer não os repete. Onde a correção estrutural cai no mesmo trecho de um item da #96, isso está indicado.

| # | Severidade | Onde | Regra | Resumo |
| --- | --- | --- | --- | --- |
| 1 | bloqueante | `run_manifest.py`:230-233; `projecao_alvo.py`:387-398; `agregar_runs.py`:195-196 | §2 confirmação por instância ("semântica única"), §4 "dois leitores… parsers diferentes" | O predicado "confirmação estruturada que conta" está escrito três vezes, e as três versões divergem |
| 2 | importante | `ros_tools.py`:618-640, 711-716, 729-741, 756-770, 779 | §4 "flag de condição experimental lida em dois lugares" | A semântica é única e mora no núcleo. Já a escolha da fonte da caixa e o efeito de uma falha do VLM dependem do modo e ficam espalhados pela casca, em 5 pontos |
| 3 | importante | `status_events.py`:16-45; `confirmacao_instancia.py`:187-230; `test_arquitetura.py`:45 | §1 contratos compartilhados, §2 ("nenhum lado inventa campo") | O contrato `instancias` só tem o lado leitor. O escritor previsto (Isaac, #93) não pode importar nem as constantes nem o validador, e não há transporte nem chave de pareamento declarados |
| 4 | importante | `v2_run_recorder.py`:60-62 × `main.py`:654, `sensors.py`:487; `v2_vlm_agent_node.py`:148-163 × :182 × `baseline_varredura.py`:187 | §2 `sim.yaml` (fonte `config_loader`), §4 "dois leitores" | `config.amostragem` lê o `sim.yaml` cru, enquanto o Isaac aplica outra regra. O bloco é montado em dois emissores, com chaves diferentes, e repete campos que já estão em `config` |
| 5 | importante | `scripts/exportar_publico.py`:85-90, 96, 166-168, 431-433 (pai) | §3 falha explícita; testabilidade | O helper `run` engole erro e código de saída. Sem git, a anonimização perde termos e a listagem copia arquivos não versionados, tudo sem aviso. O script não tem nenhum teste |
| 6 | menor | `confirmacao_instancia.py`:66-70; `v2_vlm_agent_node.py`:162 | §3 nomes; §2 manifest | A regra de decisão e o limiar de IoU do scorer vão em `config.amostragem`, que é registrado pelo agente |
| 7 | menor | `anotacao_caixas.py`:66, 74; `confirmacao_instancia.py`:181, 297-299, 352-358 | §2 vocabulário em constante | A convenção "caixas numeradas 1..N, rótulo no canto superior esquerdo" aparece em 4 lugares, sem constante e sem função comum |
| 8 | menor | `confirmacao_instancia.py`:73-88; `ros_tools.py`:749-753 | §3 coesão, nome que mente | `Confirmacao` mistura o contrato com o texto do VLM, e `_vlm_bruto` mantém o nome `vlm.found` com outro significado |
| 9 | menor | `run_manifest.py`:213, 572-574, 609-614, 778-792; `agregar_runs.py`:130 | §2 vocabulário em constante | `"yolo"`, classes e chaves da confirmação no manifest são literais; o espelho `CAMPOS_CONFIRMACAO_ESTRUTURADA` não é comparado com nenhuma constante do escritor |
| 10 | menor | `run_manifest.py`:617-633 × 256 | §4 "dois leitores…" (no mesmo módulo) | `_contar_abstencoes` percorre e filtra os `tool_result` de novo, com critérios próprios |
| 11 | menor | `scripts/empacotar_evidencias.py`:78-84, 164, 190 | §2 pareamento (#86), §3 falha explícita | A classe do protocolo é pareada por posição na lista, com fallback silencioso, e a função de biblioteca termina com `SystemExit` |
| 12 | menor | `scripts/exportar_publico.py`:33, 145, 380 (pai) | §4 "caminho absoluto em código"; §3 | `SAIDA_PADRAO = Path("C:/projs/msc/export-publico")`; `EXCL_EXTRA` é global e mutado por `montar` |
| 13 | menor | `.zcode/skills/_shared/arquitetura-v2.md`:47 | §2 (doc é parte do contrato) | A linha de `ros_tools.py` ainda cita `_vlm_person_confirmation`, que a #92 removeu |
| 14 | menor | `ros_tools.py`:892-893 × 1055-1056; 905, 962, 1025, 1157, 1185 | dívida das #81/#83 | A entrega editou em paralelo as duas cópias do parsing de varredura e acrescentou o mesmo kwarg aos 5 construtores de resposta |
| 15 | informativa | `run_manifest.py`:838 (`build_manifest`, 117 linhas) | §3 (≤ 120) | Sobram 3 linhas até o limite, e o item 1 da #96 vai acrescentar a projeção ao scorer |
| 16 | informativa | `runs/c01_deslizamento/evidencias/` (48 PNG, 44,4 MiB) | §3 organização | O pacote de evidências versionado no histórico do submódulo |
| 17 | informativa | `confirmacao_instancia.py`, `tool_defs.py`:73-110, `test_agregador_confirmacao.py` | §1, §2 | Há bons movimentos, listados abaixo |

### 1 · bloqueante — predicado da confirmação estruturada em três versões divergentes
- **Onde** `run_manifest.py`:230-233; `projecao_alvo.py`:387-398 (`caixa_escolhida`); `.zcode/skills/analise-resultados/scripts/agregar_runs.py`:195-196.
- **Antes**
  - manifest: `conf.get("found") is not True or conf.get("posture") != POSTURA_CONFIRMADORA or conf.get("abstain") is True` → inelegível. Não exige caixa.
  - re-pontuação: `confirmacao.get("found") is not True` → None, e depois só valida `box`. Não olha `posture` nem `abstain`.
  - agregador: `c["posture"] != "lying" or c["abstain"] is True or c["box"] is None` → reprova. Não olha `found`.

  Com `{found: true, posture: lying, abstain: false, box: null}`, o manifest pontua a confirmação, a re-pontuação a deixa sem caixa e o `--validar` reprova o manifest. Com `{found: true, posture: standing, box: [...]}`, a re-pontuação projeta uma caixa que o manifest não conta. A validade da caixa (4 números finitos, `x2>x1`, `y2>y1`) está escrita outras três vezes: `confirmacao_instancia._caixa4` (:117-121) + :206, `projecao_alvo.py`:393-397 e `agregar_runs._caixa_valida` (:159-163).
- **Depois** Uma função pura em `confirmacao_instancia.py`: `confirmacao_conta(conf: Mapping[str, Any]) -> tuple[bool, str]`, verdadeira se `found is True and posture == POSTURA_CONFIRMADORA and abstain is False and caixa_px_valida(box)`, e falsa com o motivo (constantes `MOTIVO_*`) nos outros casos. Junto, `caixa_px_valida(box) -> tuple[float, float, float, float] | None` como a única validação de caixa em pixels.
  - `run_manifest.elegibilidade` chama `confirmacao_conta` quando `CONFIRMACAO_CAMPO` está presente.
  - `projecao_alvo.caixa_escolhida` também chama `confirmacao_conta`, e não reimplementa a regra.
  - O agregador mantém o espelho stdlib, coberto por um teste cruzado em `tests/test_agregador_confirmacao.py` parametrizado com os mesmos casos de borda (box null, found false+lying, abstain true, standing com caixa, caixa invertida). Os três lados devem dar a mesma resposta para cada caso.

  O trecho é o mesmo do item 1 da #96 ("validar caixa única, finita, área > 0"). Vale fazer junto, na mesma sub-issue.
- **Por quê** A regra §2 nova diz "semântica única: só `posture=lying` confirma". Hoje são três semânticas próximas, e o escritor do manifest, o re-pontuador e o validador podem discordar sobre a mesma run sem que nenhum teste perceba.

### 2 · importante — fonte da caixa e efeito de falha decididos por modo em 5 pontos da casca
- **Onde** `ros_tools.py`:
  - :625 e :633 `if deteccoes is not None` (o `None` sinaliza `vlm_only`);
  - :711 `if mode == "vlm_only"`;
  - :729 `use_vlm = mode == "hybrid" and …`;
  - :736-738: no híbrido, uma falha do VLM vira `confirmacao_vazia(BOX_ORIGEM_YOLO, MOTIVO_RESPOSTA_INVALIDA, abstain=True, …)`, montada na casca; no `vlm_only` (:713-714), a mesma falha vira `_falha_percepcao` (`ok=False`, sem confirmação);
  - :762 `via_vlm = vlm is not None` decide `confidence`/`description`;
  - :779 `_contrato` deriva a origem de novo: `BOX_ORIGEM_VLM if self._perception_mode == "vlm_only" else BOX_ORIGEM_YOLO`.
- **Antes** As três funções de decisão são puras e boas (`por_yolo`, `por_vlm_hibrido`, `por_vlm_caixa`), e os quatro braços passam por elas. O caminho até elas, porém, é decidido no `ros_tools`: o mapeamento modo → fonte e o que uma falha do VLM significa em cada braço não estão declarados no núcleo nem testados como política.
- **Depois** Em `confirmacao_instancia.py`:
  - `fonte_da_caixa(perception_mode: str, usa_vlm: bool) -> str` (`BOX_ORIGEM_*`), usada por `_contrato` e pelos `confirmacao_vazia(...)` da casca;
  - `por_falha_vlm(fonte: str, n_candidatos: int | None) -> Confirmacao | None`, que declara num só lugar se a falha do VLM é abstenção ou erro em cada fonte.

  Em `ros_tools`, separar `_vlm_confirmar` em `_vlm_escolher_caixa(desc, image, deteccoes)` e `_vlm_apontar_caixa(desc, image)`, sem sentinela. Acrescentar um teste parametrizado nas 4 condições (o baseline entra pelo `V2RosTools` real em `yolo_only`) que fixe, para a mesma entrada (sem detecção, VLM fora, VLM abstém, deitada), a `confirmacao` esperada de cada braço. Fazer junto com o item 3 da #96, que muda justamente o ramo `hybrid` sem VLM.
- **Por quê** Este é o cheiro vetado da §4: com o modo lido em cinco lugares, o próximo ajuste (o item 3 da #96 já vai mexer) pode fazer os braços divergirem em silêncio. A diferença atual de tratamento de falha entre híbrido e `vlm_only` pode ser intencional, mas não está declarada em lugar nenhum.

### 3 · importante — contrato `instancias` sem lado escritor possível
- **Onde** As constantes estão em `status_events.py`:16-45. O validador e o IoU estão em `confirmacao_instancia.py`:187-230 (`iou_xyxy`, `_instancia_valida`, `instancia_da_caixa`). Só há leitor: `run_manifest.py`:315 e :603. `CONTRATOS_COMPARTILHADOS = {"v2_vlm_drone.ground_truth"}` (`test_arquitetura.py`:45). A linha da §2 de `regras-arquitetura.md` dá como escritor "Isaac/anotador, issue #93".
- **Antes** O campo mora no **resultado da tool**, que o `ros_tools` escreve, mas os dados vêm do Isaac. O app Isaac não pode importar `status_events` nem `confirmacao_instancia` (R2), então a #93 vai precisar de literais (`"prim"`, `"classe"`, `"bbox"`, `"vitima"`, `"pedestre"`). Também não estão declarados o transporte Isaac → `ros_tools` (tópico? arquivo por quadro?) nem a chave que amarra a lista ao **mesmo quadro** da confirmação (`frame_t_sim`?). E o scorer (`run_manifest`) passou a depender do módulo que também guarda os prompts do agente.
- **Depois** Antes de qualquer código da #93:
  - (i) mover `INSTANCIA_*`, `INSTANCIAS_CLASSES`, `IOU_INSTANCIA_MIN`, `CLASSE_INSTANCIA_*`, `iou_xyxy`, `validar_instancias(lista) -> list[str]` e `instancia_da_caixa` para um módulo de contrato puro. Pode ser `ground_truth.py`, que já é compartilhado, ou um novo `gt_por_quadro.py`, que nesse caso entra em `CONTRATOS_COMPARTILHADOS` no guard e em `regras-arquitetura.md` §1, no mesmo merge;
  - (ii) declarar no mesmo módulo a chave de pareamento quadro ↔ instâncias e uma função `instancias_do_quadro(...)` que o escritor chama;
  - (iii) escrever um teste de ida e volta: o escritor sintético (a função do contrato) gera a lista, `build_manifest` a classifica e o agregador valida.

  `confirmacao_instancia` fica só com a decisão do agente e os prompts.
- **Por quê** §1/§2: um contrato tem de ter um formato que os dois lados importem. Hoje ele não diverge porque não há escritor. Do jeito que está, porém, a divergência é inevitável. Se a #93 escrever literais, o achado passa a bloqueante.

### 4 · importante — `config.amostragem`: dois leitores do `sim.yaml` e dois montadores do bloco
- **Onde**
  - Recorder: `v2_run_recorder.py`:61-62 grava `camera_hz = sensors.camera.frequency` e `render_hz = world.render_hz`, lidos crus.
  - Isaac: `main.py`:654 usa `render_hz_gui` fora do modo headless, e `sensors.py`:487 tem `cam_cfg.get("frequency", 30)` como padrão.
  - Agente: `v2_vlm_agent_node.py`:148-163 tem um conjunto de chaves.
  - Baseline: `baseline_varredura.py`:187 usa `"amostragem": regra_confirmacao()`, com outro conjunto.
  - Repetição: `v2_vlm_agent_node.py`:158 e :182 avaliam a mesma expressão `os.environ.get("YOLO_MODEL", "yolov8n.pt")` no mesmo evento. É a 6ª cópia desse padrão. `yolo_conf`, `vlm_model`, `vlm_pool`, `max_steps` e `search_timeout_sec` já estão em `started`/`config`.
- **Antes** Numa run com GUI, `config.amostragem.render_hz` registra a chave que o Isaac **não** aplicou. Sem a chave da câmera, o manifest diz `null` e o Isaac usa 30. O mesmo modelo YOLO pode aparecer em `config.yolo_model` (ambiente do recorder) e em `config.amostragem.yolo_model` (ambiente do agente) com valores diferentes. As runs do baseline têm um `config.amostragem` sem `settle_sec_padrao`, `image_max_age_s` etc., e o agregador aceita as duas formas.
- **Depois**
  - (i) `camera_hz`/`render_hz` **efetivos** vindos do registro de boot do Isaac (o mesmo caminho que a #86 já usa para validar câmera/terreno aplicados), ou de uma função pura do app (`sim_timing.render_hz_aplicado(cfg, headless)`) gravada no boot. Nunca do YAML cru no recorder.
  - (ii) uma função pura `amostragem_percepcao(*, image_max_age_s, setpoint_rate_hz, search_timeout_sec, ...) -> dict` (em `tool_defs.py`, ao lado de `SCAN_*`), chamada pelo agente e pelo baseline com o mesmo conjunto de chaves. O que não se aplica a um braço vai como `None`.
  - (iii) tirar de `amostragem` o que já está em `config` (ou documentar qual campo vence), com `YOLO_MODEL_PADRAO` numa constante só (`yolo_detector.py`).
- **Por quê** §2 `sim.yaml` e §4 "dois leitores do mesmo arquivo com parsers diferentes". Este achado fica em importante, e não em bloqueante, porque nenhum leitor pontua com esses campos. Passa a bloqueante se o texto da c02 citar `render_hz`/`camera_hz` do manifest.

### 5 · importante — `exportar_publico.py`: falha silenciosa num gate de publicação, sem teste
- **Onde** `scripts/exportar_publico.py` (pai):
  - :85-90 `run()` faz `except (OSError, subprocess.SubprocessError): return ""` e ignora `returncode`;
  - :96 `termos_historico` usa essa saída, e por isso os nomes e e-mails do histórico somem sem aviso;
  - :166-168: sem saída do git, `listar` cai para `raiz.rglob("*")` e copia arquivos não versionados. Em `artigo/results` e `skills/experimentos/references` isso acontece com `filtrar=False`;
  - :431-433: `commits_origem` fica `""` sem aviso.

  Não há teste do script.
- **Antes** A varredura final (:222-249) ainda pega segredos e e-mails, mas só os nomes que entraram em `pads`. Se o `git log` falhar, a lista de nomes do histórico fica vazia e a varredura procura menos. O export sai "limpo".
- **Depois**
  - `run(cmd, cwd) -> str` com `check=True`, convertido em erro explícito (`SystemExit(2)` com mensagem) em `montar`;
  - `listar` sem fallback implícito: o caminho "sem git" só com uma flag `--sem-git`, declarada em `export_manifest.json`;
  - `export_manifest.json` registra `n_nomes_historico`/`n_emails_historico`;
  - `scripts/test_exportar_publico.py` (stdlib + `tmp_path`, repositório git temporário) com três casos: segredo plantado → exit 1, git indisponível → exit 2, nome do histórico substituído por `anon-author`.
- **Por quê** §3 proíbe fallback silencioso, e aqui a falha degrada justamente a propriedade que o script existe para garantir (o duplo-cego).

### 6 · menor — regra de decisão e parâmetro do scorer em `config.amostragem`
- **Onde** `confirmacao_instancia.py`:66-70 (`regra_confirmacao` inclui `iou_instancia_min`); `v2_vlm_agent_node.py`:162; `baseline_varredura.py`:187; `manifest-schema.md` (linha "`config.amostragem` (regra da confirmação)").
- **Antes** Limiares de postura e da caixa do VLM e o IoU mínimo ficam num bloco chamado "amostragem". O IoU é um parâmetro do **scorer** (`run_manifest._classe_por_instancia`), mas quem o registra é o agente. Um manifest reconstruído com outro `IOU_INSTANCIA_MIN` continuaria mostrando o valor antigo.
- **Depois** Separar em `config.regra_confirmacao` (registrado pelo agente/baseline: razões, borda, caixa normalizada) e `config.iou_instancia_min`, este gravado pelo próprio `build_manifest` (como `yolo_conf_min` em `campos_de_validade`). Atualizar o validador do agregador e o schema.
- **Por quê** §3 (nome que mente) e §2 (o parâmetro de pontuação tem de vir de quem pontua).

### 7 · menor — convenção de numeração das caixas em 4 lugares
- **Onde** `anotacao_caixas.py`:66 (`enumerate(..., start=1)`), :74 (rótulo acima ou dentro); `confirmacao_instancia.py`:181 (`box_id=i + 1`), :297-299 (`deteccoes[bid - 1]`), :352-358 (texto "de 1 a N … canto superior esquerdo").
- **Antes** Sobre a pergunta (b): o desenho em numpy puro está **na camada certa**. É uma função sem ROS, sem `cv2` e testável sem Isaac. O adaptador (`image_utils.png_data_url_com_caixas`, :99) só converte a mensagem, e o guard o trava no núcleo. O que falta é a convenção que liga o desenho, o prompt e a seleção, que hoje está implícita nos quatro pontos.
- **Depois** `PRIMEIRO_BOX_ID = 1` e `caixa_do_box_id(deteccoes, box_id) -> tuple[...] | None` em `confirmacao_instancia.py`, usados por `por_yolo`, `por_vlm_hibrido` e `prompt_hibrido`. `desenhar_caixas_numeradas` passa a receber `primeiro=PRIMEIRO_BOX_ID`. Tipar `caixas_xyxy: Sequence[Sequence[float]]` em `image_utils.py`:99. (Rótulo dentro do quadro e colisões ficam no item 7 da #96.)
- **Por quê** §2: o VLM e o código precisam usar o mesmo índice, e esse vocabulário deve estar numa constante.

### 8 · menor — `Confirmacao` mistura contrato e texto do VLM; `vlm.found` muda de sentido
- **Onde** `confirmacao_instancia.py`:87-88 (`confidence`, `description`, com o comentário "nao faz parte do contrato"); `ros_tools.py`:749-753 (`_vlm_bruto`: `"found": c.found`).
- **Antes** Na c01, `vlm.found` era o veredito do VLM. Na c02 passa a ser "postura lying com caixa", e o docstring diz "compatível com o formato da c01".
- **Depois** `VereditoVlm(confidence, description, raw_answer)` separado (ou um campo `veredito_vlm` opcional em `Confirmacao`), e `vlm.found` renomeado para `vlm.confirmou_instancia`, ou documentado em `docs/gravacao_runs.md` como semântica nova. Nenhum leitor de código usa o campo hoje (conferido com grep).
- **Por quê** §3 (nome que mente) e §2 (mesmo nome de campo, dois significados entre campanhas).

### 9 · menor — literais de vocabulário no escritor do manifest
- **Onde** `run_manifest.py`:213 (`conf.get("box_origem") == "yolo"`); :572-574 e :609-614 (`"verdadeira"`, `"falso_positivo"`, `"sem_ground_truth"`); :778-792 (chaves `posture`, `box`, `box_origem`, `abstain`, `classe_instancia`, `criterio_classe` escritas à mão); `agregar_runs.py`:130 (`CAMPOS_CONFIRMACAO_ESTRUTURADA`, sem teste contra o escritor).
- **Depois** `BOX_ORIGEM_YOLO` em :213; `CAMPOS_CONFIRMACAO_MANIFEST` no `run_manifest`, usado por `_confirmacao_do_manifest` e comparado com `ar.CAMPOS_CONFIRMACAO_ESTRUTURADA` em `test_agregador_confirmacao.py`; as classes vão para os `CLASSE_*` da #82.
- **Por quê** §2. Esta entrega acrescenta 6 literais de classe à dívida que a #82 está pagando.

### 10 · menor — segunda leitura do fluxo de eventos no scorer
- **Onde** `run_manifest.py`:617-633 (`_contar_abstencoes`) × :256 (`extrair_confirmacoes`).
- **Antes** As duas funções filtram `tool_result` de `TOOLS_DETECCAO`, decodificam o resultado e abrem `observations`, cada uma com o seu critério (`o.get("ok", True) is not False`).
- **Depois** Um iterador `_observacoes_de_deteccao(eventos)` usado pelas duas, ou `extrair_confirmacoes` devolvendo também a contagem de abstenções numa só passada.
- **Por quê** §4. Dois leitores do mesmo fluxo podem contar observações diferentes.

### 11 · menor — `empacotar_evidencias.py`: pareamento por posição e fallback silencioso
- **Onde** `scripts/empacotar_evidencias.py`:78-84 (`conf[idx]`, `""` se o manifest falta, releitura do JSON a cada linha), :164 (`or q.linha.get("classe_original", "")`), :190 (`raise SystemExit` dentro de `empacotar`).
- **Depois** Indexar `deteccao.confirmacoes` por `evidencia` (a chave da #86), lendo cada manifest uma vez. Quando faltar, registrar o fallback em `avisos`/`indice.csv` (`classe_protocolo_origem`). Usar `ValueError` na função e converter em `main`.
- **Por quê** A #86 tirou o pareamento por ordem de lista. O script novo o reintroduz e esconde a troca de fonte.

### 12 · menor — `exportar_publico.py`: caminho absoluto e estado global
- **Onde** :33 `SAIDA_PADRAO = Path("C:/projs/msc/export-publico")`; :145 `EXCL_EXTRA: list[str] = []` mutado em :380.
- **Depois** O padrão passa a ser `Path(args.pai).resolve().parent / "export-publico"`. `excluido(rel, eh_dir, nome, extras: tuple[str, ...])` recebe as exclusões por parâmetro.
- **Por quê** §4 (caminho absoluto quebra fora desta máquina, e o README do export promete reprodução) e §3 (uma segunda chamada de `montar` no mesmo processo herdaria a exclusão).

### 13 · menor — doc de componentes desatualizado
- **Onde** `.zcode/skills/_shared/arquitetura-v2.md`:47: "`ros_tools.py` | tools determinísticas; `_vlm_person_confirmation`".
- **Depois** "tools determinísticas; percepção por `perception_mode` via `confirmacao_instancia` (`_perceive_person`, `_vlm_confirmar`)".
- **Por quê** §2: o doc faz parte do contrato, e a #92 editou a linha seguinte (:51) sem corrigir esta.

### 14 · menor — a entrega cresce as dívidas das #81 e #83 em vez de tocá-las
- **Onde** `ros_tools.py`:892-893 e 1055-1056 (as duas cópias de `clamp(args.get("step_deg"/"settle_sec"))` editadas em paralelo); :905, 962, 1025, 1157, 1185 (o mesmo `confirmacao=self._confirmacao_agregada(...)` acrescentado aos cinco construtores de resposta).
- **Depois** Anexar à #81 (`_args_varredura`, agora com `SCAN_STEP_DEG_PADRAO`/`SETTLE_SEC_PADRAO`) e à #83 (`_Busca` e um construtor único que receba `observations` e monte `backend` + `confirmacao`).
- **Por quê** A §4 veta copiar bloco de tool. A cópia era anterior, mas a entrega a manteve: pagou as constantes e deixou o parsing duplicado.

### 15 · informativa — `build_manifest` a 3 linhas do limite
`run_manifest.py`:838, 117 linhas (era 116). O item 1 da #96 (projeção ≤ 3 m para a confirmação estruturada) deve entrar por `_classificar_confirmacoes`/`_classe_por_instancia`, com o heightmap **injetado como parâmetro**: a resolução de arquivo fica no recorder/`reconstruir_manifest`, e o `run_manifest` não ganha I/O. Se entrar por `build_manifest`, o guard (R5) dispara e o scorer passa a ler disco.

### 16 · informativa — pacote de evidências no histórico do submódulo
São 96 arquivos e 44,4 MiB sob `runs/c01_deslizamento/evidencias/`. O pacote é gerado por script e não foi editado à mão, o que está certo. Como evolução, há duas opções: Git LFS ou anexar o pacote ao release do export, com `indice.csv` + SHA-256 no repositório. Cada regeneração soma ~44 MiB ao clone.

### 17 · informativa — bons movimentos desta entrega
- `extrair_objeto_json` substituiu `_parse_person_detection`. Há um só parser da resposta do VLM, no núcleo e testado sem ROS.
- `postura_por_caixa` é a função única da postura, usada pelo agente e, via `detect_person_in_frame`, pelo baseline. Não há cópia no script do baseline.
- O vocabulário (`POSTURA_*`, `BOX_ORIGEM_*`, `MOTIVO_*`, `CONFIRMACAO_CAMPOS`) ficou em `tool_defs.py`:73-110, e `test_confirmacao_instancia.py`:203 confere que todo motivo produzido está no vocabulário.
- O espelho do agregador é comparado por igualdade de conjunto (`test_agregador_confirmacao.py`:12-16), e o manifest gerado passa pelo `--validar` (:19-25).
- Os dois módulos novos entraram em `NUCLEO_PURO` no guard e na §1 de `regras-arquitetura.md`. A mesma edição pagou a pendência de `relogio_missao.py` na tabela (achado 12 de `2539e72..e74b3a9`).
- `evidence.montar_metadados_evidencia` separou a montagem pura da gravação.

## Respostas às perguntas

**(a) Fonte única e caminho único dos quatro braços.** O vocabulário tem fonte única em `tool_defs`/`status_events` e o parser está no núcleo. A **decisão** passa pelas mesmas funções puras nos quatro braços, e não há caminho paralelo que decida a postura fora do núcleo. Há, porém, dois desvios. (1) O predicado "esta confirmação conta" tem três versões divergentes entre o manifest, a re-pontuação e o agregador (achado 1, bloqueante). (2) A escolha da fonte e o efeito de falha por `perception_mode` estão espalhados em 5 pontos da casca, sem política declarada (achado 2).

**(b) `anotacao_caixas.py`.** A camada está certa: é puro, só numpy, sem tipo de mensagem, e o guard o mantém sem `cv2`. Ele **não** é adaptador de imagem, porque não conhece `sensor_msgs.Image`. A conversão mensagem → array continua no adaptador (`image_utils`). Falta a constante da convenção de numeração (achado 7).

**(c) `instancias` para a #93.** Não está declarado de forma à prova de divergência. Escritor e leitor não podem divergir hoje só porque não há escritor. O escritor previsto (Isaac) está proibido pelo guard de importar o vocabulário e o validador, e não há transporte nem chave de pareamento por quadro (achado 3). Isso precisa ser resolvido antes do código da #93.

**(d) `config.amostragem` e `exportar_publico.py`.** Em `amostragem`, as constantes de varredura têm fonte única (`tool_defs.SCAN_*`), mas o bloco é montado em dois emissores com chaves diferentes, lê o `sim.yaml` cru (que diverge do que o Isaac aplica) e repete campos de `config` (achado 4). Ele também carrega a regra de decisão e o IoU do scorer (achado 6). O `exportar_publico.py` falha explicitamente na varredura (exit 1) e na saída dentro do repositório (exit 2), mas engole as falhas do git, que alimentam a própria anonimização, e não tem teste (achados 5 e 12).

**(e) Pareceres anteriores e #80–#83.**

| Origem | Situação nesta entrega |
| --- | --- |
| #80 (agregador: aviso de `config.reconstrucao`, `ORIGENS`, `.gitattributes`) | **aberta**. A entrega mexeu em `agregar_runs.py` (+60 linhas) sem tocar nos itens da #80 |
| #81 (`_guard_offboard`, `_args_varredura`, relógio da busca) | **aberta**. O predicado OFFBOARD continua em 5 ocorrências (`ros_tools.py`:881, 1114, 1220, 1227, 1242). `_args_varredura` está metade pago (constantes) e metade agravado (achado 14) |
| #82 (redação, `NOMES_TOOLS`, `finished`, `CLASSE_*`, teto) | **aberta e maior**: +6 literais de classe e `"yolo"` (achado 9) |
| #83 (forma das extrações da #58) | **aberta e maior**: os cinco construtores de resposta ganharam mais um kwarg igual (achado 14). `build_manifest` subiu para 117/120 (achado 15) |
| `2539e72..e74b3a9` achado 12 (`relogio_missao.py` fora da §1) | **pago** na linha nova da §1. As outras partes (linha "Detector", listas de redação na §2) continuam abertas, na #57 |
| `2539e72..e74b3a9` achados 1-11, 13-15 | sem mudança nesta entrega, cada um na sua issue |

Dívida que esta entrega paga:
- pendência de `relogio_missao.py` na §1 das regras (achado 12 anterior, parte);
- o parser de JSON do VLM, que era duplicável, ficou único e no núcleo;
- os literais 45.0/1.0 dos padrões de varredura viraram `SCAN_STEP_DEG_PADRAO`/`SETTLE_SEC_PADRAO` (parte da #81).

Dívida que esta entrega cria:
- (1) predicado triplicado e divergente → **sub-issue da #96** (junto do item 1): "`confirmacao_conta` + `caixa_px_valida` únicos; manifest/re-pontuação/agregador com teste cruzado de bordas";
- (2) política modo → fonte/falha na casca → **sub-issue da #96** (junto do item 3): "`fonte_da_caixa`, `por_falha_vlm`, `_vlm_confirmar` dividido, teste nos 4 braços";
- (3) contrato `instancias` sem escritor possível → **pré-requisito da #93**: "módulo de contrato do GT por quadro em `CONTRATOS_COMPARTILHADOS`, chave de pareamento, ida e volta";
- (4) e (6) `config.amostragem` → **issue nova** "amostragem efetiva do boot, montador único, `regra_confirmacao` e `iou_instancia_min` fora de amostragem";
- (5) e (12) `exportar_publico.py` → **sub-issue da #95**: "falha explícita do git, sem fallback implícito, testes, saída padrão relativa";
- (7), (8), (9), (10) e (13) → **issue nova** "forma da confirmação estruturada" (sem pressa; (9) pode ir para a #82);
- (11) → **sub-issue da #89**: "pareamento por `evidencia` no empacotador";
- (14) → anexar às #81 e #83;
- 15-17: informativas, sem issue (o 15 vira condição explícita na #96).

Fora do escopo (funcional, para o Codex/`revisar-codigo`):
- se uma falha de transporte do VLM no híbrido deve ser abstenção (`ros_tools.py`:736-738) ou erro de percepção, como no `vlm_only`. O achado 2 pede só que a escolha seja declarada num lugar;
- se o `render_hz` registrado vale para as runs da c01/c02 (todas headless?), isto é, se algum manifest já gravado tem `config.amostragem.render_hz` diferente do aplicado;
- se o teste `test_baseline.py`:361 ("usa a MESMA regra de postura") prova o que o nome diz, já que o `FakeTools` devolve a `confirmacao` pronta. A prova real está em `test_perception_mode.py` (`yolo_only`).

Veredito: **reprovado** (achado 1). O conserto é pequeno e cai no trecho que a #96 já vai editar: com o achado 1 resolvido na mesma rodada, o veredito passa a "aprovado com dívida registrada" (achados 2-5 com issue). O guard está limpo com a allowlist vazia, a direção das dependências foi respeitada e não há lógica de pontuação fora do núcleo.

Para o orquestrador: abrir para executores Sonnet, nesta ordem:
- (i) achados 1 e 2 como sub-issues da #96, feitos na mesma rodada dos itens 1 e 3 do Codex, só em `confirmacao_instancia.py`, `run_manifest.py`, `projecao_alvo.py`, `ros_tools.py`, o espelho do agregador e os testes;
- (ii) achado 3 como pré-requisito bloqueante da #93, com guard e `regras-arquitetura.md` no mesmo merge;
- (iii) achados 5 e 12 como sub-issue da #95, antes de qualquer publicação do export;
- (iv) achados 4 e 6, issue nova de `config.amostragem`;
- (v) achado 11, sub-issue da #89;
- (vi) achados 7-10 e 13 numa issue de forma, sem urgência, e o achado 14 anexado às #81/#83.
