# Gravação de execuções (`runs/<campanha>/run_NNN_<seed>/`)

Cada missão do agente vira um diretório com evidência persistida, no schema de
`.zcode/skills/experimentos/references/manifest-schema.md` (repositório pai).
É a base das campanhas experimentais (protocolo c01) e do `agregar_runs.py`.

## Componentes

| Peça | Onde | Papel |
| --- | --- | --- |
| `v2_run_recorder` | `ros2_ws/src/v2_vlm_drone/v2_vlm_drone/v2_run_recorder.py` | Nó observador: assina `/v2/status`, `/mavros/local_position/pose`, `/drone/range_down` e `/clock` (se houver). Abre o run no evento `started`, fecha em `finished`/`error`. |
| `run_manifest.py` | mesmo pacote | Lógica pura (sem ROS) que monta o `manifest.json`; testada em `tests/test_run_manifest.py`. |
| ground truth | `apps/isaac_app/standalone/main.py` + `v2_vlm_drone/ground_truth.py` → `runs/ground_truth/ground_truth_<cenario>_<seed>.json` + `sessao_atual.json` | Posições dos prims **efetivamente criados** (`/World/Victims/*`, `/World/People/*`), com `session_id`, `terrain`, `seed` efetiva e `spawn` (pedidas × criadas). Pessoas animadas (IRA) só entram como contagem de personagens **compostos** (ver "Ground truth: proveniência"). |
| `run_recorder_core.py` | mesmo pacote | Ciclo de vida de um run sem ROS (abrir/fechar/invalidar); o nó `v2_run_recorder` é só a casca ROS. |
| instrumentação do agente | `vlm_client.py` (chamadas/latências), `ros_tools.py` (`setpoints_clamped`), `v2_vlm_agent_node.py` (`started` com limites/modelo; `mission_stats` antes de `finished`) | Telemetria que o manifest consome. |
| `scripts/v2_recorder.sh` | — | Launcher: `./scripts/v2_recorder.sh <campanha> <seed> <condicao>`. |

## Fluxo de uma execução

1. Isaac sobe com `people.victims.seed = S` (deslizamento) ou `people.seed = S`
   (plano) → grava `runs/ground_truth/ground_truth_<cenario>_S.json`
   (`<cenario>` = `world.terrain` ou `plano`; A e B com a mesma seed não colidem).
2. PX4 → MAVROS → `./scripts/v2_recorder.sh c01_percepcao_hibrida S hibrido`.
3. `./scripts/v2_agent.sh` e a tarefa em `/v2/task`.
4. Ao `finished`/`error`: `runs/c01_percepcao_hibrida/run_NNN_S/` com
   `manifest.json`, `pose.csv` (5 Hz), `range_down.csv`, `status.log`
   (todos os eventos de `/v2/status`, um JSON por linha).
5. Validar: `python3 ../.zcode/skills/analise-resultados/scripts/agregar_runs.py runs/c01_percepcao_hibrida --validar`.

## Ground truth: proveniência (issue #32)

- **Seeds efetivas e cena** (#49): o GT grava `seeds` = `{vitimas, pedestres_plano, ira, estaticas,
  people_seed_configurada}` (a `ira` é a seed entregue ao IRA, `people.seed` em 32 bits; `null` =
  o IRA sortearia pelo relógio) e `cena_hash` = sha256 do bloco `people` do `sim.yaml` + `heightmap.json`
  do terreno (JSON canônico: independe de comentários/EOL). O recorder recalcula o hash do **seu**
  `sim.yaml`/heightmap (`config.cena_hash`) e **recusa** o GT de outra cena mesmo com a mesma seed
  (`cena do ground truth difere...`); sem `cena_hash` no GT ou sem como calculá-lo = recusa.
  `people.seed` é **obrigatória no cenário B**: ausente = erro de configuração, o Isaac aborta o
  boot (`[config] ERRO DE CONFIGURAÇÃO`, `exit 2`) com a sessão ainda `completo=false`. O spawn
  estático usa `random.Random(people.seed)` **local** (o RNG global do Python não é tocado).
- **Heightmap com buraco** (#49): `terrain_z` devolve `None` para célula sem altura/fora da grade quando há
  heightmap; `sample_zone_points` **rejeita** esses pontos (nunca cai em `people.z`, que só vale sem
  heightmap) e avisa por zona (`[victims]/[ira] AVISO: zona '...': N amostra(s) rejeitada(s)`). Zona
  inteira sobre buraco = 0 pontos + aviso (spawn incompleto). O drone sobre buraco cai no plano z=0 com aviso.
- **Seed efetiva (nome do arquivo)**: com vítimas configuradas vale `people.victims.seed` (default **7**,
  o mesmo do RNG); senão `people.seed`. Sem nenhuma, o arquivo é `..._semseed.json` e o
  recorder o recusa (defina a seed no `sim.yaml`). `victims.seed` ausente **ou `null`** (`seed: null`) =
  default 7 (`ground_truth.seed_vitimas`, `seed_origem=victims.seed(default)`); `people.seed` nulo no
  plano de pedestres = 7 (`seed_pedestres_plano`). É **uma** resolução só, usada pelo planejador e pelo GT
  (#54): `null` não dá `TypeError` nem seed diferente entre o plano e o arquivo. No cenário B `people.seed`
  é obrigatória (sem ela o boot aborta com `[config] ERRO DE CONFIGURACAO`, saída 2).
- **Sessão corrente** (issue #47): no **primeiro instante do processo** do Isaac (antes do
  `SimulationApp`, do bootstrap do IRA e do `_setup_world`) o app publica
  `sessao_atual.json` (`{session_id, completo=false, pid, iniciado_em_epoch}`) no mesmo
  diretório dos snapshots; só depois que o snapshot final do GT foi gravado ele vira
  `completo=true`. O app grava também um marcador `completo=false` do próprio GT no início
  do `_setup_people` e o snapshot final (`completo=true`, `session_id`) no fim, com escrita
  atômica (tmp + rename). Falha ao publicar a sessão é **fatal** (#54):
  `publicar_sessao_obrigatoria` remove o marcador anterior (o GT do boot passado deixa de valer) e levanta
  `SessaoGtErro`; no início do boot o app imprime `[ground_truth] ERRO FATAL` e sai com `SystemExit(2)`
  (a falha ao publicar o `completo=true` final também aborta o boot). Não existe "GT antigo aceitável":
  o `sim.yaml`/diretório do GT precisa ser gravável antes de o Isaac subir. Spawn com menos pessoas que
  o pedido grava `spawn.incompleto=true` e `spawn.diagnostico`.
- **Contagem efetiva dos pedestres IRA** (#47): o `setup_simulation` do IRA termina sem
  erro mesmo com menos personagens que o pedido (grupo sem asset, rig inválido). Depois do
  setup o app conta, por identidade (`<raiz>/<grupo>/<grupo>_<i>`, por padrão
  `/World/Characters/pedestrians/pedestrians_<i>`), as instâncias com `UsdSkel.Root` (o **rig**, que pode
  ser a própria instância ou um descendente; `scenario_people.census_pedestrians`) e grava `spawn.pedestres_pedidos`, `spawn.pedestres_efetivos`
  e `people_animated_count` = **efetivos** (nunca o pedido); efetivos < pedidos →
  `spawn.incompleto=true`. Zero personagens compostos = IRA falhou (cai no fallback
  degradado abaixo).
- **Fallback estático degradado** (#47): com `people.animated=true` e o IRA indisponível/falho,
  o app spawna pessoas estáticas **substitutas** e grava `spawn.degradado=true` +
  `spawn.degradado_motivo`; os substitutos levam `classe: pedestre_substituto` (as demais
  pessoas estáticas `pessoa_estatica`, as vítimas `vitima`). No cenário B (terreno
  configurado) o GT degradado é **recusado** (run inválida); os substitutos nunca são alvo.
  O fallback **preserva o censo do IRA** (#54): `spawn.pedestres_pedidos`/`pedestres_efetivos`,
  `spawn.incompleto` e `pedestrians_spawn[]` continuam refletindo o que o IRA realmente compôs (ex.: 10
  pedidos, 0 efetivos → `incompleto=true`), em vez de zerar; `degradado` e `incompleto` são campos
  independentes, e `people_animated_count` = efetivos (0 no fallback total).
- **Só personagens compostos contam** (#48): depois do spawn o app lê cada prim de vítima/pessoa
  estática no stage; só conta o que tem geometria composta = um `UsdGeom.Mesh` **ativo**
  descendente (inclusive sob o `SkelRoot` e através de instâncias; `scenario_people.first_active_mesh`/`read_prim`,
  #54). Um `UsdSkel.Root` sozinho, um rig cuja malha o asset desativou e um `Xform` válido porém vazio
  (camada USD sem `defaultPrim`) **não** são pessoa.
  O GT grava o **caminho real** (`prim`, com o índice original: `victim_3` continua `victim_3`
  num spawn parcial), a **posição no mundo** lida do stage (`ComputeLocalToWorldTransform`; `x,y,z`),
  o ponto planejado (`plano`) e o caminho da geometria (`geometria`); falhas entram em
  `spawn.diagnostico` (`falha de composicao: ...`) e em `spawn.incompleto`.
- **Pedestres: pedido × efetivo** (#48): o IRA ajusta cada ponto à NavMesh (origem se falhar) e
  sorteia posição para índices sem ponto. Logo após o setup (antes do PLAY, quando o `set_prim_pos`
  do loader ainda é a pose de nascimento) o app lê a posição do **rig** (o `UsdSkel.Root` que o
  Fabric move; não o `Xform` da instância, que tem offset local) de cada instância do censo e grava
  `pedestrians_spawn[]` com `prim` (caminho da instância **devolvido pelo censo**: o nome do grupo vem do
  template do IRA e pode ter sido renomeado, então o padrão `.../pedestrians/pedestrians_<i>` não é
  reconstruído), `rig` (caminho do rig lido; `null` se não composto), `pedido {x,y,z}` (plano; `null` se o IRA
  sorteou), `efetivo {x,y,z}`, `composto`, `deslocamento_m` e `x,y,z` = **efetivo** (instância não composta:
  `null`). As vítimas se
  afastam dos pedestres pelas posições **efetivas**; o diagnóstico `[diag]` (`PEOPLE_DIAG_S`)
  compara cada pedestre com o **seu** ponto inicial, identificado pelo caminho
  (`nome[índice]` na linha), e não pelo ordinal da travessia USD.
- **`drone_spawn`** (#48): posição **efetiva** aplicada ao drone (`spawn_on_terrain`: z do
  heightmap + `spawn_clearance_m`), calculada num único lugar (`scenario_people.drone_spawn`, usado
  pelo spawn do Pegasus e pelo GT); `drone_spawn_configurado` guarda o `drones[0].position` do YAML.
- **Alvos que pontuam** (`ground_truth.pessoas_alvo`): cenário B (`world.terrain` configurado)
  = **só `victims`** (decisão do protocolo; pedestres/estáticas extras nunca pontuam); cenário
  A (plano) = `victims` + `people_static`.
- **Exclusão de assets dos pedestres** (#47): `people.asset_exclude` é por **nome exato**
  (`<pasta>/<arquivo>.usd` relativo a `Isaac/People/Characters/`, ex.:
  `F_Medical_01/F_Medical_01.usd`; para os rigs de demonstração, só o arquivo). O app converte
  cada nome em agulha `/<pasta>/<arquivo>.usd` para o setting do IRA (que testa `agulha in url`);
  substring solta (`Medical`) é **erro de configuração**. Sem a chave, vale os assets de
  `people.victims.assets` + os rigs `biped_demo_meters.usd`/`Biped_Setup.usd`. A semântica é de **nome
  exato** (`scenario_people.exact_excludes`, #54): `F_Medical_01.usd` **não** exclui `F_Medical_01.usda`
  (para excluir os dois, liste os dois). Como o filtro do IRA é por substring (`agulha in url`), ao ligar o
  IRA o app lista os personagens do catálogo (`omni.client.list`) e **recusa a configuração** (`ValueError`,
  o boot falha) se alguma URL for excluída sem ser o nome exato pedido (`needle_collisions`); sem a
  listagem (offline) só avisa no log.
- **Diretório** (igual nos dois processos): env `V2_GROUND_TRUTH_DIR` >
  `world.ground_truth_dir` (relativo à raiz do projeto) > `runs/ground_truth`. Use
  caminhos que o Windows (Isaac) e o WSL (recorder) enxerguem como o mesmo arquivo; ou
  passe `-p ground_truth:=<arquivo>` ao recorder.
- O recorder **relê e valida o arquivo em cada `started`**: `sessao_atual.json` presente e
  `completo=true`; GT **da sessão ativa** (`session_id` igual; o snapshot do boot anterior ou a
  cópia da campanha de outro boot nunca vale, em nenhum candidato); seed, terreno, `completo`,
  spawn (incompleto/degradado em B). O `sessao_atual.json` é **sempre o canônico** (diretório
  resolvido abaixo), inclusive com `-p ground_truth:=<arquivo>`, que só escolhe o snapshot candidato; a
  sessão nunca é procurada ao lado dele, senão um par antigo (marcador + snapshot) valeria enquanto o marcador
  do boot novo está pendente (#54).
  Falha de qualquer um → `valida=false`, `motivo_invalida="ground_truth: ..."`,
  `sucesso=false` (falha de infraestrutura: excluída da c01, nunca pontuada pelo
  autorrelato). O snapshot usado é copiado para `ground_truth.json` no run e a
  proveniência vai em `config.ground_truth` (`session_id`, `seed`, `terrain`, `arquivo`) e, **aditivo (#66)**, o
  problema que o recorder decidiu antes do builder em `config.ground_truth.problema` (str; `""` se o GT valeu,
  senão o texto que aparece em `motivo_invalida` como `ground_truth: <problema>`); o piso do protocolo vai em
  `config.yolo_conf_min` (float; `null` = checagem desligada, pilotos). Os dois existem para que
  `scripts/reconstruir_manifest.py` reaplique a validade sem assumir valores (manifest anterior à #66: problema do GT
  pelo prefixo de `motivo_invalida`, piso = 0,5; a origem fica em `config.reconstrucao.*_de`).
- Falha ao gravar o **snapshot** do GT no app imprime `[ground_truth] ERRO` explícito (não derruba o
  simulador); o recorder então invalida as runs por GT ausente. (Falha no marcador da **sessão** é outra
  coisa: aborta o boot, ver acima.)

## Pool de chaves do VLM e fallback declarado (issue #38)

Chaves gratuitas (Gemini AI Studio, OpenAI de teste) esgotam a cota no meio de uma campanha.
`VlmClient` (`vlm_client.py`) aceita um **pool** do mesmo provedor/modelo e um **fallback**
explícito. Configuração no `.env` (as chaves ficam só lá; ver `.env.example`):

| Variável | Papel |
| --- | --- |
| `LVLM_API_KEY` + `LVLM_API_KEYS_EXTRA` | pool do mesmo provedor/modelo (extras separadas por vírgula; vazios e duplicadas são ignorados) |
| `LVLM_KEY_QUARANTINE_S` (300) / `LVLM_KEY_BACKOFF_S` (0,5) | quarentena da chave rejeitada / backoff entre chaves (dobra a cada troca, teto 5 s) |
| `LVLM_INFRA_RETRIES` (3) / `LVLM_INFRA_BACKOFF_S` (2,0) | retentativas EXTRAS na mesma chave em 5xx/timeout/conexão / backoff base (2 → 4 → 8 s, teto 30 s); o backoff é limitado pelo prazo restante da missão (#62/#63) |
| `OPENAI_API_BASE` / `OPENAI_API_KEY` / `OPENAI_MODEL` | fallback em API OpenAI-compatível (só vale com `LVLM_API_KEY` definida; sem ela `OPENAI_API_KEY` é o backend principal, como antes). Na c02 é o GLM da Z.ai (`glm-4.6v`, `https://api.z.ai/api/paas/v4`) desde a Emenda 1 (#124): mesmo caminho e mesmos tratamentos de 429/401/5xx; a troca vira `vlm.backend_trocado=true` (`[fallback]`, fora da família confirmatória) e `config.amostragem.vlm_pool[fallback_0]` registra o modelo e a `api_base` |
| `LVLM_FALLBACKS` | lista JSON de fallbacks `{api_base, model, api_key \| api_key_env, max_tokens?, extra_body?}` (prefira `api_key_env`) |
| `LVLM_EXTRA_BODY` | JSON mesclado no corpo de cada requisição do primário (ex. vLLM: `chat_template_kwargs`). **Nunca pode conter `model`** (nem o `extra_body` de um fallback): `vlm_client.py` recusa com `VlmClientError`, porque trocaria o modelo enviado sem que o manifest o registrasse (#122). Na c02 o `ambiente.env` o exporta **vazio** (errata 7) |

**Rotação.** HTTP 429 ou 401 → a chamada é refeita com a próxima chave (começa pela última que
funcionou); a chave rejeitada fica em quarentena por `LVLM_KEY_QUARANTINE_S` (ou `Retry-After`,
se maior) e a quarentena vale entre missões. Outros erros 4xx (400, 403...) **não** trocam
de chave: sobem como antes (inclusive o 400 de "não suporta tools" que alterna o agente para o
protocolo JSON). Com todas as chaves em quarentena e sem fallback a chamada falha com erro claro.

**Cota esgotada = VLM indisponível (issue #123).** Esgotados o pool inteiro e o fallback com **algum 429**
(`pool esgotado apos N tentativa(s); quarentena: [...]`), ou com todas as chaves ainda em quarentena por 429 de
uma missão anterior, o cliente levanta `VlmIndisponivelError` com `tipo=http_429` (`vlm_client.DESFECHO_COTA`),
como no 5xx persistente: o agente tenta `safe_abort` e encerra com `erro_tipo=infra_vlm`. Antes subia um
`VlmClientError` comum e a c02 gravou 23 missões como `valida=true`. Pool esgotado **só por 401** (chave inválida)
continua erro comum de configuração (nunca é cota). `LVLM_API_KEYS_EXTRA` **definida mas vazia** gera um aviso no boot
do agente (`from_env`): o `.env` da c02 tinha `LVLM_API_KEYS_EXTRA=""` e o pool do primário tinha 1 chave. O `.env` é
`source`ado pelo bash: com espaços, **entre aspas** (`LVLM_API_KEYS_EXTRA="k2, k3"`); sem aspas, `k2, k3` perde as extras.

**Falha de infraestrutura do VLM (issue #62).** HTTP 5xx (ex.: 503 "high demand"), timeout de rede e
erro de conexão (`outcome` ∈ `http_5xx`, `timeout`, `url_error`; `vlm_client.eh_desfecho_infra`) não
dizem nada sobre a chave: a chamada é **retentada na mesma chave** com backoff exponencial
(`infra_retentativas=3` extras, 2 → 4 → 8 s; `LVLM_INFRA_RETRIES`, `LVLM_INFRA_BACKOFF_S`). Persistindo,
**rotaciona** a chave e depois o backend como em 429, porém **sem quarentena** (o serviço pode
voltar). Cada tentativa fica em `vlm_attempts`/`vlm_errors` (`http_503: N`); retentativas viram
`vlm_failover` com `tipo=retentativa` (`motivo`, `tentativa`, `de`, `espera_s`) e as trocas seguem em
`vlm_trocas_chave`/`vlm_trocas_backend`. O backoff gasta tempo da missão (base `/clock`). Esgotado tudo,
o cliente levanta `VlmIndisponivelError` (`tipo` = desfecho da última tentativa), que nem as tools de
visão engolem: o agente encerra a missão (ver "Falha de infraestrutura do VLM" em "O que o manifest decide").

**Fallback, nunca silencioso.** Só quando todas as chaves do pool falharam. O modelo do
fallback **não é o do protocolo** (`LVLM_MODEL` é fixo no c01), então a troca é registrada de
três formas: evento `vlm_failover` em `/v2/status` (`chave_trocada` / `backend_trocado`, só com
**índices**), aviso no log e, no fim da missão, `mission_stats` → `manifest.vlm`:

- `backend_trocado` (`true` se alguma resposta veio de backend de fallback), `backend_usado`,
  `modelos_usados`, `trocas_chave`, `trocas_backend`, `chaves_usadas` (índices),
  `erros_por_chave` (`"primary:0": {"http_429": 2}`), `eventos_pool`; e `config.vlm_pool`
  (nome, `api_base`, modelo e nº de chaves de cada backend, vindo de `started`). Desde a errata 7 da c02 (#122) cada backend também traz **metadados do corpo**
  da requisição, `model_corpo` (o `model` do corpo **na montagem, no início da missão**, via `describe()` no `started`; não é registro por requisição) e `extra_body_chaves` (só os nomes), e o **hash da parte fixa** do corpo, `corpo_sha256`
  (sha256 do JSON canônico de `model` + `max_tokens` + `extra_body`, sem `messages`/`tools`/`temperature`; atravessa o redator de segredos por exceção por **caminho**, só em `ready`/`started`: `CAMINHOS_DIGEST_LOCAL` em `status_events.py`, como o bloco `detector` da #117, mas **condicionada ao valor**: só sai intacto um digest válido, exatamente 64 hexadecimais minúsculos, que não seja uma credencial configurada; qualquer outra coisa nesse campo sai `[chave]`, **inclusive objeto, lista, número, `null` ou booleano**, que não passam pelo redator genérico: rodada 5). O manifest **não** carrega o corpo da requisição. `vlm.modelos_usados` é o `model` do **corpo enviado** em cada requisição **com resposta válida**. A conformidade se verifica pelo artefato. Ausentes em run anterior (o validador não os exige).
- **Amostragem efetiva (#89, aditivo).** `manifest.config.amostragem` registra, por missão, o que fixa a densidade de observação: `camera_hz` e `render_hz` (do `sim.yaml`, lidos pelo recorder), e do agente (`started.amostragem`) `settle_sec_padrao` e `step_deg_padrao` (padrões do `scan_for_people`/`search_for_target`, constantes em `tool_defs.py`), `search_timeout_sec`, `max_steps`, `image_max_age_s`, `setpoint_rate_hz`, `yolo_model`, `yolo_conf`, `vlm_model` e `vlm_pool`, e (#102) as tolerâncias de associação do quadro `pose_dt_max_s` e `camera_info_dt_max_s` (parâmetros do nó do agente; padrões 0,1 s e 0,5 s em `frame_pose.py`). Ausente em manifest anterior à #89 (aceito); a reconstrução preserva; o agregador valida tipos. O `settle`/passo de yaw realmente usado em cada chamada está nos argumentos da tool em `status.log`.
- A run **não** é invalidada: a análise deve **excluir ou separar** as runs com
  `vlm.backend_trocado=true` (trocar de chave dentro do mesmo modelo não é troca de backend).
- A telemetria por tentativa (`vlm_attempts`) leva `kind`, `outcome`, `ms`, `backend`, `key`
  (índice) e `model`; nenhum valor de chave aparece em estatística, evento, `repr` ou mensagem de
  erro (o detalhe devolvido pelo provedor é redigido antes de virar log).
- Vocabulário de `vlm_attempts[].outcome` (constantes `DESFECHO_*` em `vlm_client.py`; infra = `http_5xx`,
  `timeout`, `url_error`): `ok` (só depois de validar a resposta) | `http_<código>` (429/401 rotacionam a chave;
  5xx é infra; os demais 4xx sobem) | `timeout` | `url_error` (conexão, reset, SSL, desconexão) |
  `resposta_nao_json` | `resposta_invalida` (200 sem `choices[0].message`) | `erro_inesperado` (valor
  inicial de uma tentativa: sobra se uma exceção fora das tratadas, p.ex. `KeyboardInterrupt` ou bug, interromper a
  tentativa antes de qualquer desfecho; não é falha do provedor nem de infra).

Testes: `tests/test_vlm_client.py` (servidor HTTP local fake: 429/401 → próxima chave, todas 429 →
fallback registrado, quarentena, backoff, chaves fora dos logs; 503 → retentativa 2/4/8 s → rotação →
fallback → `VlmIndisponivelError`; timeout e conexão recusada; 400 não retenta).

## Correlação de eventos por missão (issue #35)

- O agente e o baseline publicam `mission_id` em **todos** os eventos da missão
  (`started`, `vlm_step`, `tool_result`, `mission_stats`, `finished`/`error`...).
- O recorder associa cada evento ao run aberto pelo `mission_id`. Evento de **outra**
  missão (ex.: `finished` atrasado de A com B aberto) **não** fecha nem entra em B: vai
  para `runs/<campanha>/diagnostico.jsonl` (`evento_de_outra_missao`). Terminal sem run
  aberto (`terminal_orfao`) também é registrado ali, sem criar run. Eventos sem
  `mission_id` (logs antigos) continuam atribuídos ao run aberto.
- **Terminal sem `mission_id`** (#50, C9): com o run aberto **identificado** (`started` com `mission_id`), um
  `finished`/`error` sem `mission_id` **não** fecha o run: vai para `diagnostico.jsonl`
  (`terminal_sem_mission_id`) e o run segue aberto até o terminal da própria missão. Run legado (sem
  `mission_id` no `started`) segue aceitando terminal sem ID.
- Um segundo `started` com run aberto fecha o anterior como `valida=false`
  (`started recebido antes de finished`) com o `error` sintético **dentro** de
  `status.log` e dos eventos que o builder consome. O Ctrl-C com run aberto marca
  `valida=false` no manifest do **próprio** run (nada de reabrir "o último diretório"
  por ordem de string).
- Sequência validada no fechamento: exatamente 1 `started`, 1 terminal, `mission_stats`
  presente e 1 só `mission_id`; senão `valida=false` com o motivo (`vlm.chamadas=null` e
  `telemetria_ausente=true` quando falta a telemetria, nunca `0`).

## O que o manifest decide

Rigor da pontuação (issue #33): o `sucesso` nunca vem do autorrelato do agente.

- **`resultado.sucesso`** = run válida **e** `termino=complete_task` **e** ≥ 1 confirmação
  *elegível* a ≤ `fp_raio_m` (15 m, comparado em precisão integral, sem arredondar) de uma
  pessoa estática real **e** missão dentro do orçamento (`config.orcamento_s`, 600 s na
  base de tempo da run). `sucesso_agente` guarda o que o VLM declarou, para medir a divergência.
- **`termino`** olha o **resultado** das tools (`ok=true`), não só o nome: `complete_task`
  (executado com `ok`) | `land_seguranca` (`safe_abort` com `ok`: RTL ou LAND **confirmado** em `/mavros/state`) |
  `abort_nao_confirmado` (`safe_abort`, nenhum modo confirmado, mas ao menos um comando **aceito** pelo serviço) |
  `abort_recusado` (`safe_abort`, nenhum comando aceito: recusado ou exceção do serviço; também o aborto declarado sem
  `tool_result` legível) | `falha_decolagem` | `timeout_passos` | `timeout_tempo` (orçamento ou
  `finished.timeout="tempo"`) | `sem_tool_call` | `erro`. `complete_task` com argumentos
  inválidos devolve `ok=false` e **não** encerra a missão. **Mudança de semântica (#63, 2026-12-03):** antes,
  `land_seguranca` significava RTL/LAND *aceito* pelo serviço; desde a #63 é *confirmado* no PX4, e o aceito sem
  confirmação passou a `abort_nao_confirmado` (#68). Nenhuma run gravada (c01) tem aborto.
- **Confirmação elegível** (por observação positiva, com a pose **medida** do próprio frame,
  nunca `observations[-1]` nem o setpoint): `vlm_only`/`hybrid` exigem `vlm_confirmed=true`
  (o parser do VLM exige `found` **booleano JSON** — `true`/`false`; `"yes"`, `"sim"`, `1`, `"true"`
  como string e texto livre não confirmam, #50 C7);
  `yolo_only`/baseline exigem confiança YOLO numérica ≥ 0,5. O resto vira
  `deteccao.candidatos_nao_pontuados` (ex.: caixa YOLO com `confirm_vlm=false`). Sem pose
  medida → `deteccao.sem_pose_medida`, sem classificação espacial.
- **Classificação** de cada confirmação elegível (`deteccao.confirmacoes[].classe`):
  `verdadeira` (≤ 15 m de pessoa estática) | `falso_positivo` (> 15 m, cenário **sem**
  pedestres) | `nao_verificavel` (> 15 m, cenário **com** pedestres IRA: regra provisória da
  issue #36 — nem TP nem FP, contada em `deteccao.nao_verificaveis`; o sucesso exige vítima
  estática). `pessoas_animadas` registra a contagem do GT.
- **Run inválida** (`valida=false`, `motivo_invalida`; excluída pelo `agregar_runs.py`):
  `yolo_conf` efetivo ou piso **não finito** (NaN/inf);
  `finished.infra` (perda de infraestrutura com motivo explícito: MAVROS/estado/pose
  desatualizados, saída de OFFBOARD, movimentação ou pouso recusados, imagem velha);
  **VLM indisponível** (#62): `infra: vlm indisponivel (<desfecho>)` (ver abaixo);
  sequência de eventos incompleta ou misturada (ver acima);
  ground truth ausente/de outra seed-terreno-sessão (inclusive de outro boot do Isaac)/incompleto
  /degradado em B (#32, #47); `/clock` visto mas
  regressivo, congelado ou sem avanço (duração/TTD/orçamento indeterminados na base
  simulada); `yolo_conf` efetivo < `yolo_conf_min` (0,5 do protocolo) ou não registrado
  em `started` (use `-p yolo_conf_min:=0.0` no recorder só em pilotos; o valor usado fica em
  `config.yolo_conf_min`, #66); recorder encerrado
  antes de `finished`.
- **Tempo** (campos com base explícita): `config.tempo_base` = `simulacao(/clock)` |
  `parede` (nunca houve `/clock`) | `indeterminado`. `resultado.t_missao_s` e
  `t_primeira_deteccao_s` estão **na mesma base**; `t_missao_sim_s`, `t_missao_parede_s` e
  `t_primeira_deteccao_parede_s` ficam sempre à parte; `t_primeira_verdadeira_s` é o TTD da
  primeira confirmação verdadeira. O TTD usa o instante do **frame** (`frame_t_wall`/`frame_t_sim`),
  não a chegada do resultado. `config.clock` traz mensagens, regressões e segundos
  congelado. Intervalos de parede usam relógio monotônico. `config.sim_rate` = sim/parede.
  `config.relogio` = `sim` | `parede` | `indeterminado` (rótulo curto de `tempo_base`);
  `resultado.t_primeira_deteccao_sim_s` fica sempre à parte (null sem `/clock` confiável).
  Detalhes e operação em [Relógio de simulação](#relógio-de-simulação-issue-45).
- **Critério de tempo** (#50, C10; `resultado.criterio_tempo`): o orçamento do c01 é em segundos
  **simulados** e é comparado com a duração **bruta** (600,004 s não vira 600,00 antes da comparação).
  `ok` | `fora_do_orcamento` (só na base `simulacao(/clock)`) | `nao_verificavel` (`relogio=parede`: nunca
  houve `/clock`, o orçamento não pode ser pontuado como simulado; ou base `indeterminado`).
  **`sucesso` exige `criterio_tempo=ok`**; `resultado.sucesso_sem_tempo` guarda o resultado sem o critério de
  tempo (para análise de runs em parede). Run `relogio=parede` segue **válida** (fallback declarado), mas com
  `sucesso=false` e `criterio` terminado em `tempo_nao_verificavel`.
  O recorder também mede a **maior pausa do `/clock` dentro da run** (`config.clock.pausa_max_s`): pausa
  **≥ 10 s** (valor bruto, limite inclusivo; mesmo que o clock retome) = `clock_sim: pausa_no_meio`, base
  `indeterminado`, run inválida. Os valores `congelado_s` e `pausa_max_s` vão **sem arredondar** ao scorer
  (`CLOCK_CONGELADO_S = 10.0`; 10,000 s e 10,004 s invalidam, 9,996 s não; #55 C10).
- **Orçamento**: o agente (`mission_deadline_s`, padrão 600) e o baseline
  (`--deadline-s`, padrão 600) encerram com `timeout_tempo` na base `/clock` quando vivo
  (parede senão), com teto de parede de segurança (`mission_wall_cap_s`/`--wall-cap-s`,
  3600 s) para `/clock` congelado; o scorer confere de novo.
- **VLM** (`manifest.vlm`): `chamadas` = **tentativas HTTP** (sucesso, erro HTTP, timeout,
  resposta inválida), com `chamadas_planejamento` (laço do agente) × `chamadas_visao`
  (tools que olham a imagem), latências por tipo e `erros` por desfecho. `chamadas=null` +
  `telemetria_ausente=true` quando falta `mission_stats` (diferente de 0 chamadas).
- **Segurança**: `agl_min_m` do range (só valores finitos ≥ 0,3 m, ignora o solo antes da
  decolagem); `setpoints_clampados` (limites aplicados por projeção);
  `obst_min_m`/`colisoes` ficam `null` até o guard de obstáculos (RF-20).
- **Assinante de `/v2/status` no baseline** (#53): antes de publicar `ready`, o baseline espera o match DDS
  com o assinante de `/v2/status` (o recorder; `get_subscription_count() >= 1`) por até
  `--espera-assinante-s` (padrão 15 s), porque mensagens publicadas antes do match se perdem (QoS volátil) e a
  run sairia órfã. Se o prazo estoura, avisa no log, segue e o evento `started` do baseline leva
  **`sem_assinante_status: true`** (campo opcional: **ausente** quando o assinante casou; só o baseline o
  emite, o agente não; o recorder não o consome, é diagnóstico em `status.log`).
- **YOLO**: `YOLO_CONF` padrão passou a **0,5** (protocolo c01); o limiar efetivo vai em
  `started.yolo_conf` e `manifest.config.yolo_conf`.
- **Detector da run (`config.detector`, #114, aditivo).** Cada run registra QUAL detector a produziu, porque a c02 troca/ajusta o
  YOLO (#113) e a comparação só vale se o detector for o mesmo nas quatro condições. A montagem é única
  (`detector_info.montar_config_detector`, núcleo puro; o detector real a chama via `yolo_detector.descricao_detector`, que lê
  os pesos, o `YOLO_DEVICE`, as versões do `ultralytics`/`torch` por metadados do pacote e o sidecar de treino): o agente
  (`ready` e `started`), o baseline (idem) e o nó avulso (log de partida) publicam o MESMO dict, e o `run_manifest` o copia de
  `started.detector` para `config.detector`. Campos: `modelo` (nome dos pesos sem extensão), `pesos` (caminho **relativo** à raiz
  do projeto, `V2_PROJECT_ROOT` ou o cwd; nunca absoluto), `sha256` (hash do arquivo de pesos, calculado uma vez por arquivo; é ele,
  não o nome, que identifica o detector), `imgsz` (640), `conf`, `iou_nms` (0,7, padrões do `predict` agora explícitos e passados),
  `tiling` (`null` = quadro inteiro; `{linhas, colunas, sobreposicao}` quando `YOLO_TILING=LxC[@sobreposicao]` liga o tiling da #113: um `predict` por recorte, `imgsz` vale por recorte, caixas fundidas com NMS global em `deteccao_tiling.py`; `YOLO_IMGSZ` muda o `imgsz`; os padrões continuam 640 e sem tiling), `device`
  (`cpu`, `0`, ... ou `auto`), `ultralytics_version`, `torch_version` e `treino` = `{dataset, seeds, commit}` (do sidecar
  `<pesos>.treino.json` ao lado dos pesos; sem sidecar os três são `null`; `yolov8n.pt.treino.json` declara COCO). **`null` em `vlm_only`**
  (nenhum detector roda) e em manifest anterior à #114 (aceito; a reconstrução preserva o `config.detector` anterior só se a chave
  `detector` está **ausente** do `started`; `started.detector = null` explícito prevalece como `null`, #117). O `sha256`, o `commit`, o `dataset`, o
  `modelo` e os `pesos` só escapam do redator de segredos de `/v2/status` **por caminho** (`status_events.CAMINHOS_DETECTOR_LOCAL`:
  `ready.detector.*` e `started.detector.*`); sem isso viravam `[chave]` (64 hex tem cara de chave). Os mesmos nomes em `tool_result.result`, na
  memória, no log ou em qualquer outro evento seguem redigidos (a exceção não é por nome de chave, #117). O agregador (`--validar`) valida os
  tipos, avisa FORTE se as runs válidas da campanha que usam detector têm `sha256` diferentes (ou umas com e outras sem
  `config.detector`) e põe a coluna `detector` (`<modelo>@<8 primeiros hex>`) no `resumo.csv`. Histórico antes × depois:
  `docs/detector_historico.md`.

### Falha de infraestrutura do VLM (issue #62)

Antes: um HTTP 503 do provedor encerrava a missão como `event=error` e a run saía `valida=true,
sucesso=false`, contando como fracasso da condição (viés contra `vlm_only`/`hibrido`). Agora:

- **Agente** (`v2_vlm_agent_node`): se o `VlmIndisponivelError` sobe (retentativa e rotação esgotadas), tenta
  `safe_abort` (RTL/LAND; o `tool_result` aparece em `/v2/status`; falha do aborto é registrada e não
  impede o encerramento) e publica `mission_stats` + `error` com
  `erro_tipo="infra_vlm"` (`vlm_client.ERRO_TIPO_INFRA_VLM`), `vlm_tipo` (`http_503`, `timeout`, `url_error`),
  `error` (mensagem sem chaves) e `success=false`. Erros comuns do laço continuam `error` **sem** `erro_tipo`.
  O esgotamento do pool por **HTTP 429** (`vlm_tipo=http_429`) segue o mesmo caminho (#123); antes escapava como `error` comum
  e o drone nem recebia `safe_abort`.
- **Manifest** (`run_manifest.infra_vlm_tipo`): `termino=erro` com `erro_tipo=infra_vlm` → `valida=false`,
  `motivo_invalida="infra: vlm indisponivel (http_503)"` (`MOTIVO_INFRA_VLM` + desfecho). Runs **legadas**
  (sem `erro_tipo`) valem a mesma regra quando terminam em `error` e a **última** tentativa de
  `vlm_attempts` foi 5xx/timeout/conexão **ou `http_429`** (sem retentativa, foi ela que levantou a exceção; se outra
  chave ou o fallback tivesse respondido a última seria `ok`), ou, sem nenhuma tentativa (tudo em quarentena), quando o
  `error` traz o texto fixo do cliente: `VLM HTTP 429 ... pool esgotado apos` (`vlm_tipo=http_429`) ou
  `estao em quarentena` (`vlm_tipo=quarentena`). **Regra legada da #123**, que reclassifica por reconstrução as 23
  runs da c02 (`termino=erro`, `vlm.erros={'http_429': 2}`, `erro_tipo` ausente, gravadas `valida=true`).
  401/400, resposta inválida, 429 seguido de tentativa `ok` ou 5xx seguido de `ok` **não** invalidam. O agregador (`--validar`) imprime o
  grupo "re-executar" com as runs cujo motivo contém o prefixo `infra: vlm indisponivel`
  (`agregar_runs.PREFIXO_INFRA_VLM`, espelho de `run_manifest.MOTIVO_INFRA_VLM`, com teste cruzado), mesmo quando
  há outra causa de invalidação junto.
- `termino` continua `erro` e `resumo_agente` guarda a mensagem do provedor.

**Endurecimento da rodada 1 do Codex (#63).**

- **Aborto de segurança** (`ros_tools.safe_abort`, vocabulário `ABORT_ACAO_*`): RTL recusado, exceção do serviço
  (`rtl_erro_servico`) ou RTL aceito **sem** o PX4 confirmar o modo em `/mavros/state` → tenta `AUTO.LAND`
  (`action="AUTO.LAND (fallback)"`). `ok` só é verdadeiro com o **modo observado** no PX4
  (`confirmado_px4`); `aceito_pelo_servico` e `confirmado_px4` (da ação usada) vão separados, junto de
  `rtl_*`/`land_*` (`*_aceito`, `*_confirmado_px4`, `*_erro_servico`). Sem confirmação de nenhum dos dois:
  `action="nenhuma: RTL e LAND nao confirmados"`, `ok=false`, `abort_recusado=true` no resultado da tool (nome
  histórico: cobre recusado, exceção do serviço e aceito sem confirmação). O **manifest** distingue os casos em
  `resultado.termino` pelos campos `rtl_aceito`/`land_aceito`: `abort_nao_confirmado` x `abort_recusado`.
- **Prazo da missão dentro das retentativas** (`PrazoMissao` ligado ao cliente por `VlmClient.ligar_prazo` no início da missão e desligado no `finally` de `_run_task`; a conta vive em `relogio_missao.RelogioMissao`, pura e testada sem ROS):
  o cliente confere o orçamento antes de cada tentativa e antes/depois de cada backoff (espera limitada ao
  prazo restante) e levanta `PrazoMissaoExcedido`; o agente também reconfere antes de despachar **cada** tool. O timeout de cada
  requisição HTTP é `min(timeout do backend, prazo restante)` (piso 0,05 s), e a **última** falha de infra, esgotadas as
  retentativas, reavalia o prazo: se ele cruzou, a causa é o tempo e vale `timeout_tempo`, não `infra_vlm`/`safe_abort`.
  `prazo_restante` é o menor entre o orçamento (base do relógio da missão) e o teto de parede.
  Ao exceder: evento `timeout_tempo` com `motivo` e `base` (`simulacao`/`parede`), `mission_stats` (desfechos
  VLM preservados) e `finished.timeout="tempo"`; nenhuma tool roda depois do prazo.
- **Sem corpo bruto nem chave em `/v2/status`**: erro HTTP e resposta 200 malformada publicam só código HTTP, tipo de
  falha, tamanho e, no máximo, nomes de campo do conjunto fixo `choices`/`error`/`message`/`code`/`status`
  (`vlm_client.CAMPOS_DIAGNOSTICO`); nunca trecho do corpo nem nome de campo arbitrário do provedor. A redação
  (`VlmClient.redigir`) troca **toda** chave configurada, de qualquer comprimento (igualdade ou contida em token maior;
  chave com < 8 caracteres só gera aviso no boot, pois pode alterar palavras comuns dos textos), o **prefixo** de ≥ 4
  caracteres de uma chave e, por `redigir_segredos`, qualquer token com aparência de chave (`sk-…`, `AIza…`,
  `Bearer …`, sequências longas). É aplicada em **um ponto de saída**, `_publish_status` do agente (tópico e log), só
  nos **valores** string: `status_events.CAMPOS_IDENTIFICACAO` (`event`, `tool`, `mission_id`, `step`...) nunca passa
  pelo redator, e `tool_result.result` (JSON serializado pela tool) é lido como estrutura, redigido nos valores e
  serializado de novo (não-JSON é redigido como texto). Também no erro de tool de `ros_tools.execute` e no aviso do aborto.
  Os valores de vocabulário fechado gerado localmente (`status_events.CAMPOS_VOCABULARIO_LOCAL`: `perception_mode`,
  `outcome`, `backend`, `erro_percepcao`, `termino`, `base`, `classe`, `modo`...) também são preservados, em qualquer
  profundidade (ex. `vlm_attempts[].outcome` em `mission_stats`): uma chave `yolo`/`ok` não reescreve `yolo_only`/`ok`.
  O nome de tool devolvido pelo VLM só é publicado (`tool_result.tool`, tópico e log) se estiver no vocabulário de
  `tool_defs`; senão sai `status_events.TOOL_DESCONHECIDA` e o original fica só na memória local, redigido (#78).
- **Infra antes do modo JSON**: o texto `does not support tools` só aciona a troca de protocolo em
  `VlmRequisicaoError` 4xx; `VlmEncerraMissao` (base de `VlmIndisponivelError` e `PrazoMissaoExcedido`) sobe antes disso, e `ros_tools.execute`
  também a propaga em vez de devolver `{"ok": false}`.
- **Transporte**: `RemoteDisconnected`, reset e timeout (na abertura **ou** na leitura do corpo, inclusive do 5xx)
  são infra (`url_error`/`timeout`; o 5xx já conhecido é mantido); `outcome="ok"` só depois de validar a resposta.
- **Reconstrução**: sem o manifest anterior e com evidência de `/clock` (`_ts` de `started` **ou** do terminal),
  `config.clock` leva `reconstruido_sem_telemetria=true` e o relógio sai `indeterminado` (`problema="sem_telemetria"`,
  motivo `clock_sim: sem_telemetria …`, run inválida); o campo é **preservado** ao reconstruir de novo um manifest já
  reconstruído; com o manifest anterior e telemetria vale o limite inclusivo de 10 s. Um `/clock` iniciado depois de
  `started` (só `t1_sim`) não vira base de parede. Em manifest anterior à #66, os motivos `ground_truth: …` do
  manifest anterior só são repassados como `gt_problema` se o builder **não** os recalcula (ausente, spawn e sem
  pessoas são recalculados: GT presente agora deixa de invalidar); a `condicao` vem do manifest anterior,
  do `started` ou de `--condicao` (nunca adivinhada do `perception_mode`).
- **`agl_min_m`**: o recorder arredonda o range a 3 casas **antes** de pontuar, a mesma precisão do
  `range_down.csv` (0,2996 m → 0,3 m nos dois caminhos). `range_down.csv` **legado** gravado antes disso já
  perdeu a precisão: a reconstrução dele pode diferir do manifest original em leituras na fronteira de 0,3 m.

**Reconstrução do manifest** (`scripts/reconstruir_manifest.py <run_dir>... [--dry-run] [--saida arq]`):
reaplica `run_manifest.build_manifest` (a mesma função do recorder) sobre `status.log` (carimbos
`_t`/`_m`/`_ts` → tempos de parede, monotônico e simulação), `ground_truth.json`, `pose.csv` e
`range_down.csv`. Do `manifest.json` anterior só reaproveita o que o `status.log` não guarda: `config`,
`commit_tracking`, `condicao`, `arquivos` e a qualidade do `/clock`. O manifest anterior é guardado uma vez
em `manifest.anterior.json` e `config.reconstrucao` registra script, instante e origem do clock
(`manifest_anterior` ou `sem_telemetria`). Nada é editado à mão e `status.log`/`pose.csv`/GT não são tocados.
Uso típico: após mudar uma regra de validade, reaplicá-la às runs já gravadas (ex.: c01 `run_011_3` → `valida=false,
motivo_invalida="infra: vlm indisponivel (http_503)"`). Teste: `tests/test_reconstruir_manifest.py` com a
run real em `tests/fixtures/c01_run_011_3/` (copiada para `tmp_path`).

**Reconstrução de runs da c02 (#123).** O `config.projecao_alvo` da run depende do `sim.yaml` **da aquisição**, e o driver o
edita por seed (`scenario.profile`, `victims.seed`...): o `config/sim.yaml` do repositório já não é o da run. O script
procura, em `config/sim.yaml` e em `<campanha>/logs/sim_seed<S>.yaml`, o arquivo cujo sha256 (como está, só com LF ou só com
CRLF: a cópia versionada normaliza para LF e o recorder hasheou o arquivo do Windows) é o `config.sim_yaml_sha256` da run;
sem ele a projeção fica `indisponivel` e o bloco muda (a pontuação por instância não). Com ele, as runs válidas
reconstroem iguais (campo a campo) exceto `config.reconstrucao`; as inválidas mudam só `valida`, `motivo_invalida` e o
sufixo `|run_invalida` de `resultado.criterio`. Fixtures reais: `tests/fixtures/c02_run_016_4` (429, vira inválida),
`tests/fixtures/c02_run_014_4` (válida) e `tests/fixtures/c02_logs/sim_seed4.yaml`.

**Driver (#123).** `scripts/win/campanha.sh` lê o manifest recém-gravado de cada missão; `--parar-apos-infra N` (padrão 2, 0
desliga) para o driver (código 3) após N missões **consecutivas** com `infra: vlm indisponivel` (a `varredura_fixa`, que não
usa o VLM, não soma nem zera), derruba a pilha e escreve a linha em `diario.md` ("Paradas do driver"). Regra pura em
`scripts/lib/campanha_infra.py` (testes: `tests/test_campanha_infra.py`, com `wsl`/`powershell` falsos). `--retomar` só
pula (seed, condição) com run `valida=true`: o par com run inválida por infra, ou sem run, é repetido.

## Relógio de simulação (issue #45)

**Por quê.** Com RTX + PX4 em lockstep a simulação anda a ~0,2× do tempo real (issue #44).
Orçamentos em segundos de parede (`search_timeout_sec` 180 s, `mission_deadline_s` 600 s)
valeriam ~5× menos tempo simulado e o TTD ficaria em segundos de parede. O Isaac passou a
publicar `/clock` e todo orçamento/TTD do protocolo é contado em **tempo de simulação**.

**Isaac (`apps/isaac_app/standalone/clock.py`).** `config/sim.yaml: ros2.publish_clock: true`
cria o grafo `/Graph/ROS_Clock` em `_setup_drone_and_sensors` (padrão da doc/testes do Isaac 6.x):

    OnPlaybackTick ─tick→ ROS2PublishClock ←simulationTime─ IsaacReadSimulationTime
    ROS2Context ──context─┘

`IsaacReadSimulationTime` lê o tempo da *timeline* (avança `rendering_dt` por frame, o mesmo
tempo que o PX4 em lockstep vê). Chaves opcionais em `ros2`: `clock_topic` (padrão `clock`),
`clock_graph_path`, `clock_reset_on_stop` (padrão `true`). Chave ausente = desligado (configs
antigas não mudam). **Não pare/reinicie a timeline durante uma run:** o tempo volta a 0, o
recorder vê regressão de `/clock` e a run sai inválida.

**Agente e recorder: `use_sim_time:=false` + leitura explícita de `/clock`.** Escolha
deliberada: com `use_sim_time:=true` o timer de setpoints e as esperas do rclpy (setpoints OFFBOARD
a 20 Hz, esperas) param junto com o clock do Isaac — se a simulação pausar ou travar, o agente
deixa de publicar setpoints e o teto de parede nunca dispara. Em vez disso o nó assina
`/clock` (`ros_tools._on_clock`, `v2_run_recorder._on_clock`) e usa o valor só para medir
orçamentos e TTD; timers/esperas continuam em tempo de parede.

- `mission_deadline_s` (padrão 600) e `search_timeout_sec` (padrão 180) contam **segundos
  simulados** enquanto `/clock` está vivo (recebido nos últimos 5 s de parede) e estava vivo
  no início da missão/busca; senão, **parede** (fallback declarado). O motivo do aborto diz a
  base (`180s simulacao` | `180s parede`).
- `mission_wall_cap_s` (3600 s) segue como teto de parede para `/clock` congelado (publicando
  um valor parado); o recorder marca `/clock` congelado (**≥ 10 s**, valor bruto, limite inclusivo) ou regressivo como run
  inválida.
- `scripts/v2_agent.sh` e `scripts/v2_recorder.sh` imprimem na partida se `/clock` está ativo
  (`v2_print_clock_status`; informativo, nunca aborta — a descoberta DDS pode levar > 4 s).
- As esperas de voo (`settle_sec` das varreduras, `hold_sec`, `hover`, esperas do takeoff) passaram a
  contar **segundos simulados** quando `/clock` está vivo (`waits.esperar`, #50 / adendo do #45), com
  teto de parede de 10× + 2 s (clock congelado não trava a missão); sem `/clock`, parede. O baseline usa a
  mesma espera. **Timeouts de serviço MAVROS** (`_call_service`) **continuam em parede**: são latência de
  RPC, não física do voo.

**Manifest.**

| Campo | Significado |
|---|---|
| `config.relogio` | `sim` (há `/clock` confiável), `parede` (nunca houve `/clock`: fallback declarado) ou `indeterminado` (`/clock` visto mas congelado/regressivo; run inválida) |
| `resultado.t_missao_sim_s` | duração em tempo simulado (`t1_sim - t0_sim`); `null` sem `/clock` confiável |
| `resultado.t_missao_parede_s` | duração de parede (relógio monotônico); sempre presente |
| `resultado.t_missao_s` | duração **na base de `relogio`** (a que decide o orçamento de 600 s) |
| `resultado.t_primeira_deteccao_sim_s` | TTD da 1ª confirmação elegível em tempo simulado (instante do *frame*, `frame_t_sim`); `null` sem `/clock` |
| `resultado.t_primeira_deteccao_sim_motivo_nulo` | por que `t_primeira_deteccao_sim_s` é `null` **havendo confirmação elegível e `relogio=sim`** (#56 C5): `null` (sem o que explicar) \| `frame_sem_t_sim` (o frame da confirmação não tem `frame_t_sim`: foi carimbado sem `/clock`) \| `t0_sim_ausente` (o frame tem `t_sim`, mas a run não tem `t0_sim`; ramo defensivo: com `relogio=sim` o `avaliar_clock` já exige `t0_sim`). Sempre `null` quando `t_primeira_deteccao_sim_s` não é `null`, sem confirmação ou com `relogio≠sim`; o `agregar_runs.py --validar` confere o vocabulário (`MOTIVOS_TTD_SIM_NULO`) |
| `resultado.t_primeira_deteccao_s` | idem, na base de `relogio` |
| `resultado.t_primeira_deteccao_parede_s` | idem, em parede |
| `config.sim_rate` | taxa média sim/parede da run = `t_missao_sim_s / t_missao_parede_s`; `null` sem `/clock` |

Run com `relogio=parede` é válida (o fallback é legítimo), mas **não comparável** a runs
`relogio=sim` no orçamento/TTD e com **critério de tempo `nao_verificavel`** (`sucesso=false`,
`sucesso_sem_tempo` preservado; #50 C10): o `agregar_runs.py` (repo pai) deve separar as bases.

**Validação ao vivo (pendente de GPU).** Isaac com `publish_clock: true` e, no WSL:
`ros2 topic hz /clock` (~ taxa de render do app), `ros2 topic echo --once /clock`
(`sec` crescente, sem regressão); em seguida uma run curta e conferir no `manifest.json`
`config.relogio: "sim"`, `t_missao_sim_s` ≈ `sim_rate × t_missao_parede_s` e que o app e o
`[rate]` do log concordam com `sim_rate`. Testes puros: `tests/test_clock_sim.py`.

**Smoke da #105: continuidade do `/clock` entre missões do mesmo boot (#112, pendente de Isaac).** Com o Isaac ligado **uma vez** e uma
campanha de várias condições (um gravador por condição, `scripts/win/campanha.sh`), verificar e anotar aqui o que o boot fez com o tempo
entre as missões: (1) `ros2 topic echo /clock` (ou o `status.log`: `_ts` do `started` de cada run) **sobe** de uma missão para a
seguinte, sem voltar a 0 nem recuar; (2) nenhuma run do lote tem `anomalias.recuo_clock` não vazio, `config.clock.regressoes > 0` ou
`gt_por_frame.reinicios > 0` (com gravador novo por condição, `reinicios` deve ser 0 em todas; 1 numa run indica missão repetida no
mesmo gravador, agente reiniciado ou recuo de carimbo); (3) se houver recuo ou reinício do Isaac, abrir uma sessão limpa (boot novo,
gravador novo) e **repetir a run afetada**. Resultado do smoke: _(a preencher: base `/clock` contínua entre missões? sim/não, runs
conferidas, data)_.

## Re-pontuação por projeção (issues #84 e #85, decisão do pesquisador em #46)

O critério do manifest mede a distância do **drone** à vítima (≤ 15 m); perto da origem, qualquer confirmação
conta como verdadeira. A re-pontuação suplementar mede a do **alvo**, offline, sem repetir missões. A métrica é a
**fração de caixas pontuáveis a ≤ 3 m de uma vítima** — não a identificação da vítima (a caixa pode envolver um pedestre
em pé vizinho; o pé tem viés geométrico):

```bash
# WSL (PyYAML); lê runs/<campanha>/run_*/{manifest.json,ground_truth.json,status.log} e search_evidence/; NUNCA escreve no manifest
python3 scripts/repontuar_projecao.py runs/c01_deslizamento --raio-alvo 3.0 [--saida <dir>] [--evidencias <search_evidence>]
```

| Etapa | Fonte | Núcleo |
| --- | --- | --- |
| Intrínsecos e montagem | `sensors.camera` do `config/sim.yaml` (`width`, `height`, `focal_length_mm`, aberturas, `position`, `pitch_down_deg`, `orientation_mode`, `clipping_range_m`) | `projecao_alvo.camera_de_sim_cfg` (recebe o dicionário; rejeita `orientation_mode` ≠ `forward_down`; alcance = `clipping_range_m[1]`) |
| Pose do drone no quadro | `pose` (x, y, z, yaw) e `pose_medida` de `search_evidence/<busca>/target_step_NNN.json` (ou `person_found.json`) | `raio_do_pixel` (pose da câmera = drone + deslocamento girado pelo yaw + pitch; sem rolagem/arfagem) |
| Associação e pé do alvo | por braço (`projecao_alvo.REGRAS_ASSOCIACAO`): `yolo.best` nos braços YOLO; caixa única sem conflito com a descrição no híbrido; sem caixa no `vlm_only` | `selecionar_caixa`, `conflito_veredito_caixa`, `altura_estimada_m`, `pe_da_caixa` |
| Terreno | `apps/isaac_app/standalone/assets/terrains/<terrain>/heightmap.json` | `intersecta_heightmap` (raio cortado nas linhas da grade; primeira raiz exata da quadrática de cada célula; lacuna do mapa reinicia a busca; raiz na aresta só vale se `altura_terreno` tem terreno no ponto — a aresta pertence à célula da direita/de cima (#86); interpolação bilinear copiada de `scenario_people.terrain_z`, com teste de paridade) |
| Classe | vítimas e `pedestrians_spawn` do `ground_truth.json` da run | `classificar_ponto` |

Saídas, ao lado da campanha (ou em `--saida`): `repontuacao_projecao.csv` (uma linha por confirmação: caixa, bordas
tocadas, `pe_truncado`, altura estimada, ponto projetado, distância à câmera, à vítima e ao spawn, deslocamento do pé
por 0,40 m de altura residual, `classe_projetada`, `ambiguo`, `motivo_associacao`, `classe_melhor_caixa`, `pareamento`, `associacao`
(`legado` | `origem` | `indisponivel`) e `associacao_motivo`,
e a proveniência da run: hashes do YAML aplicado e do manifest, intrínsecos, montagem, `terreno`, `cena_hash`,
`heightmap_sha256`) e `resumo_projecao.csv` (por condição e `todas`: n, cobertura, fração `frac_proxima` com IC de Wilson,
`frac_pior_caso`, `frac_melhor_caixa`, `frac_sem_truncados`, erro médio/mediano/máximo de posição, ambíguos por tipo
`sem_caixa`/`caixas_multiplas`/`associacao_desconhecida`, truncados).

Associação da pose ao quadro (#109, achado 11 da rodada 2 da #93): a evidência da c02 traz `associacao_quadro` (o mesmo bloco do
`build_manifest`). **Com** o bloco, a repontuação só projeta se `associacao_quadro.pose.associacao = origem`; pose de parede com imagem
simulada (só "recepção", `pose_medida=true`) é `sem_projecao` com `motivo_sem_projecao=pose_nao_associada` (o `nao_verificavel` do manifest
oficial; bloco malformado conta como não associado) e a causa em `associacao_motivo`. Evidência **sem** o bloco (c01, anterior à #102) mantém o
comportamento anterior, declarado em `associacao=legado`. A calibração aqui é a do `sim.yaml` conferida contra o boot do Isaac
(`calibracao_divergente`), não a `CameraInfo` da evidência; por isso só a associação da pose entra. Teste: `tests/test_repontuar_projecao.py`.

Pareamento confirmação ↔ evidência (#85 item 2, #86 item 2): **por confirmação**, não por índice de lista. Dois
caminhos, escolhidos por run:

- **Manifest com chaves de pareamento (runs gravadas a partir de #86).** Cada item de `deteccao.confirmacoes[]` carrega
  `mission_id`, `frame_t_wall`, `frame_t_sim` e `evidencia` (caminho da evidência **dela**). O script lê a referência da
  própria confirmação, sem `status.log` e sem `zip`: o `frame_t_wall` e o `mission_id` do JSON da evidência têm de bater
  com os da confirmação (e o `mission_id` da confirmação com o do manifest), e `deteccao.evidencias` tem de ser a lista
  das `evidencia` das confirmações, na mesma ordem. Trocar a evidência de uma confirmação por outra de mesma
  cardinalidade, tool, backend e confiança muda o carimbo e é `pareamento_divergente`.
- **Manifest antigo (c01).** Sem as chaves (ou com só parte delas), a referência vem do `status.log` da run
  (`run_manifest.extrair_confirmacoes`, a mesma extração do manifest) e é conferida contra o manifest (tool, backend,
  confiança, lista compactada `deteccao.evidencias`), o `mission_id` e o `frame_t_wall` do JSON da evidência. Sem
  `status.log` é `pareamento_nao_verificavel`.

Em ambos, os caminhos do manifest (de outra montagem) são resolvidos pelo sufixo `search_evidence/<busca>/<arquivo>`
**restrito** a `--evidencias` (sem `..`, unidade ou caminho absoluto); o mesmo arquivo usado por duas confirmações é
colisão. Cada divergência torna `sem_projecao` só a confirmação afetada.

Câmera e terreno **aplicados** (#86 item 7): além de `cena_divergente` (manifest × ground truth), cada run é conferida
contra a linha `Config carregada:` do boot do Isaac da sua seed (`runs/<campanha>/logs/isaac_seed<seed>.log`, `--logs`
muda o diretório). O script compara **todos** os campos do modelo pinhole aplicado (`fx`, `fy`, `cx`, `cy`, montagem,
`pitch_down_deg`, `orientation_mode`, alcance) com `sensors.camera` do log, o `world.terrain` do log com o terreno
aplicado e recomputa o `cena_hash` (bloco `people` do log + heightmap aplicado, a fórmula de `ground_truth.cena_hash`)
contra o da run: heightmap diferente do da aquisição muda o hash. Qualquer divergência torna `sem_projecao` as
confirmações da run, com `motivo_sem_projecao=calibracao_divergente` (e o detalhe em `pareamento`). **Qual boot é o da run:**
uma seed pode ter vários boots (`isaac_seed<seed>.log` e, nas re-execuções, `isaac_seed<seed>.<carimbo>.log`); o script usa o
que anuncia a sessão do ground truth da run (`[ground_truth] sessao <8 hex> publicada`) e **recusa** (`erro:`, saída 2, nenhum CSV)
quando não há casamento inequívoco (nenhum log anuncia a sessão, mais de um anuncia, ou vários logs sem sessão verificável; run
pós-Emenda 2 com log que não anuncia sessão). Só um único log legado de uma run anterior à Emenda 2 segue valendo. **Sem nenhum log da seed
a run pontua, mas a lacuna é listada nos avisos** (`calibracao e terreno NAO verificados por run`): o hash de
`sim.yaml` por run não serve de prova (muda com qualquer edição do arquivo; a c01 tem 12). Para a c02, mantenha
`logs/isaac_seed<seed>.log` ao lado das runs.

Definição e limites: `.zcode/skills/experimentos/references/metricas.md`; tabela no artigo: `agregar_runs.py --projecao
<repontuacao_projecao.csv>` (skill `analise-resultados`; recomputa o resumo só das runs filtradas). Testes:
`tests/test_projecao_alvo.py`, `tests/test_repontuar_projecao.py`.

## Limitações conhecidas

- A posição usada no erro do manifest é a **do drone** no momento da confirmação, não a
  da pessoa na imagem (sem estimativa de profundidade na tool). O raio de
  15 m cobre o alcance útil da câmera a 25° de pitch. A posição do **alvo** só existe
  na re-pontuação offline acima (#84).
- Uma execução por missão: um segundo `started` sem `finished` fecha o
  anterior como `erro`.
- O recorder encerrado (Ctrl-C) com run aberto grava manifest parcial com
  `valida=false` (no diretório do próprio run).
- Pedestres animados (IRA) não têm posição no ground truth: no cenário B as confirmações
  longe das vítimas estáticas ficam `nao_verificavel` (regra provisória, issue #36) quando há
  pedestres **compostos** (`people_animated_count` > 0); a alternativa completa é a
  classificação geométrica do alvo (#46) ou o app publicar as poses dos agentes IRA a 2 Hz.

## Modo de percepção (`perception_mode`, issues #2 e #34)

Parâmetro ROS do `v2_vlm_agent` (ou env `PERCEPTION_MODE`), fixado pelo
operador por execução e registrado em `started`/`manifest.config.perception_mode`:

| Modo | `detect_person_in_frame` / `scan_for_people` / `search_for_target` | `inspect_camera` | Chamadas de **visão** ao VLM |
| --- | --- | --- | --- |
| `hybrid` (padrão) | YOLO em todo frame; com candidato, VLM confirma contra a descrição do alvo (`confirm_vlm=false` deixa só candidato, não pontuado) | disponível | só nos candidatos (+ `inspect_camera`) |
| `yolo_only` | YOLO em todo frame; `found` = detecção com conf ≥ `YOLO_CONF`; o VLM nunca vê a imagem | **removida** dos schemas e do prompt JSON, **recusada** no dispatcher (`ok=false, blocked=true`) e no backend visual | **0** (run inválida se > 0) |
| `vlm_only` | YOLO desligado; VLM julga todo frame contra a descrição | disponível | 1 por frame (+ `inspect_camera`) |

**Planejamento × visão.** O laço do agente (escolher a próxima tool) usa o VLM como modelo de
linguagem **sem imagem** em *todos* os modos, inclusive `yolo_only`: isso é o
*planejador textual* e é contado à parte. `vlm.chamadas_planejamento` (sempre > 0 num
agente) separa-se de `vlm.chamadas_visao` (tools que enviam a imagem). A comparação de
percepção do c01 usa `chamadas_visao`; `yolo_only` isola a **percepção**, não o planejador.
O baseline `varredura_fixa` não tem planejador: 0 chamadas de qualquer tipo.

**Contrato das saídas de detecção** (positivo, negativo e erro, no nível da tool e em cada
observação): `ok`, `found`, `vlm_confirmed`, `perception_mode` (modo **configurado**) e
`backend` (o que **executou**: `yolo` | `yolo+vlm` | `vlm` | `null` se nada rodou). Em erro,
`found=false`, `vlm_confirmed=false` e `error`. Erro **antes da inferência** (nenhum detector rodou): `backend=null` e `erro_percepcao` com a causa (#50
C12, #55, #56). Vocabulário completo: `sem_imagem` (nenhuma imagem recebida em `/drone/camera/image_raw`),
`imagem_desatualizada` (idade do frame > `image_max_age_s`; leva `image_age_s`), `imagem_invalida` (falha ao
converter a imagem ROS) e `detector_indisponivel` (a **inicialização** do detector falhou:
`DetectorIndisponivel`). Exceção declarada: no `hybrid`, se o YOLO já executou e só a etapa VLM recebe
imagem inválida, vale `backend=yolo` (o YOLO rodou) com `erro_percepcao="imagem_invalida"` e sem confirmação. A **pose do frame** (`pose`, `pose_medida`) é a medida
mais próxima **não posterior** à recepção da imagem (`pose.idade_s` = atraso da pose em relação ao frame;
sem pose anterior ou com atraso > 1 s: `pose=null` + `pose_motivo`); x/y/z vão **sem arredondar** (#50 C5). Candidato híbrido sem confirmação:
`backend="yolo"`, `found=false` (desde a #96: candidato do YOLO, não encerra a busca), `vlm_confirmed=false`,
`candidato_sem_confirmacao=true`, `confirmacao.motivo="sem_veredito_vlm"`. A
memória do agente cita a origem real (`YOLO`, `YOLO+VLM`, `VLM`).

Implementação: `V2RosTools._perceive_person` / `execute` (`ros_tools.py`),
`tool_defs.tool_schemas(perception_mode)`; testes em `tests/test_perception_mode.py`.
Exemplo: `./scripts/v2_agent.sh -p perception_mode:=vlm_only`.

## Confirmação estruturada por instância (c02, issue #92)

**Semântica única nas 4 condições** (`yolo_only`, `varredura_fixa`, `hybrid`, `vlm_only`): a percepção confirma o alvo
"pessoa **deitada**" e só ele. Só `posture = lying` amarrada a **uma** caixa (uma instância) confirma; pessoa em pé não
confirma; na dúvida a percepção **se abstém** (abstenção = não confirmação). O `perception_mode` decide **apenas a fonte
da caixa** (`box_origem`); a regra de decisão é a mesma (`confirmacao_instancia.py`, núcleo puro). O **método de inferir a
postura difere por braço** (tabela abaixo): os contrastes entre braços comparam **estratégias completas de percepção**
(fonte da caixa + quem decide a postura), não isolam o efeito da fonte da caixa.

**Uma só política por modo** (`confirmacao_instancia.politica_confirmacao`, usada por `ros_tools`; o modo não é testado em
vários pontos da casca): fonte da caixa, se o YOLO roda, se o VLM **decide**, e o efeito de uma **falha do VLM**:

| Modo | Fonte | YOLO | VLM decide a confirmação | Falha do VLM (sem resposta utilizável) |
| --- | --- | --- | --- | --- |
| `yolo_only`, `varredura_fixa` | `yolo` | sim | nunca (o VLM não é chamado) | não se aplica |
| `hybrid` | `yolo` | sim | **sim** (exigido na c02); `confirm_vlm=false` = inspeção só-YOLO **candidata** (`found=false`, `sem_veredito_vlm`) | **abstenção** (`confirmacao.abstain=true`, `motivo=resposta_invalida`); a busca segue |
| `vlm_only` | `vlm` | não | sim | **erro** da percepção (`ok=false`, `backend=vlm`, sem confirmação) |

**Parser da resposta do VLM** (conservador, #96): um **único** objeto JSON (sem array de topo, sem segundo objeto, sem chave
duplicada, sem `NaN`/`Infinity`), `abstain` **booleano explícito**, `posture` no vocabulário; caixa com 4 números finitos,
`x2>x1`, `y2>y1`, dentro do quadro (híbrido: caixa do YOLO escolhida por `box_id`; vlm_only: escala 0–1, **sem** conversão
de pixels ou 0–1000). Qualquer desvio, inclusive inteiro gigante (overflow), vira abstenção.

| Condição | Fonte da caixa (`box_origem`) | Quem decide a postura |
| --- | --- | --- |
| `yolo_only`, `varredura_fixa` | `yolo` | `postura_caixa.classificar_postura` (#111; ver "Postura nos braços sem VLM" abaixo): razão largura/altura (`r ≥ 1,2` lying, `r ≤ 0,8` standing, entre os dois unknown; caixa **cortada** pela borda não decide) ou, com pose 6-DoF e intrínsecos do quadro associados, a geometria (altura equivalente e extensão no solo). Política (b) `classificador`: confirma a caixa lying de maior confiança; política (a) `qualquer_pessoa`: confirma a caixa válida de maior confiança sem avaliar a postura (`motivo=postura_nao_avaliada`). A efetiva é `POLITICA_POSTURA_SEM_VLM` (hoje (a), provisória). |
| `hybrid` | `yolo` | o VLM recebe o quadro com as caixas do YOLO **numeradas** 1..N e responde `{box_id, posture, abstain, ...}`; confirma só `posture=lying` + `box_id` inteiro em 1..N com caixa válida. `confirm_vlm=false` (ou `YOLO_CONFIRM_VLM=false`): a regra de razão acima só gera **candidato** (`found=false`, `candidato_sem_confirmacao`, não pontuado, `target_found` continua `false`). |
| `vlm_only` | `vlm` | o VLM responde `{posture, box: [x1,y1,x2,y2] normalizada 0–1, abstain, ...}`; caixa inválida (fora de 0–1, degenerada, lado < 0,01, área > 0,9) → abstém. A caixa vai a pixels em `box` e fica em `box_norm`. |

**`confirmacao`** (em `detect_person_in_frame`, `scan_for_people`, `search_for_target`, no nível da tool e em cada
observação; ausente só em erro de entrada, onde vale o default `motivo=sem_percepcao`): `{found, posture, box, box_origem,
abstain, motivo}` + opcionais `box_id` (1..N), `box_norm` (0–1, vlm), `box_conf` (confiança YOLO da caixa escolhida),
`n_candidatos`. `box` em **pixels** do quadro analisado, `null` sem instância. Vocabulário em `tool_defs.py`:
`POSTURA_{LYING,STANDING,UNKNOWN}`, `BOX_ORIGEM_{YOLO,VLM}`, `CONFIRMACAO_CAMPOS`, `MOTIVO_*` (`sem_deteccao`,
`sem_percepcao`, `nao_deitada`, `postura_incerta`, `vlm_absteve`, `resposta_invalida`, `postura_invalida`,
`box_id_invalido`, `caixa_invalida`, `sem_caixa`, `sem_veredito_vlm`, `postura_nao_avaliada`). `found` do resultado e `vlm_confirmed` derivam dela. O formato de
resposta da c01 (`{"found": true}` sem postura) **não confirma mais**. A regra efetiva (`razao_deitada_min`, `razao_em_pe_max`,
`fracao_borda`, `altura_pe_min_m`, `extensao_deitada_min_m`, `extensao_deitada_max_m`, `politica_postura_sem_vlm`, `lado_min_norm`,
`area_max_norm`, `iou_instancia_min`, e a inclinação da câmera `camera_pitch_down_deg`) vai em `started.amostragem` →
`manifest.config.amostragem` (agente e baseline).

### Postura nos braços sem VLM (issue #111, decisão (b) do §0 do protocolo c02)

`postura_caixa.classificar_postura(box_px, frame_wh, pose_6dof, intrinsecos)` → `(postura, confianca, motivo)` é a **única** regra de
postura de `yolo_only` e da `varredura_fixa` (`por_yolo` e o baseline passam por ela; núcleo puro, sem ROS). Sem pose, a razão
largura/altura; com `pose_6dof` e `intrinsecos` **associados ao quadro** (`associacao_quadro`, #102) e a inclinação da câmera
(`camera_pitch_down_deg`, parâmetro do nó / `--camera-pitch-down-deg` do baseline; os scripts de lançamento leem
`sensors.camera.pitch_down_deg` do `sim.yaml`), a geometria: o pé da caixa vira um ponto no solo (plano z = 0 do ponto de
decolagem, ou o terreno quando injetado), o topo lido na vertical dá a **altura equivalente** `h` e o raio do topo, interceptado
com o solo, a **extensão** `s` no sentido da visada. Em pé = `h ≥ 1,2 m`, `s` longe de um corpo (> 2,4 m) e largura ≤ 1,5 m; deitada =
`h < 1,2 m`, extensão do corpo entre 1,0 e 2,4 m e caixa não cortada em cima/embaixo; o resto é `unknown` (abstenção). Constantes
antropométricas a priori (não ajustadas na c01). Geometria pedida e inutilizável (pose/intrínsecos ausentes ou não associados,
pé sem solo) cai na razão com o detalhe no `motivo` (`razao_caixa|sem_pose`, ...). **O classificador nunca lê `instancias`** (R8;
`tests/test_postura_caixa.py` confere por AST).

**Política (a) × (b)**: `confirmacao_instancia.POLITICA_POSTURA_SEM_VLM` (uma constante; `politica_postura_sem_vlm()` a lê a cada
chamada). (b) `classificador`: só `lying` confirma; (a) `qualquer_pessoa`: a caixa válida de maior confiança confirma com
`posture=lying` atribuída pela política e `motivo=postura_nao_avaliada` (o campo `posture` leva o valor confirmador da política, não uma
medida). A constante só vale `classificador` com `docs/validacao_postura.json` em `status=validada`
(`tests/test_postura_politica.py` confere). Valida-se com `python3 scripts/validar_postura.py [runs/c01_deslizamento | --conjunto
frames_isaac.jsonl]`, que imprime acurácia, matriz de confusão e quebras por condição (braço, borda, distância), mede a cobertura do
detector e grava `docs/validacao_postura.{md,json}`. Regra do §0: acurácia ≥ 90 % → (b); < 90 % → (a); lida por classe (≥ 90 % de
recall em `lying` e em `standing`, ≥ 30 amostras por classe) porque a acurácia agregada esconde uma classe sem acerto. Com a c01 (só
pedestres; o YOLOv8n enquadrou 1 de 25 vítimas deitadas no campo) a validação é **inconclusiva** e vale (a) até haver frames do Isaac com
o anotador (#93); o formato do `--conjunto` e as pendências estão em `docs/validacao_postura.md`.

**Evidência (`target_step_NNN.json`, `person_found.json`, `step_NNN_found.json`)**, campos aditivos: `mission_id`;
`frame_t_wall`/`frame_t_sim` (carimbos do quadro); `pose_6dof` = `{x, y, z, quat_xyzw, yaw_deg, idade_s, convencao}` — a
pose **medida** do quadro (`/mavros/local_position/pose`, ENU, `quat_xyzw` = base_link FLU → mundo; antes só o yaw era
guardado); `intrinsecos` = `{fonte: "camera_info", frame_id, width, height, fx, fy, cx, cy, k, d, distortion_model}` do
último `/drone/camera/camera_info` (intrínsecos **efetivos**, não os do `sim.yaml`), **só se casam com o quadro**
(dimensões iguais às da imagem congelada, `fx`, `fy` > 0, centro finito, `frame_id` não vazio — a MESMA função pura que decide a
calibração disponível para a projeção, `frame_pose.motivo_intrinsecos_invalidos`, #109; `t_origem_s` = carimbo de origem
(segundos, só leitura), `t_origem_ns` = o mesmo em ns inteiros (o valor que se compara) e `t_recepcao_wall_s` preservados). O quaternion da pose precisa ter norma 1 (±1e-3). Faltando ou inválido, o campo é
`null` com `pose_6dof_motivo` / `intrinsecos_motivo`.

**Carimbos do quadro (#96).** `frame_t_wall` = recepção (parede); `frame_t_origem_s` = `header.stamp` da imagem e
`frame_base_origem` (`simulacao` | `parede` | `desconhecida`: carimbo ≥ 1e9 é epoch de parede, abaixo é tempo simulado, zero
é desconhecido); `frame_t_sim` = o carimbo de **origem** quando a base é `simulacao` (`frame_t_sim_fonte=origem`), senão o
`/clock` da **recepção** do quadro (`frame_t_sim_fonte=recepcao`), nunca o último `/clock` da consulta. A **pose** do quadro é
a de maior carimbo de origem `≤` o do quadro **na mesma base** (`pose.associacao=origem`, `idade_s` na base de origem); sem base
comum (o MAVROS roda com `use_sim_time:=false`, carimbo de parede; a imagem do Isaac, tempo simulado) a pose cai na ordem de
recepção (`pose.associacao=recepcao`, a mais próxima não posterior à recepção da imagem): é só medida informativa (a distância do
drone), **nunca** `pose_6dof` nem base de projeção. `pose_6dof` guarda `associacao`, `t_origem_s`, `base_origem` e
`t_recepcao_mono_s` para medir latência. Sem pose confiável: `pose=null` + motivo.

**Carimbos em ns inteiros (#109).** O `header.stamp` da imagem, da pose e do `CameraInfo` é guardado e comparado como **inteiro em
nanossegundos** (`ros_tools._carimbo_ns`, `FrameRegistro.t_origem_ns`, `PoseAmostra.t_origem_ns`); a tolerância (s) é convertida
para ns **uma vez** (`frame_pose.tolerancia_ns`) e o limite é **inclusivo** (`|Δt| == tolerância` associa). Em segundos de ponto
flutuante `42,0 − 41,9 = 0,10000000000000142` rejeitava o atraso nominal de 0,1 s e, em tempo de parede (epoch ≈ 1,7·10⁹ s, resolução
do float ≈ 2,4·10⁻⁷ s), `1700000000 s + 0 ns` e `+ 1 ns` colapsavam em `dt_s = 0,0` (pose 1 ns **posterior** aceita). Agora a pose 1 ns
posterior ao quadro é rejeitada em simulação e em parede. Os campos em segundos do resultado (`frame_t_origem_s`, `pose.t_origem_s`,
`dt_s`, `pose_dt_s`, `camera_info_dt_s`) continuam em segundos, **derivados** dos ns, só para relatório.

**Associação do quadro (#102).** A projeção do pé da caixa exige pose e calibração do **instante do quadro**. O resultado de
percepção traz `associacao_quadro = {pose, camera_info}`, cada um `{associacao, base, dt_s, tol_s, motivo}` com `associacao` ∈
{`origem`, `indisponivel`}: a pose só é `origem` se o carimbo de origem estiver na **mesma base temporal** do quadro
(`simulacao`↔`simulacao`, `parede`↔`parede`) e anterior a ele em `dt_s ≤ pose_dt_max_s` (padrão 0,1 s); o `CameraInfo` só se o
`frame_id` for **igual** ao da imagem, o carimbo estiver na mesma base com `|dt_s| ≤ camera_info_dt_max_s` (padrão 0,5 s) **e a calibração
for válida para o quadro** (#109: dimensões iguais às da imagem, `fx`, `fy` > 0, centro finito, `frame_id` não vazio; `CameraInfo` 480×540 para um
quadro 960×540, ou com focais zero, é `indisponivel` e o `motivo` traz a causa; antes só a evidência a rejeitava e o manifest pontuava
`calibracao=origem` + `verdadeira` com a câmera do `sim.yaml`). **A projeção usa os intrínsecos validados do quadro (#110, achado 14 da rodada 3)**: a
`camera_info` associada leva `intrinsecos = {width, height, fx, fy, cx, cy}` (os que `motivo_intrinsecos_invalidos` validou), o
`build_manifest` projeta com eles (`projecao_alvo.contexto_com_intrinsecos_do_quadro`; montagem, pitch, alcance e terreno continuam os do
`ContextoProjecao`) e, se vierem de **outro modelo** que o do contexto (dimensões diferentes, ou `fx`/`fy`/`cx`/`cy` a mais de 0,1 %),
ou **não vierem** (resultado anterior à #110), a confirmação é `nao_verificavel` com `motivo_projecao=calibracao_indisponivel` e a causa em
`motivo_associacao`: o `config.projecao_alvo.camera` do manifest sempre descreve o que foi aplicado. O caso reproduzido (quadro e `CameraInfo` 480×540, contexto 960×540)
dava `verdadeira` a 0,00 m com o modelo do contexto e `falso_positivo` a 4,85 m com os intrínsecos recebidos; agora é `nao_verificavel`
(`tests/test_projecao_intrinsecos_110.py`). Base
distinta (ex.: pose de parede, imagem simulada), carimbo ausente ou atraso maior = `indisponivel` com o `motivo`: `pose_6dof` e
`intrinsecos` ficam `null` na evidência (com `*_motivo`) e a confirmação por projeção é `nao_verificavel` com
`motivo_projecao=pose_nao_associada` (pose, conferida primeiro) ou `calibracao_indisponivel`, nunca `verdadeira`. O manifest
grava por confirmação `associacao`, `calibracao`, `base_origem`, `pose_dt_s`, `camera_info_dt_s` e `motivo_associacao`, e as
tolerâncias em `config.amostragem`; o IoU com o GT do próprio quadro não depende disso. A re-projeção atual (`projecao_alvo`) ainda assume drone nivelado (só yaw); usar o
quaternion completo é trabalho futuro.

**GT por frame (contrato; quem grava é a issue #93, quem casa com o quadro é o gravador, #104).** Cada confirmação lida pelo
`run_manifest` tem `instancias = [{prim, classe, bbox}]`: as pessoas visíveis **no mesmo quadro**; `prim` = caminho USD,
`classe` ∈ {`vitima`, `pedestre`}, `bbox` = caixa 2D justa do anotador em pixels `[x1, y1, x2, y2]`. As `instancias` vêm do
**casamento do gravador** (`gt_frames.jsonl`, ver "GT por instância"); a tool de percepção só traz a chave do quadro
(`instancias_chave_ns`) e o `instancias` embutido em um `tool_result` é ignorado quando o gravador casou (run anterior à #104,
sem `gt_frames.jsonl`, ainda lê o campo do resultado). Vocabulário e IoU mínimo (0,5, pré-registrado): `status_events.py`
(`INSTANCIAS_CAMPO`, `INSTANCIA_CLASSE_*`, `IOU_INSTANCIA_MIN`).

**Manifest** (`deteccao.confirmacoes[]`, campos aditivos, só quando a tool trouxe `confirmacao`; runs da c01 reconstruídas
continuam idênticas: a identidade confirmada compara **duas reconstruções** do mesmo `status.log`, a do builder anterior à
#92 e a atual, byte a byte; a reconstrução difere do `manifest.json` gravado na época, por metadados de reconstrução e campos
legados recalculados): `posture`, `box`, `box_origem`, `abstain`, `classe_instancia`, `criterio_classe` e, quando classificada
por instância, `instancia_prim` e `iou_instancia`. `deteccao.abstencoes` = nº de observações em abstenção.
`deteccao.gt_por_frame = {analisados, casados, perdidos, expirados}` (#104) = cobertura do GT por instância nos quadros
realmente analisados (`analisados = casados + perdidos + expirados`; ausente em run anterior à #104; o agregador valida tipos
e a soma em `--validar`). Classificação:

- **com `instancias`** (`criterio_classe = instancia`): a instância de maior IoU com `box` decide; IoU ≥ 0,5 com `vitima` →
  `classe=verdadeira`; com `pedestre` → `falso_positivo` (`classe_instancia=pedestre`); nenhuma instância ≥ 0,5 →
  `falso_positivo` (`classe_instancia=nenhuma`); `instancias` malformado ou confirmação sem caixa → `sem_ground_truth`
  (`gt_invalido`/`sem_caixa`, nunca vira vitima). `nao_verificavel` não se aplica (o GT por frame resolve os pedestres);
  `dist_m` segue calculado só como informação.
  Empate no maior IoU entre classes **diferentes** (caixas idênticas, dentro de 1e-9): `classe_instancia=empate_iou`,
  `classe=nao_verificavel`, independente da ordem da lista (a vítima só prevalece com IoU estritamente maior); empate na mesma
  classe usa o menor `prim`. `iou_instancia` é gravado **sem arredondar**.
- **sem `instancias`** (`classe_instancia = sem_gt_por_frame`, `criterio_classe = projecao`): **a posição do drone nunca
  pontua** uma confirmação estruturada (o raio de 15 m só vale para manifest **sem** `confirmacao`, a c01). O pé da caixa
  (centro-inferior) é projetado no heightmap (`projecao_alvo.projetar_pe`, drone nivelado, só yaw) e a distância horizontal à
  vítima mais próxima decide: `≤ 3 m` → `verdadeira`, `> 3 m` → `falso_positivo`; sem projeção confiável (pose ou
  calibração não associadas ao quadro, `pose_nao_associada`/`calibracao_indisponivel`, #102; contexto indisponível, pose não
  medida, raio sem interseção) → `nao_verificavel` com `motivo_projecao`. Grava `dist_proj_m` (`null` se
  não verificável). Caixa ausente/invertida/de área zero → `sem_ground_truth` (`classe_instancia=sem_caixa`). `sucesso`, o
  TTD verdadeiro (`t_primeira_verdadeira_s`) e `resultado.criterio` derivam da mesma classificação; o texto do critério cita só
  a regra aplicada (`instancia_iou>=0.5` e/ou `projecao_pe_caixa<=3m_de_vitima`).
  O heightmap e a câmera chegam a `build_manifest` **por parâmetro** (`projecao: ContextoProjecao`): o recorder os resolve de
  `config/sim.yaml` (`sensors.camera`) e de `apps/isaac_app/standalone/assets/terrains/<world.terrain>/heightmap.json` por caminho
  relativo à raiz do projeto (`V2_PROJECT_ROOT`/cwd; no WSL o repo em `/mnt/c`); a reconstrução (`reconstruir_manifest.py`) faz o
  mesmo e exige que o `sim.yaml` atual tenha o `sha256` da run. Faltando, `nao_verificavel` com o motivo. A proveniência vai em
  `config.projecao_alvo` (`disponivel`, `terreno`, `heightmap_sha256`, `camera`, `raio_m`, `motivo`).
  A pontuação por projeção suplementar (`scripts/repontuar_projecao.py`, `alvo = caixa_escolhida`) usa a **mesma** regra de
  "a confirmação conta" (`confirmacao_instancia.confirmacao_conta`: `found`, `lying`, `abstain=false`, caixa válida).
- Elegibilidade: confirmação estruturada que não "conta" (`confirmacao_conta`: `posture != lying`, `found != true`,
  `abstain != false` ou sem caixa válida) é inelegível, e o agregador espelha a mesma regra; em
  `yolo_only`/baseline vale a confiança da **caixa escolhida** (`box_conf`), não a de `yolo.best`.

Implementação: `confirmacao_instancia.py`, `anotacao_caixas.py` (desenho numérico das caixas numeradas, só numpy),
`image_utils.png_data_url_com_caixas`, `evidence.py`, `run_manifest.py`; testes em `tests/test_confirmacao_instancia.py`,
`tests/test_evidencia_6dof.py`, `tests/test_manifest_confirmacao.py`, `tests/test_perception_mode.py` (final do arquivo).
O agregador (`analise-resultados`) valida os campos (`validar_aditivos`).

## Baseline `varredura_fixa` (issues #3 e #35)

`scripts/baseline_varredura.py` (launcher `scripts/v2_baseline.sh`) é a
condição não-agente do protocolo c01: decola, percorre uma grade fixa
(padrão 8 yaws × 45° em 3 alturas = 24 pontos), roda o YOLO em cada ponto e **registra cada
confirmação**; **desde a Emenda 2 do protocolo c02 (#130) não encerra na primeira confirmação**:
percorre a grade inteira (ou até o teto de 600 s de simulação, que não é estendido), **pousa
normalmente** (`land {}`; o alvo já está marcado) se houve ao menos uma confirmação e termina com
`complete_task` (`success` = houve confirmação; quem pontua é o gravador, pelo IoU). Sem confirmação,
esgotada a grade, pousa com `force=true`. Não há VLM nem decisão em laço. A regra efetiva fica em
`config.amostragem.baseline_regra_parada` (`grade_completa`; `primeira_deteccao` só com `--stop-on-found`,
a regra das 12 runs pré-emenda) e o `finished` leva `grade_pontos_percorridos`. A grade efetiva e quantos pontos foram percorridos chegam ao manifest em `config.amostragem.baseline_grade` (`alturas_m`, `yaw_step_deg`, `pontos`, `pontos_percorridos`; rodada 4 da #130): a grade sai do `started.amostragem` (`baseline.descricao_grade`), os percorridos do `finished` (`run_manifest._campo_amostragem`), inclusive no `finished` da decolagem que falha (0 de 24); o gravador não inventa o número sem o `finished`. O `resumo_agente` sai de
`baseline.resumo_varredura` a partir de `politica_postura_sem_vlm()` (#127).

Desde a #92 `found` exige **pessoa deitada** (a mesma função pura de postura por caixa do agente, via `detect_person_in_frame`); pessoa em pé não para a varredura.

Reusa as mesmas tools do agente (`V2RosTools` em `perception_mode=yolo_only`):
mesmos limites de voo, mesma recusa sem autopiloto, mesmo YOLO, mesmos
eventos em `/v2/status`. O gravador funciona sem adaptação:

```bash
./scripts/v2_recorder.sh c01_percepcao_hibrida 7 varredura_fixa   # terminal 1
./scripts/v2_baseline.sh --alturas 3 6 9 --yaw-step 45             # terminal 2
```

Guardas (C8): a condição de voo é checada **antes e depois** de cada espera (yaw/altura) e
da inferência, e exige estado MAVROS recente (≤ 5 s), pose recente (≤ 2 s), conexão,
armado e **OFFBOARD**; a imagem do detector também precisa ser recente (≤ 3 s) e 3 falhas
seguidas do detector abortam. Retornos de `goto_position` e `land` são tratados: recusa →
`safe_abort` + `finished.infra` (run inválida com o motivo). `safe_abort` só devolve
`ok=true` se RTL ou LAND foi **aceito** (`rtl_aceito`/`land_aceito`; o modo visto em
`/mavros/state` vai à parte em `*_confirmado_px4`); se os dois forem recusados o término é
`abort_recusado`. Orçamento esgotado (`--deadline-s`, 600 s na base `/clock`) pousa com
`force` e termina `timeout_tempo` (não é infraestrutura). Passo de yaw que não divide 360°
(ex.: `--yaw-step 110`) gera todos os múltiplos < 360° **após o arredondamento** (0/110/220/330;
`179,9999999` gera 0 e 180, nunca um 360,0 duplicado; passo < 0,01° ou não finito é recusado). A guarda de voo
é revista também **depois do `goto_position`** (antes do `set_yaw`); `set_yaw` recusado aborta com
`infra`; **LAND recusado no timeout de tempo** tenta `safe_abort` e marca a run **inválida**
(`infra: pouso recusado no timeout de tempo`), não só `land_ok=false`.

Grade em `v2_vlm_drone/baseline.py` (testes em `tests/test_baseline.py`).
Validado sem MAVROS: falha limpa na decolagem com `termino=falha_decolagem`
gravado pelo recorder.


## GT por instância, trajetória dos pedestres e perfil c02 (issue #93)

Escritor no Isaac, leitores no agente e no gravador; o formato de tudo isto é o módulo puro
`v2_vlm_drone/cena_dinamica.py` (contrato compartilhado, importado pelo app Isaac; o vocabulário de `instancias`
continua sendo o de `status_events.py`).

### Anotador de instâncias → `/drone/camera/instances`

- `apps/isaac_app/standalone/anotador_instancias.py`: `bounding_box_2d_tight` do Replicator anexado ao render product
  que **já existe** para o `image_raw` (nenhum segundo render), com semântica `class` por prim. O rótulo do protocolo
  vai nas vítimas (`/World/Victims/*`), nas estáticas e no **rig** de cada pedestre IRA (o IRA já marca o rig como
  `character`; o pixel herda o rótulo do prim rotulado mais próximo). A classe vem do **caminho** do prim
  (`cena_dinamica.classificar_prim`), e a identidade do pedestre é a instância `<raiz>/<grupo>/<grupo>_<i>` (a mesma
  de `/people/poses` e do `pedestrians_spawn` do GT). Só bbox (sem `instance_segmentation`): nenhuma métrica do
  protocolo usa a máscara, que custaria um AOV a mais por quadro.
- **Render product explícito (#105).** O anotador não anexa ao "primeiro render product da câmera": lê o caminho que o
  próprio grafo da câmera declara (`/Graph/ROS_Camera/RenderProduct.outputs:renderProductPath`, o produto que alimenta o
  `ROS2CameraHelper` do `image_raw`) e o valida contra o stage (`cena_dinamica.escolher_render_product`, puro e testado):
  tem de apontar para o prim da câmera e ter a **resolução de `sensors.camera.width/height` (960×540)**; produto inexistente,
  de outra câmera, ambíguo ou de outra resolução desliga o anotador com o motivo no log (`[instancias] ERRO: ...`) em vez de
  publicar caixas em outra escala. Resolvido no smoke (#105): `/Render/OmniverseKit/HydraTextures/Replicator`, 960×540.
- **Tipo da mensagem: `vision_msgs/Detection2DArray`** (não JSON em `std_msgs/String`): o carimbo vai no `header`
  tipado, `ros2 topic echo`/rosbag enxergam o tipo e é o formato do ecossistema. Não se usou o
  `ROS2CameraHelper type=bbox_2d_tight` nativo porque ele não leva o prim (só o id semântico numérico, exigindo um
  segundo tópico para casar) e não filtra por classe. Campos: `header.stamp` e `frame_id` = os do `image_raw` **do
  mesmo quadro**; por detecção, `id` = prim, `results[0].hypothesis.class_id` = `vitima | pedestre | pessoa_estatica`,
  `score` = visibilidade (1 − oclusão), `bbox.center.position`/`size_x/size_y` = centro e tamanho em pixels (caixa
  justa: só pixels visíveis; instância totalmente oclusa não aparece).
- **Sincronização**: o carimbo vem do annotator `IsaacReadSimulationTime` do **mesmo render product** (a mesma fonte do
  carimbo do `image_raw`), não da timeline, e a mensagem sai a cada quadro novo (`sensors.camera.instances.hz: 0`).
  Medido em headless (`scripts/v2_gt_dinamico_check.sh`, subscrição RELIABLE do `image_raw`): 322 mensagens de
  instâncias para 322 imagens em 20 s; 309/321 com carimbo idêntico em ns, os outros 12 a 1 ns (arredondamento do
  tempo do quadro). Por isso o pareamento aceita ±`TOLERANCIA_CHAVE_NS` (2 ns); quadros distam ≥ 1 ms.
- **Fluxo (#104): Isaac → tópico → gravador casa por carimbo → manifest; o agente só carimba.** O agente **não assina**
  `/drone/camera/instances` (a subscrição e o buffer de 64 quadros saíram de `ros_tools`): em cada percepção o resultado traz
  só `instancias_chave_ns` = `cena_dinamica.chave_quadro` (`header.stamp` do `image_raw` analisado, em ns), que vai a
  `/v2/status` e nunca ao VLM (R8). O `v2_run_recorder` assina o tópico (`cena_dinamica.instancias_da_mensagem` converte
  `Detection2DArray` → `{prim, classe, bbox [x1, y1, x2, y2]}`, só `vitima`/`pedestre`) e o `pareamento_gt.PareadorGt`
  (núcleo puro) casa cada quadro analisado com as instâncias do mesmo carimbo (`chaves_candidatas`: exata, depois ±1 e ±2 ns).
  Antes, o agente consultava **uma vez** antes da inferência e a ordem de chegada pela ponte DDS decidia se o quadro era
  pontuado por IoU ou por projeção (achado 1 da revisão da #93); agora a imagem e o GT se esperam:
  - **`casado`**: as instâncias do carimbo chegaram (antes do `tool_result` ou até `espera_gt_s` depois; lista vazia = GT
    válido, ninguém visível);
  - **`expirado`**: a espera esgotou sem elas. A espera é de tempo de **simulação** medido no carimbo do próprio fluxo de GT
    (o quadro expira quando chega uma mensagem de GT com carimbo ≥ quadro + `espera_gt_s`), sem relógio de parede nem
    `/clock` (a `publish_clock` pode estar desligada); ao fechar o run, o que ainda esperava expira. Parâmetro do recorder
    `-p espera_gt_s:=2.0` (**padrão 2 s**; `pareamento_gt.ESPERA_S_PADRAO`), **registrado em `config.amostragem.espera_gt_s`**
    (#107: sem ele não se sabe sob qual regra a run foi pontuada; lotes com esperas diferentes não são comparáveis; o valor do gravador **prevalece** sobre
    um `started.amostragem.espera_gt_s` que o evento traga, #110; o agregador `--validar` exige `espera_gt_s` finito e ≥ 0 quando presente e aceita
    manifests antigos sem o campo); o resultado não depende de quando o `tool_result`
    chega (testado com todas as ordens, `tests/test_pareamento_gt.py`). **Elegibilidade única (#109, `pareamento_gt.gt_elegivel`)**: uma
    mensagem de GT de carimbo `g` casa o quadro `K` se `g` está entre as chaves candidatas de `K` **e** a janela de `K` ainda estava aberta quando
    a mensagem chegou, isto é, o fluxo de GT, **medido no carimbo do GT**, ainda não tinha alcançado `K + espera_gt_s` antes dela. A mesma função
    vale na entrada do GT (quadro pendente) e na consulta ao buffer (quadro registrado depois), então o desfecho depende só da sequência de GT, nunca da
    posição do `tool_result`: `tool_result → avanço para K+2 s → par K+2 ns` e `avanço → par → tool_result` são ambos `expirado` (antes o segundo dava
    `casado/verdadeira`); `tests/test_pareamento_elegibilidade_109.py` permuta o evento de status sobre uma sequência fixa de GT, no pareador e no
    `RunRecorderCore` real até o `build_manifest`;
  - **`perdido`**: não há par possível: o carimbo é mais antigo que a **retenção** do gravador (4096 mensagens ≈ 4,5 min a
    15 Hz; GT nunca publicado e GT descartado não se distinguem) ou o quadro foi analisado sem carimbo (uma vez por análise).
  **Determinismo do pareamento (#110, achado 13 da rodada 3 da #93).** O desfecho de um quadro é função **só da sequência de
  mensagens de GT**: a posição do `tool_result` entre elas não muda `casado`/`expirado`/`perdido`, nem a classe e
  `resultado.sucesso`/`t_primeira_verdadeira_s` no manifest. Três regras, todas puras e aplicadas nos **dois** caminhos (mensagem
  chegando com o quadro pendente; quadro registrado depois, consultando o buffer; e no fechamento do run):
  1. *Elegibilidade* (`gt_elegivel`, #109, acima).
  2. *Seleção* (`pareamento_gt.selecionar_gt`; ordem total `(chave ≠ exata, ordem de recepção)`): entre as mensagens elegíveis vence a
     **chave exata**; sem exata, a **aproximada (±1/±2 ns) recebida primeiro**. Mensagem **repetida** (mesmo carimbo) **não substitui a
     primeira**: conserva conteúdo e elegibilidade, então uma duplicata idêntica depois da janela não invalida um par, e duas mensagens
     conflitantes na chave exata valem pela primeira. Consequência: com **só aproximadas** o quadro **espera** o fechamento da janela
     (fluxo ≥ `K + espera_gt_s`) ou do run para decidir, porque uma exata tardia ainda dentro da janela vence; só a exata resolve na hora.
  3. *Época e retenção* (fronteiras da garantia):
     - **Reinício de época** (carimbo que recua mais de `REGRESSAO_RELOGIO_S` = 10 s: o Isaac reiniciou): o buffer zera e o fluxo
       recomeça, mas a **primeira mensagem da época nova é julgada contra o fluxo anterior** (`visto_ate` = o maior carimbo da época
       velha). `GT(K+11 s) → GT(K)` com espera de 2 s é `expirado` em qualquer posição do status, porque a janela de `K` já fechara quando
       o fluxo velho passou de `K+2 s`; com espera de 20 s é `casado` em qualquer posição. O custo, documentado: o primeiro carimbo depois do
       reinício é inelegível para um quadro de mesmo carimbo, se a janela for menor que o recuo. O `tool_result` carrega só o carimbo, não a
       época: **um quadro registrado depois do reinício é atribuído à época corrente** (a independência da posição vale dentro de uma época).
     - **Missão = época (#112, achado 18 da rodada 4 da #93).** O carimbo do quadro não identifica a época, então o buffer de GT **não
       atravessa missões**: ao receber `started` com `mission_id` **diferente** do da run anterior (ou sem `mission_id`, identidade
       ambígua), ou `started` depois de um `ready` (agente novo, outro processo), o gravador (`RunRecorderCore._abrir_run` →
       `PareadorGt.reiniciar_epoca`) descarta buffer, fluxo visto, marca de retenção, pendentes e desfechos, **conta em
       `deteccao.gt_por_frame.reinicios`** e escreve `AVISO: epoca do pareamento GT reiniciada (...)` no log. Antes, num mesmo gravador, o GT
       da missão A atravessava o `started` de B: com o `/clock` recuado 5 s (abaixo de `REGRESSAO_RELOGIO_S`) o GT novo de B era tratado
       como duplicata do antigo e o quadro casava com o de A; com 11 s o reinício era julgado contra o fluxo de A; nos dois casos a posição do
       status mudava classe, `resultado.sucesso` e `t_primeira_verdadeira_s`. Agora a segunda missão tem o **mesmo desfecho que em gravador
       novo** (`tests/test_epoca_pareamento_112.py`: recuo de 5 s e de 11 s, status em todas as posições). `reinicios` conta os descartes desde o
       fechamento da run anterior (o do próprio `started`, um `ready` entre as runs e um recuo de carimbo > 10 s dentro da run); vale 0 numa
       run de gravador novo. Fronteiras: (a) a **primeira** run do gravador não tem época anterior, então o GT recebido antes do seu
       `started` fica (o quadro analisado logo depois ainda o usa); (b) numa run de missão nova, o GT recebido **antes do `started`** (entre o
       fim da missão anterior e o início desta) pertence à época descartada; um quadro da missão nova cujo GT chegou antes do `started`
       vira `expirado` (projeção declarada), nunca casa com GT da missão anterior; (c) mesmo `mission_id` e nenhum `ready`: o buffer atravessa
       como antes. A operação por processo continua valendo (`scripts/win/campanha.sh` relança o gravador por condição), mas a garantia não
       depende mais dela.
     - **Recuo do `/clock` dentro da MESMA missão** (#112): não reinicia a época (a missão é a mesma) e não é corrigido em silêncio; é
       **registrado**: `anomalias.recuo_clock = [{t_antes_s, t_depois_s}]` no manifest (leituras do `/clock` em s de simulação, até 20
       registros; a contagem total fica em `config.clock.regressoes`, que já marca `config.clock.problema = regressivo` e invalida a run
       pelo relógio). `agregar_runs.py --validar` lista a run como **SUSPEITA** nos avisos (sem reprová-la nem excluí-la por si). O recuo
       **entre** missões não entra em `anomalias`: o `/clock` só é vigiado com run aberta; o efeito dele no pareamento é o reinício acima.
     - **Retenção** (`retencao_quadros`, 4096 carimbos distintos; sai o mais antigo recebido): quadro cuja candidata já saiu do buffer e que
       não tem exata elegível retida é **`perdido`**, tanto ao ser registrado quanto quando a saída ocorre com ele pendente (janela longa),
       nunca `casado` num caminho e `perdido` no outro. Um status que chega **depois** de a mensagem sair do buffer é `perdido` por
       definição (fora da retenção); dentro da retenção a posição não importa.
     Testes: `tests/test_selecao_gt_110.py` permuta o `tool_result` sobre sequências com duplicata, aproximada × exata, reinício de época,
     retenção estourada e `espera_gt_s=0`, no pareador e no `RunRecorderCore` real até o `build_manifest`;
     `tests/test_epoca_pareamento_112.py` cobre duas missões no mesmo gravador (recuo de 5 s e 11 s, com um controle que reproduz a
     divergência sem o reinício), `ready`, `mission_id` ausente, `anomalias.recuo_clock` e o cruzamento com o agregador.
  O desfecho de cada quadro (uma linha por carimbo distinto) vai para **`gt_frames.jsonl`** da run (`run_recorder_core.
  GT_FRAMES_ARQUIVO`/`ler_gt_frames`: `{chave_ns, estado, instancias}`), criado em todo run do recorder (vazio sem
  percepção) e listado em `arquivos`. `build_manifest(gt_frames=...)` lê dele as `instancias` de cada confirmação (pela
  `instancias_chave_ns` do item; quadro sem par = `sem_gt_por_frame`, projeção declarada) e calcula
  `deteccao.gt_por_frame`; `scripts/reconstruir_manifest.py` o relê (reconstrução idêntica). A c01 (anotador desligado)
  fica com `casados = 0` e `expirados` = quadros analisados.
  Lista vazia = GT válido; nunca se usa "a última mensagem recebida". O `run_manifest` classifica a confirmação por IoU contra
  a lista (#92). Teste de ida e volta: `tests/test_instancias_quadro.py` (escritor sintético =
  `cena_dinamica.instancias_do_quadro`, leitor = `instancias_da_mensagem` + `instancia_da_caixa`); casamento e manifest:
  `tests/test_pareamento_gt.py`, `tests/test_gt_pareado_gravador.py`.
- **Tópico (#104)**: `cena_dinamica.topico_instancias(cfg)` = `/<sensors.camera.namespace>/<instances.topic>` do `sim.yaml`
  efetivo (padrão `/drone/camera/instances`), a **mesma** função no escritor (`anotador_instancias.setup_instancias`) e nos
  leitores (`v2_run_recorder`, que aceita `-p instances_topic:=` para sobrepor e grava em `config.topico_instancias` o tópico
  **efetivamente assinado** — não o do `sim.yaml` quando diferem; se o `sim.yaml` não for lido, o gravador cai no padrão e
  avisa no log, #107. Desde a #110 é o nome **resolvido pelo ROS** (`subscription.topic_name`: namespace do nó, `-r __ns:=/review`, remap
  `-r /a:=/b`), o mesmo no manifest e no log: com `-p instances_topic:=my_boxes -r __ns:=/review` o manifest registra `/review/my_boxes`
  (antes `my_boxes`, rejeitado pelo agregador) e com o remap `/review/over:=/review/actual` registra `/review/actual` (antes
  `/review/over`); `tests/test_topico_resolvido_110.py` sobe o nó real; `scripts/v2_gt_dinamico_check.py`, com `--topico`). Mudar `instances.topic` não deixa mais o GT
  publicado sem leitor (`tests/test_topico_instancias.py`). `main.py` usa as constantes de classe do contrato (`cena_dinamica.CLASSE_*`).
- `sensors.camera.instances: {enabled, topic, hz}`; `hz > 0` decima por tempo de simulação (quadros sem par ficam sem
  GT e saem `expirado`); desligado = o anotador nem é criado (c01).

### Trajetória dos pedestres → `/people/poses` e `pedestres.csv`

- `pedestres_poses.py` lê `omni.anim.behavior.core.get_agent(rig).get_world_translation()` (o IRA move os
  personagens no Fabric; o xform USD fica na pose de spawn) a cada `ros2.people_poses.hz` (2 Hz) de tempo de
  **simulação** e publica `std_msgs/String` com `{"t_sim_s", "pedestres": [{prim, x, y, z, v}]}`
  (`cena_dinamica.montar_poses/ler_poses`). Pedestre sem agente fica fora da mensagem (aviso no log), nunca com a pose
  de spawn. Medido: 10 pedestres, passo mediano de 0,48 s de simulação, deslocamentos de 3 a 10 m em 10 s.
- `v2_run_recorder` assina `/people/poses` e grava `pedestres.csv` (`run_recorder_core.PEDESTRES_CSV_CAMPOS` =
  `t_s, t_sim_s, prim, x, y, z`; uma linha por pedestre e amostra; `t_sim_s` = tempo do **carimbo da amostra** menos o
  do `started`; lido por `ler_pedestres_csv`). O arquivo é criado na 1ª amostra e entra em `arquivos` do manifest
  só então (run sem o tópico, como a c01, não o tem).

### Isolamento do ground truth (issue #101, bloqueante da c02)

O GT por instância existe **só para o gravador**. Desde a #104 o agente nem o recebe: o resultado da tool de percepção traz
só `instancias_chave_ns` (o carimbo do quadro); `instancias` (`{prim, classe, bbox}` do anotador) é do gravador. O filtro
continua valendo como defesa em profundidade (e cobre a chave); se o modelo os lesse, veria a classe e a caixa da vítima.
Fonte única: `status_events.CAMPOS_SO_GRAVADOR = {instancias, instancias_chave_ns}` (`instancias_chave_ns` é o carimbo do
quadro do GT, só serve ao pareamento e denuncia que há GT; nenhum outro campo do resultado é GT: `confirmacao`, `yolo` e
`vlm` são a percepção do próprio agente). O filtro é `status_events.sem_campos_so_gravador` (puro, recursivo: dicts e
listas, inclusive `observations[]` de `scan_for_people`/`search_for_target` e `first_match`).

| Destino | Conteúdo | Por quê |
| --- | --- | --- |
| `/v2/status` → evento `tool_result` (gravador, manifest, `status.log`) | resultado **completo**, com `instancias_chave_ns` | o gravador casa a chave com o GT e o `run_manifest` classifica a confirmação pela instância de maior IoU (`classe_instancia`) |
| histórico de mensagens do VLM (`messages`, ramo de tools nativas e ramo JSON) | cópia **sem** `CAMPOS_SO_GRAVADOR` (`V2VlmAgentNode._para_o_modelo`) | o modelo decide só pelo que percebe |
| memória (`V2Memory.add_action`/`add_finding`, que vira prompt) | resumo do resultado **sem** `CAMPOS_SO_GRAVADOR`; findings só com a descrição da percepção | idem |
| quadro anotado enviado ao VLM no híbrido | só as caixas numeradas do YOLO (`anotacao_caixas`) | a caixa do GT nunca é desenhada |
| `search_evidence/*.json` (disco, lido pelo pesquisador) | metadados completos | não volta ao modelo |

`ros_tools.execute` devolve sempre o resultado completo; quem decide o que o modelo lê é o agente, por um único caminho
(`_para_o_modelo`). O guard **R8** (`tests/test_arquitetura.py`) reprova qualquer `messages.append` em
`v2_vlm_agent_node.py` que use `result` fora de `_para_o_modelo`, e `tests/test_isolamento_gt.py` roda a cadeia real
(`execute` → `_perceive_person` → agente → cliente VLM falso → `RunRecorderCore` com o GT do Isaac) nas três tools, nos três
modos e nos dois protocolos, também com uma regressão simulada em que o agente volta a trazer `instancias`: o histórico, a
memória e o quadro anotado não têm instância, prim, classe do GT, coordenadas de caixa do GT nem a chave do quadro, o
`tool_result` publicado tem a chave e o gravador casa o quadro (`gt_por_frame.casados = 1`). Campo novo só-gravador = entrar em `CAMPOS_SO_GRAVADOR`
(o teste e o guard passam a cobri-lo sem outra mudança).

### Perfil `c02` (`config/sim.yaml`)

`scenario.profile` (padrão `c01`) escolhe `profiles.<nome>`, mesclado por cima do arquivo
(`ground_truth.aplicar_perfil`: dicts mesclam, listas e escalares substituem; perfil desconhecido = erro). O Isaac
(`config_loader`), o recorder e os scripts leem a mesma cena; `scripts/lib/simcfg.py raio_voo_m` entrega o raio de voo
a `v2_agent.sh`/`v2_baseline.sh` (`-p max_radius_m`; 15 no c01, 40 no c02).
Troca: `python scripts/lib/yamlset.py scenario.profile=c02` (e `=c01` para voltar). O `c02` define:

| Chave | c02 |
| --- | --- |
| `scenario.flight_radius_m` | 40 |
| `scenario.victim_ring_m` | [18, 35] m da decolagem; o boot **aborta** (`[config]`, saída 2) se uma zona não couber no anel |
| `people.victims` | 5 vítimas, 5 zonas (`leque_norte`, `campo_oeste`, `oeste_da_casa`, `encosta_norte`, `margem_estrada`), longe dos props |
| `sensors.camera.instances` / `ros2.people_poses` | ligados |

- `cena_hash` cobre o perfil: o bloco `people` efetivo (zonas) já entrava; o nome do perfil e o raio de voo entram
  só fora do `c01` com raio padrão, então **o hash do c01 não muda**. O recorder calcula com o mesmo `aplicar_perfil`.
- O GT ganha `perfil_cenario` (perfil, raio, anel, distância real de cada vítima à decolagem, `fora_do_anel`) e
  `dist_decolagem_m` por vítima. Seed 7: 24,5 / 25,1 / 28,1 / 32,9 / 32,7 m, `fora_do_anel = []`.

### Custo (headless, `RATE_LOG_S=20`, RTX 5090)

A carga externa da máquina variou entre as medições (a mesma configuração c01 deu 0,61× cedo e 0,43× depois, com
outro programa usando a GPU; no smoke da #105 a mesma configuração c02 com anotador deu 0,45× e, uma hora depois,
0,395×): a comparação válida é a de execuções **seguidas, alternando só `instances.enabled`** (mesmo cenário, seed 1,
perfil c02, poses dos pedestres ligadas, `hz: 0`). Medida do smoke da #105 (`runs/c02_smoke_gt/`, `[rate]` dos logs do Isaac
em `logs/`; razão = Δsim/Δparede em regime, de 20 s ao fim da janela):

| Par (mesma sessão) | Configuração | anotador desligado | anotador ligado | efeito do anotador |
| --- | --- | ---: | ---: | ---: |
| 1. sem PX4, drone parado, 300 s, A-B-A-B | só Isaac + câmera + poses | 0,541× / 0,538× | 0,504× / 0,511× | **−5,9 %** (média 0,540× → 0,508×) |
| 2. PX4 + MAVROS + agente `varredura_fixa` + gravador, missões de 40–63 s | missão real (decolar, 2–6 passos, pousar) | 0,450× / 0,450× (runs 003, 004) | 0,452× / 0,457× (runs 001, 002) | **+0,6 %** (dentro do ruído: ±0,005) |
| 3. PX4 + MAVROS ociosos (sem voo, sem agente) | anotador desligado | 0,544× (220–440 s do log `px4_off_b`) | — (a sessão `px4_on_d` teve 2 voos, 0,503×: não comparável) | não isolado |

Leituras: (i) o anotador custa ≈ 6 % da taxa quando só o Isaac roda e **nada mensurável** com o agente ativo (a taxa da missão
é dominada pelo agente + YOLO + gravador: 0,45× nas duas variantes); (ii) PX4 + MAVROS ociosos não custam (0,544× contra 0,538–
0,541× sem PX4); (iii) a deriva da máquina (0,45× → 0,395× na mesma configuração, ver acima) é **maior** que qualquer efeito do
anotador, então a taxa de referência da c02 em missão é **≈ 0,40–0,45×** (um orçamento de 600 s de simulação = 22–25 min de parede),
não ≥ 0,5×.

**Correção (#105, achado 4).** A frase anterior "o anotador e as poses não derrubam a taxa de forma mensurável (≥ 0,5× em
todas as execuções)" estava **errada**: o par c02 da tabela antiga (0,43× e 0,42×) ficava abaixo de 0,5×, e a linha de 0,59×
comparava com um controle c01 de outra janela (0,61×, perfil diferente). O que está medido acima: ≈ −6 % do anotador sem PX4,
≈ 0 com agente, e **nenhuma configuração com PX4 + agente chega a 0,5×** (0,395–0,457×). A tabela antiga, mantida só como
histórico (carga da máquina variável, perfis diferentes entre linhas):

| Configuração (histórico) | razão sim/parede |
| --- | --- |
| c01, sem anotador nem poses (controle) | 0,61× (cedo) / 0,43× (com a máquina carregada) |
| c02, só poses (anotador desligado) | 0,43× |
| c02, anotador a 15 Hz + poses | 0,42× |
| c02, anotador a cada quadro (padrão) + poses, janela limpa | 0,59× (controle c01 cedo: 0,61×) |

Conferência rápida do GT dinâmico: `scripts/v2_gt_dinamico_check.sh --segundos 20` no WSL (taxas, pareamento de carimbos, classes,
pedestres); o smoke completo da #105 está na seção seguinte.

### Smoke no Isaac: alinhamento do GT por quadro (#105)

Ambiente: Isaac 6.2 headless, `cenario_deslizamento`, perfil `c02`, seed 1 (`runs/c02_smoke_gt/sim.yaml.smoke`; só difere do
`sim.yaml` do repositório em `scenario.profile: c02` e `people.seed`/`people.victims.seed: 1`, que **não** entram no
repositório: a c02 troca o perfil por `scripts/lib/yamlset.py scenario.profile=c02` e o c01 continua reproduzível). Voo roteirizado
sem agente (`scripts/v2_voo_gt.sh --preset giro`: decola a 6 m em OFFBOARD e gira 360° em passos de 45°), `scripts/v2_gt_dinamico_check.py`
escutando `image_raw`, `/drone/camera/instances`, `/people/poses`, `/clock` e a pose do MAVROS. Relatório consolidado, overlays e
números completos em `runs/c02_smoke_gt/relatorio.md`.

- **Render product explícito 960×540.** O anotador ligou em `/Render/OmniverseKit/HydraTextures/Replicator` (resolução conferida
  contra `sensors.camera.width/height`); `image_raw` e instâncias chegam **na mesma contagem** (2637 imagens, 2636 mensagens de instâncias
  em 150 s); o carimbo da instância é idêntico em ns ao da imagem em 2608/2636 e a 1 ns nos outros 28; o `/clock` = carimbo da imagem (≤ 1 µs) em 2636/2637.
- **Caixa sobre os pixels (inspeção visual dos overlays, 3 dos 16 PNGs em `runs/c02_smoke_gt/overlay/`):** as caixas vermelhas (vítima)
  e azuis (pedestre) cobrem os alvos; a cruz magenta é a projeção independente (pose do PX4 + GT + modelo da câmera).
- **Erro do centro (caixa publicada − projeção independente), mediana em px, por base de tempo da pose:**

| Pose do MAVROS | pedestre (n) | pedestre, melhor deslocamento temporal | vítima (n) | Δt pose-imagem |
| --- | ---: | ---: | ---: | --- |
| `use_sim_time:=true` (carimbo em simulação), giro 150 s | **12,5 px** (807; p90 28,0; drone parado 11,8 px, n = 618) | **10,2 px** a −0,4 s | 26,9 px (945; p90 41,1) | mediana 0,000 s, p90 0,000, máx 0,096 s (`origem`) |
| `use_sim_time:=false` (parede), giro 190 s | 16,4 px (808; p90 38,4; parado 15,7 px) | **15,8 px** a −0,1 s | 29,4 px (946; p90 41,3) | `recepcao`: mediana 0,011 s, p90 0,025, máx 0,063 (informativa) |
| `use_sim_time:=false` (parede), giro 330 s | 26,2 px (790; p90 38,7) | 23,9 px a +0,3 s | 24,9 px (810; p90 51,5) | `recepcao`: mediana 0,012 s, p90 0,028, máx 0,145; 34 quadros sem pose |

  A curva do erro contra o deslocamento temporal é plana (10,2–12,5 px em sim; 15,8–19,9 px em parede): o resíduo é **geométrico**, não de
  tempo. 10–12 px a 26 m equivalem a ≈ 0,35 m no mundo (≈ meia largura de um pedestre). O erro da **vítima** (≈ 27 px ≈ 0,85 m a 26 m,
  viés `du` ≈ +23 px contra −1 px do pedestre) é maior e **de sinal diferente**: compatível com o ponto do GT da vítima não ser o centro do
  corpo visível (o corpo deitado tem ≈ 1,7 m); **não investigado**. O viés de `du` também depende do yaw da pose (de −19 a +34 px
  entre as faixas de 45° do giro), o que indica erro de yaw/montagem da câmera na pose do PX4, não do anotador; o verificador passou a
  gravar o **erro relativo pedestre − vítima no mesmo quadro** (a mesma pose nos dois, o erro de pose sai da diferença) para
  separar as duas causas no próximo smoke.
- **Alvos em movimento.** `/people/poses` 1,17 Hz de parede (passo mediano 0,48 s de simulação), 10 pedestres distintos, deslocamentos máximos de 10,6 a
  24,3 m no giro; classes vistas: `vitima` 966 e `pedestre` 1451 detecções em 945 quadros, **339 quadros com as duas classes juntas**.
- **Sem PX4** (drone parado no spawn; `sem_px4_check.json`): 459 quadros com instâncias em 30 s, nenhuma detecção no campo de visão da
  decolagem (o campo não tem alvo): o verificador reprova por exigir as duas classes, como esperado; serve só à conferência dos carimbos.
- **Cobertura `gt_por_frame` das missões gravadas** (agente `varredura_fixa`, gravador novo por missão):

| run | anotador | analisados | casados | expirados | perdidos | reinícios | classe da confirmação |
| --- | --- | ---: | ---: | ---: | ---: | ---: | --- |
| 001, 002 (MAVROS parede) | ligado | 6 / 6 | 6 / 6 | 0 | 0 | 0 | por instância (IoU 0,87–0,91), `pedestre` = falso positivo |
| 003, 004 (MAVROS parede) | desligado | 2 / 1 | 0 | 2 / 1 | 0 | 0 | `nao_verificavel` (`sem_gt_por_frame` → projeção → `pose_nao_associada`) |
| 005, 006 (MAVROS sim) | ligado | 2 / 3 | 2 / 3 | 0 | 0 | 0 | por instância (IoU 0,91–0,93), `pedestre` = falso positivo |

  100 % dos quadros analisados com o anotador ligado casaram (11/11); com ele desligado (c01) 100 % expiram, como projetado. As runs 003 e
  004 mostram o problema da #106 em manifest real: sem GT por quadro, a projeção cai em `nao_verificavel` porque a pose está em parede.

### Base de tempo da pose: `use_sim_time` no MAVROS (#106)

**Conclusão: VIÁVEL** (opção (a) da #106). Com `MAVROS_USE_SIM_TIME=true` a pose entra na mesma base do quadro e o fallback por projeção deixa
de ser sempre `nao_verificavel`; nada se degradou no MAVROS/PX4 nas duas sessões voadas em `true` (`pc2` e `sm`).

**Cuidado de implementação.** O `px4.launch` do pacote `mavros` **não tem** o argumento `use_sim_time`: `ros2 launch mavros px4.launch use_sim_time:=true` é
ignorado em silêncio e o nó sobe com `false` (verificado com `ros2 param get` no smoke; ver o comentário do launch). `config/mavros_px4.launch`
repassa o parâmetro ao `<node>` e `scripts/run_mavros_px4.sh` o usa; `ros2 param get /mavros/mavros use_sim_time` → `True` confere. Padrão
continua `false` (`MAVROS_USE_SIM_TIME=true ./scripts/v2_start_mavros.sh` liga); **a campanha c02 deve exportá-lo**. Os demais nós do projeto
seguem em `use_sim_time:=false` (ver `scripts/lib/env.sh`).

| Medida | `false` (parede) | `true` (simulação) |
| --- | --- | --- |
| Base do carimbo da pose (`mavros_base`) | `parede` em 2760/2760 e 4529/4529 | `simulacao` em 2528/2528 |
| Δt pose − imagem | só por recepção: mediana 0,011–0,012 s (n = 2846, 4718) | **mediana 0,000 s, p90 0,000, máx 0,096 s; 2637/2637 dentro de 0,1 s** |
| `associacao=origem` (regra do agente, `associar_pose_ao_quadro`) | **0/2877 e 0/4752** (0 %; `base temporal distinta`) | **2634/2637 = 99,89 %** (3 sem pose anterior ao 1º quadro) |
| `associacao` nos manifests de missão | `indisponivel` em 4/4 (runs 001–004) | `origem` em 2/2 (runs 005 e 006; `pose_dt_s` 0,004 e 0,008 s) |
| Conjunto de postura (651 caixas, pose 6-DoF) | — | `associacao=origem`, `base_origem=simulacao` em 651/651 |
| Último carimbo da pose − `/clock` | — | −0,032 s |
| Taxa da pose (pose/imagem) | 14,5 Hz / 15,1 Hz = 0,96 | 16,9 Hz / 17,6 Hz = 0,96 (igual: o `/clock` não altera o fluxo) |

Estabilidade (logs do MAVROS e do PX4 SITL de cada sessão, copiados para `runs/c02_smoke_gt/logs/{mavros,px4sitl}_*.out`):

| Sessão | `use_sim_time` | `HEARTBEAT` | timeouts / perdas | `TM: Time jump` | PX4: armar → decolar → pousar → desarmar por pouso | falhas de failsafe |
| --- | --- | --- | --- | --- | --- | --- |
| `pa` (≈ 14 min) | false | ok | 0 | 16 | 4 → 4 → 4 → 3 (a 4ª interrompida ao derrubar a sessão) | 0 |
| `pb` (≈ 7 min) | false | ok | 0 | 8 | 4 → 4 → 4 → 4 | 0 |
| `pd` (≈ 5 min) | false | ok | 0 | 5 | 2 → 2 → 2 → 2 (2 `poll timeout` do lockstep) | 0 |
| `pc2` (≈ 19 min) | **true** | ok | 0 | 23 | 3 → 3 → 3 → 3 (PX4 `pc`) | 0 |
| `sm` (≈ 14 min) | **true** | ok | 0 | 0 | 4 → 4 → 4 → 4 | 0 |

`TM: Time jump detected` é a ressincronização de relógio do MAVROS com o FCU: 1,1/min com `false` e 0,7/min com `true` (23 em ≈ 33 min), sem
relação com a base. Em `true` voaram: 3 ciclos na sessão `pc2` (giro a 6 m do check e coleta de postura) e, na `sm`, 2 missões `varredura_fixa` pelo agente (decolar,
varrer a 3 e 6 m, `land`, `complete_task`; `armed:false` ao fim de cada uma), 1 voo de giro a 3 m e 1 missão híbrida (decolar 5 m, `goto_relative`,
`safe_abort` → AUTO.RTL aceito e pouso; **sem gravador**, ver o relatório): armar, OFFBOARD, decolar e pousar funcionaram em todos. Ressalvas:
(i) logo depois do `HEARTBEAT` o `/mavros/state` ainda mostrou `connected: false` no `/clock` 16 s e `true` no 35 s (≈ 45 s de parede a 0,4×) com `true`
(sem medida equivalente com `false`); os scripts já esperam `armed:false` antes de cada missão e isso é coberto; (ii) a razão sim/parede **não** foi isolada (a sessão `sm`
rodou a 0,395× contra 0,45× antes, já nos primeiros 120 s, antes das missões: deriva da máquina, não do MAVROS); (iii) não houve missão
com VLM hospedado gravada em `true` (só a híbrida acidental, sem gravador), então o Δt e a taxa de `origem` de uma missão híbrida
completa ficam para o lote de fumaça da c02.

### Precedência do ambiente da campanha (#118)

O tratamento de cada run vem do **ambiente do processo** (`PERCEPTION_MODE`, `YOLO_*`, `YOLO_CONFIRM_VLM`, `MAVROS_USE_SIM_TIME`), e o gravador só o **registra**
(`config.perception_mode`, `config.detector`, `config.yolo_confirm_vlm`; `condicao` é o rótulo passado ao gravador). A ordem de precedência é
**export do driver > `runs/<campanha>/ambiente.env` > `.env`**: o driver (`scripts/win/campanha.sh`) exporta ao WSL, comando a comando, as chaves do `ambiente.env` e `PERCEPTION_MODE` por condição,
e `v2_load_dotenv` (`scripts/lib/env.sh`) **nunca sobrescreve variável já exportada** (inclusive exportada vazia: `YOLO_TILING=` é "quadro inteiro", não "ausente"); o `.env` só preenche o que falta
(segredos do VLM, caminhos). Sem `ambiente.env` (c01, uso interativo) nada é exportado pelo driver e o `.env` vale como sempre. Detalhe da c02: `docs/reproducao_c02.md` ("Precedência do ambiente").

O validador não confia no rótulo: `agregar_runs.py --validar` reprova manifest cuja `condicao` não bate com `config.perception_mode` (`hibrido→hybrid`, `yolo_only→yolo_only`, `vlm_only→vlm_only`,
`varredura_fixa→yolo_only`), e `--protocolo c02` (ou `config.perfil_cenario == "c02"`) reprova `config.detector.tiling` ≠ `null`, híbrido com `config.yolo_confirm_vlm` ≠ `true` e, só com a opção explícita,
o que não é verificável (perfil, modo ou detector ausentes). Confirmação com caixa e `associacao` ≠ `origem` é **aviso forte** (não invalida): com `MAVROS_USE_SIM_TIME=true` a pose casa na origem.

### Continuidade do `/clock` entre missões do mesmo boot (#112)

Seis missões em três boots do Isaac (001+002, 003+004 e 005+006: um boot por par): `config.clock.regressoes = 0` e
`clock.problema = ''` em **6/6**, `anomalias.recuo_clock = []` em 6/6, `deteccao.gt_por_frame.reinicios = 0` em 6/6. O `/clock` é
contínuo entre as missões do mesmo boot (carimbos do GT: 001 termina em 346,1 s de simulação e 002 começa em 386,2 s; 005 termina em 63,8 s e
006 começa em 97,0 s), sem recuo: **não houve recuo para exercitar `recuo_clock`**. `reinicios = 0` é o esperado porque `scripts/win/campanha.sh` e
`missao.sh` relançam o gravador por missão (a garantia de código da #112 só aparece num gravador reutilizado; coberta por
`tests/test_epoca_pareamento_112.py`, não pelo smoke).

### `range_down` e a malha do terreno (épico #43, item A6)

O raio único para baixo **atravessa a malha quando o corpo do drone está encostado no solo** (z local < ≈ 0,15–0,2 m): em repouso e nos
últimos centímetros do pouso o sensor devolve **1,06 m** (e 1,07–1,14 m no primeiro segundo de decolagem, z < ≈ 0,1 m), não ≈ 0,1–0,2 m. No ar o sensor acompanha o
solo: a diferença `range − z` tem mediana 0,00–0,01 m por run (p5 de −0,24 a −0,02 m e p95 de +0,05 a +0,10 m; n = 1138 leituras acima de 2,5 m nas 4 missões 001–004) e
0 leituras não finitas em 2404. Voo `giro` a 3 m (`logs/voo_giro_pouso_simtime.out`, pouso em AUTO.LAND): `range/z` = 0,25/0,20 m a 4,5 s do
início do pouso e **1,12/0,01 m** a 4,8 s, depois 1,06 m constante até desarmar (8,1 s de simulação). **Não bloqueia pouso nem guarda de altura**:
(i) nenhum código consome `range_down` para decidir (a guarda de altura é `clamp(z, min_alt_m, max_alt_m)` do setpoint, `ros_tools.py`; o pouso
é do detector de pouso do PX4; `range_down` só é gravado e resumido em `seguranca.agl_min_m`); (ii) PX4 desarmou por pouso em 16 de 17 ciclos
dos logs (o 17º, em `pa`, foi interrompido ao derrubar a sessão), `setpoints_recusados = 0` e `setpoints_clampados = 0` nas 6 runs; (iii) o `agl_min_m` do manifest
ignora leituras < 0,3 m e a leitura espúria de 1,06 m não o afeta (0,30–0,40 m nas 6 runs). Se algum dia a guarda passar a usar `range_down`,
tratar leitura > `z` + 0,5 m com `z` < 0,3 m como solo (ou ignorar o sensor abaixo de 0,3 m).
