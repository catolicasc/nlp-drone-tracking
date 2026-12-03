Parecer de arquitetura — npl-drone-tracking `22b8219..1930cd5` (#53, #54, #55, #56; HEAD de revisão 1930cd5), 2026-12-03
Guard: ok (0 violações fora da allowlist; Windows `python -X utf8 tests/test_arquitetura.py` sem saída; WSL `pytest tests/test_arquitetura.py -q` 2 passed) | Allowlist: 13 entradas (issue #58)

Rodei também o guard com a `ALLOWLIST` vazia em 22b8219 e em 1930cd5 (cópia por `git archive`): 14 violações nos dois, nenhuma nova, mas duas funções já acima do limite **cresceram** (`main.py::_setup_ira_people` 121 → 125 linhas; `run_manifest.py::build_manifest` 272 → 276). A allowlist é por arquivo e não enxerga esse crescimento (achado 13).

| # | Severidade | Onde | Regra | Resumo |
| --- | --- | --- | --- | --- |
| 1 | bloqueante | `docs/gravacao_runs.md`:54-56, 70, 79, 226, 272, 290, 341; `.zcode/skills/experimentos/references/manifest-schema.md`:104; `agregar_runs.py`:83 | §2 (manifest, GT e percepção: fonte única = código + doc; campo novo = teste + doc + validador do agregador) | As 4 entregas mudam três contratos e não tocam nenhum doc: o limiar do `/clock` agora é `>=` e o doc diz `> 10 s`; há campo novo no manifest sem doc nem validador; o vocabulário de `erro_percepcao` ganhou 3 valores; o doc do GT descreve o comportamento anterior |
| 2 | importante | `ros_tools.py`:65, 310-311, 524, 700, 708 | §2 percepção, §4 "dois leitores…" | O "registro único" do frame convive com `_last_image` e `_image_recv_wall`; três caminhos ainda leem `_last_image` |
| 3 | importante | `ros_tools.py`:526, 531, 606, 614, 710, 717; `yolo_detector.py`:58 | §2 ("nenhum lado inventa campo; vocabulário em constantes") | `erro_percepcao` aparece como literal em 7 lugares, e o detector (outra camada) também escreve no vocabulário do contrato |
| 4 | importante | `tests/test_ground_truth.py`:521-523, 542-545 | §4 "Teste que só repete a implementação" | Dois testes fazem grep/AST no fonte de `main.py` e `v2_run_recorder.py` em vez de testar o efeito |
| 5 | importante | `ros_tools.py`:520 → 609 | §4 "Arredondar antes de validar" | `image_age_s` é arredondado a 2 casas e depois comparado com `_image_max_age_s` (a linha foi reescrita em #55 e manteve o `round`) |
| 6 | menor | `run_manifest.py`:476-478, 521 | §3 (função ≤ 120; vocabulário em constante) | `build_manifest` (allowlist #58) cresce com lógica nova inline e mais dois literais de vocabulário |
| 7 | menor | `scenario_people.py`:39-48 | §1 App Isaac — puro; §3 | `_gt_mod()` mexe em `sys.path` dentro do código de produção para servir aos testes (é a 3ª cópia do bootstrap) |
| 8 | menor | `main.py`:1030 | §3 nomes | `_tem_personagem` devolve `str | bool`: o nome promete um booleano e a função devolve um caminho |
| 9 | menor | `scripts/baseline_varredura.py`:101, 182, 273 | §3 configuração | O default 15.0 aparece duas vezes (argparse e `getattr`); `getattr(self, "_sem_assinante", False)` esconde a ordem de inicialização |
| 10 | menor | `scenario_people.py`:212-213, 241-243 | §4 "validar o valor final enviado" | x/y já são validados depois do arredondamento, mas `z` passa por `z_max` antes de arredondar; a docstring diz "arredonda ANTES de validar" (as mesmas palavras do cheiro vetado) |
| 11 | menor | `ground_truth.py`:43, 68-79; `scenario_people.py`:36 | §2 GT (fonte única), §3 nomes | `seed_pedestres_plano` usa `SEED_PADRAO_VITIMAS`; as duas funções de seed são idênticas; `GROUND_TRUTH_SCHEMA = 2` duplica `SCHEMA_GT` e não tem uso |
| 12 | menor | `main.py`:1063 | §4 "caminho … em código"; duplicação | `"/Isaac/People/Characters"` está como literal, e `sp.CHARACTERS_PREFIX` (`scenario_people.py`:50) já existe |
| 13 | informativa | `tests/test_arquitetura.py` (`ALLOWLIST`, `_violacao`) | §5 ("a lista só encolhe") | A chave `arquivo regra` não detecta que uma função da allowlist cresceu nem um R6 novo num arquivo já listado |
| 14 | informativa | `regras-arquitetura.md` §1 × `test_arquitetura.py` `APP_PURO` | §1 | A regra põe `clock.py` em "App Isaac" e o guard o trata como puro |
| 15 | informativa | `scripts/baseline_varredura.py`:97-112; `v2_vlm_agent_node.py`:85 | §4 `sleep` fixo; duplicação | A espera por condição é um laço local; um helper puro em `waits.py` serviria aos dois emissores de `/v2/status` |

### 1 · bloqueante — contratos mudaram no código e não no documento-fonte
- **Onde**
  - `docs/gravacao_runs.md`:226 ("pausa\n  > 10 s … run inválida") e :272 ("`/clock` congelado (> 10 s)"); `.zcode/skills/experimentos/references/manifest-schema.md`:104 ("> 10 s = `clock.problema=\"pausa_no_meio\"`"). O código diz outra coisa: `run_manifest.py`:250 e :255 usam `>= CLOCK_CONGELADO_S` (#55 C10).
  - `run_manifest.py`:521 cria `"t_primeira_deteccao_sim_motivo_nulo": ttd_sim_motivo`, com os valores `"frame_sem_t_sim"`/`"t0_sim_ausente"` (:478). O campo não está na tabela de `gravacao_runs.md`:290, nem em `manifest-schema.md`, nem em `agregar_runs.validar_aditivos` (:83).
  - `gravacao_runs.md`:341 lista só `erro_percepcao="imagem_desatualizada"`. O código passou a emitir também `sem_imagem`, `imagem_invalida` e `detector_indisponivel` (#55/#56 C12).
  - Ground truth: :54-56 ("Falha ao publicar a sessão … imprime `[ground_truth] ERRO`"), mas agora o boot aborta (`SessaoGtErro`, `SystemExit(2)`). :70 ("geometria composta (`UsdSkel.Root` ou `Mesh` descendente)"), mas agora só uma `Mesh` ativa conta (`first_active_mesh`). :79 ("lê a posição de cada instância `/World/Characters/pedestrians/pedestrians_<i>`"), mas agora lê o rig e o grupo pode ter sido renomeado. O campo novo `rig` em `pedestrians_spawn[]` (`scenario_people.py`:445) também não está documentado, e o doc não diz nada sobre o censo preservado no fallback, a semântica exata de `asset_exclude` com aborto por colisão nem `victims.seed: null`.
  - O campo opcional `sem_assinante_status` no `started` do baseline (`baseline_varredura.py`:182) também não aparece em doc nenhum.
- **Antes** Na regra, o contrato do manifest é `run_manifest.py` **+** `docs/gravacao_runs.md`, e `manifest-schema.md` é o que a skill `experimentos` consulta. Depois das 4 entregas, código e doc dizem limiares e vocabulários diferentes.
- **Depois** Um commit `docs(contratos)` por issue, ou um único commit que referencie #54/#55/#56:
  - corrigir os três "> 10 s" para "≥ 10 s (valor bruto, limite inclusivo)";
  - acrescentar a linha `resultado.t_primeira_deteccao_sim_motivo_nulo` (`null` | `frame_sem_t_sim` | `t0_sim_ausente`) em `gravacao_runs.md` e em `manifest-schema.md`;
  - em `agregar_runs.validar_aditivos`, criar `MOTIVOS_TTD_SIM_NULO` e validar o campo como os outros vocabulários (`RELOGIOS`);
  - listar o vocabulário de `erro_percepcao` em :341;
  - reescrever :54-56, :70, :79 e a nota do fallback (censo preservado, `rig`, `asset_exclude` exato + colisão, seed nula).
- **Por quê** A tabela de severidades trata contrato divergente como bloqueante. A c01 está congelada e o agregador e a seção Methodology leem os docs: com "> 10 s" no documento, uma run com pausa de exatamente 10 s seria descrita como válida no texto e marcada inválida pelo código.

### 2 · importante — o "registro único" do frame não é o único estado do frame
- **Onde**
  - `ros_tools.py`:65 (`_frame_reg`) e :310-311 (`self._last_image = msg` / `self._image_recv_wall = t_mono`, que continuam sendo gravados);
  - :524 (`_run_yolo_detection`), :700 (`_maybe_save_evidence`: `getattr(self, "_analyzed_image", None) or self._last_image`) e :708 (`_inspect_image`) ainda leem `_last_image`;
  - o helper de teste `registra_frame` (`tests/test_perception_mode.py`:35-45) precisa manter as três cópias em sincronia.
- **Antes** O callback mantém o `FrameRegistro` novo **e** os dois atributos antigos. Qualquer leitor novo pode pegar o caminho antigo e voltar a misturar frames, que é exatamente o defeito que a #55 C5 corrigiu.
- **Depois** Ficar com um único atributo:
  - `@property def _last_image(self) -> Image | None: return self._frame_reg.image if self._frame_reg else None`;
  - remover `_image_recv_wall`, ou transformá-lo em property derivada de `self._frame_reg.t_mono`;
  - no callback, gravar só `self._frame_reg = FrameRegistro(...)`;
  - `registra_frame` passa a escrever apenas `t._frame_reg`.
- **Por quê** §2 (percepção: os carimbos `frame_t_*` vêm do frame) e §4 (duas fontes do mesmo dado acabam divergindo em silêncio).

### 3 · importante — vocabulário de `erro_percepcao` sem fonte única, com um escritor numa camada estranha ao contrato
- **Onde**
  - `ros_tools.py`:526 e :710 (`"erro_percepcao": "sem_imagem"`), :531 (`"detector_indisponivel"`), :606 (`erro_percepcao="sem_imagem"`), :614 (`"imagem_desatualizada"`), :717 (`"imagem_invalida"`);
  - `yolo_detector.py`:58 (`"erro_percepcao": "imagem_invalida"`).
- **Antes** São literais espalhados. O detector, que pela tabela do §1 é a camada "Detector" e não o escritor do contrato (`ros_tools.py`), também produz um valor do vocabulário. Os testes conferem os mesmos literais e não um conjunto.
- **Depois**
  - Criar em `tool_defs.py` (núcleo, que `ros_tools` já importa) `ERRO_SEM_IMAGEM`, `ERRO_IMAGEM_INVALIDA`, `ERRO_IMAGEM_DESATUALIZADA`, `ERRO_DETECTOR_INDISPONIVEL` e `ERROS_PERCEPCAO = frozenset({...})`.
  - No detector, lançar `class ImagemInvalida(ValueError)`, irmã de `DetectorIndisponivel`, em vez de montar o dicionário; `ros_tools._run_yolo_detection` faz o mapeamento exceção → constante.
  - Em `test_perception_mode.py`, verificar `r["erro_percepcao"] in ERROS_PERCEPCAO` e cobrir cada constante.
- **Por quê** Pelo §2 o vocabulário vive em constantes do módulo-fonte e os dois lados importam ou testam contra ele. Com literais, um erro de digitação gera um valor novo sem que nada perceba.

### 4 · importante — testes que inspecionam o fonte em vez de medir o efeito
- **Onde** `tests/test_ground_truth.py`:521-523 (`assert "publicar_sessao_obrigatoria" in src and "except _gt.SessaoGtErro" in src and "raise SystemExit(2)" in src`) e :542-545 (AST de `_caminho_sessao`: `"_gt_explicito" not in ast.unparse(metodo)`).
- **Antes** Os dois testes travam a grafia do código e não o comportamento. Um rename ou uma extração de função quebra o teste sem que nada tenha mudado, e um comportamento errado com a mesma grafia passa.
- **Depois**
  - (a) Recorder: extrair `ground_truth.caminho_sessao_ativa(env_dir, cfg_dir, root) -> Path` (ou documentar que `caminho_sessao` é essa função) e fazer `_caminho_sessao` só chamá-la. O teste de efeito já existe (:526, par antigo ao lado do `ground_truth` explícito), então :542-545 pode sair.
  - (b) `main.py`: o comportamento já é coberto por `test_falha_ao_publicar_ou_remover_o_marcador_aborta_o_boot`. Se o pesquisador quiser manter a amarra estrutural "o app usa a variante fatal", ela vira a regra R8 de `tests/test_arquitetura.py` (AST: `main.py` não chama `publicar_sessao_ou_invalidar`), com a issue, e não fica disfarçada de teste funcional.
- **Por quê** É o cheiro "Teste que só repete a implementação" (§4).

### 5 · importante — idade do frame arredondada antes de ser comparada com o limite
- **Onde** `ros_tools.py`:520 (`"image_age_s": round(time.monotonic() - reg.t_mono, 2)`) e :609 (`if … idade > self._image_max_age_s:`).
- **Antes** O valor comparado com o limite é o arredondado (2,004 s passa como 2,00). O `round` já existia, mas a #55 reescreveu esta linha e o manteve.
- **Depois** No registro, `"image_age_s_bruto": time.monotonic() - reg.t_mono`; a comparação de :609 usa o bruto, e só o campo que vai para o contrato/log (`image_age_s=round(idade, 2)` em :614) é arredondado.
- **Por quê** É o cheiro "Arredondar antes de validar" (§4, vide #54 item 7), o mesmo defeito que esta rodada corrigiu no `/clock` (`run_recorder_core.py`:225-227).

### 6 · menor — `build_manifest` cresce com lógica e vocabulário inline
- **Onde** `run_manifest.py`:476-478 (`ttd_sim_motivo = "frame_sem_t_sim" if not isinstance(primeira.get("t_sim"), (int, float)) else "t0_sim_ausente"`) e :521. A função tinha 272 linhas e agora tem 276, e está na allowlist pela #58.
- **Depois** Criar `def motivo_ttd_sim_nulo(primeira: dict | None, usa_sim: bool, t_sim_det: float | None) -> str | None` no nível do módulo, com as constantes `MOTIVO_FRAME_SEM_T_SIM`/`MOTIVO_T0_SIM_AUSENTE`, que o agregador também passa a usar (achado 1).
- **Por quê** §3: função grande se resolve extraindo etapas com nome, e a #58 só fecha se a função encolher.

### 7 · menor — `sys.path` alterado dentro do módulo puro do app
- **Onde** `scenario_people.py`:39-48 (`except ImportError: … sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "ros2_ws" / "src" / "v2_vlm_drone"))`).
- **Antes** É andaime de teste dentro do código de produção, e é a 3ª cópia do bootstrap (as outras estão em `main.py`:52-54 e `tests/test_ground_truth.py`:172). O módulo também fica preso à profundidade do repositório (`parents[3]`).
- **Depois** Pôr o bootstrap de caminhos em `tests/conftest.py`, uma única vez para `apps/isaac_app/standalone` e `ros2_ws/src/v2_vlm_drone`, e trocar `_gt_mod()` por `from v2_vlm_drone import ground_truth as _gt` no topo de `scenario_people.py`. O contrato é permitido pelo §1, e `main.py` já prepara o caminho antes do `import scenario_people` (:54 < :121).
- **Por quê** §1 (o app puro importa contratos, não monta o ambiente) e §3 (uma configuração em um lugar só).

### 8 · menor — nome que promete booleano e devolve caminho
- **Onde** `main.py`:1030 (`def _tem_personagem(caminho: str) -> str | bool:`) e `census_pedestrians(…, tem_personagem: Callable[[str], Any])`.
- **Depois** Renomear para `_rig_do_personagem(caminho) -> str | None` e mudar a assinatura do censo para `rig_de: Callable[[str], str | None]`, eliminando o ramo `isinstance(rig, str)` de `scenario_people.census_pedestrians`.
- **Por quê** §3 (nomes que mentem; um tipo de retorno misto empurra a checagem de tipo para quem chama).

### 9 · menor — default duplicado e `getattr` defensivo no baseline
- **Onde** `baseline_varredura.py`:101 (`float(getattr(self._a, "espera_assinante_s", 15.0))`), :182 (`getattr(self, "_sem_assinante", False)`) e :273 (`default=15.0`).
- **Depois** Ler `self._a.espera_assinante_s` direto (o argparse garante o atributo) e inicializar `_sem_assinante` antes de qualquer caminho que publique `started`, sem `getattr`. Se os testes constroem o nó sem argparse, o default fica numa constante `ESPERA_ASSINANTE_S = 15.0` usada pelos dois lados.
- **Por quê** §3 (configuração num só lugar; `getattr` com default disfarça erro de inicialização).

### 10 · menor — `z` validado antes do arredondamento; docstring com a frase do cheiro
- **Onde** `scenario_people.py`:241 (`if hm is not None and z_max is not None and z > z_max:`) e :243 (`ZonePoint(x, y, round(z, decimals) …)`). A docstring em :212-213 diz "arredonda x/y (e z) ANTES de validar".
- **Depois** Calcular `z = round(terrain_z(...), decimals)` quando `decimals` existe, antes das checagens de `z`, e reescrever a docstring como "valida o ponto já arredondado (o mesmo que vai ao IRA)".
- **Por quê** §4 ("validar o valor final enviado"). O efeito numérico está fora do escopo deste parecer; o ponto aqui é manter uma única forma de validar.

### 11 · menor — seeds e esquema do GT: nome e constante duplicada
- **Onde**
  - `ground_truth.py`:75-79: `seed_pedestres_plano` devolve `SEED_PADRAO_VITIMAS`, e as funções de :68 e :75 diferem só no dicionário de entrada;
  - `scenario_people.py`:36: `GROUND_TRUTH_SCHEMA = 2`, sem uso no repositório, duplica `ground_truth.SCHEMA_GT` (:42).
- **Depois** Criar `SEED_PADRAO_PLANO = 7` (com `SEED_PADRAO_VITIMAS = SEED_PADRAO_PLANO`, por compatibilidade) e um `_seed_ou_padrao(cfg)` privado chamado pelas duas funções públicas. Apagar `GROUND_TRUTH_SCHEMA` de `scenario_people.py`.
- **Por quê** §2 (GT com fonte única) e §3 (nomes de domínio corretos).

### 12 · menor — prefixo do catálogo em literal
- **Onde** `main.py`:1063 (`raiz = f"{get_assets_root_path()}/Isaac/People/Characters"`). Já existe `scenario_people.py`:50 `CHARACTERS_PREFIX = "People/Characters/"`.
- **Depois** Usar `raiz = f"{get_assets_root_path()}/Isaac/{sp.CHARACTERS_PREFIX.rstrip('/')}"`.
- **Por quê** §4 (caminho em código) e duplicação.

### 13 · informativa — a granularidade da allowlist esconde crescimento
- **Onde** `tests/test_arquitetura.py`, em `_violacao`, com chave `f"{_rel(p)} {regra}"`.
- **Depois** Chavear R5 por `arquivo regra símbolo` e guardar o tamanho aprovado (ex.: `"…/run_manifest.py R5 build_manifest": ("#58", 272)`), falhando quando a função passar desse teto. Para R6, chavear por `arquivo regra função`. Mudança de regra = mesmo commit em `regras-arquitetura.md` §5, com issue.
- **Por quê** §5 ("a lista só encolhe"). Hoje um arquivo na allowlist aceita qualquer número de violações novas da mesma regra.

### 14 · informativa — `clock.py` classificado de dois jeitos
- **Onde** Em `regras-arquitetura.md` §1, `clock.py` está na linha "App Isaac" (pode `rclpy`/Isaac); o guard o coloca em `APP_PURO`.
- **Depois** Alinhar os dois no próximo commit de regra.

### 15 · informativa — espera por condição como helper do núcleo
- **Onde** `baseline_varredura.py`:97-112 (laço com `get_subscription_count` e `dormir(0.1)`). O agente publica `ready` direto (`v2_vlm_agent_node.py`:85).
- **Depois** Criar `waits.esperar_condicao(pred: Callable[[], bool], limite_s: float, *, sleep, mono, passo_s=0.1) -> bool` (puro, com teste) e usá-lo no baseline e, se o protocolo pedir, no agente. Os dois emissores de `/v2/status` ficam com a mesma política.

Dívida que esta entrega paga:
- arredondar antes de validar, no `/clock` (`run_recorder_core.py`:225-227: valores brutos; `run_manifest.py`:250/255: limite inclusivo sobre o bruto) e no plano de pedestres (x/y validados já arredondados);
- resolução de seeds de vítimas e pedestres numa fonte única (`ground_truth.seed_vitimas`/`seed_pedestres_plano`), usada pelo planejador e pelo GT;
- a regra de composição da vítima saiu do app para o módulo puro (`scenario_people.first_active_mesh`/`read_prim`, com o `pxr` importado localmente e motivo declarado), testável sem Isaac, inclusive com OpenUSD em memória;
- a semântica de `asset_exclude` virou funções puras testadas (`exact_excludes`, `needle_collisions`);
- o recorder resolve a sessão por um caminho só (o canônico);
- o `FrameRegistro` imutável entrou no núcleo (`frame_pose.py`:17);
- o baseline espera uma condição observável (`get_subscription_count`) em vez de correr contra o recorder (#53, §4 "sleep fixo");
- a exceção tipada `DetectorIndisponivel` substitui o `RuntimeError` genérico.

Dívida que esta entrega cria:
- docs/contratos divergentes do código (achado 1) → issue nova "docs(contratos): sincronizar gravacao_runs.md, manifest-schema.md e agregador com #54/#55/#56";
- estado do frame duplicado (2) e vocabulário `erro_percepcao` sem constantes (3) → issue nova "refactor(percepcao): frame e erro_percepcao com fonte única";
- testes por inspeção de fonte (4) → mesma issue de (1), ou R8 no guard;
- `image_age_s` arredondado antes do limite (5) → issue nova pequena;
- menores 6-12 → anexar à #58 (6, 8, 10, 12) e a uma issue de higiene do GT (7, 9, 11).

Fora do escopo (funcional, para o Codex/`revisar-codigo`, se o pesquisador quiser):
- se o desvio de até +0,005 m em `z` contra `z_max` (achado 10) importa na c01;
- se o `ready` do agente sem espera por assinante gera runs órfãs como gerava no baseline;
- se `"frame_t_sim" in item` (presença × nulo) cobre todos os registros legados em `runs/`.

Veredito: reprovado (achado 1). Os demais achados não reprovam sozinhos: com o achado 1 resolvido, o veredito passa a "aprovado com dívida registrada" (2, 3, 4 e 5 com issue).

Para o orquestrador: abrir uma sub-issue bloqueante "docs(contratos) #54/#55/#56" (achado 1 + item 4a) para um executor Sonnet, só docs e `agregar_runs.validar_aditivos` com teste; uma sub-issue importante "percepção com fonte única" (achados 2, 3 e 5) para um executor Sonnet; anexar 6-12 à #58 e propor, em issue de regra, a allowlist por símbolo (13).
