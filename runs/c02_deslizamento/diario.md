# Diário — c02_deslizamento

Protocolo: `protocolo.md` (**congelado em 2026-12-04**, commit `e7515c6`; cabeçalho marcado em `21fcf85`). Driver: `lancar.sh` → `scripts/win/campanha.sh c02_deslizamento --seeds "<seeds>" --retomar`;
ambiente (detector, `MAVROS_USE_SIM_TIME`, perfil, piso do YOLO, teto de parede): `ambiente.env`. Comando exato e versões: `docs/reproducao_c02.md`.
Toda re-execução, falha de infraestrutura e intervenção manual entra aqui com data, run e ação.

| data | run | evento | ação |
| --- | --- | --- | --- |
| 2026-12-04 (antes do lote) | — | antes do lote: conferido que o `.env` fixa `YOLO_MODEL=yolov8n.pt` e que `v2_load_dotenv` o relia **depois** do que o driver exporta, o que teria rodado a c02 com o detector da c01 sem erro algum (o manifest teria registrado `yolov8n.pt`). Nenhuma run foi gravada assim | `v2_load_dotenv` passou a deixar o export do chamador prevalecer para `YOLO_MODEL/IMGSZ/CONF/DEVICE/TILING` (`e7515c6`; teste em `tests/test_campanha_ambiente.py`); o `.env` não foi editado |
| 2026-12-04 02:07 | — | **lote de fumaça disparado**: `bash runs/c02_deslizamento/lancar.sh "1"` (seed 1 × 4 condições), tracking `21fcf85`, `build_ros.sh` antes (nada a recompilar), nenhum processo vivo antes (`tasklist`, `pgrep`); driver em `driver_seeds_1.out`, log em `campanha.log`. Ordem da seed 1: `varredura_fixa`, `hibrido`, `vlm_only`, `yolo_only` | aguardar |
| 2026-12-04 02:09 | run_001_1 (`varredura_fixa`) | válida; confirmação 26,5 s de parede / 15,2 s de simulação (`t_primeira_deteccao_s` 15,23); caixa sobre **pedestre** (`pedestrians_3`, IoU 0,919) → **falso positivo** (política (a) confirma qualquer pessoa); `associacao=origem`, Δt 0 s; `gt_por_frame` 1/1 casado; sim/parede 0,569 | — |
| 2026-12-04 02:11 | run_002_1 (`hibrido`) | válida, **sucesso**: passo 5, TTD 16,99 s de simulação, caixa do YOLO sobre `victim_2` (IoU 0,953, classe `vitima`, `criterio_classe=instancia`); 7 chamadas ao Gemini (5 planejamento, 2 visão), 1 abstenção; `origem`, Δt 0 s; `gt_por_frame` 5/5; sim/parede 0,566 | — |
| 2026-12-04 02:14 | run_003_1 (`vlm_only`) | válida, **sem sucesso**: `termino=land_seguranca` aos 82,7 s de simulação (140,4 s de parede), 4 passos, 28 chamadas (4 planejamento, 24 visão), **20 abstenções**, nenhuma confirmação (`detector: null`, esperado sem YOLO); `gt_por_frame` 24/24; sim/parede 0,589 | — |
| 2026-12-04 02:16 | run_004_1 (`yolo_only`) | válida; confirmação a 13,25 s de simulação, caixa sobre **pedestre** (`pedestrians_0`, IoU 0,943) → **falso positivo**; `origem`, Δt 0,004 s; `gt_por_frame` 2/2; 5 chamadas de planejamento, 0 de visão; sim/parede 0,576 | — |
| 2026-12-04 02:16 | — | fim do lote (≈ 9 min, ≈ 2 min por missão com o boot); `agregar_runs.py runs/c02_deslizamento --validar`: **4 execuções válidas, 0 problemas**; Isaac/PX4/MAVROS/agente/gravador derrubados pelo driver (conferido: nenhum `kit.exe`, `px4`, `mavros`, `v2_*`); `config/sim.yaml` restaurado (`git diff` vazio) | conferência dos manifests abaixo |

## Conferência dos 4 manifests (lote de fumaça, seed 1)

| Item | `varredura_fixa` 001 | `hibrido` 002 | `vlm_only` 003 | `yolo_only` 004 |
| --- | --- | --- | --- | --- |
| `valida` / `reinicios` / `anomalias.recuo_clock` | true / 0 / `[]` | true / 0 / `[]` | true / 0 / `[]` | true / 0 / `[]` |
| `config.detector.sha256` | `2331d7a2…0a5b` | `2331d7a2…0a5b` | `null` (sem detector) | `2331d7a2…0a5b` |
| `config.detector` `imgsz` / `conf` / `device` / tiling | 960 / 0,5 / cpu / — | 960 / 0,5 / cpu / — | — | 960 / 0,5 / cpu / — |
| `config.yolo_conf` / `yolo_conf_min` / `yolo_model` | 0,5 / 0,5 / `models/c02_yolov8s_person.pt` | idem | idem | idem |
| `config.amostragem.politica_postura_sem_vlm` | `qualquer_pessoa` | `qualquer_pessoa` | `qualquer_pessoa` | `qualquer_pessoa` |
| `config.perfil_cenario` / raio / vítimas | c02 / 40 m / 5 | idem | idem | idem |
| confirmação: `classe` / `classe_instancia` / IoU | falso_positivo / pedestre / 0,919 | verdadeira / vitima / 0,953 | — | falso_positivo / pedestre / 0,943 |
| `associacao` / `base_origem` / `pose_dt_s` | origem / simulacao / 0,0 | origem / simulacao / 0,0 | — | origem / simulacao / 0,0039 |
| `gt_por_frame` (analisados / casados / expirados / perdidos) | 1 / 1 / 0 / 0 | 5 / 5 / 0 / 0 | 24 / 24 / 0 / 0 | 2 / 2 / 0 / 0 |
| `resultado.criterio` | por instância (IoU ≥ 0,5) | por instância (IoU ≥ 0,5) | por instância ou projeção do pé (fallback declarado; sem confirmação) | por instância (IoU ≥ 0,5) |
| `config.sim_rate` / `config.clock.regressoes` | 0,569 / 0 | 0,566 / 0 | 0,589 / 0 | 0,576 / 0 |
| chamadas ao VLM (planejamento / visão) | 0 | 7 (5 / 2) | 28 (4 / 24) | 5 (5 / 0) |

Nenhuma divergência: nenhum item exigiu corrigir e repetir o lote. Observações (não são divergências do protocolo):

- n = 1 por condição: **não é resultado**, só conferência de pipeline. Que `varredura_fixa` e `yolo_only` confirmem pedestres (falso positivo) é o comportamento esperado da política (a); `vlm_only` terminou por `land_seguranca` com 20 abstenções.
- `resultado.resumo_agente` da `varredura_fixa` ainda diz "postura pela razão largura/altura" (texto do `complete_task` em `scripts/baseline_varredura.py:265`); a política efetiva está certa (`config.amostragem`) e o texto não entra em nenhuma métrica. Não alterado, para não mudar o código depois do lote.
- A confirmação do `yolo_only` ocorreu num quadro de `frame_t_sim` 268 s, enquanto `t_primeira_deteccao_s` é 13,25 s: são relógios diferentes (`frame_t_sim` é o carimbo absoluto do `/clock` do Isaac desde o boot, que acumula as missões anteriores do mesmo boot e a decolagem; `t_primeira_deteccao_s` conta desde o início da missão); sem recuo nem reinício.
- O lote de fumaça conta como o **bloco da seed 1** da campanha (protocolo §4): `lancar.sh` com `--retomar` não o repete. Se o pesquisador preferir descartá-lo, apagar os diretórios `run_001_1`…`run_004_1` inteiros (nunca o manifest) antes de disparar a campanha.
- Evidências dos 3 quadros confirmados (PNG + JSON) em `evidencias_fumaca/`; o `isaac_seed1.log` fica na máquina (`*.log` é ignorado).


## Seeds 2–12 (2026-12-04 03:34–04:46) e a reclassificação das runs de HTTP 429 (#123)

O lote das seeds 2–12 gravou **47 runs** (a seed 8 ficou com 3 condições). De `run_016_4` (seed 4, 03:55) em diante, **23 missões dos braços com agente** (`hibrido` 8, `vlm_only` 8, `yolo_only` 7) terminaram em `event=error`
com `VLM HTTP 429 … (pool esgotado apos 2 tentativa(s); quarentena: ['fallback_0:0', 'primary:0'])`, `vlm.erros={'http_429': 2}`, `erro_tipo` ausente, `termino=erro`, `passos` 1–3, e entraram como `valida=true` (o validador `--protocolo c02` aceitava: 47 válidas).
**Causa:** o cliente só levantava `VlmIndisponivelError` (caminho infra da #62: `safe_abort` + `erro_tipo=infra_vlm` + `valida=false`) para 5xx/timeout/conexão; o esgotamento do pool por 429 subia como `VlmClientError` comum e o agente o gravava como `event=error` sem `erro_tipo`
(e sem `safe_abort`: o drone ficava armado no ar). A cota diária (`gemini-2.5-flash`) acabou na seed 4 e o fallback (`gpt-5-mini`, OpenAI) também respondeu 429; o pool do primário tinha **1 chave** (`LVLM_API_KEYS_EXTRA=""` no `.env`) e o do fallback, 1.

| data | run | evento | ação |
| --- | --- | --- | --- |
| 2026-12-04 (pós-lote) | 23 runs (tabela abaixo) | `termino=erro`, 429 com o pool esgotado, gravadas `valida=true` | **reclassificadas por reconstrução** (`scripts/reconstruir_manifest.py runs/c02_deslizamento/run_*`, código da #123; nenhum manifest editado à mão; o anterior de cada run está em `manifest.anterior.json`): `valida=false`, `infra: vlm indisponivel (http_429)`; as 24 restantes ficam iguais campo a campo, exceto `config.reconstrucao` (a reconstrução leu o `sim.yaml` de cada seed em `logs/sim_seed<S>.yaml`, conferido por sha256; sem ele o bloco `config.projecao_alvo` das válidas mudaria) |
| 2026-12-04 (pós-lote) | — | `agregar_runs.py runs/c02_deslizamento --validar --protocolo c02` | antes da reconstrução, com o validador novo: **23 problemas** (`termino=erro` com `valida=true`); depois: **24 válidas, 23 inválidas por infra (grupo "re-executar"), 0 problemas** |

| run | seed | condição | passos | chamadas VLM | `vlm.erros` | `valida` antes → depois | `motivo_invalida` (depois) |
| --- | --- | --- | --- | --- | --- | --- | --- |
| `run_016_4` | 4 | `yolo_only` | 3 | 4 | `{"http_429": 2}` | `true` → `false` | `infra: vlm indisponivel (http_429)` |
| `run_017_5` | 5 | `hibrido` | 3 | 4 | `{"http_429": 2}` | `true` → `false` | `infra: vlm indisponivel (http_429)` |
| `run_018_5` | 5 | `yolo_only` | 1 | 2 | `{"http_429": 2}` | `true` → `false` | `infra: vlm indisponivel (http_429)` |
| `run_020_5` | 5 | `vlm_only` | 2 | 3 | `{"http_429": 2}` | `true` → `false` | `infra: vlm indisponivel (http_429)` |
| `run_022_6` | 6 | `vlm_only` | 4 | 6 | `{"http_429": 2}` | `true` → `false` | `infra: vlm indisponivel (http_429)` |
| `run_024_6` | 6 | `hibrido` | 3 | 4 | `{"http_429": 2}` | `true` → `false` | `infra: vlm indisponivel (http_429)` |
| `run_026_7` | 7 | `yolo_only` | 2 | 3 | `{"http_429": 2}` | `true` → `false` | `infra: vlm indisponivel (http_429)` |
| `run_027_7` | 7 | `hibrido` | 3 | 4 | `{"http_429": 2}` | `true` → `false` | `infra: vlm indisponivel (http_429)` |
| `run_028_7` | 7 | `vlm_only` | 1 | 2 | `{"http_429": 2}` | `true` → `false` | `infra: vlm indisponivel (http_429)` |
| `run_029_8` | 8 | `hibrido` | 1 | 2 | `{"http_429": 2}` | `true` → `false` | `infra: vlm indisponivel (http_429)` |
| `run_030_8` | 8 | `vlm_only` | 1 | 2 | `{"http_429": 2}` | `true` → `false` | `infra: vlm indisponivel (http_429)` |
| `run_032_9` | 9 | `hibrido` | 1 | 2 | `{"http_429": 2}` | `true` → `false` | `infra: vlm indisponivel (http_429)` |
| `run_033_9` | 9 | `yolo_only` | 1 | 2 | `{"http_429": 2}` | `true` → `false` | `infra: vlm indisponivel (http_429)` |
| `run_034_9` | 9 | `vlm_only` | 1 | 2 | `{"http_429": 2}` | `true` → `false` | `infra: vlm indisponivel (http_429)` |
| `run_037_10` | 10 | `vlm_only` | 2 | 3 | `{"http_429": 2}` | `true` → `false` | `infra: vlm indisponivel (http_429)` |
| `run_038_10` | 10 | `yolo_only` | 1 | 2 | `{"http_429": 2}` | `true` → `false` | `infra: vlm indisponivel (http_429)` |
| `run_039_10` | 10 | `hibrido` | 1 | 2 | `{"http_429": 2}` | `true` → `false` | `infra: vlm indisponivel (http_429)` |
| `run_040_11` | 11 | `hibrido` | 1 | 2 | `{"http_429": 2}` | `true` → `false` | `infra: vlm indisponivel (http_429)` |
| `run_041_11` | 11 | `yolo_only` | 1 | 2 | `{"http_429": 2}` | `true` → `false` | `infra: vlm indisponivel (http_429)` |
| `run_042_11` | 11 | `vlm_only` | 1 | 2 | `{"http_429": 2}` | `true` → `false` | `infra: vlm indisponivel (http_429)` |
| `run_044_12` | 12 | `hibrido` | 1 | 2 | `{"http_429": 2}` | `true` → `false` | `infra: vlm indisponivel (http_429)` |
| `run_045_12` | 12 | `vlm_only` | 1 | 2 | `{"http_429": 2}` | `true` → `false` | `infra: vlm indisponivel (http_429)` |
| `run_046_12` | 12 | `yolo_only` | 1 | 2 | `{"http_429": 2}` | `true` → `false` | `infra: vlm indisponivel (http_429)` |

**A re-executar (protocolo §4, `lancar.sh` com `--retomar`; 24 missões):** seed 4: yolo_only; seed 5: hibrido, vlm_only, yolo_only; seed 6: hibrido, vlm_only; seed 7: hibrido, vlm_only, yolo_only; seed 8: hibrido, vlm_only e **yolo_only** (par ausente: o driver registrou `seed 8 yolo_only: SEM RUN FECHADO` em 04:29 e a seed 8 ficou com 3 runs; causa não investigada, os `/tmp/campanha_*.log` do WSL foram sobrescritos pelas missões seguintes); seed 9: hibrido, vlm_only, yolo_only; seed 10: hibrido, vlm_only, yolo_only; seed 11: hibrido, vlm_only, yolo_only; seed 12: hibrido, vlm_only, yolo_only. Pré-condição: quota/chaves do VLM disponíveis (decisão do pesquisador); com o driver novo, **2 missões consecutivas com infra do VLM param a campanha** e a linha entra em "Paradas do driver" abaixo.

## Paradas do driver por infraestrutura do VLM (#123)

| data | seed | condicao | runs consecutivas | acao |
| --- | --- | --- | --- | --- |
| 2026-12-04 08:59 | 10 | hibrido | run_064_10, run_065_10 | driver PAROU apos 2 missoes consecutivas com `infra: vlm indisponivel` (quota, chave ou rede do VLM); nada mais foi executado. Corrigir a causa e relancar com `--retomar` (repete so os pares invalidos e os ausentes) |

## Emenda 1 — fallback do VLM: `gpt-5-mini` (OpenAI) → `glm-4.6v` (Z.ai) (#124, 2026-12-04)

**Motivo.** A OpenAI respondeu HTTP 429 por **billing** em 2026-12-04 (o `gpt-5-mini` também esgotou nas 23 missões da errata 6) e a campanha não pode parar quando a quota do `gemini-2.5-flash` cair. Decisão do pesquisador: o fallback declarado passa a ser um GLM de visão da Z.ai (API OpenAI-compatível `https://api.z.ai/api/paas/v4`). É **emenda** (muda um valor do §0), não errata; nada muda na análise: missão servida pelo fallback segue `[fallback]`, fora de H1–H3 e S1–S7.

**Vigência.** Missões com `inicio` ≥ 2026-12-04T09:29:00-03:00 (= `EMENDA1_VIGENCIA` no agregador; data/hora do commit da emenda no tracking). `gpt-5-mini` segue aceito pelo validador só em run iniciada antes disso (as 24 válidas já gravadas, inclusive a seed 1).

**Ping real com imagem** (via `VlmClient.chat`, mesmo caminho do agente; PNG 64×64 base64 com a metade esquerda vermelha e a direita verde; pergunta curta; `max_tokens=300`; chave lida do `.env` sem ser impressa: 49 caracteres, formato válido):

| modelo | HTTP | latência | respondeu ao conteúdo da imagem |
| --- | --- | --- | --- |
| `glm-4.5v` | 200 | 3,6 s | sim (esquerda vermelha, direita verde) |
| `glm-4.6v` | 200 | 2,6 s | sim (esquerda vermelha, direita verde) |
| `glm-4.1v-thinking-flash` | 400 | — | (ping de texto do orquestrador; descartado) |

Chamada de ferramenta com `tools` e `tool_choice=auto` em `glm-4.6v`: `finish_reason=tool_calls` com a função pedida. Modelo inexistente: HTTP 400 com corpo `{"error": ...}` (tratado como `VlmRequisicaoError`, sem rotação). Respostas trazem `reasoning_content` e `usage` detalhado (campos extras ignorados pelo cliente). **Escolhido `glm-4.6v`**: ambos acertam a imagem; o 4.6v é o mais recente da família de visão, foi o mais rápido na amostra e aceita ferramentas nativas. O formato do 429 da Z.ai (`{"error": {"code", "message"}}`, sem `Retry-After`) é o da documentação e **não foi provocado** (não se força 429 em API paga); está coberto por double em `tests/test_vlm_client.py`.

**`vlm_client.py`.** Nenhuma mudança de código: o caminho `OPENAI_*` serve (corpo com `image_url` em data URI, `max_tokens` só se configurado, `choices[0].message`, 429/401 rotacionam, 400 sobe). Dois testes novos com double (resposta no formato Z.ai com imagem; 429 por saldo em todo o pool vira `VlmIndisponivelError` `http_429`). O manifest registra `vlm_pool[fallback_0]` com `model=glm-4.6v` e `api_base=https://api.z.ai/api/paas/v4` (`describe()`); `config.vlm_model` segue o primário.

**Arquivos.** `ambiente.env` (`OPENAI_MODEL`, `OPENAI_API_BASE`), `protocolo.md` (§0 "Modelo VLM", linha **Emenda 1** na tabela, "Fora do plano"), `docs/reproducao_c02.md`, `docs/gravacao_runs.md`, testes; agregador no repo pai (`FALLBACK_C02`, `FALLBACK_C02_ANTERIOR`, `EMENDA1_VIGENCIA`).

## Verificação pós-campanha do validador estrito nos 48 manifests válidos e errata 7 (#122, 2026-12-04)

Campanha concluída (tracking `1093954`: 48 missões válidas, 12 por condição). Comando: `python ../.zcode/skills/analise-resultados/scripts/agregar_runs.py runs/c02_deslizamento --validar --protocolo c02`, rodado **antes** e **depois** da errata 7 (validador com a regra nova de fallback sem `backend_trocado` e a conferência de `model_corpo`/`extra_body_chaves`).

| | antes da errata 7 | depois da errata 7 |
| --- | --- | --- |
| manifests lidos | 74 (48 `valida=true` + 26 `valida=false` por infra) | 74 |
| problemas | 0 | 0 |
| avisos | 26 (cada uma das inválidas por infra: `http_429` ×23, `url_error` ×3; não reprovam) | 26 (idênticos) |
| saída completa | referência | **idêntica byte a byte** |
| veredito | `validacao: OK` (código de saída 0) | `validacao: OK` (código de saída 0) |

Conferência direta dos 48 válidos com `validar_protocolo_c02(j, "c02")` (a parte de protocolo do validador estrito): `hibrido` 12, `vlm_only` 12, `yolo_only` 12, `varredura_fixa` 12 = 48; **0 problemas, 0 avisos**. Nos 48, `vlm.modelos_usados` é `["gemini-2.5-flash"]` (`hibrido`, `vlm_only` e `yolo_only`, que ainda planeja por texto: 36) ou vazio (`varredura_fixa`) e `vlm.backend_trocado=false`: **nenhuma run usou o fallback** (as 36 runs com agente foram respondidas pelo primário do protocolo; as 12 `varredura_fixa` não chamam o VLM). Nenhum `manifest.json` foi alterado.

**Limite declarado:** os manifests desta campanha são anteriores à errata 7 e não trazem `model_corpo`, `extra_body_chaves` nem `corpo_sha256`; para os 48, o que o artefato prova é `modelos_usados` (os modelos das tentativas **com resposta válida**, não de toda tentativa), e a ausência de `LVLM_EXTRA_BODY` foi conferida no `.env` ativo e nos processos pelo Codex (rodada 4 da #116). **Para as 48 runs coletadas, a evidência do corpo da requisição vem da inspeção do ambiente, não do artefato** (elas são anteriores à errata 7 e não trazem `model_corpo` nem `corpo_sha256`): é isso que o artigo terá de declarar. A partir da errata 7 o artefato carrega **metadados** do corpo (`model_corpo`, `extra_body_chaves`) e o **hash da parte fixa** do corpo (`corpo_sha256`: `model`, `max_tokens` e `extra_body`); **não** carrega o corpo da requisição.

**Rodada 2 da #122 (2026-12-04, mesmo dia, depois da revisão do Codex).** Correções: (1) o `yolo_only` **chama o VLM no planejamento** (nas 12 runs válidas: 61 chamadas, todas de planejamento, `gemini-2.5-flash`; totais nas 48: `hibrido` 98 (63 de planejamento), `yolo_only` 61 (61), `vlm_only` 205 (63), `varredura_fixa` 0), então o validador estrito passou a conferir o VLM nos **três** braços com agente (a errata 5 dizia que `yolo_only` ignorava; só `varredura_fixa` ignora); (2) `corpo_sha256` chegava ao manifest como `[chave]` (o redator de segredos o confundia com chave) e agora atravessa por exceção por caminho; (3) o parser do `ambiente.env` recusa `LVLM_EXTRA_BODY` não vazio sem reproduzir o valor. O validador estrito foi rodado antes e depois: **mesma saída byte a byte** (`campanha c02_deslizamento: 74 execucoes validas, 0 problemas`, `validacao: OK`, código de saída 0); como **nenhuma** das 48 runs coletadas usou fallback (as **36 runs com agente** têm `modelos_usados=['gemini-2.5-flash']` e as **12 `varredura_fixa`** têm `modelos_usados=[]`; todas com `backend_trocado=false`), nenhuma classificação muda. Detalhe na errata 7 do `protocolo.md`.

**Rodada 3 da #122 (2026-12-04, mesmo dia, depois da segunda reprovação do Codex).** Dois bloqueios e um ajuste de texto. (1) **O rótulo `varredura_fixa` era um escape da validação do VLM** (agregador, pai `6a2f082`): a regra passou a ser escolhida pelo rótulo (o `yolo_only` e a `varredura_fixa` têm o mesmo `perception_mode`), e uma run **com agente** rotulada `varredura_fixa` ficava sem nenhuma validação do VLM (cópia de `run_004_1`: código de saída 1 com o rótulo `yolo_only`, 0 com `varredura_fixa`). Agora `varredura_fixa` é **reprovada quando a telemetria `vlm` mostra uso do VLM** (`chamadas`, `chamadas_planejamento`, `chamadas_visao`, latências, `erros`, `modelos_usados`, `backend_trocado`, `backend_usado`, trocas, `chaves_usadas`, `erros_por_chave`, `eventos_pool`); bloco `vlm` ausente ou `telemetria_ausente` é não verificável. As **12 `varredura_fixa` reais** seguem aceitas: todas com `vlm.chamadas=0`, `chamadas_planejamento=0`, `chamadas_visao=0`, `modelos_usados=[]`, `backend_trocado=false`, `backend_usado=null`, trocas 0 e listas/dicionários vazios (`run_001_1`, `run_007_2`, `run_009_3`, `run_015_4`, `run_019_5`, `run_021_6`, `run_025_7`, `run_031_8`, `run_035_9`, `run_036_10`, `run_043_11`, `run_047_12`). (2) **A exceção do digest preservava qualquer string** (tracking `8bd8c32`): uma credencial configurada igual ao `corpo_sha256` calculado por `describe()` saía no tópico e no log, e uma string fora do formato passava quando inserida direto no campo. Agora só atravessa um digest local válido (exatamente 64 hexadecimais minúsculos) que **não** seja credencial configurada (igual ou contida numa chave); o resto sai `[chave]`. `api_base`, `model`, `model_corpo` e `extra_body_chaves` seguem redigidos, e o digest segue redigido em `finished`, `mission_stats` e `tool_result`. (3) **Descrição:** `vlm.modelos_usados` reúne os modelos das tentativas **com resposta válida**, não de toda tentativa (o texto do "Limite declarado" acima dizia "por tentativa"), e para as 48 runs coletadas **a evidência do corpo da requisição vem da inspeção do ambiente, não do artefato**. O validador estrito foi rodado antes e depois: **mesma saída byte a byte** (`campanha c02_deslizamento: 74 execucoes validas, 0 problemas`, `validacao: OK`, código de saída 0); nenhum manifest foi alterado e nenhuma classificação mudou.

**Rodada 4 da #122 (2026-12-04, mesmo dia, depois da terceira reprovação do Codex).** Dois bloqueios e duas frases do diário. (1) **[ALTA] A comparação de credencial era unidirecional** (tracking `e90049a`): a exceção do digest redigia quando a chave era igual ao digest ou **continha** o digest, mas não quando o **digest continha a chave**. O Codex reproduziu com o `VlmClient` real credenciais sintéticas de **32 e de 6 caracteres** contidas no digest calculado por `describe()`: saíam **inteiras** no tópico, no log e nos dois pools do manifest. Agora a comparação é bidirecional (`k in valor or valor in k`), **inclusive chave curta** (1 e 2 caracteres também): um digest que contenha qualquer credencial configurada sai `[chave]`, mesmo ao custo de redigir à toa (uma linha de evidência) em vez de vazar (a chave e a submissão). Teste de ponta a ponta (`started` → redator real → `_publish_status` → gravador → manifest) em 32, 6, 2 e 1 caractere, mais o digest inserido direto no campo. As 48 runs coletadas não trazem `corpo_sha256`, então nenhuma saída delas muda. (2) **[MÉDIA] Contador ausente ou nulo deixava run com agente passar como baseline** (agregador, pai `8aef7f4`): `vlm={}` e `vlm={"chamadas": null}` davam código de saída 0 no estrito, e retirar só `chamadas` de uma baseline real também. Agora `chamadas`, `chamadas_planejamento` e `chamadas_visao` ausentes, nulos ou não numéricos são **não verificáveis** (reprova no estrito, aviso forte pelo perfil), como o bloco `vlm` ausente; qualquer evidência de uso segue reprovando. As **12 `varredura_fixa` reais** seguem aceitas (os três contadores em 0). (3) **Texto:** duas frases acima corrigidas (o artefato carrega metadados e o hash da parte fixa do corpo, não o corpo; e `gemini-2.5-flash` vale para as 36 runs com agente, enquanto as 12 baselines têm `modelos_usados=[]`). O validador estrito foi rodado antes e depois, nos dois espelhos (`.zcode` e `.claude`): **mesma saída byte a byte** (`campanha c02_deslizamento: 74 execucoes validas, 0 problemas`, `validacao: OK`, código de saída 0); nenhum manifest foi alterado e nenhuma classificação mudou.
