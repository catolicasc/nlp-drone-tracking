# Revisão adversarial da c01 — catolicasc/npl-drone-mestrado#26

Revisão do submódulo em `279bcc0`, por Codex gpt-6.2-sol (reasoning high). As referências aos módulos Python ROS usam os nomes dos arquivos dentro de `ros2_ws/src/v2_vlm_drone/v2_vlm_drone/`. O critério aplicado é o de `../.zcode/skills/experimentos/references/protocolo-c01.md:42–49` — confirmação positiva do backend previsto, a até 15 m de uma pessoa real, e término por `complete_task` dentro do orçamento.

## Achados

### C1 — bloqueante — O caminho padrão do ground truth derruba o Isaac na inicialização

- **Onde** — `apps/isaac_app/standalone/main.py:221–237,357–366,468–496` e `config/sim.yaml:20–22`.
- **Problema** — O fallback usa `_PROJECT_ROOT`, que não está definido nesse módulo. A expressão roda antes do `try`. O objeto já dispõe de `self.project_root`.
- **Cenário de falha** — Com a configuração versionada, `world.ground_truth_dir` está vazio. Sem `V2_GROUND_TRUTH_DIR`, a chamada em `finally` lança `NameError` antes de montar o drone, tanto no plano quanto no deslizamento. Reproduzi a exceção executando apenas o método extraído, com a biblioteca padrão.
- **Correção sugerida** — Usar `self.project_root / "runs" / "ground_truth"` no fallback e resolver o diretório dentro do bloco que trata falhas de escrita, com erro explícito para a campanha.

### C2 — bloqueante — O manifest pode registrar sucesso sem ground truth ou sem a execução de `complete_task`

- **Onde** — `run_manifest.py:60–70,162–206,216–222`, `v2_vlm_agent_node.py:161–201`, `ros_tools.py:866–872`, `../.zcode/skills/analise-resultados/scripts/agregar_runs.py:43–64,137–147`.
- **Problema** — O término usa a contagem do nome da tool, mesmo quando o resultado é inválido ou `ok=false`. Se faltam pessoas nas listas do ground truth, a regra passa a aceitar o autorrelato do agente. O builder grava `valida=true` em ambos os casos.
- **Cenário de falha** — Uma confirmação a 2 m seguida de `complete_task` com argumentos inválidos e `finished.success=false` ainda dá `termino=complete_task` e `resultado.sucesso=true`. Com GT ausente, uma alucinação seguida de `finished.success=true` também dá sucesso, com o sufixo `|sem_ground_truth`. Os dois manifests obtiveram código 0 no validador em sondagens em memória e entram na taxa de sucesso.
- **Correção sugerida** — Exigir resultado decodificado com `ok is True` no evento que efetivamente encerrou a missão, idealmente com `terminal_tool` no evento final e identificador de missão. Exigir uma confirmação verificável para `resultado.sucesso=true`. Preservar `sucesso_agente` como telemetria e registrar GT obrigatório ausente como falha de infraestrutura, com motivo e exclusão da c01. Aplicar a mesma verificação do resultado à classificação de `safe_abort`.

### C3 — bloqueante — Um run pode usar ground truth de outro cenário ou de outro boot

- **Onde** — `apps/isaac_app/standalone/main.py:357–366,415–428,446–493,546–555`, `v2_run_recorder.py:82–95,123–141`, `scripts/v2_recorder.sh:28–36`.
- **Problema** — A seed do arquivo depende de haver posições de vítimas. A busca usa só o nome por seed, o primeiro JSON legível e uma leitura no construtor. O recorder ignora os overrides de diretório do escritor e aceita um payload sem conferir `seed`, `terrain` ou a sessão do simulador.
- **Cenário de falha** — Os cenários A e B da seed 7 escrevem no mesmo nome padrão. O recorder do cenário B, iniciado antes da nova escrita, mantém o conteúdo anterior durante toda a missão. Se o spawn de vítimas falha e `people.seed=3`, `victims.seed=7`, o escritor pode gravar `ground_truth_3.json` e o recorder continuar aceitando o arquivo 7 de um boot anterior. Com vítimas presentes e seed omitida, o RNG usa 7 e o arquivo é rotulado 0.
- **Correção sugerida** — Resolver uma configuração comum para cenário, seed efetiva e caminho. Gravar o identificador da sessão, o hash do cenário e as posições dos prims efetivamente criados. Carregar e validar o snapshot correspondente em `started`, com escrita atômica e sem reutilizar arquivo de outra sessão. Honrar o caminho configurado em ambos os processos.

### C4 — bloqueante — A métrica de FP do deslizamento ignora as pessoas animadas

- **Onde** — `apps/isaac_app/standalone/main.py:368–372,480–490,816–841`, `run_manifest.py:80–102,192–207`, `../.zcode/skills/experimentos/references/protocolo-c01.md:34–49`.
- **Problema** — O GT grava apenas uma contagem configurada para IRA. O cálculo de distância conhece somente `victims` e `people_static`.
- **Cenário de falha** — O drone confirma um pedestre a 5 m, com a vítima estática mais próxima a 30 m. O resultado real atende à regra de proximidade, mas o manifest grava um FP e pode perder um sucesso. Se só houver IRA, o código grava zero FP, classifica todas as detecções como sem GT e pode inflar o sucesso pelo autorrelato.
- **Correção sugerida** — Capturar posições dos personagens animados com timestamp de simulação e cruzá-las com o frame da confirmação. Se a campanha decidir medir somente vítimas estáticas, fixar esse escopo no protocolo e na tarefa antes da coleta e definir o tratamento de detecções de pedestres.

### C5 — bloqueante — A posição usada para validar a detecção pode pertencer a outro frame ou ser um setpoint

- **Onde** — `run_manifest.py:94–102,106–138,192–197,242–254`, `ros_tools.py:240–248,316–321,468–485,529–571,670–709`.
- **Problema** — O builder usa `observations[-1]` e metadados no nível da tool. Uma observação negativa posterior pode fornecer a pose, e a evidência que `scan_for_people` anexa à observação não entra no manifest. As tools também serializam a pose do comando quando ainda não receberam pose medida e consultam a pose após a inferência. A distância horizontal é arredondada antes de aplicar o limite.
- **Cenário de falha** — Com `stop_on_found=false`, um scan confirma a 12 m e termina voltado a outro setor, com última observação negativa a 18 m. O manifest marca FP. Invertendo as distâncias, a negativa vira evidência de um sucesso. Sem pose do agente, um setpoint dentro do raio também pode produzir sucesso. Uma distância de 15,004 m é arredondada para 15,00 m e passa.
- **Correção sugerida** — Extrair cada observação positiva com pose medida e finita, timestamp do frame e sua evidência. Usar `first_match` quando o contrato exigir uma única confirmação por tool. Associar imagem e pose no instante de captura, informar pose indisponível e comparar a distância em precisão integral antes de arredondar a saída.

### C6 — bloqueante — `inspect_camera` permite percepção visual por VLM em `yolo_only`

- **Onde** — `ros_tools.py:115–120,150–157,400–426,434–466`, `tool_defs.py:20–22,56,74–87`, `v2_vlm_agent_node.py:38–42,141–146,223–239`, `docs/gravacao_runs.md:57–66`.
- **Problema** — As três tools de detecção respeitam o modo. `inspect_camera` continua disponível nos dois protocolos de tools e encaminha a imagem diretamente ao VLM. O planejador textual do agente também chama o VLM em todos os modos.
- **Cenário de falha** — Em `yolo_only`, o planejador pede a `inspect_camera` para localizar pessoas e usa a resposta visual para decidir para onde buscar. A run permanece rotulada como YOLO isolado. Mesmo sem essa tool, o agente exige um VLM para planejar e suas chamadas entram em `vlm.chamadas`.
- **Correção sugerida** — Filtrar `inspect_camera` dos schemas e do prompt JSON e bloquear a operação no dispatcher ou na entrada do backend visual. Se a condição preserva o planejador textual, explicitar isso nas métricas e distinguir chamadas de planejamento e visão. O baseline já fornece o caminho sem cliente VLM real.

### C7 — bloqueante — A confirmação aceita evidência abaixo do critério da c01

- **Onde** — `ros_tools.py:94–96,347–353,407–426,488–507`, `yolo_detector.py:47–54,74–83`, `run_manifest.py:113–126`, `v2_vlm_agent_node.py:110–123`, `scripts/baseline_varredura.py:103–110,142–147`, `../.zcode/skills/experimentos/references/protocolo-c01.md:24–29,45–49`.
- **Problema** — O híbrido aceita `confirm_vlm=false` por chamada e o manifest não examina `vlm_confirmed`. O default do YOLO é 0,35, o limiar efetivo não aparece em `started` e o scorer não verifica o valor numérico contra 0,50. O parser do VLM converte `"false"` em verdadeiro e admite texto com a palavra “pessoa” como confirmação, dependendo das palavras negativas.
- **Cenário de falha** — Uma caixa YOLO de 0,42 perto de uma pessoa real encerra o baseline e pode contar como sucesso. No híbrido, `confirm_vlm=false` transforma uma caixa em confirmação válida para o manifest. Em `vlm_only`, `{"found":"false"}` vira `found=true`.
- **Correção sugerida** — Fixar e registrar o limiar efetivo da c01, validar `found` como booleano e exigir `ok is True` e a confirmação do backend previsto para pontuar. Para runs híbridas da c01, exigir confirmação VLM ou registrar o ponto como candidato YOLO, sem pontuá-lo.

### C8 — bloqueante — O baseline pode continuar a grade após a queda do MAVROS e reportar sucesso com pouso recusado

- **Onde** — `scripts/baseline_varredura.py:111–155`, `ros_tools.py:163–165,185–186,209–228,237–238,577–596,738–743,776–809,811–862`.
- **Problema** — A guarda observa o último `State`, sem prazo de validade nem verificação de `OFFBOARD`. A grade só checa segurança antes de cada ponto. O baseline ignora o retorno de movimentação e pouso, e o detector pode reutilizar a última imagem. O `safe_abort` retorna `ok=true` mesmo com RTL e LAND recusados.
- **Cenário de falha** — MAVROS desaparece após um `State(connected=true, armed=true, mode="OFFBOARD")`. Sem novo estado, a grade pode avançar, detectar no frame antigo, receber `land.ok=false` e emitir `complete_task` com sucesso. Se chegar `connected=false` antes da próxima guarda, o baseline já tenta RTL com fallback LAND, mas registra aborto mesmo quando nenhum comando foi aceito.
- **Correção sugerida** — Medir frescor de estado, pose e imagem e checar a condição de voo antes e depois de esperas e inferência. Tratar retornos de movimentação e pouso e registrar confirmação do PX4 separadamente da tentativa. Após uma detecção, usar pouso normal, pois `target_found` já foi marcado. Uma perda de infraestrutura deve ter motivo explícito no run.

### C9 — importante — O recorder perde ou mistura eventos de ciclo de vida e aceita execuções incompletas

- **Onde** — `v2_run_recorder.py:174–215,217–264`, `run_manifest.py:162–190,221–222,250–253`, `v2_vlm_agent_node.py:110–123,171,206–216`, `../.zcode/skills/analise-resultados/scripts/agregar_runs.py:43–64,243–251`.
- **Problema** — Um terminal órfão some. Um segundo `started` passa um erro sintético a `_fechar_run` sem incluí-lo em `_eventos`, que é a fonte usada pelo builder. Os eventos não carregam um identificador de missão. No shutdown, o recorder reabre o diretório lexicalmente maior para marcar validade, em vez de manter a referência ao run que fechou.
- **Cenário de falha** — Um `finished` atrasado da missão A fecha o diretório já aberto para B, com tarefa de B e terminal de A. A fica válida e com classificação derivada dos eventos anteriores, normalmente `timeout_tempo` se só houve `started`. Se faltar `mission_stats`, o VLM aparece com zero chamadas. Em uma campanha grande, ordenar `run_999_*` e `run_1000_*` como strings pode invalidar a pasta errada no shutdown.
- **Correção sugerida** — Correlacionar os eventos por `mission_id`, registrar terminais órfãos em diagnóstico da campanha e incluir o evento sintético na mesma trilha consumida pelo builder. Gravar `valida` e `motivo_invalida` no manifest do próprio run durante o fechamento. Validar completude e consistência da sequência e distinguir telemetria ausente de zero.

### C10 — importante — Duração, TTD e orçamento usam relógios diferentes

- **Onde** — `v2_run_recorder.py:144–156,182,206–207,235–238`, `run_manifest.py:131–137,200–210,231–245`, `v2_vlm_agent_node.py:141–160,188–199`, `scripts/baseline_varredura.py:111–130,169`, `ros_tools.py:577–587`, `docs/gravacao_runs.md:40–42`, `../.zcode/skills/experimentos/references/manifest-schema.md:49–52`.
- **Problema** — `t_missao_s` pode ser de simulação, enquanto `t_primeira_deteccao_s` sempre vem da recepção do resultado em tempo de parede. Basta o último `/clock` ser maior que o primeiro para aceitar a janela inteira, mesmo após congelamento. O agente aplica o máximo de passos, mas não impõe os 600 s simulados. O baseline usa tempo monotônico de parede desde a espera por MAVROS e o builder não verifica o orçamento ao decidir sucesso.
- **Cenário de falha** — O clock avança 1 s e congela. A confirmação chega aos 40 s de parede. O manifest pode registrar uma missão de 1 s com TTD de 40 s. Uma missão com `complete_task` após 600 s simulados ainda pode ser pontuada. A c01 prevê um cenário abaixo do tempo real, então o corte de parede também pode encerrar cedo.
- **Correção sugerida** — Registrar timestamps de simulação no evento/frame, medir frescor e regressão do clock e expor duração e TTD em campos com bases explícitas. Aplicar o deadline simulado comum no agente e no baseline e conferir o orçamento no scorer. Usar tempo monotônico para medir intervalos de parede.

### C11 — importante — As contagens e latências de VLM omitem tentativas que falharam

- **Onde** — `vlm_client.py:108–128,130–135`, `v2_vlm_agent_node.py:206–239`, `run_manifest.py:250–253`, `../.zcode/skills/analise-resultados/scripts/agregar_runs.py:22–32,137–151`.
- **Problema** — `calls` e `latencies_ms` só são atualizados após receber e decodificar JSON. Erro HTTP, timeout e resposta não JSON ficam fora. Um JSON decodificado que falha na extração de `choices` já conta. O agregador atual também não inclui as métricas do bloco `vlm`.
- **Cenário de falha** — A primeira requisição recebe HTTP 400 por falta de suporte a tools nativas e a segunda recebe JSON. Foram duas tentativas, mas o manifest grava uma chamada e só a latência da segunda. A condição com mais falhas pode parecer mais econômica.
- **Correção sugerida** — Contar e medir as tentativas de HTTP em `finally`, com tipo de chamada e desfecho explícitos. Agregar as métricas correspondentes à definição aprovada para a campanha.

### C12 — menor — O contrato de `backend` e `vlm_confirmed` varia conforme o nível da saída

- **Onde** — `ros_tools.py:381–427,468–485,535–571,670–711`.
- **Problema e cenário de falha** — Um candidato híbrido sem confirmação sai como `hybrid_sem_confirmacao` na observação e como `hybrid` no objeto externo do scan. A busca só expõe as flags dentro das observações. Em erro, os retornos antecipados omitem `vlm_confirmed` e outros campos prometidos. Uma detecção em `vlm_only` ainda escreve “(YOLO)” na memória do agente.
- **Correção sugerida** — Expor modo configurado e backend executado em campos distintos, manter um formato estável para resultado positivo, negativo e erro, e usar a origem real na memória.

### C13 — menor — A grade perde ângulos com passos que não dividem 360°

- **Onde** — `baseline.py:29–45`, `scripts/baseline_varredura.py:161–162`, `tests/test_baseline.py:16–34`.
- **Problema e cenário de falha** — A API aceita `--yaw-step 110`. A regra documentada inclui 330°, mas `round(360/110)` gera só 0°, 110° e 220°. O padrão 45° gera os 24 pontos previstos.
- **Correção sugerida** — Gerar os múltiplos enquanto forem estritamente menores que 360°, com teste para um passo que não divide o círculo.

## Respostas às seis perguntas

### 1. O que fica gravado e o que `agregar_runs.py --validar` aceita

O validador lê apenas diretórios `run_*`, verifica se o JSON abre e se existem as chaves obrigatórias e `resultado.sucesso`. Um manifest com `valida=false` pode retornar 0 e é excluído da agregação. Campos de CSV, consistência temporal e integridade da evidência ficam fora dessa checagem. Referências em `../.zcode/skills/analise-resultados/scripts/agregar_runs.py:22,43–64,137–147,243–251` e `../.zcode/skills/experimentos/references/manifest-schema.md:3–6,49–62`.

| Caso | Gravação e avaliação | `--validar` |
| --- | --- | --- |
| `finished` sem `started` e sem run aberto | Descarta o evento antes do log. Nenhuma pasta nem manifest nova. Evita inventar um run, mas perde a falha. `v2_run_recorder.py:174–193`. | Uma campanha vazia retorna 1. Se houver runs existentes estruturalmente corretos, retorna 0 e a perda fica invisível. |
| Dois `started` seguidos | Fecha o primeiro sem incorporar o erro sintético. Se os eventos anteriores se resumem ao primeiro `started`, grava `termino=timeout_tempo`, `sucesso=false`, resumo vazio, `valida=true`. Se houve tools, a regra pode escolher outro término. Abre a segunda pasta com headers e novo `started`. `v2_run_recorder.py:184–215,217–243`, `run_manifest.py:162–190,221–222,247`. | Aceita o primeiro manifest. Enquanto o segundo estiver aberto, a pasta sem manifest gera problema e código 1. Após fechamento estruturalmente correto, aceita ambos. |
| `tool_result.result` não é JSON | Preserva o evento externo no log, conta a tool e trata o resultado como `{}`. Uma detecção é ignorada. Um `takeoff` inválido pode virar `falha_decolagem` e um `complete_task` inválido pode determinar o término e até o sucesso. A perda de evidência deveria ser explícita. `v2_run_recorder.py:174–193`, `run_manifest.py:60–70,113–119,169–201`. | Aceita. |
| `observations=[]` com `found=true` | Usa `pose` no nível do resultado se for dict. Sem ela, conta uma confirmação e preenche TTD, `sem_ground_truth=1`, `erro_pos_m=[]`, sem TP nem FP para essa detecção. Com GT de pessoas e sem outra confirmação válida, `sucesso=false`. Sem GT de pessoas, o fallback ainda pode dar sucesso. Para scan/busca, um positivo sem observação ou pose confiável deveria ficar sem classificação espacial. `run_manifest.py:94–102,113–138,192–207,262–270`. | Aceita. |
| `/clock` para ou regride | Parar preserva o último valor. Se esse valor avançou desde o início, a duração simulada fica truncada, a taxa fica enviesada e o CSV repete `t_sim_s`. Em `t1_sim <= t0_sim` (regressão ou nenhum avanço), `tempo_base="parede"`, `sim_rate=null` e duração em parede, sem alerta de integridade. Amostras após regressão podem trazer `t_sim_s` negativo no CSV. TTD continua em parede nos dois casos. `v2_run_recorder.py:144–156,206–207,235–238`, `run_manifest.py:131–137,208–210,233–245`. | Aceita ambos. |
| Range com NaN ou ±inf | O CSV bruto contém `nan`, `inf` ou `-inf`. O manifest filtra os não finitos e usa o mínimo dos valores finitos ≥ 0,3 m, ou `null` se não houver nenhum. O tratamento do resumo está correto para esses valores. O filtro de 0,3 m é um proxy, então também exclui leituras baixas ocorridas em voo. `v2_run_recorder.py:165–172`, `run_manifest.py:212–214,255–257`. | Aceita. |
| Pose nunca chega | O CSV fica só com cabeçalho, `amostras=0` e `distancia_m=0.0`, o que representa ausência de trajetória medida como deslocamento zero. Uma pose embutida ainda permite sucesso, inclusive a pose substituta do setpoint se faltar pose também no agente. Sem pose na detecção, um positivo fica sem verificação espacial. `v2_run_recorder.py:147–163,209–211`, `run_manifest.py:73–77,120–136,192–207,254`, `ros_tools.py:240–248,316–321`. | Aceita. |

### 2. Modos de percepção e metadados

- **`yolo_only`** — `detect_person_in_frame`, `scan_for_people` e `search_for_target` passam os argumentos a `_perceive_person`. O predicado `mode == "hybrid"` impede a chamada a `_vlm_person_confirmation` mesmo com `confirm_vlm=True`. O desvio visual é `inspect_camera`. O agente também chama o planejador VLM. Nas saídas normais da detecção, `backend=yolo_only` e `vlm_confirmed=false` descrevem o backend configurado e a ausência de confirmação visual VLM. `ros_tools.py:400–426,434–475,524–535,636–670`, `v2_vlm_agent_node.py:141–146,223–239`.
- **`vlm_only`** — As três tools retornam do ramo VLM antes de chegar ao YOLO, inclusive na falha retornada pelo backend. `inspect_camera` usa VLM. Nas observações normais, `backend=vlm_only` e `vlm_confirmed=found`. A indicação “YOLO” na memória é incorreta. `ros_tools.py:387–402,434–485,535–545,670–682`.
- **`hybrid`** — Sem candidato, só o YOLO roda e a observação indica `backend=hybrid` e `vlm_confirmed=false`. Com confirmação habilitada, `vlm_confirmed` é verdadeiro só com `vlm.ok` e `vlm.found`. Um candidato com a confirmação desligada recebe `found=true` e `backend=hybrid_sem_confirmacao`. O scan externo expõe apenas o modo, a busca deixa as flags aninhadas e erros retornados pelo backend podem omitir campos. `ros_tools.py:381–427,535–571,670–711`.

### 3. Guardas e pouso do baseline

O baseline chama as tools compartilhadas. `takeoff` e `goto_position` passam por `_safe_xyz`, que recorta altitude e projeta XY no raio a partir de home. A altitude inicial já passa pelo clamp em `takeoff` e as alturas da grade são recortadas na construção, portanto esses recortes prévios podem ficar fora de `setpoints_clamped`. `takeoff` recusa sem conexão e `goto_position` exige estado armado em OFFBOARD. `set_yaw`, `hover` e a detecção em frame não aplicam essa guarda. Referências em `baseline.py:19–25,38–42`, `scripts/baseline_varredura.py:111–142` e `ros_tools.py:237–270,468–485,738–746,776–809`.

A cada ponto, `_safety_check(t0)` testa pedido de aborto, conexão, desarme, timeout monotônico e bateria abaixo do limite quando a leitura existe. Recebendo estado desconectado, o baseline chama `safe_abort`, tenta RTL e depois LAND se necessário, publica `finished.aborted=true` e retorna 2. Com o publisher de estado silencioso, vale o último estado e a execução pode continuar como em C8. Referências em `scripts/baseline_varredura.py:111–142` e `ros_tools.py:163–165,237–238,577–596,837–862`.

O protocolo exige `complete_task` após uma confirmação válida. A documentação do baseline também prevê pousar e descreve `force=true`. Depois de detecção, o baseline já chama `confirm_target()`, portanto `land({})` satisfaz a guarda e pede o mesmo `AUTO.LAND`. `force=true` muda o comportamento na grade esgotada sem alvo. O baseline ignora a resposta do pouso e reporta conclusão do fluxo mesmo com o pedido rejeitado. Referências em `../.zcode/skills/experimentos/references/protocolo-c01.md:24–25,45–49`, `docs/gravacao_runs.md:71–81`, `scripts/baseline_varredura.py:142–155` e `ros_tools.py:811–835`.

### 4. Concorrência

- **Recorder** — Na entrada atual, as subscriptions usam o grupo padrão mutuamente exclusivo e `rclpy.spin(node)` usa o executor padrão. `_fechar_run` é chamado no mesmo fluxo de callbacks, e `shutdown()` roda depois que o spin retorna. Assim, um callback de pose ou range não pode escrever no meio de `close()` nessa configuração. Uma chamada externa concorrente a `shutdown()` ou grupos reentrantes mudariam essa premissa. O problema atual é de associação de eventos entre missões, descrito em C9. Referências em `v2_run_recorder.py:110–114,147–193,196–223,251–278`.
- **Agente** — Para esses contadores, a leitura sem lock é adequada no fluxo atual. `_busy` impede duas missões, e a mesma thread zera, atualiza via tools/chamadas síncronas e publica o snapshot antes de liberar `_busy`. O timer publica os comandos atuais e não incrementa `setpoints_clamped`. O callback de emergência chama `land(force=True)`, que não toca nesses contadores. Esse callback pode, porém, concorrer com comandos de voo da missão e não sinaliza o aborto observado por `_safety_check`. Referências em `v2_vlm_agent_node.py:88–127,141–216`, `vlm_client.py:117–128` e `ros_tools.py:89–93,140–144,194–204,256–270,577–584,811–835`.

### 5. Seed, caminho e efeito do IRA

Com um diretório resolvível, no plano com vítimas desativadas e `people.seed=S`, o RNG de pessoas estáticas e o arquivo usam S. No deslizamento com vítimas geradas e `people.victims.seed=S`, o RNG de vítimas e o arquivo também usam S. Ausência de posições ou da seed de vítimas quebra essa correspondência nos casos detalhados em C3. O caminho padrão pretendido bate com o fallback do recorder, mas falha por C1. Um caminho alternativo só funciona quando o arquivo também está em uma das pastas que o recorder procura ou é informado com `-p ground_truth:=<arquivo>`. A ordem é caminho explícito, pasta da campanha, pasta global. Referências em `apps/isaac_app/standalone/main.py:357–366,415–428,446–493`, `v2_run_recorder.py:123–141` e `scripts/v2_recorder.sh:28–36`.

Com vítimas estáticas no GT, omitir IRA só pode manter ou aumentar a distância ao humano de referência. Isso pode inflar FP e reduzir TP/sucesso, mantendo fixos os mesmos eventos. Sem qualquer pessoa com posição, ocorre o efeito oposto na contagem de FP: ela fica em zero e a cobertura vai para `sem_ground_truth`. Referências em `apps/isaac_app/standalone/main.py:481–490` e `run_manifest.py:80–102,192–207`.

### 6. Lacunas da suíte atual

Os testes do manifest alimentam o builder diretamente, exercitam um clock crescente e verificam um manifest bem formado no agregador. Um teste cristaliza sucesso sem GT. Os testes de percepção usam backends simulados e uma guarda de conexão sempre verdadeira. Os de baseline exercitam apenas a grade. Ficam descobertos os ciclos do recorder, a proveniência do GT, o isolamento pelo dispatcher, a classificação diante de dados incompletos e a reação a falhas durante o voo. Referências em `tests/test_run_manifest.py:25–56,89–147`, `tests/test_perception_mode.py:20–21,33–66,110–147` e `tests/test_baseline.py:16–35`.

O Python 3.12 local está sem `pytest`. Executei sondagens em memória com a biblioteca padrão para o caminho do GT, as regras do builder e o código de saída do validador. A análise de callbacks e voo é estática.

## Cinco testes antes da c01

1. **`test_recorder_correlaciona_eventos_e_invalida_run_incompleto`** — Alimentar callbacks com terminal órfão, início A, início B, terminal atrasado de A e terminal de B. Assertar diagnóstico do órfão, erro sintético no log e `valida is False` de A, B permanecendo aberto após o terminal de A e um único fechamento de B com os próprios eventos. Repetir fechamento por shutdown com numeração acima de 999 e verificar a pasta exata marcada.
2. **`test_manifest_exige_confirmacao_verificavel_e_complete_task_executado`** — Parametrizar GT ausente, resultado inválido, `complete_task.ok=false`, positivo sem pose medida, scan com positivo a 12 m e última observação negativa a 18 m, distâncias reais 15,000 e 15,004 m. Assertar sucesso apenas com confirmação elegível e término executado, FP para 15,004 m, evidência do positivo no scan, e motivo explícito quando falta dado obrigatório. Incluir clock congelado/regressivo e range não finito no fixture e verificar tempo indeterminado na base simulada e AGL calculado só sobre valores elegíveis. Verificar também que o agregador exclui runs marcados inválidos.
3. **`test_modos_isolam_backend_visual_no_dispatcher`** — Usar spies em `execute` com imagem disponível e `confirm_vlm=True`. Em YOLO, assertar zero chamadas visuais ao VLM inclusive via `inspect_camera`. Em VLM, assertar zero chamadas YOLO. No híbrido, assertar que candidato sem confirmação e resposta `{"found":"false"}` não são pontuados como positivos. Verificar modo, backend e flag em sucesso, negativo e erro.
4. **`test_baseline_aborta_sem_estado_fresco_ou_pouso_aceito`** — Simular a última mensagem armada/OFFBOARD deixando de chegar no meio de uma espera, uma imagem antiga ainda positiva e RTL/LAND recusados. Assertar que a grade para antes de outra detecção, a tentativa de aborto tem desfecho explícito, e não há `complete_task` com sucesso. Na variante com detecção válida e `land.ok=false`, assertar que o baseline solicitou pouso normal e registrou a falha.
5. **`test_ground_truth_vincula_seed_cenario_sessao_e_pose_ira`** — Usar doubles do simulador para gerar plano com `people.seed=3` e deslizamento com `victims.seed=7`. Assertar escrita no caminho padrão, seeds internas e nomes corretos, diagnóstico de spawn de vítima incompleto, rejeição de arquivo antigo ou de terreno diferente e classificação verdadeira para uma confirmação a 5 m do pedestre IRA no timestamp correspondente, com vítimas estáticas a 30 m.
