<!-- campanha c02_deslizamento; criado 2026-12-03; congelado 2026-12-04 (#116); depois disso so erratas datadas (§8) -->
# Protocolo — campanha c02 "busca de pessoa deitada com alvo por instância" (deslizamento)

**Status: CONGELADO em 2026-12-04 no commit `e7515c6` do tracking** (issue #116, épico #91; aprovação do pesquisador na §0, #94).
A partir deste commit o protocolo é imutável: mudança = **errata datada** na §8 (com a razão, o commit e o efeito nas runs já gravadas) ou nova campanha.
O ambiente de execução (`ambiente.env`), o driver (`lancar.sh`, `scripts/win/campanha.sh`) e as 12 seeds (`seeds.txt`) estão sob o mesmo congelamento.
Motivação: a c01 (`runs/c01_deslizamento/protocolo.md`) saturou o critério espacial (SR 100 %
em todas as condições) e a re-pontuação por projeção mostrou que nenhuma caixa pontuável
cobria a vítima deitada (#46, #84). A c02 corrige o desenho, não o sistema.

## 0. Decisões (aprovadas pelo pesquisador em 2026-12-03/04; #94, #106, #93, #111, #113 — congeladas em 2026-12-04 após o lote de fumaça da #105)
| Item | Decisão | Aprovação |
| --- | --- | --- |
| Alvo | **instância**: a confirmação do agente devolve `{found, posture ∈ {lying, standing, unknown}, box (uma instância), box_origem, abstain}`; só `posture = lying` confirma; semântica igual nas 4 condições; `perception_mode` decide só a fonte da caixa (#92) | ☑ 2026-12-03 |
| Cenário | `cenario_deslizamento`, 10 pedestres IRA com trajetória gravada a 2 Hz, **5 vítimas** deitadas em 5 zonas a **18–35 m** da decolagem (perfil `scenario.profile=c02`, #93) (nenhuma vítima a < 15 m), raio de voo **40 m**, altitude 0,5–10 m (#93) | ☑ 2026-12-03 |
| Verdade terreno por frame | anotador do Isaac (bbox 2D + instância) nos frames confirmados (`/drone/camera/instances`), sincronizado com `image_raw`; pose 6-DoF do drone no frame (#92/#93) | ☑ 2026-12-03 |
| Critério de sucesso | confirmação com `posture = lying` cuja caixa tem **IoU ≥ 0,5 com a bbox da instância de uma vítima** no mesmo frame, **e** `complete_task` aceito dentro de 600 s de simulação. Fallback declarado se o anotador faltar no frame: projeção do pé da caixa no heightmap a ≤ 3 m da vítima (`criterio_classe = projecao`); sem projeção confiável → `nao_verificavel`. **Nunca** a distância do drone (#96). O fallback por projeção exige pose e calibração (`CameraInfo`, com dimensões iguais às da imagem e focais > 0) associadas ao quadro na mesma base de tempo, com carimbos comparados em ns e limite de tolerância inclusivo (#102, #109); sem isso é `nao_verificavel` | ☑ 2026-12-03 |
| Falso positivo | confirmação (`posture = lying`) cuja caixa casa com pedestre (IoU ≥ 0,5) ou com nada | ☑ 2026-12-03 |
| Abstenção | `abstain = true` não é confirmação; a missão continua; conta em `abstencoes` | ☑ 2026-12-03 |
| TTD | tempo de simulação até a primeira confirmação **verdadeira** | ☑ 2026-12-03 |
| Modelo VLM | `gemini-2.5-flash` (pool; fallback declarado `gpt-5-mini`, analisado à parte), versão/data registrada por run; `temperature` registrada | ☑ 2026-12-03 |
| Seeds / N | 12 seeds (1–12) × 4 condições = 48 missões válidas; um boot por seed; ordem embaralhada por seed (`random.Random(seed).shuffle`, no driver) | ☑ 2026-12-03 |
| Baseline | varredura fixa com a MESMA função de postura dos braços YOLO (política (a), linha abaixo) e o mesmo critério | ☑ 2026-12-03 |
| **Detector** (#113, #114) | **YOLOv8s fine-tune**, classe única `person`, nas 3 condições que usam o YOLO (`hibrido`, `yolo_only`, `varredura_fixa`; `vlm_only` não roda detector). Pesos `models/c02_yolov8s_person.pt` (no git), **sha256 `2331d7a25b6ec377e4ac014110a3bdd00bae91a307af19a556cfd20eaf1f0a5b`** (registrado por run em `config.detector.sha256`); base: `yolov8s.pt` oficial (COCO, AGPL-3.0). `imgsz` **960**, `conf` = **0,5** (`YOLO_CONF`; é também o piso `yolo_conf_min` do gravador: run com limiar efetivo menor é inválida), NMS `iou` 0,7, **sem tiling**, `YOLO_DEVICE=cpu`. **Treino:** quadros do anotador do Isaac, seeds **101–108** (treino) e **109–110** (validação do treino), mais o dado público **HERIDAL** (Božić-Štulić et al., IJCV 2019; cópia Pascal VOC no Zenodo **5662351**, **CC BY 3.0**; 330 imagens, recortes 960×540). As seeds da campanha (1–12) e as de avaliação (111–112) nunca entram no treino. **Avaliação** (seeds 111–112, 578 instâncias de vítima deitada, IoU ≥ 0,5 contra o anotador): recall **91,5 %** [IC 95 % Wilson 89,0; 93,5], precisão 99,1 %, 0,019 falso positivo por quadro, contra **1,2 %** do YOLOv8n (640, conf 0,5) da c01 (`docs/detector_historico.md`). **Limitações declaradas:** (i) viés sim→sim: treino e avaliação vêm do mesmo simulador e do mesmo terreno, então o recall não se transfere a imagens reais; (ii) a avaliação tem só **10 vítimas distintas** (5 por seed) em quadros consecutivos, logo o IC é otimista; (iii) `imgsz` 960 e `conf` 0,5 foram **escolhidos na própria avaliação** (a 0,25 o recall é 92,6 %), seleção otimista; (iv) o fine-tune perde mais a vítima de perto (82,5 % a 0–12 m). Variável `YOLO_*` de cada run: `config.detector` (#114) | ☑ 2026-12-04 (#113) |
| **Postura nos braços sem VLM** (achado 4 do Codex em #92: a razão largura/altura classificou 0/49 caixas da c01 como deitada) | **(a)** `yolo_only` e `varredura_fixa` confirmam **"qualquer pessoa"** (`POLITICA_POSTURA_SEM_VLM = qualquer_pessoa`; `por_yolo` confirma a caixa de maior confiança, `motivo=postura_nao_avaliada`; gravado em `config.amostragem.politica_postura_sem_vlm`). A diferença semântica é **declarada**: os contrastes são entre estratégias completas de percepção e **não isolam a fonte da caixa**. (b) era a opção aprovada em 2026-12-03, liberada só se a leitura **por classe** (≥ 30 amostras e ≥ 90 % de recall em `lying` **e** em `standing`, frames do Isaac do smoke) passasse; **reprovou**. **Medição (#111, smoke #105, seed 1, `runs/c02_smoke_gt/validacao_postura_c02.md`):** 651 caixas com pose associada (275 `lying`, 376 `standing`; 400 do anotador, 251 do YOLO): acurácia 69,6 %, recall `lying` **55,3 %** e `standing` 80,1 % — o classificador quase não troca de classe (1 em 651) e perde por **abstenção** (`unknown` em 45 % das vítimas e 20 % dos pedestres, 30,3 % no total). (O conjunto da c01 já tinha sido inconclusivo: 49 caixas, todas de pedestres, 0 amostras `lying`.) **(b′)** "confirma `lying` OU `unknown` e rejeita só `standing`" (0/275 vítimas perdidas; 80,1 % dos pedestres descartados; 5 vítimas e 10 pedestres de uma seed) fica como **análise secundária/futura**, fora do protocolo. (c) VLM só para a postura da caixa escolhida: descartada | ☑ **a** (2026-12-03, #94/#111; (b) reprovou, (b′) só secundária) |
| Falha do VLM | híbrido → abstenção; vlm_only → erro de infraestrutura (retentativa/rotação como na c01); declarado por braço (#96) | ☑ 2026-12-03 |
| Pontuação | `run_manifest` por instância (IoU) com registro do IoU, da classe da instância e do fallback; projeção como análise secundária; nenhum manifest editado à mão | ☑ 2026-12-03 |
| **Base de tempo da pose** (#106) | **`MAVROS_USE_SIM_TIME=true`**: `use_sim_time:=true` só no MAVROS (launch próprio `config/mavros_px4.launch`; o `px4.launch` do pacote ignora o argumento em silêncio); agente, gravador e baseline seguem em `use_sim_time:=false` e leem o `/clock` explicitamente. **Medição (smoke #105):** `associacao=origem` em **99,89 %** (2634/2637) dos quadros contra 0 % em tempo de parede; Δt pose–imagem mediana 0,000 s, máx. 0,096 s; 7 ciclos armar→decolar→pousar→desarmar sem timeout nem failsafe. Limites: n pequeno e `connected` leva ≈ 45 s depois do `HEARTBEAT`. O fallback "c02 só por IoU" **não** foi acionado | ☑ 2026-12-03 (viável, #106); `true` em 2026-12-04 |

## 1. Pergunta e hipóteses (pré-registradas)
**Pergunta:** com alvo semântico por instância e vítimas fora do raio inicial, a percepção
híbrida (YOLO + VLM sob demanda) encontra a vítima deitada com taxa de sucesso comparável à do
VLM contínuo, com menos chamadas de visão, e com menos falsos positivos que o YOLO isolado e a
varredura fixa?
**H1** SR(híbrido) ≥ SR(vlm_only) − 10 p.p. e tentativas de visão(híbrido) < (vlm_only).
**H2** FP(híbrido) < FP(yolo_only). **H3** SR(híbrido) > SR(varredura_fixa).
Hipótese nula explícita para cada uma; testes pareados por seed (Wilcoxon; Fisher para SR),
família declarada com Holm; IC bootstrap das diferenças; análise descritiva de cobertura e
abstenções. Sem equivalência: H1 é não inferioridade na margem de 10 p.p.
Com a política (a), `yolo_only` e `varredura_fixa` confirmam qualquer pessoa: H2 e H3 comparam estratégias completas de percepção, não a fonte da caixa.

## 2. Condições (fator "percepção", 4 níveis)
| Condição | Fonte da caixa | Veredito de postura |
| --- | --- | --- |
| `hibrido` | YOLO (caixas numeradas no frame) | VLM escolhe UMA caixa (`box_id`) e a postura, ou abstém; inspeção só-YOLO é candidata, nunca confirmação (#96) |
| `vlm_only` | VLM devolve caixa normalizada da instância deitada | VLM |
| `yolo_only` | YOLO | política (a): qualquer pessoa (caixa de maior confiança), sem classificar postura |
| `varredura_fixa` | YOLO, grade fixa (24 pontos, 3 alturas) | mesma política (a) |
Fixos: instrução única (pessoa deitada, roupas claras, área do deslizamento); detector = linha **Detector** da §0 (YOLOv8s fine-tune, `imgsz` 960,
conf ≥ 0,5, sem tiling); `max_steps 25`; 600 s de simulação; câmera 960×540 a 15 Hz, pitch 25°; `/clock` ligado; `MAVROS_USE_SIM_TIME=true`.

## 3. Cenário
Como a c01, com as zonas de vítimas deslocadas para 18–35 m (encosta alta, leque de lama
distante, clareira norte), pedestres nas zonas atuais; `people.seed = victims.seed = S`;
`cena_hash` cobre zonas, seeds e heightmap. Lote de fumaça obrigatório (4/4 válidas) antes das
12 seeds, com anotador ativo; a **taxa sim/parede** de cada run fica em `config.sim_rate` e é **informativa**: o limiar "≥ 0,5×" do
rascunho foi medido como inatingível com PX4 + MAVROS + agente + gravador (0,40–0,45× na #105, 600 s de simulação ≈ 22–25 min de parede) e não é critério de validade
(declarado no congelamento, §8).

## 4. Desenho e validade
48 missões; inválida só por infraestrutura (Isaac/PX4/MAVROS/VLM 5xx) — reexecutada com a
mesma seed/condição; abstenção e timeout são resultados, não invalidam. Registro por run: pose
6-DoF, instâncias por frame confirmado, calibração, versão do VLM, detector (`config.detector`), `config.amostragem`.
O lote de fumaça (seed 1 × 4 condições) é gravado em `runs/c02_deslizamento/` com o protocolo congelado; se as 4 runs forem válidas e conferirem (§7), elas **são** o bloco da seed 1
da campanha (o driver com `--retomar` não as repete).

## 5. Métricas
SR por instância (IC Wilson), FP por missão, abstenções, TTD (sim), passos, tempo de missão,
caminho, tentativas VLM (planejamento/visão), latência p50/p95, IoU da confirmação, cobertura do
anotador. Não coletadas: GPU/VRAM (a menos que #5 esteja pronto), distância a obstáculo.

## 6. Análise
`agregar_runs.py runs/c02_deslizamento --validar`, `--baseline ... --condicao hibrido --familia`,
`--projecao` como secundária; figuras SR/FP/TTD; tabela única por condição.

## 7. Pré-requisitos (antes da primeira missão)
- [x] #92 (agente: confirmação por instância) mergeado e conferido pelo Codex (fechada).
- [x] #93 (Isaac: anotador, trajetória dos pedestres, cenário c02) mergeado e conferido (fechada).
- [x] Este protocolo aprovado (§0) e congelado (cabeçalho; #116).
- [x] (2026-12-04, errata 1) Lote de fumaça 4/4 com `agregar_runs.py --validar` OK, IoU registrado e conferência dos manifests (#116): `config.detector.sha256` = pesos da §0, `imgsz` 960,
  `config.yolo_conf` 0,5, `politica_postura_sem_vlm = qualquer_pessoa`, `associacao = origem` nas confirmações com caixa, `gt_por_frame` casados, `reinicios = 0`.

## 8. Congelamento e erratas
**Congelado em 2026-12-04** (commit no cabeçalho). Alterações feitas **no ato** do congelamento em relação ao rascunho de 2026-12-03 (todas já decididas pelo pesquisador ou
declaradas aqui antes de qualquer missão da campanha): linha **Detector** (nova; #113, decisão de 2026-12-04); linha **Postura** = (a) com a medição que reprovou (b) (#111, decisão de 2026-12-03);
linha **Base de tempo** = `MAVROS_USE_SIM_TIME=true` com a medição do smoke (#106); §2 (detector e veredito de postura de `yolo_only`/`varredura_fixa` reescritos conforme a política (a)); §3
(a taxa sim/parede deixa de ser limiar de validade: **ajuste do executor, a confirmar pelo pesquisador**); §4 (o lote de fumaça conta como o bloco da seed 1); §7 (pré-requisitos marcados).

| data | commit | errata | efeito nas runs |
| --- | --- | --- | --- |
| 2026-12-04 | `21fcf85` (código dos manifests do lote) | **Errata 1** — lote de fumaça (seed 1 × 4 condições, `run_001_1`…`run_004_1`) concluído e conferido (`diario.md`). (i) §7: a caixa do lote de fumaça foi marcada. (ii) §3: a taxa sim/parede do lote foi **0,566–0,589×** (≥ 0,5×, o limiar do rascunho), não os 0,40–0,45× da #105 em que o texto do congelamento se apoiou; a razão varia com a deriva da máquina e com a duração da missão (as 4 runs duram 17–83 s de simulação), então a leitura de §3 fica: **`config.sim_rate` é registrado por run e é informativo, nunca excludente** — nada mais muda. | nenhum (as 4 runs são válidas; o protocolo, o ambiente e o driver seguem como congelados) |
| 2026-12-04 | `304fdc0` | **Errata 2** — precedência do ambiente e tiling explícito (#118; achados 1 e 2 do Codex, rodada 2 da #116). (i) Falha encontrada antes das seeds 2–12: `v2_load_dotenv` só preservava do chamador cinco `YOLO_*`; com um `.env` conflitante, `PERCEPTION_MODE` (o braço pedido virava `hybrid`), `MAVROS_USE_SIM_TIME` (a pose voltava ao tempo de parede) e `YOLO_CONFIRM_VLM` (o híbrido deixava de confirmar com o VLM) eram sobrescritos, e a ausência de `YOLO_TILING` no `ambiente.env` deixava o `.env` ligar o tiling (`2x2@0.2`: o mesmo peso, outra inferência). (ii) **Regra, daqui em diante:** precedência **export do driver > `ambiente.env` > `.env`**; `v2_load_dotenv` nunca sobrescreve variável já exportada (o `.env` só preenche o que falta; as chaves do VLM continuam vindo dele). (iii) `ambiente.env` passa a exportar explicitamente `YOLO_TILING=` (vazio = quadro inteiro) e `YOLO_CONFIRM_VLM=true`; `PERCEPTION_MODE` segue exportado por condição pelo driver (`hibrido→hybrid`, `yolo_only→yolo_only`, `vlm_only→vlm_only`, `varredura_fixa→yolo_only`). Os valores que o protocolo fixa **não mudam** (§0 e §2 já diziam sem tiling, híbrido confirmado pelo VLM e `MAVROS_USE_SIM_TIME=true`): a errata os torna explícitos e verificáveis. (iv) `agregar_runs.py --validar --protocolo c02` passa a reprovar `condicao` ≠ `config.perception_mode` efetivo, `config.detector.tiling` ≠ `null`, perfil ≠ `c02` e híbrido sem `config.yolo_confirm_vlm`, e a avisar forte confirmação com caixa e `associacao` ≠ `origem` (o validador deve ser rodado com `--protocolo c02` em toda análise da c02). Testes com `.env` hostil nas 4 condições (agente e MAVROS reais com `ros2` falso). | nenhum: as 4 runs da seed 1 (`run_001_1`…`run_004_1`) permanecem **válidas** (conferidas pelo Codex e pelo validador novo: `perception_mode` igual ao braço, `tiling` null, `yolo_confirm_vlm=true` no híbrido, `associacao=origem`; 4 válidas, 0 problemas). As seeds 2–12 só rodam depois da #118 |
| 2026-12-04 | `383153e` (agregador, repo pai) | **Errata 3** — regra de análise **pré-registrada** de H1/H2/H3, fixada antes de qualquer missão das seeds 2–12 (Codex, rodada 2 da #116, achado 3; #119). O §6 apontava um comando que roda Fisher bicaudal sem pares nem margem e TTD pela primeira confirmação *elegível*; o §1 só enunciava as alternativas. O comando, as hipóteses nulas, os testes, a família Holm, o tratamento de pares incompletos, a censura do TTD e o que é resultado inconclusivo estão na §8.1. | nenhum (as 4 runs da seed 1 seguem válidas; com n = 1 por braço todos os contrastes saem "insuficientes" e nenhuma escolha da §8.1 usou o resultado delas) |
| 2026-12-04 | `f77cd2c` (agregador, repo pai, #120) | **Errata 4** — **duas famílias** de contrastes, fixadas antes de qualquer missão das seeds 2–12 (decisão do pesquisador sobre o achado de poder da #119; #120). **Regra, daqui em diante:** (i) **família confirmatória** = H1a, H1b, H2, H3 (as hipóteses do §1), **Holm fechada com k = 4**, α = 0,05; H1 = H1a **e** H1b ajustadas < α; (ii) **família exploratória** = S1–S7, **p bruto**, rótulo `exploratoria`, **sem ajuste e sem decisão** (nunca entram no Holm nem geram veredito; o texto do artigo os apresenta como exploratórios). (iii) Regra do n mínimo inalterada: n de pares < 6 → insuficiente, p = 1 na família confirmatória (k fixo em 4); na exploratória, sem p. (iv) `plano_c02.csv` ganha a coluna `familia` (`confirmatoria`/`exploratoria`, no lugar de `tipo`), `p_holm` e `k_familia` só nas confirmatórias; o relatório imprime as duas famílias em seções separadas e a resolução da H1a recalculada para k = 4. **Motivo (poder com 12 pares):** na errata 3 os 11 contrastes dividiam um só Holm; com 12 pares a H1a (não inferioridade em −10 p.p.) só rejeitaria, mesmo no caso garantido, com `n01 = 0` e `n10 ≥ 6` (p bruto ≤ 0,0045), isto é, o híbrido teria de ganhar do `vlm_only` em metade das seeds; com k = 4 bastam `n10 ≥ 4` no pior caso e `n10 ≥ 2` se as outras três rejeitarem (tabela na §8.1). Os secundários S1–S7 não são hipóteses do §1 e não devem diluir H1–H3. A decisão não olhou nenhum resultado (as 4 runs da seed 1 têm n = 1 por braço). Substitui, na §8.1, a família única de 11 contrastes da errata 3; o resto da errata 3 (testes, pareamento, margem, TTD) segue. | nenhum (as 4 runs da seed 1 seguem válidas; n = 1 por braço: todos os contrastes saem "insuficientes") |

### 8.1 Errata 3 (e 4) — regra de análise pré-registrada (2026-12-04, #119, #120)

**Comando (substitui o do §6 para a inferência; da raiz do repositório pai):**

```bash
python -X utf8 .zcode/skills/analise-resultados/scripts/agregar_runs.py npl-drone-tracking/runs/c02_deslizamento --validar
python -X utf8 .zcode/skills/analise-resultados/scripts/agregar_runs.py npl-drone-tracking/runs/c02_deslizamento --protocolo c02 --saida npl-drone-artigo/results/c02_deslizamento --latex --csv --figuras
```

`--protocolo c02` só aceita manifests com `config.perfil_cenario=c02`, ignora `--baseline/--familia` (aviso) e exporta `plano_c02.csv` (um contraste por linha: `familia`, hipótese, teste, n de pares, diferença, IC, p bruto e, só nas confirmatórias, p ajustado por Holm e `k_familia`) no lugar de `contrastes.csv`; o relatório imprime a família confirmatória e a exploratória em seções separadas (errata 4). `--projecao` segue como análise secundária. Sem a flag, a saída é a exploratória da c01 e o agregador avisa que o plano não foi aplicado.

**Unidade e pareamento.** Unidade = a missão; bloco = a seed (mesma cena nos 4 braços). Todo contraste é **pareado por seed** e só usa **pares completos**: a seed entra se os dois braços têm exatamente uma run válida e o valor da métrica existe (sem `mission_stats`, a seed sai só dessa métrica). Seeds sem par, com mais de uma run válida no braço ou só com run `[fallback]` (`backend_trocado`, analisada à parte) ficam **fora e são listadas** no relatório; reexecutar o par inválido (§4) é o que as recupera. Com **menos de 6 pares** o contraste é **insuficiente**: nenhum teste, p bruto "n/d", e, na família confirmatória, conta como p = 1 (o tamanho da família não depende dos dados); na exploratória fica sem p.

**Interpretação do texto de H1** (ambíguo no §1): "SR(híbrido) ≥ SR(vlm_only) − 10 p.p. **e** tentativas de visão(híbrido) < (vlm_only)" é uma **conjunção** de duas componentes (H1a e H1b), cada uma com a sua nula; "tentativas de visão" = `vlm.chamadas_visao` (tentativas HTTP que enviam imagem, inclusive erro e timeout; `manifest-schema.md`); a margem vale para a diferença de SR em pontos percentuais (−10 p.p.), unilateral, sem afirmação de equivalência (§1).

| Id | Família | Hipótese (alternativa) | Nula | Teste (pareado por seed) |
| --- | --- | --- | --- | --- |
| H1a | confirmatória | SR(híbrido) − SR(vlm_only) > −10 p.p. | SR(híbrido) − SR(vlm_only) ≤ −10 p.p. | **não inferioridade exata incondicional** (abaixo) |
| H1b | confirmatória | visão(híbrido) < visão(vlm_only) | visão(híbrido) ≥ visão(vlm_only) | Wilcoxon de postos sinalizados exato, unilateral |
| H2 | confirmatória | FP(híbrido) < FP(yolo_only) | FP(híbrido) ≥ FP(yolo_only) | Wilcoxon exato, unilateral |
| H3 | confirmatória | SR(híbrido) > SR(varredura_fixa) | SR(híbrido) ≤ SR(varredura_fixa) | McNemar exato, unilateral |
| S1 | exploratória | SR(híbrido) ≠ SR(yolo_only) | igual | McNemar exato, bilateral |
| S2, S3 | exploratória | FP(híbrido) ≠ FP(vlm_only); FP(híbrido) ≠ FP(varredura_fixa) | igual | Wilcoxon exato, bilateral |
| S4–S6 | exploratória | TTD(híbrido) ≠ TTD(vlm_only); TTD(híbrido) ≠ TTD(yolo_only); TTD(híbrido) ≠ TTD(varredura_fixa) | igual | Wilcoxon exato, bilateral, sobre o TTD restrito (abaixo) |
| S7 | exploratória | abstenções(híbrido) ≠ abstenções(vlm_only) | igual | Wilcoxon exato, bilateral |

H1 = H1a **e** H1b; H2 e H3 têm uma única componente. Os contrastes S1–S7 são **exploratórios** (não são hipóteses do §1; o §1 trata abstenções como descritivas; a errata 3 os pusera na família Holm e a **errata 4** os tirou: p bruto, sem ajuste e sem decisão). Abstenções só contra `vlm_only` (`yolo_only` e `varredura_fixa` não abstêm por construção); visão só contra `vlm_only` (os demais têm 0 por construção).

**Famílias e decisão (errata 4).** **Família confirmatória:** **Holm** só sobre os **4 contrastes** H1a, H1b, H2 e H3, `α = 0,05`; a família é fechada (k = 4), mesmo que algum contraste fique sem dados. **Família exploratória:** S1–S7 com **p bruto**, rotulados "exploratório", sem ajuste e sem decisão (nunca entram no Holm). Uma hipótese é **suportada** se o p ajustado de **todas** as suas componentes é `< 0,05`; caso contrário é **"não demonstrada (inconclusiva)"** — nunca "equivalente" nem "inferior" (nenhum teste de inferioridade é pré-registrado). Custo assumido (errata 4): a família é fechada em k = 4 (o menor p é multiplicado por 4, não por 11). O relatório lista cada contraste com a hipótese que testa, o teste, o n de pares, a diferença (híbrido − base), o IC 95 % bootstrap percentil dos pares (2000 reamostragens, semente fixa; descritivo, a decisão vem do p), o p bruto e (nas confirmatórias) o p ajustado.

**SR e a margem de −10 p.p. (H1a).** Escolha: **teste exato incondicional de não inferioridade para dois binários pareados**, não o bootstrap. Motivo: o McNemar condiciona nos discordantes e testa diferença 0. Com margem ≠ 0, a lei dos discordantes depende da frequência de discordantes (parâmetro de perturbação). Já o bootstrap por seed, com tudo concordante (como os 12/12 da c01) degenera em IC de largura zero e "provaria" a não inferioridade com 12 pares, o que o desenho não sustenta. Implementação: estatística de escore de Tango (variância restrita à nula) ordenando as saídas `(n10, n01)` (`n10` = híbrido acerta e `vlm_only` falha; `n01` = o inverso); p = o **supremo**, sobre a frequência de discordantes, da probabilidade de uma saída tão extrema na fronteira da nula (`p10 = t`, `p01 = t + 0,10`). H3 e S1 (sem margem) usam o McNemar exato condicional.

**Resolução com 12 pares (o que é inconclusivo; recalculada para k = 4, errata 4).** Sem ajuste, a H1a só rejeita com `n01 = 0` e `n10 ≥ 2`, `n01 = 1` e `n10 ≥ 4`, `n01 = 2` e `n10 ≥ 6`, `n01 = 3` e `n10 ≥ 8`. **Tudo concordante (inclusive 12/12 nos dois braços, como na c01) dá p = 0,28: inconclusivo.** Com o Holm de k = 4, a H1a rejeita se `p bruto < 0,05 / m`, em que `m` é o multiplicador de Holm da H1a (1 se as outras três já rejeitaram e ela é a última; 4 se ela tem o menor p). Menor `n10` que rejeita, por `n01` (n = 12):

| posição da H1a no Holm | limiar `0,05/m` | `n01 = 0` | `n01 = 1` | `n01 = 2` | `n01 = 3` |
| --- | --- | --- | --- | --- | --- |
| m = 1 (as outras três rejeitam) | 0,0500 | `n10 ≥ 2` | `n10 ≥ 4` | `n10 ≥ 6` | `n10 ≥ 8` |
| m = 2 | 0,0250 | `n10 ≥ 3` | `n10 ≥ 6` | `n10 ≥ 8` | — |
| m = 3 | 0,0167 | `n10 ≥ 3` | `n10 ≥ 6` | `n10 ≥ 8` | — |
| m = 4 (garantido, qualquer que seja o resultado das outras) | 0,0125 | `n10 ≥ 4` | `n10 ≥ 6` | `n10 ≥ 9` | — |

("—" = nenhuma saída rejeita.) Para comparação, com a família de 11 contrastes da errata 3 o caso garantido exigia `n01 = 0` e `n10 ≥ 6`, ou `n01 = 1` e `n10 ≥ 8`. O `m` de cada execução é a posição da H1a na ordem crescente dos p brutos das quatro confirmatórias (Holm). Com 12 seeds a não inferioridade na margem de 10 p.p. só é demonstrável se o híbrido superar o `vlm_only` em algumas seeds; um empate de SR **não** a demonstra e o artigo deve dizê-lo (o agregador imprime esta tabela a cada execução, para os 12 pares planejados e, se diferente, para os pares observados).

**TTD (primeira confirmação verdadeira, com censura).** O TTD de tabela, figura e contrastes é `resultado.t_primeira_verdadeira_s` (segundos de simulação): **nunca** `t_primeira_deteccao_s`, que mede a primeira confirmação elegível e pode ser falso positivo. O protocolo (§0, §5) define o TTD mas não diz o que fazer sem confirmação verdadeira; esta errata fixa: **sem confirmação verdadeira em 600 s (o orçamento), a run é censurada à direita em 600 s**, inclusive quando houve só falsos positivos, e o contraste usa o **tempo restrito** `min(TTD, 600 s)` por seed (diferença híbrido − base, Wilcoxon exato bilateral): a ordem é conhecida mesmo com censura (o censurado é ≥ qualquer tempo observado), e par censurado nos dois braços tem diferença zero e não pesa. A **tabela e a figura** mostram o TTD **só das runs que alcançaram a confirmação**, com `k/n` (as censuradas são contadas e não entram na média/mediana, que é descritiva e condicional ao sucesso: nunca é testada).

**Fora do plano.** Condições com sufixo (`[fallback]`, `[parede]`) não entram nos contrastes; a análise secundária por projeção, o fallback `gpt-5-mini` e qualquer comparação não listada acima são exploratórios e declarados como tais no texto (S1–S7 são exploratórios por construção: errata 4).
