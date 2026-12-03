<!-- campanha c02_deslizamento; criado 2026-12-03; imutavel apos aprovacao -->
# Protocolo — campanha c02 "busca de pessoa deitada com alvo por instância" (deslizamento)

**Status: RASCUNHO PRÉ-REGISTRADO, AGUARDANDO APROVAÇÃO DO PESQUISADOR (issue #94, épico #91).**
Depois de aprovado (☐ assinatura na §0), este arquivo é imutável; mudança = nova campanha.
Motivação: a c01 (`runs/c01_deslizamento/protocolo.md`) saturou o critério espacial (SR 100 %
em todas as condições) e a re-pontuação por projeção mostrou que nenhuma caixa pontuável
cobria a vítima deitada (#46, #84). A c02 corrige o desenho, não o sistema.

## 0. Decisões (aprovadas pelo pesquisador em 2026-12-03; #94, #106, #93 — congela após o lote de fumaça)
| Item | Decisão proposta | Aprovação |
| --- | --- | --- |
| Alvo | **instância**: a confirmação do agente devolve `{found, posture ∈ {lying, standing, unknown}, box (uma instância), box_origem, abstain}`; só `posture = lying` confirma; semântica igual nas 4 condições; `perception_mode` decide só a fonte da caixa (#92) | ☑ 2026-12-03 |
| Cenário | `cenario_deslizamento`, 10 pedestres IRA com trajetória gravada a 2 Hz, **5 vítimas** deitadas em 5 zonas a **18–35 m** da decolagem (perfil `scenario.profile=c02`, #93) (nenhuma vítima a < 15 m), raio de voo **40 m**, altitude 0,5–10 m (#93) | ☑ 2026-12-03 |
| Verdade terreno por frame | anotador do Isaac (bbox 2D + instância) nos frames confirmados (`/drone/camera/instances`), sincronizado com `image_raw`; pose 6-DoF do drone no frame (#92/#93) | ☑ 2026-12-03 |
| Critério de sucesso | confirmação com `posture = lying` cuja caixa tem **IoU ≥ 0,5 com a bbox da instância de uma vítima** no mesmo frame, **e** `complete_task` aceito dentro de 600 s de simulação. Fallback declarado se o anotador faltar no frame: projeção do pé da caixa no heightmap a ≤ 3 m da vítima (`criterio_classe = projecao`); sem projeção confiável → `nao_verificavel`. **Nunca** a distância do drone (#96). O fallback por projeção exige pose e calibração (`CameraInfo`, com dimensões iguais às da imagem e focais > 0) associadas ao quadro na mesma base de tempo, com carimbos comparados em ns e limite de tolerância inclusivo (#102, #109); sem isso é `nao_verificavel` | ☑ 2026-12-03 |
| Falso positivo | confirmação (`posture = lying`) cuja caixa casa com pedestre (IoU ≥ 0,5) ou com nada | ☑ 2026-12-03 |
| Abstenção | `abstain = true` não é confirmação; a missão continua; conta em `abstencoes` | ☑ 2026-12-03 |
| TTD | tempo de simulação até a primeira confirmação **verdadeira** | ☑ 2026-12-03 |
| Modelo VLM | `gemini-2.5-flash` (pool; fallback declarado `gpt-5-mini`, analisado à parte), versão/data registrada por run; `temperature` registrada | ☑ 2026-12-03 |
| Seeds / N | 12 seeds (1–12) × 4 condições = 48 missões válidas; um boot por seed; ordem embaralhada por seed | ☑ 2026-12-03 |
| Baseline | varredura fixa com a MESMA função de postura dos braços YOLO e o mesmo critério | ☑ 2026-12-03 |
| **Postura nos braços sem VLM** (achado 4 do Codex em #92: a razão largura/altura classificou 0/49 caixas da c01 como deitada) | **(a)** confirmam "qualquer pessoa" com diferença semântica declarada; **(b)** classificador de postura validado com o GT por instância do Isaac (recomendado; fallback (a) se acurácia < 90 %); **(c)** VLM só para a postura da caixa escolhida | ☐ a ☑ **b** ☐ c (2026-12-03; fallback (a) se acurácia < 90 %). **Medição (#111, `docs/validacao_postura.md`):** conjunto c01 = 49 caixas YOLO, todas de pedestres (a projeção rotulou 4 como vítima; a inspeção visual mostrou pedestres, com a vítima fora da caixa); acurácia 91,8 % (45/49, 4 `unknown`), mas **0 amostras `lying`**: o YOLOv8n enquadrou 1 de 25 vítimas deitadas no campo de visão. Validação **inconclusiva**; **opção efetiva: (a) provisória** (`por_yolo` confirma a caixa de maior confiança, `motivo=postura_nao_avaliada`; contrastes descritos como estratégias completas de percepção, não isolam a fonte da caixa) até validar (b) com frames do Isaac (≥ 30 caixas por classe, acurácia e recall por classe ≥ 90 %); trocar = uma constante (`POLITICA_POSTURA_SEM_VLM`) + `validar_postura.py` |
| Falha do VLM | híbrido → abstenção; vlm_only → erro de infraestrutura (retentativa/rotação como na c01); declarado por braço (#96) | ☑ 2026-12-03 |
| Pontuação | `run_manifest` por instância (IoU) com registro do IoU, da classe da instância e do fallback; projeção como análise secundária; nenhum manifest editado à mão | ☑ 2026-12-03 |
| Base de tempo da pose (#106) | `use_sim_time:=true` só no MAVROS, medido no lote de fumaça (Δt pose↔imagem, estabilidade); se instável → c02 pontua só por IoU e o fallback por projeção fica declarado indisponível | ☑ 2026-12-03 |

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

## 2. Condições (fator "percepção", 4 níveis)
| Condição | Fonte da caixa | Veredito de postura |
| --- | --- | --- |
| `hibrido` | YOLO (caixas numeradas no frame) | VLM escolhe UMA caixa (`box_id`) e a postura, ou abstém; inspeção só-YOLO é candidata, nunca confirmação (#96) |
| `vlm_only` | VLM devolve caixa normalizada da instância deitada | VLM |
| `yolo_only` | YOLO | função pura de postura (razão da caixa + regra declarada) |
| `varredura_fixa` | YOLO, grade fixa (24 pontos, 3 alturas) | mesma função pura |
Fixos: instrução única (pessoa deitada, roupas claras, área do deslizamento); YOLOv8n conf ≥ 0,5;
`max_steps 25`; 600 s de simulação; câmera 960×540 a 15 Hz, pitch 25°; `/clock` ligado.

## 3. Cenário
Como a c01, com as zonas de vítimas deslocadas para 18–35 m (encosta alta, leque de lama
distante, clareira norte), pedestres nas zonas atuais; `people.seed = victims.seed = S`;
`cena_hash` cobre zonas, seeds e heightmap. Lote de fumaça obrigatório (4/4 válidas) antes das
12 seeds, com anotador ativo e taxa sim/parede ≥ 0,5×.

## 4. Desenho e validade
48 missões; inválida só por infraestrutura (Isaac/PX4/MAVROS/VLM 5xx) — reexecutada com a
mesma seed/condição; abstenção e timeout são resultados, não invalidam. Registro por run: pose
6-DoF, instâncias por frame confirmado, calibração, versão do VLM, `config.amostragem`.

## 5. Métricas
SR por instância (IC Wilson), FP por missão, abstenções, TTD (sim), passos, tempo de missão,
caminho, tentativas VLM (planejamento/visão), latência p50/p95, IoU da confirmação, cobertura do
anotador. Não coletadas: GPU/VRAM (a menos que #5 esteja pronto), distância a obstáculo.

## 6. Análise
`agregar_runs.py runs/c02_deslizamento --validar`, `--baseline ... --condicao hibrido --familia`,
`--projecao` como secundária; figuras SR/FP/TTD; tabela única por condição.

## 7. Pré-requisitos (antes da primeira missão)
- [ ] #92 (agente: confirmação por instância) mergeado e conferido pelo Codex.
- [ ] #93 (Isaac: anotador, trajetória dos pedestres, cenário c02) mergeado e conferido.
- [ ] Este protocolo aprovado (§0) e imutável.
- [ ] Lote de fumaça 4/4 com `agregar_runs.py --validar` OK e IoU registrado.
