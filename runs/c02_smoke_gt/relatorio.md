# Smoke da #105: GT dinâmico no Isaac, custo, base de tempo da pose (#106), época do GT (#112), `range_down` (#43 A6) e postura (#111)

Consolidação do que o smoke produziu em `runs/c02_smoke_gt/` (Isaac 6.2 headless, `cenario_deslizamento`, perfil `c02`, seed 1; RTX 5090).
Texto longo e tabelas completas: `docs/gravacao_runs.md` (seções "Custo", "Smoke no Isaac", "Base de tempo da pose", "Continuidade do `/clock`",
"`range_down` e a malha"). Commit do código sob teste: tracking `864ab8d` (+ o commit que traz este relatório). A configuração usada está em
`sim.yaml.smoke` (difere do `sim.yaml` do repositório só em `scenario.profile: c02` e `people.seed`/`people.victims.seed: 1`; `sim.yaml.orig` = o do
repositório); o repositório **não** recebe essas três linhas (a c02 troca o perfil com `yamlset.py`; o c01 e `docs/reproducao_c01.md` seguem intactos).

## (i) Overlay e alinhamento

- Quadros e classes: com PX4 e giro a 6 m, **2636 quadros com instâncias em 150 s** (MAVROS sim), 945 com detecção, **339 com vítima e pedestre juntos**;
  `vitima` 966 e `pedestre` 1451 detecções; em parede 4752 (330 s) e 2877 (190 s) quadros, 354 e 494 com as duas classes. Sem PX4 (drone parado,
  30 s): 459 quadros, nenhuma detecção (o campo de visão do spawn não tem alvo; reprovado por exigir as duas classes, como esperado).
- Resolução e render product: `image_raw` 960×540 = esperado; anotador no `/Render/OmniverseKit/HydraTextures/Replicator`; contagem igual de imagens e
  instâncias (2637 × 2636, borda da janela); carimbo idêntico em ns em 2608/2636 e a 1 ns nos outros 28.
- Overlays: 16 PNGs gerados (8 sim, 8 parede); 3 inspecionados a olho (caixas sobre os pixels dos pedestres e das vítimas, cruz da projeção
  independente deslocada 25–50 px por erro de pose). No git: 10 (5 + 5) em `overlay/`.
- **Mediana do erro do centro (caixa publicada − projeção), por base de tempo da pose:**

| Base do MAVROS | pedestre, deslocamento 0 | pedestre, melhor deslocamento | vítima, deslocamento 0 |
| --- | ---: | ---: | ---: |
| sim (`true`), giro 150 s | 12,5 px (n = 807) | **10,2 px** a −0,4 s | 26,9 px (n = 945) |
| parede (`false`), giro 190 s | 16,4 px (n = 808) | **15,8 px** a −0,1 s | 29,4 px (n = 946) |
| parede (`false`), giro 330 s | 26,2 px (n = 790) | **23,9 px** a +0,3 s | 24,9 px (n = 810) |

  A curva contra o deslocamento é plana (10,2–12,5 px em sim): o resíduo é geométrico (≈ 0,35 m a 26 m), não de tempo. A vítima erra mais
  (≈ 27 px ≈ 0,85 m) e com viés de sinal oposto (`du` ≈ +23 px contra −1 do pedestre): compatível com o ponto do GT da vítima não ser o centro do
  corpo visível; não investigado. O viés de `du` varia com o yaw da pose (−19 a +34 px entre faixas de 45°), apontando erro de yaw/montagem do PX4, não do
  anotador. O verificador agora também grava o erro **relativo** pedestre − vítima no mesmo quadro para separar as causas no próximo smoke
  (o código existe e tem teste sintético, `tests/test_gt_dinamico_check_105.py`; **não foi exercitado em Isaac vivo**, porque entrou depois da última
  medição). IoU aproximado do pedestre (caixa justa × prisma ideal): mediana 0,18–0,20 (informativo; não é critério).

## (ii) Cobertura `gt_por_frame` dos manifests gravados (6 runs, `varredura_fixa`, gravador novo por missão)

| run | MAVROS | anotador | analisados | casados | expirados | perdidos | reinícios | `associacao` | confirmação |
| --- | --- | --- | ---: | ---: | ---: | ---: | ---: | --- | --- |
| 001 | parede | ligado | 6 | 6 | 0 | 0 | 0 | indisponivel | pedestre, IoU 0,91, falso positivo |
| 002 | parede | ligado | 6 | 6 | 0 | 0 | 0 | indisponivel | pedestre, IoU 0,87, falso positivo |
| 003 | parede | desligado | 2 | 0 | 2 | 0 | 0 | indisponivel | `nao_verificavel` (`pose_nao_associada`) |
| 004 | parede | desligado | 1 | 0 | 1 | 0 | 0 | indisponivel | `nao_verificavel` (`pose_nao_associada`) |
| 005 | **sim** | ligado | 2 | 2 | 0 | 0 | 0 | **origem** (0,004 s) | pedestre, IoU 0,91, falso positivo |
| 006 | **sim** | ligado | 3 | 3 | 0 | 0 | 0 | **origem** (0,008 s) | pedestre, IoU 0,93, falso positivo |

Com o anotador ligado **11/11 quadros casaram** (0 expirados, 0 perdidos); desligado, 3/3 expiram (c01, como projetado). As runs 003 e 004 são a #106 em
manifest real. As 6 runs são válidas (`valida = true`, `termino = complete_task`, 0 vítimas verdadeiras: o baseline confirmou uma "pessoa deitada" em todas (um pedestre em 001, 002, 005 e 006 = falso positivo; 003 e 004 `nao_verificavel`),
porque a política efetiva é (a) `qualquer_pessoa`).

## (iii) Custo por par (razão sim/parede em regime; anotador = só `instances.enabled`, `hz: 0`)

| Par (mesma sessão) | anotador desligado | anotador ligado | efeito |
| --- | ---: | ---: | ---: |
| sem PX4, parado, 300 s, A-B-A-B | 0,541× / 0,538× | 0,504× / 0,511× | **−5,9 %** |
| PX4 + MAVROS + agente + gravador, missão (runs 003/004 × 001/002) | 0,450× / 0,450× | 0,452× / 0,457× | **+0,6 %** (ruído) |
| PX4 + MAVROS ociosos | 0,544× | (não isolado: a sessão tinha 2 voos, 0,503×) | — |

Na mesma configuração a razão caiu de 0,45× para **0,395×** uma hora depois (runs 005/006, e já nos primeiros 120 s da sessão): a deriva da máquina é maior que o
efeito do anotador. **Correção do doc:** a frase "≥ 0,5× em todas" está errada (0,43×, 0,42× e 0,395–0,457× com PX4 + agente ficam abaixo de 0,5×; o 0,59× comparava com um
controle c01 de outra janela). Razão de referência da c02 em missão: ≈ 0,40–0,45× (600 s de simulação ≈ 22–25 min de parede).

## (iv) #106, `use_sim_time` no MAVROS: **VIÁVEL**

| | `false` (parede) | `true` (simulação) |
| --- | --- | --- |
| base do carimbo da pose | parede (2760/2760; 4529/4529) | simulação (2528/2528) |
| Δt pose − imagem | só recepção: mediana 0,011–0,012 s | **mediana 0,000 s; p90 0,000; máx 0,096; 2637/2637 ≤ 0,1 s** |
| `associacao=origem` (regra do agente) | **0 %** (0/2877; 0/4752) | **99,89 %** (2634/2637) |
| `associacao` nos manifests de missão | indisponivel 4/4 | origem 2/2 (Δt 0,004 e 0,008 s) |
| heartbeat / timeouts / perdas | ok / 0 / 0 (3 sessões) | ok / 0 / 0 (2 sessões) |
| `TM: Time jump` (ressincronia do FCU) | 29 em ≈ 26 min (1,1/min) | 23 em ≈ 33 min (0,7/min) |
| armar → decolar → pousar → desarmar por pouso (PX4) | 10 → 10 → 10 → 9 | 7 → 7 → 7 → 7 |
| failsafe | 0 | 0 |

Armar, OFFBOARD, decolar e pousar funcionaram pelas ferramentas do agente em `true` (2 missões gravadas + 1 híbrida com VLM sem gravador, que decolou, andou e fez
`safe_abort` → RTL). Pedir `true` ao `px4.launch` do pacote **não funciona** (o argumento não existe): foi preciso `config/mavros_px4.launch`. Padrão do script
continua `false`; a c02 deve exportar `MAVROS_USE_SIM_TIME=true`. Limites: n pequeno (2 missões gravadas em `true`, `varredura_fixa`, sem VLM gravado); a razão sim/parede não foi
isolada; logo depois do `HEARTBEAT` o `connected` leva ≈ 45 s de parede para virar `true`. Decisão final cabe ao §0 do protocolo (#94).

## (v) #112, `reinicios` e `recuo_clock`

6/6 runs: `reinicios = 0`, `anomalias.recuo_clock = []`, `config.clock.regressoes = 0`, `clock.problema = ''`. O `/clock` é contínuo entre as missões do mesmo
boot (001 → 002: 346,1 s → 386,2 s; 003 → 004: 52,6 s → 89,4 s; 005 → 006: 63,8 s → 97,0 s): não houve recuo para exercitar. `reinicios = 0` é esperado
porque `missao.sh`/`campanha.sh` relançam o gravador por missão; a garantia de código da #112 só se manifesta num gravador reutilizado e está coberta pelos testes, não por este smoke.

## (vi) #43 A6, `range_down` atravessou a malha?

**Sim, só com o corpo encostado no solo; não bloqueia pouso nem guarda.** Em repouso e nos últimos ≈ 0,2 m do pouso o raio devolve **1,06 m** (decolagem: 1,06 → 1,14 m em
z < 0,1 m; pouso a 3 m: `range/z` = 0,25/0,20 m e logo **1,12/0,01 m**, 1,06 constante até desarmar a 8,1 s de simulação; `logs/voo_giro_pouso_simtime.out`). No ar acompanha o
solo (`range − z` mediana 0,00–0,01 m, n = 1138; 0 leituras não finitas em 2404). Nada consome `range_down` para decidir (guarda de altura = clamp do setpoint; pouso = detector do PX4;
`range_down` só alimenta `seguranca.agl_min_m`, que ignora < 0,3 m); PX4 desarmou por pouso em 16/17 ciclos (o 17º foi cortado ao derrubar a sessão); `setpoints_recusados = 0`,
`setpoints_clampados = 0` nas 6 runs. Recomendação: nenhuma mudança agora; se a guarda passar a usar o sensor, ignorá-lo abaixo de 0,3 m de `z`.

## Postura (#111): `validar_postura.py --conjunto runs/c02_smoke_gt/postura.jsonl`

Saída completa do script: `validacao_postura_c02.md` e `.json` (ao lado). `docs/validacao_postura.{md,json}` **não** foram regenerados: `tests/test_validar_postura.py` os fixa à fonte padrão
(c01) e continuam com a validação c01 "inconclusiva"; a c02 só passa a valer ali quando o pesquisador decidir a política.

Conjunto: 651 caixas com pose 6-DoF associada por `origem` (651/651; MAVROS sim) = **275 `lying` (vítima) e 376 `standing` (pedestre)**; ≥ 30 em cada classe: **cumprido, sem voo extra**.
400 caixas do anotador (200 + 200: isola o classificador do detector) e 251 do YOLO (75 vítimas + 176 pedestres: o que os braços sem VLM de fato veem). Altitude da pose 2,9–9,0 m;
distância à câmera da vítima 3,2–47,6 m (mediana 14,8 m; n = 275) e do pedestre 8,8–54,9 m (n = 82, os demais sem projeção); 6 faixas de yaw de 45°; 49 caixas de vítima e 151 de pedestre a menos de 1 % da borda. Cinco vítimas e dez pedestres
de **uma única seed**: as 651 caixas são quadros consecutivos dos mesmos alvos, então o IC binomial abaixo é otimista.

| Variante / fonte | n | acurácia | recall `lying` | recall `standing` | abstenção (`unknown`) |
| --- | ---: | ---: | ---: | ---: | ---: |
| **`geometria_plano` (decisória), todas** | 651 | **69,6 %** [65,9; 73,0] | **55,3 %** | **80,1 %** | 30,3 % |
| `geometria_plano`, anotador | 400 | 62,5 % | 54,0 % | 71,0 % | 37,2 % |
| `geometria_plano`, YOLO | 251 | 80,9 % | 58,7 % | 90,3 % | 19,1 % |
| `razao`, todas | 651 | 81,7 % | 88,7 % | 76,6 % | 17,2 % |
| `razao`, YOLO | 251 | 89,2 % | 93,3 % | 87,5 % | 10,4 % |

Matriz da decisória: `lying` → 152 `lying`, **0 `standing`**, 123 `unknown`; `standing` → **1 `lying`**, 301 `standing`, 74 `unknown`.
**Leitura por classe** (≥ 30 amostras e ≥ 90 % de recall em cada): amostras ok (275 e 376); recall `lying` 55,3 % ✗ e `standing` 80,1 % ✗ → regra do §0 **reprovada**;
política efetiva continua **(a) `qualquer_pessoa`**. `POLITICA_POSTURA_SEM_VLM` **não foi alterada**.
**O que a medida mostra e uma proposta (não aplicada):** o classificador quase não erra (1 troca em 651 = 0,15 %); o que o reprova é a **abstenção** (45 % das vítimas e 20 % dos
pedestres viram `unknown`, contados como erro pela leitura declarada). Uma política (b′) "confirma se `lying` **ou** `unknown`; rejeita só `standing`" não perderia nenhuma
vítima neste conjunto (0/275 `lying` → `standing`; 0/75 no YOLO) e descartaria 80,1 % dos pedestres (90,3 % no YOLO: 159/176) em vez de nenhum em (a). Também a variante `razao` no YOLO
(89,2 %; recall 93,3 / 87,5 %) passa perto do limiar, mas não é a decisória. Qualquer troca é decisão do pesquisador e exigiria nova seed (outra cena) para não validar no mesmo conjunto.

## O que não foi possível / incidentes

- **Missão híbrida acidental e sem gravador.** Ao montar o voo de pouso chamei `missao.sh` sem argumentos; ele subiu o agente em modo híbrido com o VLM hospedado (18 chamadas ao Gemini,
  gasto de cota pequeno) e o gravador recusou a condição vazia (nenhuma run foi criada). A missão decolou, procurou e fez `safe_abort` → RTL; o voo roteirizado só começou depois do `armed:false`.
  Usei-a apenas como observação de estabilidade (sem números de manifest); o log foi descartado.
- Taxa sim/parede em `use_sim_time:=true` **não isolada** (deriva da máquina de ≈ 13 % entre sessões).
- O **toque** do pouso nas runs gravadas não existe (o gravador fecha em `finished`, com o drone ainda descendo; o mínimo de `range_down` nas runs é 0,10–0,13 m); a medida de pouso vem do voo roteirizado.
- Erro relativo pedestre − vítima (separar yaw do PX4 de ponto do GT da vítima): implementado e testado só com dados sintéticos; sem medida em Isaac.
- Não houve missão **com VLM hospedado gravada** em `use_sim_time:=true` (a taxa de `origem` de uma missão híbrida completa fica para o lote de fumaça da c02).

## Arquivos

`overlay/` (PNGs selecionados), `postura.jsonl`, `validacao_postura_c02.{md,json}`, `run_001_1`…`run_006_1/` (manifest, `gt_frames.jsonl`, `pose.csv`, `range_down.csv`, `pedestres.csv`, `status.log`), `px4_giro_mavros_*.json` e
`relatorio_giro_*.md` (saída bruta do verificador), `logs/*.out` (verificador, voo de pouso, MAVROS e PX4 SITL de cada sessão), `logs/px4_*.log` e `logs/sim_mavros_true.log` (`[rate]` do Isaac;
os `sem_px4_*.log` de ≈ 5 MB ficam fora do git; as linhas `[rate]` deles estão em `logs/taxas_sem_px4.out`), `missao.sh`, `subir_isaac.sh`, `subir_px4_mavros.sh`, `derrubar_tudo.sh`, `wsl.sh`,
`taxa_intervalo.py`, `resumo_run.py`.

---

# Anexo: saída automática do verificador (`v2_gt_dinamico_check.py`, anexada a cada execução)

## A/B - sem PX4, drone parado no spawn (seed 1, perfil c02)

- Resultado: **REPROVADO**; ground truth `ground_truth_cenario_deslizamento_1.json`; pose da camera: `estatica`; janela 30 s; `image_raw` (960, 540) (esperado (960, 540)).
- Quadros com instancias: 459; com deteccao: 0; **com vitima e pedestre no mesmo quadro: 0**; deteccoes por classe: `{}`.
- Associacao da pose ao quadro: `{'estatica': 459}`; |dt| pose-quadro n=459, mediana 0.000 s, p90 0.000, max 0.000.
- Base de tempo `imagens`: `458`
- Base de tempo `clock_msgs`: `459`
- Base de tempo `mavros_msgs`: `0`
- Base de tempo `mavros_base`: `{}`
- Base de tempo `clock_menos_imagem_s`: `{'n': 458, 'mediana': 0.0, 'p90': 0.0, 'max': 0.03200000000000003, 'mediana_assinada': 0.0, 'identicos_1us': 457, 'n_total': 458}`
- Base de tempo `clock_menos_poses_s`: `{'n': 30, 'mediana': 0.003999999999997783, 'p90': 0.004999999999999005, 'max': 0.005000000000002558, 'mediana_assinada': 0.003999999999997783}`
- Erro do centro da caixa (pedestre): n=0; relativo a altura da caixa n=0; vies medio du=None, dv=None; alvos a n=0.
- Erro do centro da caixa (vitima): n=0; relativo a altura da caixa n=0; vies medio du=None, dv=None; alvos a n=0.
- IoU aproximado, pedestre (caixa justa x prisma ideal): n=0.
- Varredura do deslocamento temporal das poses dos pedestres (mediana px): ; melhor = `None`.
- Classes exigidas ['vitima', 'pedestre']: FALTAM ['vitima', 'pedestre'].

## A/B - com PX4, giro a 6 m, MAVROS use_sim_time:=false (seed 1, c02)

- Resultado: **APROVADO**; ground truth `ground_truth_cenario_deslizamento_1.json`; pose da camera: `mavros`; janela 330 s; `image_raw` (960, 540) (esperado (960, 540)).
- Quadros com instancias: 4752; com deteccao: 1537; **com vitima e pedestre no mesmo quadro: 354**; deteccoes por classe: `{'pedestre': 1359, 'vitima': 961}`.
- Associacao da pose ao quadro: `{'sem_pose': 34, 'recepcao': 4718}`; |dt| pose-quadro n=4718, mediana 0.012 s, p90 0.028, max 0.145.
- Base de tempo `imagens`: `4752`
- Base de tempo `clock_msgs`: `4752`
- Base de tempo `mavros_msgs`: `4529`
- Base de tempo `mavros_base`: `{'parede': 4529}`
- Base de tempo `clock_menos_imagem_s`: `{'n': 4752, 'mediana': 0.0, 'p90': 0.0, 'max': 0.03200000000000003, 'mediana_assinada': 0.0, 'identicos_1us': 4751, 'n_total': 4752}`
- Base de tempo `clock_menos_poses_s`: `{'n': 316, 'mediana': 0.0049999999999954525, 'p90': 0.012000000000000455, 'max': 0.01300000000000523, 'mediana_assinada': -0.0040000000000048885}`
- Base de tempo `mavros_base_dominante`: `parede`
- Base de tempo `associacao_agente`: `{'origem': 0, 'indisponivel': 4752, 'n': 4752, 'taxa_origem': 0.0, 'motivos': {'base temporal distinta': 4752}}`
- Base de tempo `pose_ultimo_carimbo_menos_clock_s`: `None`
- Base de tempo `mavros_taxa_hz_parede`: `13.82144791795332`
- Erro do centro da caixa (pedestre): n=790, mediana 26.2 px, p90 38.7, max 79.2; relativo a altura da caixa n=790, mediana 0.23 , p90 0.37, max 0.92; vies medio du=-25.561334259103035, dv=-3.822563878174094; alvos a n=790, mediana 11.6 m, p90 17.6, max 17.8.
- Erro do centro da caixa (vitima): n=810, mediana 24.9 px, p90 51.5, max 110.0; relativo a altura da caixa n=810, mediana 2.42 , p90 4.71, max 8.47; vies medio du=-23.976046584067603, dv=5.7735562847437905; alvos a n=810, mediana 27.1 m, p90 32.8, max 33.2.
- IoU aproximado, pedestre (caixa justa x prisma ideal): n=790, mediana 0.18 , p90 0.33, max 0.48.
- Varredura do deslocamento temporal das poses dos pedestres (mediana px): -0.6 s = 33.4, -0.5 s = 31.3, -0.4 s = 29.9, -0.3 s = 29.6, -0.2 s = 29.4, -0.1 s = 28.6, +0.0 s = 26.2, +0.1 s = 24.7, +0.2 s = 24.4, +0.3 s = 23.9, +0.4 s = 24.0, +0.5 s = 24.9, +0.6 s = 26.2; melhor = `{'deslocamento_s': 0.3, 'mediana_px': 23.87324005992393}`.
- Overlays: `overlay/quadro_t00028.936_ns28936000000.png`, `overlay/quadro_t00034.952_ns34952000000.png`, `overlay/quadro_t00043.528_ns43528000000.png`, `overlay/quadro_t00048.072_ns48072000000.png`, `overlay/quadro_t00057.224_ns57224000000.png`, `overlay/quadro_t00062.152_ns62152000000.png`, `overlay/quadro_t00066.664_ns66664000000.png`, `overlay/quadro_t00072.680_ns72680000000.png`
- Classes exigidas ['vitima', 'pedestre']: todas vistas.
