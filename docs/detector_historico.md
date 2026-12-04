# Histórico do detector de pessoa (#114)

Qual detector produziu cada run, e o que mudou entre a c01 e a c02. A identidade de um detector é o `sha256` dos pesos
(`manifest.config.detector.sha256`, issue #114), não o nome do arquivo: `yolov8n.pt` pode ser trocado por outros pesos sem mudar de
nome. O formato do campo está em `docs/gravacao_runs.md` ("Detector da run") e `.zcode/skills/experimentos/references/manifest-schema.md`.

O agregador (`agregar_runs.py --validar`) avisa FORTE se as runs válidas de uma campanha têm `sha256` diferentes; o `resumo.csv` leva
a coluna `detector` (`<modelo>@<8 primeiros hex do sha256>`).

## c01 — detector original

Detector das 48 missões válidas da c01 (`runs/c01_deslizamento`, 12 seeds × 4 condições; as condições `hibrido`, `varredura_fixa` e
`yolo_only` usam o YOLO, a `vlm_only` não). As runs da c01 são **anteriores** ao `config.detector`: o manifest tem só `config.yolo_model`
(`yolov8n.pt`) e `config.yolo_conf` (0,5); o restante abaixo vem de `docs/reproducao_c01.md` e do ambiente do WSL em 2026-12-03
(o mesmo da campanha).

| Parâmetro | Valor |
| --- | --- |
| Modelo | YOLOv8n (`yolov8n.pt`, pesos oficiais da Ultralytics pré-treinados no COCO; sem fine-tune do projeto) |
| Pesos | `yolov8n.pt` na raiz do tracking, `sha256` `f59b3d833e2ff32e194b5bb8e08d211dc7c5bdf144b90d2c8412c47ccfc83b36` (o arquivo versionado hoje confere com o de `docs/reproducao_c01.md`) |
| `imgsz` | 640 (padrão do `predict`; a c01 não o passava) |
| `conf` | **0,5** (piso do protocolo c01; `YOLO_CONF`, registrado em `started.yolo_conf` e `config.yolo_conf`) |
| `iou` (NMS) | 0,7 (padrão do `predict`) |
| Tiling | nenhum |
| Dispositivo | CPU (`YOLO_DEVICE=cpu`, a GPU fica com o VLM local e o Isaac) |
| Versões | `ultralytics 8.4.224`; `torch 2.15.0` (metadados do venv do WSL; `docs/reproducao_c01.md` registra `2.15.0+cu132`) |
| Classe | só `person` (id 0) |

### Números medidos com esse detector

| Medida | Valor | Fonte |
| --- | --- | --- |
| Caixas do YOLO salvas na c01 | **49**, em 36 quadros com YOLO; **todas de pedestres** (nenhuma de vítima deitada; 0 amostras `lying`) | `docs/validacao_postura.md` §1 e §4; `docs/validacao_postura_rotulos.csv` |
| Vítimas deitadas dentro do campo de visão que ficaram dentro de alguma caixa | **1 de 25** (19 dos 36 quadros têm ao menos uma vítima no campo; limite superior, oclusão ignorada) | `docs/validacao_postura.md` §4 |
| Taxa de sucesso (SR) pelo critério do protocolo (distância da pose do drone ao alvo) | **100 %** nas 4 condições (12/12 cada; IC 95 % Wilson [75,8 %; 100 %]) | `npl-drone-artigo/results/c01_deslizamento/resumo.csv` |
| Caixas a ≤ 3 m de uma vítima, por projeção do pé da caixa no terreno | **1 de 24** caixas pontuáveis (4,2 %; IC 95 % [0,7 %; 20,2 %]); as outras 24 das 48 confirmações são ambíguas (12 sem caixa, 7 com caixas múltiplas, 5 com associação desconhecida) | `npl-drone-artigo/results/c01_deslizamento/resumo_projecao.csv` (linha `todas`), `repontuacao_projecao.csv` |
| Acurácia do classificador de postura sobre essas caixas | 91,8 % (45/49), mas só em `standing`: mede especificidade, não a tarefa; validação **inconclusiva** | `docs/validacao_postura.md` |

Leitura: o SR de 100 % da c01 vem do critério de distância (o drone terminou perto do alvo), não de o detector ter enquadrado a
vítima: o YOLOv8n a 640 px, `conf` 0,5, enquadrou 1 de 25 vítimas deitadas no campo de visão. A troca do detector (#113) ataca esse
gargalo; esta tabela é o "antes".

## c02 — escolha

A/B da #113 no mesmo conjunto de avaliação, pontuado contra o anotador de instâncias (#93). **Nada foi trocado nos scripts**: o padrão
continua `yolov8n.pt`, `imgsz` 640, `conf` 0,5, sem tiling. A troca é decisão do pesquisador e vai para o `protocolo.md` da c02
(proposta ao fim da seção). Cada linha vem de `runs/c02_detector/resultados/<config>.json` (`config.detector` completo + métricas por
`conf`, por classe e por faixa de distância; tabela gerada: `resultados/resumo.md`).

### Conjunto de avaliação (nunca entrou em treino)

`runs/c02_detector/dados/aval/` (`indice.jsonl` + rótulos YOLO; as imagens PNG ficam fora do git, ~520 MB): `cenario_deslizamento`,
perfil `c02`, **seeds 111 e 112**, voo roteirizado `v2_voo_gt.py --preset dataset` (giro a 5 m na origem e, por vítima do GT, aproximação
a 30/20/12/7 m dela a 9/7/5/3 m de altura mais um ponto lateral a 10 m; altura mínima de 3 m + margem sobre o ponto mais alto do terreno
ao redor), gravado por `scripts/gravar_dataset_detector.py` com a mesma regra de pose do agente. Rótulo = instância do anotador
(`/drone/camera/instances`, classe `vitima` | `pedestre`, visibilidade ≥ 0,3 e caixa ≥ 3 px; o resto é região a ignorar).

| Conjunto | Seeds | Quadros | Quadros com vítima | Instâncias `vitima` | Instâncias `pedestre` |
| --- | --- | ---: | ---: | ---: | ---: |
| Avaliação (decisão) | 111, 112 | 586 (286 + 300) | **444** (215 + 229) | 578 | 643 |
| Treino do fine-tune | 101–108 | 2235 | 1772 | — | — |
| Validação do treino (escolha do ponto) | 109, 110 | 547 | 442 | — | — |
| Sanidade (`runs/c02_smoke_gt/postura.jsonl`, seed 1) | 1 | 651 caixas, **sem imagens** | — | 200 (anotador) | 200 (anotador) |

O conjunto de sanidade da #105 guarda só caixas e poses (nenhum PNG), então **não dá para reavaliar os detectores nele**; serve de
comparação de distribuição. A seed 1 é da c02, por isso não entrou em nenhuma decisão. As 75 caixas de vítima que o YOLOv8n (640, conf
0,25) acertou no smoke têm distância mediana à câmera de 12,4 m e altura de 50 px, contra 15,4 m e 30 px das 200 caixas do anotador:
o detector original só pega a vítima grande e próxima, o que bate com os 6,1 % medidos abaixo (conf 0,25). Distribuição do conjunto novo
(vítima, mediana [p10; p90]): distância 17,4 m [8,5; 31,6], altura da caixa 24 px [10; 74] (smoke: 15,4 m, 30 px), largura 68 px [36; 144].

### Métricas (conjunto de avaliação, 578 instâncias de vítima deitada; IoU ≥ 0,5 contra o anotador, detecção de qualquer classe `person`)

Recall = vítimas do anotador cobertas por uma caixa do detector / vítimas do anotador. Precisão = detecções que casam com alguma pessoa
rotulada / detecções (as que casam só com instância a ignorar não contam). IC 95 % de Wilson (otimista: os quadros são consecutivos e as
instâncias vêm de **10 vítimas distintas**, 5 por seed). ms/quadro = mediana de `detectar_bgr` (o caminho do agente), GPU = RTX 5090 e
CPU = `YOLO_DEVICE=cpu` (60 quadros), ambos com o Isaac desligado.

| Detector | Pesos (`sha256`, 8 hex) | `imgsz` | `conf` | Tiling | Recall vítima deitada (IoU ≥ 0,5) [IC 95 %] | Precisão | FP / quadro | ms / quadro CPU | ms / quadro GPU |
| --- | --- | ---: | ---: | --- | ---: | ---: | ---: | ---: | ---: |
| **Original (c01): YOLOv8n** | `yolov8n.pt` (`f59b3d83`) | 640 | 0,5 | — | **1,2 %** (7/578) [0,6; 2,5] | 97,3 % | 0,015 | 10,2 | 7,7 |
| Original, `conf` 0,25 | `yolov8n.pt` (`f59b3d83`) | 640 | 0,25 | — | 6,1 % (35/578) [4,4; 8,3] | 89,8 % | 0,087 | 10,2 | 7,7 |
| Opção 1a: YOLOv8n, só `imgsz` | `yolov8n.pt` (`f59b3d83`) | 1280 | 0,25 | — | 18,5 % (107/578) [15,6; 21,9] | 97,6 % | 0,026 | 27,8 | 12,4 |
| Opção 1a, `conf` 0,5 | `yolov8n.pt` (`f59b3d83`) | 1280 | 0,5 | — | 8,5 % (49/578) | 99,4 % | 0,005 | 27,8 | 12,4 |
| **Opção 1b: YOLOv8n, imgsz 1280 + tiling 2×2 (melhor da opção 1)** | `yolov8n.pt` (`f59b3d83`) | 1280 | 0,25 | 2×2, sobreposição 0,2 | **30,8 %** (178/578) [27,2; 34,7] | 91,5 % | 0,114 | 106,9 | 36,9 |
| Opção 1b, `conf` 0,5 | `yolov8n.pt` (`f59b3d83`) | 1280 | 0,5 | 2×2 | 18,3 % (106/578) | 97,7 % | 0,026 | 106,9 | 36,9 |
| **Opção 3: YOLOv8s fine-tune** | `models/c02_yolov8s_person.pt` (`2331d7a2`) | 960 | 0,25 | — | **92,6 %** (535/578) [90,1; 94,4] | 95,7 % | 0,089 | 41,6 | 12,0 |
| **Opção 3, `conf` 0,5** | `models/c02_yolov8s_person.pt` (`2331d7a2`) | 960 | 0,5 | — | **91,5 %** (529/578) [89,0; 93,5] | **99,1 %** | **0,019** | 41,6 | 12,0 |

Variantes avaliadas além do pedido (todas em `resultados/resumo.md`): YOLOv8n a 1920 (25,1 % a conf 0,25; 14,4 % a 0,5) e 640 + tiling
(20,4 %; 8,1 %); fine-tune a 640 (91,7 %; 90,1 %), 1280 (92,4 %; 91,3 %) e 1280 + tiling (89,3 %; 86,9 %, precisão 80,5 % e 0,46 FP/quadro: o
tiling piora o fine-tune, porque o modelo já vê a pessoa inteira e os recortes só criam falsos positivos).

Recall de vítima por faixa de distância à câmera (n por faixa: 171 / 144 / 236 / 27):

| Detector | 0–12 m | 12–20 m | 20–35 m | ≥ 35 m |
| --- | ---: | ---: | ---: | ---: |
| Original 640, conf 0,5 | 3,5 % | 0,7 % | 0,0 % | 0,0 % |
| Opção 1b (1280 + 2×2, conf 0,25) | 67,2 % | 20,1 % | 13,1 % | 11,1 % |
| Opção 3 (960, conf 0,5) | 82,5 % | 96,5 % | 94,5 % | 96,3 % |

O fine-tune perde mais **perto** (0–12 m): das 49 vítimas que ele deixa passar a conf 0,5, 21 estão encostadas na borda do quadro
(corpo cortado) e 30 estão a menos de 12 m (visibilidade mediana 1,0, ou seja, não é oclusão; visto de 3–5 m o corpo ocupa o quadro
quase todo, de cima, fora da aparência do treino). Não investigado além disso.

### Fine-tune (opção 3)

| Item | Valor |
| --- | --- |
| Base | `models/yolov8s.pt` = YOLOv8s oficial (COCO, AGPL-3.0), `sha256` `1f47a78bf100391c2a140b7ac73a1caae18c32779be7d310658112f7ac9aa78a` (fora do git) |
| Pesos | `models/c02_yolov8s_person.pt` (22,5 MB, **no git**), `sha256` `2331d7a25b6ec377e4ac014110a3bdd00bae91a307af19a556cfd20eaf1f0a5b` (melhor ponto por mAP50-95 na validação: época 59 de 60) |
| Sidecar | `models/c02_yolov8s_person.pt.treino.json` (`{dataset, seeds, commit}` da #114 + hiperparâmetros, seed do treino, `sha256`, contagens); `commit` = `a5e1848` |
| Classe | uma só, `person` (id 0), vítimas **e** pedestres (o classificador de postura é que separa; duas classes não foram usadas) |
| Dados sintéticos | quadros do anotador, seeds **101–108** (2235, treino) e **109–110** (547, validação do treino); seeds 1–12 (c02) e 111–112 (avaliação) recusadas pelo script |
| Dado público | **HERIDAL** (Božić-Štulić et al., IJCV 2019; cópia convertida para Pascal VOC, Zenodo 5662351, versão 0.0.1, **CC BY 3.0**): 330 imagens (4000×3000) de um subconjunto fixo (semente 113), recortadas em janelas 960×540 em escala nativa (598 janelas de treino, 78 de validação; 2 janelas com pessoa + 1 de fundo por imagem) |
| Hiperparâmetros | `epochs` 60 (`patience` 20; rodou as 60), `imgsz` 960, `batch` 16, `seed` 113, `deterministic`, otimizador `auto`, `flipud` 0,5, `fliplr` 0,5, `mosaic` 1,0, `cache` ram; demais padrões do ultralytics 8.4.224 |
| Treino | ≈ 17 min na RTX 5090; curvas e `args.yaml` em `runs/c02_detector/treino/c02_yolov8s_person/` |

**Ablação sem o HERIDAL** (mesmos dados sintéticos, mesmo treino): pesos `models/c02_yolov8s_person_sint.pt` (`sha256`
`54e240569d3dc9316ba80404772464b8ab7e8df7c0124bd1b8fe79fd02edcef1`, fora do git): recall 91,9 % a conf 0,25 e **90,7 %** a conf 0,5, FP/quadro 0,075 e 0,036. O
dado público acrescenta ~1 ponto de recall (dentro do IC) e corta os falsos positivos pela metade; **no conjunto de avaliação o ganho
vem do dado sintético**, não do HERIDAL.

### Escolha e recomendação (não aplicada)

**Recomendação: opção 3**, `YOLO_MODEL=models/c02_yolov8s_person.pt`, `YOLO_IMGSZ=960`, `YOLO_CONF=0.5`, sem tiling (`YOLO_TILING` vazio), nas
quatro condições (baseline incluído). Critério da issue, recall de vítima deitada com IoU ≥ 0,5: **91,5 % contra 30,8 %** da melhor
configuração da opção 1 e **1,2 %** do original, com margem muito maior que os ICs. Em custo, 12 ms/quadro na GPU e 42 ms na CPU (o
detector da c01 roda em CPU para deixar a GPU ao VLM e ao Isaac): ~4× o tempo do original (10 ms) na CPU, mas bem abaixo dos 107 ms da
opção 1b; a latência do VLM não foi medida aqui para comparar. Dentro da opção 3 as variantes (imgsz 640/960/1280, conf 0,25/0,5) empatam em recall (90,1–92,6 %, ICs sobrepostos); escolhi
960 e conf 0,5 pelos menos falsos positivos (0,019/quadro contra 0,089 a conf 0,25), com 1,1 ponto a menos de recall; se o pesquisador
priorizar recall puro, `conf` 0,25 é a alternativa. A configuração `conf` e `imgsz` foi escolhida **no mesmo conjunto de avaliação**
(entre poucas variantes; viés pequeno), o checkpoint foi escolhido na validação (seeds 109–110).

Mudanças que a adoção exige (todas fora desta entrega): exportar as quatro variáveis no `campanha.sh`/`.env`, `YOLO_DEVICE=cpu`
mantido, linha "Detector" do `runs/c02_deslizamento/protocolo.md` (modelo, pesos + `sha256`, `imgsz`, `conf`, tiling, proveniência do
treino), `config.detector` sai preenchido do `descricao_detector` com `imgsz` 960 e o `treino` do sidecar. O `conf` 0,5
proposto é o mesmo piso do protocolo da c01.

### Limitações (declarar no artigo)

- **Viés sim→sim.** Treino e avaliação vêm do mesmo renderizador, do mesmo terreno e dos mesmos 5 assets de vítima e assets de pedestre; só
  a seed (posição, sorteio de assets, rotas dos pedestres) muda. Os 91,5 % medem o ganho de especializar o detector no domínio do
  experimento, **não** a generalização para vítimas reais ou outro simulador. As seeds 1–12 da c02 compartilham esses assets e o terreno,
  então o desempenho nelas deve ser parecido, mas isso é uma expectativa, não uma medida (nenhuma seed da c02 foi usada).
- **Poucas vítimas distintas.** 10 vítimas na avaliação (5 por seed) e 40 no treino; os ICs tratam as 578 instâncias como independentes e são otimistas.
- A comparação original × fine-tune não é "justa" no sentido de capacidade do modelo: o original nunca viu o domínio. Ela mede a
  decisão prática da c02 (qual detector entra na campanha), não a superioridade de uma arquitetura.
- Câmera: 960×540 fixos; `imgsz` e tiling não mudam os pixels, só a escala de inferência.
- Quadros com vítima na borda do quadro e a menos de 12 m são onde o fine-tune erra (acima).

### O que não foi possível

- **SARD** (IEEE DataPort, DOI 10.21227/ahxm-k331; também no Kaggle) exige login; sem credenciais, não baixado. Não usado.
- **HERIDAL original** (`ipsar.fesb.unist.hr`): conexão recusada nas duas tentativas; usada a **cópia do Zenodo** (CC BY 3.0, derivada da
  mesma base, "modified version … used to train the AIR detector"), de 8,3 GB; baixadas só 340 das 1684 imagens por requisições de intervalo
  (`~/dados_publicos/heridal`, fora do git, 1,6 GB). A licença é a declarada no registro do Zenodo; a do artigo original não foi verificada.
- Reavaliar os 651 do smoke: sem imagens gravadas (acima).
- Incidente: a seed 104 bateu no bloco de encosta (waypoint lateral sobre um buraco do heightmap) e acumulou quadros parados; descartada e
  regravada com o roteiro corrigido (`runs/c02_detector/logs/sessao_104_falha_batida.out`). As seeds 101–103 e 105 foram gravadas com o
  roteiro anterior à correção (sem a folga sobre o terreno), sem ocorrências.

### Reprodução

```bash
# no Git Bash, na raiz do tracking: uma sessao por seed (Isaac headless + PX4 + MAVROS + gravador + voo), repete para 111/112 (aval) e 101-110 (treino)
bash runs/c02_detector/sessao_dataset.sh 111 aval 2400
git checkout config/sim.yaml            # a sessao reescreve seeds e perfil do sim.yaml; restaure ao fim
# no WSL (venv do YOLO): avaliacao e treino
export V2_PROJECT_ROOT=$PWD
./scripts/avaliar_detector.sh --nome n_1280_tiling2x2 --pesos yolov8n.pt --imgsz 1280 --tiling 2x2@0.2 --conf 0.25 0.5 --conjunto runs/c02_detector/dados/aval --tempo-cpu
./scripts/treinar_detector.sh --conjunto-sintetico runs/c02_detector/dados/treino --seeds-treino 101 102 103 104 105 106 107 108 --seeds-val 109 110 \
    --heridal ~/dados_publicos/heridal --base models/yolov8s.pt --saida-pesos models/c02_yolov8s_person.pt
python runs/c02_detector/resumo_resultados.py
```

`config.detector` de uma run com o detector proposto: `YOLO_MODEL=models/c02_yolov8s_person.pt YOLO_IMGSZ=960 YOLO_CONF=0.5` (e
`YOLO_TILING=2x2@0.2` só para a opção 1b). O tiling grava `{linhas: 2, colunas: 2, sobreposicao: 0.2}` em `config.detector.tiling`.

## Reprodução dos números da c01

```bash
# validação de postura (cobertura do detector, §4), no WSL
python3 scripts/validar_postura.py runs/c01_deslizamento
# SR e resumo por projeção (agregador do repositório pai)
python3 .zcode/skills/analise-resultados/scripts/agregar_runs.py runs/c01_deslizamento --csv --saida <saida>
# versões do ambiente do detector
~/.local/share/nlp-drone-tracking/.python_deps/yolo-venv/bin/python -c "import importlib.metadata as m; print(m.version('ultralytics'), m.version('torch'))"
sha256sum yolov8n.pt
```
