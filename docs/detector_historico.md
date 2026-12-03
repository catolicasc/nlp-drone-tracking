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

Preenchida pela #113 (A/B no mesmo conjunto de avaliação: quadros do smoke `runs/c02_smoke_gt/postura.jsonl` + quadros novos do anotador
em seeds fora da c02; rótulo = instância do anotador, #93; métrica principal = recall de vítima deitada com IoU ≥ 0,5). Cada linha
traz o `config.detector` completo (pesos + `sha256`) do que foi avaliado; o vencedor vira o detector das quatro condições e seu
`config.detector` é o que o agregador confere em toda a campanha.

| Detector | Pesos (`sha256`, 8 hex) | `imgsz` | `conf` | Tiling | Recall vítima deitada (IoU ≥ 0,5) | Precisão | FP / quadro | ms / quadro CPU | ms / quadro GPU |
| --- | --- | ---: | ---: | --- | ---: | ---: | ---: | ---: | ---: |
| Original (c01): YOLOv8n | `yolov8n.pt` (`f59b3d83`) | 640 | 0,5 | — | | | | | |
| Opção 1a: YOLOv8n reconfigurado, sem tiling | `yolov8n.pt` (`f59b3d83`) | 1280 | 0,25 | — | | | | | |
| Opção 1b: YOLOv8n reconfigurado, com tiling 2×2 | `yolov8n.pt` (`f59b3d83`) | 1280 | 0,25 | 2×2 | | | | | |
| Opção 3: YOLOv8s com fine-tune | `models/<pesos>.pt` (preencher) | | | | | | | | |

Preencher junto: dataset do fine-tune (SARD/HERIDAL: versão e licença; quadros do anotador em seeds 101–110 para treino e 111–112
para validação, nunca as seeds 1–12 da c02), hiperparâmetros, épocas, seed do treino e `sha256` dos pesos (publicar hash e link se
> 50 MB; pesos fora do git), no sidecar `<pesos>.treino.json` (`{dataset, seeds, commit}`) ao lado dos pesos, que o
`config.detector.treino` lê. Escolha: *(a preencher pela #113, com o critério e a margem)*.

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
