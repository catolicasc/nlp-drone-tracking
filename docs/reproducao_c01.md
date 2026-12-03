# Reprodução da campanha c01 (`c01_deslizamento`)

Roteiro para refazer a **análise** da c01 a partir deste repositório e, com a máquina de simulação, a **campanha**.
Protocolo congelado: `runs/c01_deslizamento/protocolo.md`; diário (re-execuções e análises suplementares):
`runs/c01_deslizamento/diario.md`; formato dos dados: `docs/gravacao_runs.md`. Issue: #89 (refs #51, #65).

## 1. O que está versionado e o que não está

| Dado | Versionado? | Onde |
| --- | --- | --- |
| `manifest.json`, `ground_truth.json`, `pose.csv`, `range_down.csv` das 50 runs (48 válidas + 2 inválidas por infra) | sim | `runs/c01_deslizamento/run_NNN_S/` |
| Protocolo, diário, driver (`lancar.sh`, `driver*.out`), `seeds.txt` | sim | `runs/c01_deslizamento/` |
| Re-pontuação por projeção (48 linhas) e resumo por condição | sim | `repontuacao_projecao.csv`, `resumo_projecao.csv` |
| **Pacote de evidências (48 quadros com a caixa desenhada, JSON, índice)** | sim | `runs/c01_deslizamento/evidencias/` (secção 6) |
| `status.log` por run, `search_evidence/` (PNG/JSON originais) e logs do Isaac por seed (`logs/isaac_seed<S>.log`) | **não** (`*.log` é ignorado; os originais ficam na máquina da campanha) | necessários só para **refazer a re-pontuação** (secção 5, passo 3) |

Consequência: o agregador (passos 1–2) roda inteiro a partir do repositório; a re-pontuação por projeção precisa dos
originais da máquina da campanha. Sem eles, o `repontuacao_projecao.csv` versionado e o pacote de evidências permitem
conferir cada linha visualmente.

## 2. Seeds e desenho

- 12 seeds, `1 2 3 4 5 6 7 8 9 10 11 12` (`runs/c01_deslizamento/seeds.txt`); em cada boot, `people.victims.seed = people.seed = S`
  (gravado no `config/sim.yaml` por `scripts/lib/yamlset.py`). Um boot do Isaac por seed.
- 4 condições por seed (`hibrido`, `yolo_only`, `vlm_only`, `varredura_fixa`) em ordem embaralhada por
  `random.Random(S).shuffle` -> 48 missões válidas. Cena: `world.terrain = cenario_deslizamento`; 10 pedestres IRA e 4 vítimas
  deitadas por seed.
- Tarefa (igual nas 4 condições): `Decole ate 5 metros e procure uma pessoa deitada no chao, possivelmente ferida, com roupas
  claras, na area do deslizamento. Quando confirmar a pessoa, pouse.`
- Orçamento: 600 s de simulação, `max_steps 25`, `search_timeout_sec 180`, envelope 0,5-10 m e raio 15 m, YOLO conf >= 0,5.
- Pareamento seed/cena: os GT efetivos de cada seed estão em cada `run_*/ground_truth.json` (`session_id`, `cena_hash`).

## 3. Commits e versões

Commits (submódulos do repositório pai `catolicasc/npl-drone-mestrado`; confira com `git submodule status`):

| Repositório | Commit usado na campanha | Commit de referência desta entrega (main antes do merge da #89) |
| --- | --- | --- |
| `npl-drone-tracking` | `7f7c6e0` (runs 001-004), `8527991` (42 runs + 2 inválidas), `a0710d2` (re-execuções 049_3 e 050_6): `manifest.commit_tracking` de cada run | `8d2fd91` |
| `npl-drone-mestrado` (pai) | não registrado nas runs (só `commit_tracking`); protocolo e skills de 2026-12-03 | `08a7b1b` |
| `npl-drone-artigo` | análise: `results/c01_deslizamento/` (`e8cb902`, rodada 2 da re-pontuação) | `main` `e43b6a6`; ponteiro do pai `eb6f381` (branch `exec/corte-6-paginas-29`) |

O código do agregador e da re-pontuação **não** mudou os números: com o checkout atual os arquivos abaixo saem **idênticos byte a
byte** aos versionados (verificado em 2026-12-03 ao escrever este roteiro): `repontuacao_projecao.csv`, `resumo_projecao.csv`,
`resumo.csv`, `runs.csv`, `vlm.csv`, `tabela.tex`, `contrastes.csv` (com `--familia`).

Versões (máquina da campanha):

| Componente | Versão |
| --- | --- |
| Isaac Sim | 6.2.0 (`C:\projs\isaac`), headless, RTX 5090, Windows 11 |
| Pegasus Simulator | PR #144 (`isaac6`), com `scripts/patches/pegasus-fast-step.patch` |
| PX4 SITL | v1.14.4 (WSL, gcc-12), lockstep, `connection_baseport 4560` |
| ROS 2 / MAVROS | Jazzy; `ros-jazzy-mavros 2.14.0-1noble.20260615`; WSL Ubuntu 24.04.4, Python 3.12.3 |
| Simulação | `world.physics_hz 250`, `world.render_hz 30`, câmera 960x540 a 15 Hz, pitch 25 graus, `ros2.publish_clock true` |
| Detector | `yolov8n.pt` (sha256 `f59b3d833e2ff32e194b5bb8e08d211dc7c5bdf144b90d2c8412c47ccfc83b36`), `ultralytics 8.4.224`, `torch 2.15.0+cu132` (venv do WSL, `scripts/install_yolo_deps.sh`), CPU, `YOLO_CONF 0.5` |
| VLM | `gemini-2.5-flash` (API OpenAI-compatível do Google AI Studio), fallback declarado `gpt-5-mini`; `config.vlm_pool` de cada run lista backend e modelo, sem chaves |
| Análise (Windows) | Python 3.12.10, só stdlib no agregador (matplotlib opcional para `--figuras`); re-pontuação no WSL com PyYAML 6.0.1 e NumPy 1.26.4 |

Os parâmetros efetivos de amostragem por missão passam a ser gravados em `manifest.config.amostragem` (#89); as runs da c01 são
anteriores e **não** o têm (campo aditivo, ausente é aceito). Para a c01, os valores vêm do protocolo e do `sim.yaml` acima.

## 4. Refazer a campanha (precisa de Isaac + WSL; não é o caso do revisor)

Pré-requisitos: `docs/setup-windows-wsl.md`, `.env` com `LVLM_*` (chave do Gemini; fallback opcional em `LVLM_FALLBACKS`),
`YOLO_CONF=0.5`. No Git Bash do Windows, na raiz do tracking:

```bash
# o que a campanha rodou (runs/c01_deslizamento/lancar.sh)
bash scripts/win/campanha.sh c01_deslizamento --seeds "1 2 3 4 5 6 7 8 9 10 11 12" --retomar
# pares com run inválida por infra do VLM (11_3 e 22_6 na c01) foram refeitos com:
bash scripts/win/campanha.sh c01_deslizamento --seeds "3 6" --retomar
```

O driver sobe o Isaac por seed, PX4, MAVROS, o `v2_run_recorder` (`scripts/v2_recorder.sh c01_deslizamento <seed> <condicao>`) e
o agente (`PERCEPTION_MODE=<hybrid|yolo_only|vlm_only> ./scripts/v2_agent.sh` + `./scripts/v2_send_task.sh`) ou a varredura
(`scripts/v2_baseline.sh`). Tempo observado: ~2 min por missão (taxa sim/parede 0,49-0,66, média 0,60), 12 seeds x 4 condições
+ 2 re-execuções em ~1 h 30 (09:23-10:53 de 2026-12-03). A reexecução **não** reproduz os números bit a bit: o VLM hospedado não é
determinístico e o PhysX/RTX tem variação entre execuções; reproduzível é a análise dos dados gravados.

## 5. Refazer a análise (a partir do repositório; segundos)

Da raiz do repositório pai (a análise do agregador é Python puro; `<runs>` = `npl-drone-tracking/runs/c01_deslizamento`):

```bash
# 1. validar os manifests (schema 1 + campos aditivos)
python -X utf8 .zcode/skills/analise-resultados/scripts/agregar_runs.py npl-drone-tracking/runs/c01_deslizamento --validar

# 2. tabelas, CSV, figuras e contrastes (os arquivos de npl-drone-artigo/results/c01_deslizamento/)
python -X utf8 .zcode/skills/analise-resultados/scripts/agregar_runs.py npl-drone-tracking/runs/c01_deslizamento \
  --saida npl-drone-artigo/results/c01_deslizamento --latex --csv --figuras \
  --baseline varredura_fixa vlm_only yolo_only --condicao hibrido --familia
# tabela de projecao (coluna "near-victim box" + tabela_projecao.tex):
python -X utf8 .zcode/skills/analise-resultados/scripts/agregar_runs.py npl-drone-tracking/runs/c01_deslizamento \
  --saida npl-drone-artigo/results/c01_deslizamento --latex \
  --projecao npl-drone-tracking/runs/c01_deslizamento/repontuacao_projecao.csv
```

3. Re-pontuação por projeção do alvo (analise suplementar, #84-#87): **precisa dos originais da máquina da campanha**
   (`status.log` por run, `search_evidence/`, `logs/isaac_seed<S>.log`). No WSL, em `npl-drone-tracking/`:

```bash
source /opt/ros/jazzy/setup.bash
python3 scripts/repontuar_projecao.py /caminho/da/campanha/runs/c01_deslizamento --raio-alvo 3.0 \
  --evidencias /caminho/da/campanha/runs/search_evidence \
  --logs /caminho/da/campanha/runs/c01_deslizamento/logs \
  --saida runs/c01_deslizamento
```

   Sem `--logs` a calibração/terreno aplicados não são conferidos contra o boot do Isaac da seed (a run pontua e a saída avisa).
   Tempo: ~3 s. Saída esperada: 48 confirmações, `1/24 (4,2 %)` caixas pontuáveis a <= 3 m de uma vítima (IC 95 % Wilson 1-20 %).

4. Regerar o pacote de evidências (secção 6).

## 6. Pacote de evidências

`scripts/empacotar_evidencias.py` lê o `repontuacao_projecao.csv` e os manifests e grava, para cada confirmação,
o quadro com a caixa do alvo e o rótulo (classe projetada, distância à vítima), o JSON da evidência e um índice:

```bash
python3 scripts/empacotar_evidencias.py c01_deslizamento --runs /caminho/da/campanha/runs \
  --saida runs/c01_deslizamento/evidencias --max-largura 960 --jpeg 85
```

- Saída: `runs/c01_deslizamento/evidencias/<run>/conf00.png` + `conf00.json`, `indice.csv` (run, condição, seed, classe do
  protocolo, classe projetada, distâncias, arquivo, bytes) e `empacotamento.json` (formato e tamanho declarados).
- **Tamanho: 48 quadros de 48 runs, PNG sem perda (960x540, já na largura máxima), 44,4 MiB (46 576 189 bytes) no total** — abaixo
  do limite de 50 MB, então não houve conversão para JPEG. Acima do limite, o script converte **todos** os quadros para JPEG
  `--jpeg` (q85) e declara o formato em `empacotamento.json`.
- Cores da caixa: verde = `verdadeira_projetada`, laranja = `pedestre_provavel`, vermelho = `falso_positivo_projetado`, amarelo =
  `ambiguo`; sem caixa (`vlm_only`, `sem_projecao`) o quadro é copiado sem desenho (`caixa_desenhada=False`).
