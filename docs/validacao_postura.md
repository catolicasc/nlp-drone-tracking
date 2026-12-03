# Validação do classificador de postura (#111)

Gerado por `python3 scripts/validar_postura.py runs/c01_deslizamento`. Núcleo: `postura_caixa.classificar_postura`; regra do §0 do protocolo c02 (#94).

## Decisão: política efetiva dos braços sem VLM = **`qualquer_pessoa`** — validação **inconclusiva**

- amostras insuficientes por classe (lying: 0/30): a opcao (b) nao se afirma sem medida.
- A leitura LITERAL do §0 (só a acurácia agregada) daria (b): 91,8 % ≥ 90%. NÃO foi aplicada: o conjunto não tem vítima nenhuma (todas as caixas são de pedestres), então o número mede especificidade, não a tarefa. Pesquisador: confirmar a leitura por classe (n ≥ 30 cada) ou dispensá-la.
- Regra (§0): acurácia ≥ 90% → (b) `classificador`; < 90% → (a) `qualquer_pessoa`. Leituras declaradas: `unknown` conta como erro; (b) exige também ≥ 90% por classe e ≥ 30 amostras em cada classe (classes desbalanceadas escondem uma classe sem acerto na média).
- Variante decisória: `geometria_plano` (pose 6-DoF + intrínsecos + solo plano z = 0 — o que o agente calcula em voo).
- Acurácia agregada medida: **91,8 %** (n = 49); recall `lying` = n/d (n = 0), recall `standing` = 91,8 % (n = 49).

## 1. Conjunto de validação

Fonte: caixas YOLO salvas em `c01_deslizamento/evidencias` (36 quadros com YOLO, 49 caixas); rótulo pela re-pontuação por projeção (pé da caixa ≤ 3 m de vítima = `lying`; demais = `standing`) com as correções de inspeção visual de `docs/validacao_postura_rotulos.csv` (4 caixas).

- **Limitação (declarada):** a c01 é anterior ao GT por instância (#93); não há `instancias` por quadro. O rótulo por projeção diz ONDE a caixa está, não a postura de quem está nela: um pedestre em pé a ≤ 3 m de uma vítima vira `lying`. Nas caixas assim rotuladas a inspeção visual do quadro (executor e Codex em #92) mostrou pedestres em pé, com a vítima deitada visível FORA da caixa — ver `docs/validacao_postura_rotulos.csv`.
- Pose da evidência = x, y, z e yaw (drone nivelado, sem quaternion: evidência anterior a #102); intrínsecos = modelo do `sim.yaml` (não a CameraInfo do quadro). O terreno da c01 é quase plano (z ≈ 0,1 m), por isso `geometria_plano` ≈ `geometria_terreno`.
- O conjunto não tem amostra confiável de `lying` (ver a cobertura do detector): **a sensibilidade do classificador a vítimas deitadas NÃO foi medida**; só a especificidade em pedestres.

## 2. Resultado por variante

| Variante | n | acurácia [IC 95 %] | recall lying | recall standing | abstenção (unknown) |
| --- | ---: | --- | ---: | ---: | ---: |
| `razao` | 49 | 91,8 % [80,8 %; 96,8 %] | n/d | 91,8 % | 8,2 % |
| `geometria_plano` (decisória) | 49 | 91,8 % [80,8 %; 96,8 %] | n/d | 91,8 % | 8,2 % |
| `geometria_terreno` | 49 | 91,8 % [80,8 %; 96,8 %] | n/d | 91,8 % | 8,2 % |

Matriz de confusão da variante decisória (`geometria_plano`):

| rótulo \ predição | lying | standing | unknown | n |
| --- | ---: | ---: | ---: | ---: |
| lying | 0 | 0 | 0 | 0 |
| standing | 0 | 45 | 4 | 49 |

Motivos devolvidos pelo classificador (variante decisória): `geometria_ambigua` × 4, `geometria_pose` × 45.

## 3. Por condição

| Estrato | Valor | n | acertos | unknown |
| --- | --- | ---: | ---: | ---: |
| condicao | hibrido | 19 | 18 | 1 |
| condicao | varredura_fixa | 16 | 15 | 1 |
| condicao | yolo_only | 14 | 12 | 2 |
| borda | cortada | 23 | 19 | 4 |
| borda | inteira | 26 | 26 | 0 |
| distancia_camera | 0-6 m | 6 | 4 | 2 |
| distancia_camera | 6-12 m | 19 | 17 | 2 |
| distancia_camera | >= 12 m | 24 | 24 | 0 |

## 4. Cobertura do detector (limite a montante do classificador)

Nos 36 quadros da c01 com YOLO, 19 têm ao menos uma vítima deitada do GT dentro do campo de visão (limite superior: oclusão ignorada); das 25 vítimas no campo, **1** ficam dentro de alguma caixa do YOLO. A caixa só existe se o detector a produz: um classificador perfeito não confirma uma vítima que o YOLOv8n não enquadra (achado 4 do Codex em #92; o classificador é o gargalo só DEPOIS da detecção).

## 5. Varredura sintética (consistência geométrica; NÃO entra na decisão)

Adulto em pé e deitado (6 azimutes) projetados pelo mesmo modelo de câmera a 3 altitudes × 6 distâncias × 3 posições laterais, drone nivelado, só caixas inteiras no quadro. Mostra a falha da razão com a câmera inclinada e que a geometria não troca as classes dentro do modelo; é prova de consistência, não de validade (o modelo é o mesmo dos dois lados).

| Variante | rótulo | n | lying | standing | unknown | erros (troca lying↔standing) |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| `razao` | lying | 244 | 201 | 11 | 32 | 11 |
| `razao` | standing | 32 | 0 | 32 | 0 | 0 |
| `geometria_plano` | lying | 244 | 218 | 0 | 26 | 0 |
| `geometria_plano` | standing | 32 | 0 | 32 | 0 | 0 |

## 6. Pendências

- **Frames do Isaac com o anotador (#93)** para validar a opção (b): ≥ 30 caixas de vítima deitada e ≥ 30 de pedestre em pé, variando orientação da vítima no chão, distância (6–30 m), altitude (3–9 m), inclinação e borda do quadro. Cada linha do `--conjunto` (JSONL): `{run, condicao, caixa, frame_wh, pose_6dof, intrinsecos, rotulo, [dist_camera_m]}` com `rotulo` = classe da instância do GT (`vitima`/`pedestre`), `caixa` = bbox do anotador (isola o classificador do detector) e, num segundo conjunto, a caixa do YOLO com IoU ≥ 0,5 com a instância (mede o conjunto detector + classificador); `pose_6dof` e `intrinsecos` vêm da evidência do quadro (associados, `associacao_quadro`), `rotulo` do `gt_frames.jsonl` da run.
- Enquanto isso a política efetiva é **(a) provisória**: trocar para (b) é UMA edição (`confirmacao_instancia.POLITICA_POSTURA_SEM_VLM`) junto com a regravação de `docs/validacao_postura.json` por este script.

## 7. Reprodução

```bash
python3 scripts/validar_postura.py runs/c01_deslizamento
```
