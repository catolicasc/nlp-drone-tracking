# Validação do classificador de postura (#111)

Gerado por `python3 scripts/validar_postura.py --conjunto runs/c02_smoke_gt/postura.jsonl`. Núcleo: `postura_caixa.classificar_postura`; regra do §0 do protocolo c02 (#94).

## Decisão: política efetiva dos braços sem VLM = **`qualquer_pessoa`** — validação **reprovada**

- abaixo de 90%: acuracia, recall(lying), recall(standing).
- Regra (§0): acurácia ≥ 90% → (b) `classificador`; < 90% → (a) `qualquer_pessoa`. Leituras declaradas: `unknown` conta como erro; (b) exige também ≥ 90% por classe e ≥ 30 amostras em cada classe (classes desbalanceadas escondem uma classe sem acerto na média).
- Variante decisória: `geometria_plano` (pose 6-DoF + intrínsecos + solo plano z = 0 — o que o agente calcula em voo).
- Acurácia agregada medida: **69,6 %** (n = 651); recall `lying` = 55,3 % (n = 275), recall `standing` = 80,1 % (n = 376).

## 1. Conjunto de validação

Fonte: `postura.jsonl`: caixas de frames do Isaac com o anotador (rótulo = classe da instância do GT).

Rótulo pela classe da INSTÂNCIA do GT por frame (`vitima` = lying, `pedestre` = standing).

## 2. Resultado por variante

| Variante | n | acurácia [IC 95 %] | recall lying | recall standing | abstenção (unknown) |
| --- | ---: | --- | ---: | ---: | ---: |
| `razao` | 651 | 81,7 % [78,6 %; 84,5 %] | 88,7 % | 76,6 % | 17,2 % |
| `geometria_plano` (decisória) | 651 | 69,6 % [65,9 %; 73,0 %] | 55,3 % | 80,1 % | 30,3 % |
| `geometria_terreno` | 651 | 69,6 % [65,9 %; 73,0 %] | 55,3 % | 80,1 % | 30,3 % |

Matriz de confusão da variante decisória (`geometria_plano`):

| rótulo \ predição | lying | standing | unknown | n |
| --- | ---: | ---: | ---: | ---: |
| lying | 152 | 0 | 123 | 275 |
| standing | 1 | 301 | 74 | 376 |

Motivos devolvidos pelo classificador (variante decisória): `geometria_ambigua` × 197, `geometria_pose` × 454.

## 3. Por condição

| Estrato | Valor | n | acertos | unknown |
| --- | --- | ---: | ---: | ---: |
| condicao | smoke | 651 | 453 | 197 |
| borda | cortada | 200 | 102 | 97 |
| borda | inteira | 451 | 351 | 100 |
| distancia_camera | 0-6 m | 2 | 0 | 2 |
| distancia_camera | 6-12 m | 74 | 32 | 42 |
| distancia_camera | >= 12 m | 281 | 188 | 93 |
| distancia_camera | sem_projecao | 294 | 233 | 60 |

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
python3 scripts/validar_postura.py --conjunto runs/c02_smoke_gt/postura.jsonl
```
