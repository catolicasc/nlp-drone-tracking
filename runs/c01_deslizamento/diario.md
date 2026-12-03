# Diário — c01_deslizamento

Protocolo: `protocolo.md` (congelado em 2026-12-03). Driver: `scripts/win/campanha.sh c01_deslizamento --seeds "1 2 3 4 5 6 7 8 9 10 11 12" --retomar`.
Toda re-execução, falha de infraestrutura e intervenção manual entra aqui com data, run e ação.

| data | run | evento | ação |
| --- | --- | --- | --- |
| 2026-12-03 09:23 | — | campanha disparada: `runs/c01_deslizamento/lancar.sh` (driver destacado, pid 43184), tracking `7f7c6e0`, lotes de fumaça 2/3/4 válidos antes | aguardar; `--retomar` em caso de queda |
| 2026-12-03 09:43 | run_011_3 (seed 3, vlm_only) | `termino=erro`: Gemini HTTP 503 UNAVAILABLE após confirmação verdadeira; pool não rota em 5xx; manifest saiu `valida=True, sucesso=False` | falha de infraestrutura (protocolo §4): reclassificar como inválida e re-executar ao fim da campanha (#62) |
| 2026-12-03 10:02 | run_022_6 (seed 6, vlm_only) | `termino=erro`: Gemini HTTP 503 após confirmação verdadeira (9 chamadas); mesmo padrão da run_011_3 | infra (#62): reclassificar e re-executar ao fim |
| 2026-12-03 10:50 | run_011_3, run_022_6 | manifests reconstruídos com `scripts/reconstruir_manifest.py` (#62, tracking `a0710d2`): `valida=False`, motivo `infra: vlm indisponivel (http_503)`; originais em `manifest.anterior.json` | `campanha.sh c01_deslizamento --seeds "3 6" --retomar` refaz os dois pares vlm_only |
| 2026-12-03 10:53 | run_049_3, run_050_6 | re-execução dos pares (3, vlm_only) e (6, vlm_only): ambas válidas com sucesso; run_049_3 sofreu 1 HTTP 503 e a retentativa da #62 recuperou | campanha completa: 48 válidas (50 gravadas, 2 inválidas por infra) |
