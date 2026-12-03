"""Vocabulario dos eventos de /v2/status compartilhado entre quem os escreve (agente, baseline) e quem os le
(run_manifest, recorders); issue #66, achado 5 do guardiao.

Fica fora de `vlm_client` (transporte HTTP) e de `run_recorder_core` (que importa `run_manifest`; o scorer nao pode
importar o recorder). Modulo puro, so stdlib. Os nomes dos eventos e seus campos obrigatorios seguem em
`run_recorder_core`/`docs/gravacao_runs.md`; aqui ficam os VALORES de campos enumerados.
"""

from __future__ import annotations

# Campo `erro_tipo` do evento `error`: a missao terminou porque o VLM ficou indisponivel (5xx/timeout/conexao apos
# retentativas e rotacao; issue #62). O manifest invalida a run por ele (`run_manifest.MOTIVO_INFRA_VLM`).
ERRO_TIPO_INFRA_VLM = "infra_vlm"
ERROS_TIPO = frozenset({ERRO_TIPO_INFRA_VLM})
