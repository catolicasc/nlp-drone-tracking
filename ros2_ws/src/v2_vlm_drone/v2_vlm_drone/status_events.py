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

# Campos de /v2/status que identificam o protocolo (nomes de evento/tool/missao e vocabularios fechados): seus
# VALORES nunca passam pelo redator de segredos (#77); uma chave configurada igual a `finished` nao pode reescrever
# `event`. Texto livre (error, summary, motivo...) e o conteudo de `tool_result.result` continuam redigidos.
CAMPOS_IDENTIFICACAO = frozenset({
    "event", "tool", "mission_id", "step", "erro_tipo", "vlm_tipo", "terminal_tool", "base", "mission_elapsed_base", "tipo",
})

# Campos cujos VALORES vem de vocabularios fechados gerados localmente (modo de percepcao, desfecho de tentativa VLM,
# nome de backend, erro de percepcao, termino, base do relogio, classe do detector...): preservados pela redacao em
# QUALQUER profundidade (dict/list, ex. `vlm_attempts[].outcome` em `mission_stats`), porque uma chave configurada
# igual a `yolo` ou `ok` nao pode reescrever `yolo_only` nem `ok` e invalidar o manifest (#78). Nunca carregam texto
# do provedor.
CAMPOS_VOCABULARIO_LOCAL = frozenset({
    "perception_mode", "outcome", "backend", "erro_percepcao", "termino", "base", "classe", "modo", "mode", "kind",
    "timeout",
})

# Valor publicado em `tool_result.tool` quando o VLM devolve um nome fora do vocabulario de `tool_defs`: o nome
# original (texto do provedor, pode embutir uma chave) so existe na memoria local redigida (#78).
TOOL_DESCONHECIDA = "[tool desconhecida]"
