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

# GT POR FRAME (contrato da #92; quem GRAVA e a issue #93, o Isaac/anotador): o resultado da tool de percepcao (cada
# observacao positiva de `scan_for_people`/`search_for_target`, ou o resultado de `detect_person_in_frame`) pode trazer
# `instancias` = lista de {prim, classe, bbox}: as instancias de PESSOA visiveis NO MESMO QUADRO da confirmacao.
# `prim` = caminho USD da pessoa (`/World/Victims/...`, `/World/People/...`), `classe` ao vocabulario abaixo e `bbox` =
# caixa 2D justa do anotador em PIXELS [x1, y1, x2, y2] do quadro. O `run_manifest` classifica a confirmacao pela
# instancia de maior IoU com a caixa escolhida (IoU >= `IOU_INSTANCIA_MIN`, pre-registrado). Sem o campo (e COM
# `confirmacao` estruturada), a classificacao usa a PROJECAO do pe da caixa no terreno (`criterio_classe = projecao`, #96):
# a posicao do drone nunca pontua uma confirmacao estruturada. So manifest SEM `confirmacao` (c01) segue a distancia.
INSTANCIAS_CAMPO = "instancias"
INSTANCIA_PRIM = "prim"
INSTANCIA_CLASSE = "classe"
INSTANCIA_BBOX = "bbox"
INSTANCIA_CLASSE_VITIMA = "vitima"
INSTANCIA_CLASSE_PEDESTRE = "pedestre"
INSTANCIAS_CLASSES = frozenset({INSTANCIA_CLASSE_VITIMA, INSTANCIA_CLASSE_PEDESTRE})
IOU_INSTANCIA_MIN = 0.5

# `deteccao.confirmacoes[].classe_instancia` do manifest: o que a caixa escolhida cobre no GT por frame
CLASSE_INSTANCIA_VITIMA = INSTANCIA_CLASSE_VITIMA        # IoU >= minimo com uma vitima
CLASSE_INSTANCIA_PEDESTRE = INSTANCIA_CLASSE_PEDESTRE    # IoU >= minimo com um pedestre
CLASSE_INSTANCIA_NENHUMA = "nenhuma"                     # nenhuma instancia do quadro atinge o minimo (fundo)
CLASSE_INSTANCIA_SEM_GT = "sem_gt_por_frame"             # a tool nao trouxe `instancias` (c01, ou Isaac sem #93)
CLASSE_INSTANCIA_SEM_CAIXA = "sem_caixa"                 # confirmacao sem caixa (nao deveria ocorrer na c02)
CLASSE_INSTANCIA_GT_INVALIDO = "gt_invalido"             # `instancias` malformado (entrada invalida nunca vira vitima)
CLASSE_INSTANCIA_EMPATE = "empate_iou"                   # classes diferentes empatam no maior IoU (#96): nao verificavel
CLASSES_INSTANCIA = frozenset({
    CLASSE_INSTANCIA_VITIMA, CLASSE_INSTANCIA_PEDESTRE, CLASSE_INSTANCIA_NENHUMA, CLASSE_INSTANCIA_SEM_GT,
    CLASSE_INSTANCIA_SEM_CAIXA, CLASSE_INSTANCIA_GT_INVALIDO, CLASSE_INSTANCIA_EMPATE,
})
# `deteccao.confirmacoes[].criterio_classe`: de onde veio `classe` (so em confirmacoes com `confirmacao` estruturada)
CRITERIO_CLASSE_INSTANCIA = "instancia"
CRITERIO_CLASSE_PROJECAO = "projecao"                    # sem `instancias`: pe da caixa projetado no terreno, <= 3 m de vitima (#96)
CRITERIO_CLASSE_DISTANCIA = "distancia_pose"             # LEGADO: o builder nao o emite mais; o validador ainda o aceita

# `deteccao.confirmacoes[].motivo_projecao` quando a associacao do quadro (#102) impede a projecao: a classe e
# `nao_verificavel`, nunca `verdadeira`. Os demais motivos (contexto, raio sem intersecao...) seguem texto livre.
MOTIVO_PROJECAO_POSE_NAO_ASSOCIADA = "pose_nao_associada"          # pose de outra base temporal, ausente ou com atraso > tolerancia
MOTIVO_PROJECAO_CALIBRACAO_INDISPONIVEL = "calibracao_indisponivel"  # CameraInfo de outro frame_id/base ou com atraso > tolerancia
MOTIVOS_PROJECAO_ASSOCIACAO = frozenset({MOTIVO_PROJECAO_POSE_NAO_ASSOCIADA, MOTIVO_PROJECAO_CALIBRACAO_INDISPONIVEL})
# `associacao_quadro` do resultado de percepcao (e campos achatados em `deteccao.confirmacoes[]`): como pose e
# CameraInfo foram casados com o quadro
ASSOCIACAO_QUADRO_CAMPO = "associacao_quadro"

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
