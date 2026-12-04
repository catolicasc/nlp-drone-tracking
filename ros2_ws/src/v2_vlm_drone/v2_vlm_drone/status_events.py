"""Vocabulario dos eventos de /v2/status compartilhado entre quem os escreve (agente, baseline) e quem os le
(run_manifest, recorders); issue #66, achado 5 do guardiao.

Fica fora de `vlm_client` (transporte HTTP) e de `run_recorder_core` (que importa `run_manifest`; o scorer nao pode
importar o recorder). Modulo puro, so stdlib. Os nomes dos eventos e seus campos obrigatorios seguem em
`run_recorder_core`/`docs/gravacao_runs.md`; aqui ficam os VALORES de campos enumerados.
"""

from __future__ import annotations

import json
from typing import Any

# Campo `erro_tipo` do evento `error`: a missao terminou porque o VLM ficou indisponivel (5xx/timeout/conexao apos
# retentativas e rotacao; issue #62). O manifest invalida a run por ele (`run_manifest.MOTIVO_INFRA_VLM`).
ERRO_TIPO_INFRA_VLM = "infra_vlm"
ERROS_TIPO = frozenset({ERRO_TIPO_INFRA_VLM})

# GT POR FRAME (contrato da #92; quem GRAVA e a issue #93, o Isaac/anotador; quem PAREIA com o quadro e o gravador, #104):
# cada confirmacao lida pelo `run_manifest` tem `instancias` = lista de {prim, classe, bbox}: as instancias de PESSOA
# visiveis NO MESMO QUADRO da confirmacao (casadas por `instancias_chave_ns`; a tool de percepcao nao as traz mais).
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
INSTANCIAS_CHAVE_NS_CAMPO = "instancias_chave_ns"        # carimbo (ns) do quadro analisado: a UNICA coisa do GT que o agente publica (#104)

# PAREAMENTO QUADRO <-> INSTANCIAS NO GRAVADOR (#104): o agente so carimba o quadro (`instancias_chave_ns`); quem junta a
# imagem analisada com as `instancias` do mesmo carimbo e o gravador (`pareamento_gt.PareadorGt`), com espera limitada, de
# modo que a ordem de chegada pela ponte DDS nao muda o criterio de pontuacao do quadro. Estado de cada quadro analisado:
GT_ESTADO_CASADO = "casado"        # as `instancias` do carimbo chegaram dentro da espera (lista vazia = GT valido)
GT_ESTADO_PERDIDO = "perdido"      # sem par possivel: carimbo mais antigo que a retencao do gravador, ou quadro sem carimbo
GT_ESTADO_EXPIRADO = "expirado"    # a espera (tempo de SIMULACAO do proprio fluxo de GT) esgotou sem as instancias do carimbo
GT_ESTADOS = frozenset({GT_ESTADO_CASADO, GT_ESTADO_PERDIDO, GT_ESTADO_EXPIRADO})
# `deteccao.gt_por_frame` do manifest: cobertura do GT nos quadros REALMENTE analisados (analisados = casados + perdidos +
# expirados). Quadro sem GT casado e pontuado pela projecao (`sem_gt_por_frame`), portanto a cobertura e o que diz qual
# criterio valeu em cada confirmacao.
GT_POR_FRAME_CAMPO = "gt_por_frame"
GT_FRAMES_ANALISADOS = "analisados"
GT_FRAMES_CASADOS = "casados"
GT_FRAMES_PERDIDOS = "perdidos"
GT_FRAMES_EXPIRADOS = "expirados"
GT_POR_FRAME_CAMPOS = (GT_FRAMES_ANALISADOS, GT_FRAMES_CASADOS, GT_FRAMES_PERDIDOS, GT_FRAMES_EXPIRADOS)
# EPOCA DO PAREAMENTO (#112, achado 18 da rodada 4 da #93): `deteccao.gt_por_frame.reinicios` = quantas vezes o gravador
# DESCARTOU o buffer de GT (a epoca) desde o fechamento da run anterior ate o fechamento desta: `started` de missao com
# `mission_id` diferente da anterior, `started` depois de um `ready` (agente novo) ou carimbo de GT que recuou mais que
# `pareamento_gt.REGRESSAO_RELOGIO_S`. ADITIVO (fora de `GT_POR_FRAME_CAMPOS`, que sao os quatro contadores da soma
# `analisados = casados + perdidos + expirados`); ausente em run anterior a #112 (aceito).
GT_FRAMES_REINICIOS = "reinicios"
GT_POR_FRAME_CAMPOS_ADITIVOS = (GT_FRAMES_REINICIOS,)

# ANOMALIAS DA RUN (#112): bloco `anomalias` do manifest, aditivo, escrito pelo gravador. `recuo_clock` = lista de
# `{t_antes_s, t_depois_s}`: cada vez que o `/clock` recuou DENTRO da run (a mesma missao), com as duas leituras do
# `/clock` em s de simulacao absolutos. A run com recuo nao e invalidada por este campo (a regressao do `/clock` ja marca
# `config.clock.problema = regressivo`); o agregador a lista como SUSPEITA em `--validar`.
ANOMALIAS_CAMPO = "anomalias"
ANOMALIA_RECUO_CLOCK = "recuo_clock"
RECUO_T_ANTES_S = "t_antes_s"
RECUO_T_DEPOIS_S = "t_depois_s"
RECUO_CLOCK_CAMPOS = (RECUO_T_ANTES_S, RECUO_T_DEPOIS_S)
RECUO_CLOCK_MAX_REGISTROS = 20     # teto da lista (a contagem total fica em `config.clock.regressoes`)

# ISOLAMENTO DO GROUND TRUTH (#101): campos que existem so para o GRAVADOR/manifest e NUNCA podem chegar ao VLM (nem no
# historico de mensagens, nem na memoria que vira prompt). `/v2/status` carrega o resultado COMPLETO da tool (o recorder
# precisa de `instancias` para classificar a confirmacao); o modelo recebe a copia sem estes campos
# (`sem_campos_so_gravador`). `instancias` = {prim, classe vitima|pedestre, bbox} do anotador do Isaac: ler isso e ver
# o gabarito. `instancias_chave_ns` = carimbo do quadro do GT, so serve ao pareamento do recorder e denuncia que ha GT.
# Nenhum outro campo do resultado de percepcao e GT (`confirmacao`, `yolo`, `vlm` sao a percepcao do proprio agente).
CAMPOS_SO_GRAVADOR = frozenset({INSTANCIAS_CAMPO, INSTANCIAS_CHAVE_NS_CAMPO})


def sem_campos_so_gravador(obj: Any) -> Any:
    """Copia de `obj` sem as chaves de `CAMPOS_SO_GRAVADOR` em qualquer profundidade (dicts e listas, ex.
    `observations[]` do `search_for_target`); o original nao e alterado. Funcao pura: e o unico filtro do que o
    modelo pode ler de um resultado de tool (#101)."""
    if isinstance(obj, dict):
        return {k: sem_campos_so_gravador(v) for k, v in obj.items() if k not in CAMPOS_SO_GRAVADOR}
    if isinstance(obj, (list, tuple)):
        return [sem_campos_so_gravador(v) for v in obj]
    return obj


def json_sem_campos_so_gravador(texto: str) -> str:
    """Versao do filtro para o resultado JSON JA serializado de uma tool: desserializa, filtra e serializa de novo
    (`ensure_ascii=False`). Texto que nao e JSON valido passa como esta (nao ha estrutura onde esconder campos)."""
    try:
        estrutura = json.loads(texto)
    except ValueError:
        return texto
    return json.dumps(sem_campos_so_gravador(estrutura), ensure_ascii=False)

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

# `config.detector` (#114/#117): `sha256` dos pesos (64 hex) e `commit` do treino (hex) tem a aparencia de chave que o redator
# troca por `[chave]`, e `modelo`/`pesos`/`dataset` podem passar de 32 caracteres sem separador; todos vem do arquivo de pesos e do
# sidecar locais (`detector_info`), nunca do provedor. A excecao vale por CAMINHO (tupla de chaves a partir do campo do evento), nao
# por NOME de chave: um `dataset`/`commit`/`sha256` em `tool_result.result`, na memoria ou no log e texto de origem externa e segue
# redigido (#117, achado 1 do Codex). So `ready`/`started` (agente, baseline) carregam o bloco `detector`.
EVENTOS_COM_DETECTOR = frozenset({"ready", "started"})
CAMINHOS_DETECTOR_LOCAL = frozenset({
    ("detector", "modelo"), ("detector", "pesos"), ("detector", "sha256"),
    ("detector", "treino", "dataset"), ("detector", "treino", "commit"),
})
# `corpo_sha256` de cada backend do pool do VLM (#122, rodadas 2 e 3): sha256 (64 hex) do corpo fixo da requisicao, calculado localmente por
# `VlmClient.describe()` a partir de modelo, max_tokens e extra_body; um hash nao e segredo, mas tem a aparencia de chave e o redator o
# trocava por `[chave]` (o manifest recebia `corpo_sha256="[chave]"`). Mesma regra do detector: por CAMINHO, so em `ready`/`started`, so este
# campo. NAO abre `extra_body_chaves` (nomes de chave do extra_body) nem `api_base`/`model`/`model_corpo` (seguem redigidos). O pool aparece em
# `started.vlm_pool` (-> `config.vlm_pool`) e em `started.amostragem.vlm_pool` (-> `config.amostragem.vlm_pool`); listas nao entram no caminho.
# DIFERENTE do detector, a excecao e CONDICIONAL ao VALOR (rodada 3): `VlmClient.redigir_valores(caminhos_digest=...)` so preserva um digest
# local valido (exatamente 64 hexadecimais, `digest_local_valido`) que NAO seja uma credencial configurada; qualquer outro valor nesse campo
# (string fora do formato, credencial igual ao digest) sai `[chave]`.
CAMINHOS_DIGEST_LOCAL = frozenset({
    ("vlm_pool", "corpo_sha256"), ("amostragem", "vlm_pool", "corpo_sha256"),
})

# Valor publicado em `tool_result.tool` quando o VLM devolve um nome fora do vocabulario de `tool_defs`: o nome
# original (texto do provedor, pode embutir uma chave) so existe na memoria local redigida (#78).
TOOL_DESCONHECIDA = "[tool desconhecida]"
