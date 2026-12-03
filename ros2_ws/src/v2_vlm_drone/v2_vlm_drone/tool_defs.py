"""Tool schemas and system prompt for Oracle Vision V2."""

from __future__ import annotations

import copy
from typing import Any

# Padroes de varredura por yaw (scan_for_people/search_for_target): passo e espera apos cada giro.
# Fonte unica: as tools usam estes valores e o agente os registra em `started.amostragem` (#89).
SCAN_STEP_DEG_PADRAO = 45.0
SETTLE_SEC_PADRAO = 1.0


SYSTEM_PROMPT = """Você é o agente VLM-only do drone Oracle Vision V2.

Você recebe tarefas em linguagem natural e controla o drone por ferramentas.
Ambiente: Isaac Sim + Pegasus + PX4 SITL via MAVROS. Frame local: x para frente,
y lateral, z para cima. Você nunca inventa estado: consulte ferramentas.

Regras de segurança:
- Sempre comece com get_drone_status.
- Só use takeoff/goto/rotate se connected=true.
- Use takeoff antes de movimentos se o drone estiver desarmado.
- Respeite altitude e raio máximos retornados por get_drone_status.
- land é sempre permitido.
- Para tarefas visuais simples, use inspect_camera.
- Para detectar pessoa no frame atual, use detect_person_in_frame (YOLO local + confirmação VLM opcional).
- O modo de percepção (hybrid | yolo_only | vlm_only) é fixado pelo operador; confirm_vlm só tem efeito em hybrid.
- A percepção só confirma pessoa DEITADA (campo confirmacao.posture=lying), amarrada a UMA caixa (confirmacao.box); pessoa em pé não confirma e, na dúvida, a percepção se abstém (confirmacao.abstain=true), o que conta como não confirmado.
- Para procurar pessoas girando o drone, use scan_for_people depois de decolar.
- Termine toda tarefa com complete_task.

Regras de busca de alvo (CRÍTICO):
- Quando a tarefa descrever um alvo específico (ex.: "mulher, cabelo loiro, camisa azul"),
  EXTRAIA essas características e passe em search_for_target(target_description="...").
  A descrição fica guardada na memória da missão e o loop de busca só termina quando
  o VLM confirmar o alvo correspondente.
- land (pouso normal) SÓ após get_drone_status ou search_for_target retornarem
  target_found=true. O pouso normal é consequência da confirmação do alvo,
  NÃO a próxima etapa linear após uma tentativa de busca.
- Se search_for_target retornar found=false com abort_reason (timeout, bateria,
  conexão perdida, varredura esgotada), você pode: tentar nova busca com padrão
  diferente, mover para novo setor, ou encerrar com safe_abort.
- Em qualquer condição crítica (bateria baixa, conexão perdida, comportamento
  anômalo), use safe_abort imediatamente — ele executa RTL com fallback LAND.
"""


# Tools que enviam a imagem a um VLM. Em perception_mode=yolo_only a percepcao visual e SO do YOLO
# (protocolo c01, issue #34): saem dos schemas, do prompt JSON e sao recusadas no dispatcher.
VISUAL_VLM_TOOLS = ("inspect_camera",)

# Vocabulario de `erro_percepcao` (fonte unica, #61): por que a percepcao nao chegou a executar.
# `ros_tools` escreve, `run_manifest`/testes leem; nenhum lado usa literal.
ERRO_SEM_IMAGEM = "sem_imagem"
ERRO_IMAGEM_INVALIDA = "imagem_invalida"
ERRO_IMAGEM_DESATUALIZADA = "imagem_desatualizada"
ERRO_DETECTOR_INDISPONIVEL = "detector_indisponivel"
ERROS_PERCEPCAO = frozenset({
    ERRO_SEM_IMAGEM, ERRO_IMAGEM_INVALIDA, ERRO_IMAGEM_DESATUALIZADA, ERRO_DETECTOR_INDISPONIVEL,
})


# Campos de `safe_abort` que dizem "o servico MAVROS ACEITOU o comando" (fonte unica, #74). `ros_tools.safe_abort`
# escreve, `run_manifest._abort_aceito` le (distingue `abort_nao_confirmado` de `abort_recusado`); nenhum lado usa
# literal. `tests/test_perception_mode.py` passa o resultado real da tool por `build_manifest`.
ABORT_CAMPO_ACEITO_SERVICO = "aceito_pelo_servico"
ABORT_CAMPO_RTL_ACEITO = "rtl_aceito"
ABORT_CAMPO_LAND_ACEITO = "land_aceito"
ABORT_CAMPOS_ACEITO = (ABORT_CAMPO_ACEITO_SERVICO, ABORT_CAMPO_RTL_ACEITO, ABORT_CAMPO_LAND_ACEITO)


# Confirmacao ESTRUTURADA POR INSTANCIA (issue #92, c02): `confirmacao = {found, posture, box, box_origem, abstain,
# motivo}` em toda tool de percepcao, IGUAL nas 4 condicoes. So `posture == lying` confirma; `perception_mode` decide
# apenas a FONTE da caixa (`box_origem`): YOLO (yolo_only, varredura_fixa, hybrid) ou VLM (vlm_only). A logica de
# selecao/abstencao fica em `confirmacao_instancia.py`; aqui so o vocabulario (fonte unica, lido por `ros_tools`,
# `run_manifest` e testes).
POSTURA_LYING = "lying"
POSTURA_STANDING = "standing"
POSTURA_UNKNOWN = "unknown"
POSTURAS = frozenset({POSTURA_LYING, POSTURA_STANDING, POSTURA_UNKNOWN})
POSTURA_CONFIRMADORA = POSTURA_LYING     # unica postura que confirma o alvo ("pessoa deitada")

BOX_ORIGEM_YOLO = "yolo"
BOX_ORIGEM_VLM = "vlm"
BOX_ORIGENS = frozenset({BOX_ORIGEM_YOLO, BOX_ORIGEM_VLM})

CONFIRMACAO_CAMPO = "confirmacao"                       # chave no resultado da tool e em cada observacao
CONFIRMACAO_CAMPOS = ("found", "posture", "box", "box_origem", "abstain", "motivo")
# aditivos (presentes quando a fonte os tem): `box_id` (1..N, hibrido), `box_norm` (0-1, vlm_only),
# `box_conf` (confianca do YOLO da caixa escolhida), `n_candidatos` (caixas YOLO oferecidas)
CONFIRMACAO_CAMPOS_OPCIONAIS = ("box_id", "box_norm", "box_conf", "n_candidatos")

# `confirmacao.motivo`: por que nao confirmou (vazio quando found=true)
MOTIVO_CONFIRMADO = ""
MOTIVO_SEM_DETECCAO = "sem_deteccao"            # fonte nao produziu nenhuma caixa/instancia
MOTIVO_SEM_PERCEPCAO = "sem_percepcao"          # a percepcao nao chegou a executar (default do contrato)
MOTIVO_NAO_DEITADA = "nao_deitada"              # instancia(s) vista(s), nenhuma deitada (todas em pe)
MOTIVO_POSTURA_INCERTA = "postura_incerta"      # ha instancia sem postura decidivel (razao ambigua, caixa cortada)
MOTIVO_VLM_ABSTEVE = "vlm_absteve"              # o VLM declarou abstencao
MOTIVO_RESPOSTA_INVALIDA = "resposta_invalida"  # JSON do VLM ilegivel ou campo obrigatorio ausente/de tipo errado
MOTIVO_POSTURA_INVALIDA = "postura_invalida"    # posture fora de {lying, standing, unknown}
MOTIVO_BOX_ID_INVALIDO = "box_id_invalido"      # hibrido: indice fora de 1..N (ou nao inteiro)
MOTIVO_CAIXA_INVALIDA = "caixa_invalida"        # vlm_only: caixa fora de 0-1, degenerada ou grande demais
MOTIVO_SEM_CAIXA = "sem_caixa"                  # deitada declarada sem apontar instancia
MOTIVO_SEM_VEREDITO_VLM = "sem_veredito_vlm"    # hybrid sem confirmacao do VLM: o YOLO so deixa um CANDIDATO (#96)
MOTIVO_POSTURA_NAO_AVALIADA = "postura_nao_avaliada"   # politica (a) dos bracos sem VLM: qualquer pessoa confirma (#111)
MOTIVOS_CONFIRMACAO = frozenset({
    MOTIVO_CONFIRMADO, MOTIVO_SEM_DETECCAO, MOTIVO_SEM_PERCEPCAO, MOTIVO_NAO_DEITADA, MOTIVO_POSTURA_INCERTA,
    MOTIVO_VLM_ABSTEVE, MOTIVO_RESPOSTA_INVALIDA, MOTIVO_POSTURA_INVALIDA, MOTIVO_BOX_ID_INVALIDO,
    MOTIVO_CAIXA_INVALIDA, MOTIVO_SEM_CAIXA, MOTIVO_SEM_VEREDITO_VLM, MOTIVO_POSTURA_NAO_AVALIADA,
})

# Classificador de postura da caixa (`postura_caixa.classificar_postura`, #111): o MOTIVO que ele devolve junto da postura
# (diagnostico do classificador; nao e o `confirmacao.motivo`). `razao_caixa` = so a razao largura/altura; `geometria_pose`
# = altura/extensao no solo com pose 6-DoF e intrinsecos do quadro. Quando a geometria foi pedida e nao deu, o motivo da
# razao leva o detalhe: `razao_caixa|<POSTURA_GEO_*>`.
POSTURA_MOTIVO_RAZAO = "razao_caixa"
POSTURA_MOTIVO_GEOMETRIA = "geometria_pose"
POSTURA_MOTIVO_CAIXA_INVALIDA = "caixa_invalida"
POSTURA_MOTIVO_RAZAO_AMBIGUA = "razao_ambigua"
POSTURA_MOTIVO_CAIXA_CORTADA = "caixa_cortada"
POSTURA_MOTIVO_GEOMETRIA_AMBIGUA = "geometria_ambigua"
POSTURA_GEO_SEM_POSE = "sem_pose"
POSTURA_GEO_SEM_INTRINSECOS = "sem_intrinsecos"
POSTURA_GEO_SEM_MONTAGEM = "sem_montagem_camera"
POSTURA_GEO_POSE_INVALIDA = "pose_invalida"
POSTURA_GEO_POSE_NAO_ASSOCIADA = "pose_nao_associada"
POSTURA_GEO_INTRINSECOS_INVALIDOS = "intrinsecos_invalidos"
POSTURA_GEO_SEM_INTERSECAO = "sem_intersecao_solo"

# Politica de postura dos bracos SEM VLM (yolo_only, varredura_fixa; decisao (b)/(a) do §0 do protocolo c02, #94/#111):
# `classificador` = so `posture=lying` do classificador de caixa confirma (b); `qualquer_pessoa` = a caixa YOLO de maior
# confianca confirma sem avaliar a postura (a, diferenca semantica declarada). A constante efetiva fica em
# `confirmacao_instancia.POLITICA_POSTURA_SEM_VLM`.
POLITICA_POSTURA_CLASSIFICADOR = "classificador"
POLITICA_POSTURA_QUALQUER_PESSOA = "qualquer_pessoa"
POLITICAS_POSTURA_SEM_VLM = frozenset({POLITICA_POSTURA_CLASSIFICADOR, POLITICA_POSTURA_QUALQUER_PESSOA})


def system_prompt(perception_mode: str = "hybrid") -> str:
    """Prompt do agente ajustado ao modo de percepcao (yolo_only nao menciona inspect_camera)."""
    if perception_mode != "yolo_only":
        return SYSTEM_PROMPT
    linhas = [ln for ln in SYSTEM_PROMPT.splitlines() if "inspect_camera" not in ln]
    texto = "\n".join(linhas)
    return texto.rstrip("\n") + (
        "\n- Modo de percepção yolo_only: a percepção é somente YOLO (detect_person_in_frame, "
        "scan_for_people, search_for_target). Não existe análise visual por VLM neste modo.\n"
    )


def json_tool_protocol_prompt(perception_mode: str = "hybrid") -> str:
    tools = [
        {
            "name": item["function"]["name"],
            "description": item["function"]["description"],
            "parameters": item["function"]["parameters"],
        }
        for item in tool_schemas(perception_mode)
    ]
    return (
        "O servidor local não suporta OpenAI tools nativas. Mesmo assim, você deve escolher tools.\n"
        "Responda somente JSON válido, sem markdown e sem texto extra, em um destes formatos:\n"
        '{"tool": "nome_da_tool", "arguments": {...}}\n'
        'ou {"tool_calls": [{"tool": "nome_da_tool", "arguments": {...}}]}.\n'
        "Use exatamente uma ou mais tools da lista abaixo. Quando terminar, chame complete_task.\n\n"
        f"Tools disponíveis:\n{tools}"
    )


def tool_schemas(perception_mode: str = "hybrid") -> list[dict[str, Any]]:
    todas = _todas_as_tools()
    if perception_mode == "yolo_only":
        return [t for t in todas if t["function"]["name"] not in VISUAL_VLM_TOOLS]
    return todas


def _todas_as_tools() -> list[dict[str, Any]]:
    """Copia profunda da tabela `_TOOLS` (o chamador pode mutar o resultado sem afetar o modulo)."""
    return copy.deepcopy(_TOOLS)


def _tool(name: str, description: str, properties: dict[str, dict[str, str]], required: tuple[str, ...] = ()) -> dict[str, Any]:
    """Schema OpenAI de uma tool: parametros `properties`, `required` so se houver, sem campos extras."""
    parameters: dict[str, Any] = {"type": "object", "properties": properties}
    if required:
        parameters["required"] = list(required)
    parameters["additionalProperties"] = False
    return {"type": "function", "function": {"name": name, "description": description, "parameters": parameters}}


def _num(description: str | None = None) -> dict[str, str]:
    return {"type": "number", "description": description} if description else {"type": "number"}


def _int(description: str) -> dict[str, str]:
    return {"type": "integer", "description": description}


def _bool(description: str) -> dict[str, str]:
    return {"type": "boolean", "description": description}


def _str(description: str | None = None) -> dict[str, str]:
    return {"type": "string", "description": description} if description else {"type": "string"}


# Tabela de dados das tools expostas ao VLM (ordem = ordem no prompt/protocolo JSON).
_TOOLS: list[dict[str, Any]] = [
    _tool(
        "get_drone_status",
        "Retorna conexão MAVROS, modo PX4, armed, pose, setpoint e limites de segurança.",
        {},
    ),
    _tool(
        "inspect_camera",
        "Analisa a imagem atual da câmera do drone com o VLM multimodal.",
        {"question": _str("Pergunta objetiva sobre o frame atual da câmera.")},
        ("question",),
    ),
    _tool(
        "detect_person_in_frame",
        (
            "Detecta pessoas no frame atual com YOLO. Se houver candidato, pode confirmar com VLM "
            "e salvar evidência em runs/search_evidence."
        ),
        {"confirm_vlm": _bool("Se true, confirma candidatos YOLO com VLM antes de marcar found.")},
    ),
    _tool(
        "scan_for_people",
        (
            "Procura pessoas girando o drone em etapas. Usa YOLO em cada frame e confirma com VLM "
            "somente quando houver candidato. Retorna found=true quando uma pessoa for confirmada."
        ),
        {
            "sweeps": _int("Número de voltas completas de varredura."),
            "step_deg": _num("Graus por etapa de yaw. Use 45 ou 60 para busca rápida."),
            "settle_sec": _num("Tempo de espera após cada giro antes de analisar a câmera."),
            "stop_on_found": _bool("Se true, encerra a varredura assim que encontrar pessoa."),
            "confirm_vlm": _bool("Se true, confirma detecções YOLO com VLM."),
        },
    ),
    _tool(
        "search_for_target",
        (
            "Busca em LOOP até confirmar o alvo descrito: varia o yaw, roda YOLO por frame "
            "e, diante de candidato, pede confirmação ao VLM contra target_description. "
            "Sai por confirmação (found=true), timeout de busca, bateria mínima, perda de "
            "conexão ou varredura esgotada (nestes casos found=false com abort_reason e "
            "você deve chamar safe_abort). Use após takeoff."
        ),
        {
            "target_description": _str(
                "Características do alvo extraídas da tarefa, ex.: "
                "'mulher, cabelo loiro, camisa azul'. Obrigatório."
            ),
            "sweeps": _int("Número máximo de voltas completas de varredura (1-6)."),
            "step_deg": _num("Graus por etapa de yaw (15-120; use 45 ou 60)."),
            "settle_sec": _num("Tempo de estabilização após cada giro antes de analisar."),
            "confirm_vlm": _bool("Se true (recomendado), confirma candidatos YOLO contra a descrição via VLM."),
        },
        ("target_description",),
    ),
    _tool(
        "safe_abort",
        (
            "Aborto por condição de segurança: para setpoints, executa AUTO.RTL com "
            "fallback AUTO.LAND e encerra a missão como falha controlada. Use quando a "
            "busca retornar abort_reason (timeout/bateria/conexão) ou em qualquer anomalia crítica."
        ),
        {"reason": _str("Motivo do aborto (ex.: 'bateria crítica', 'timeout de busca').")},
        ("reason",),
    ),
    _tool(
        "takeoff",
        "Entra em OFFBOARD, arma e sobe para altitude z em metros.",
        {"z": _num("Altitude alvo em metros.")},
        ("z",),
    ),
    _tool(
        "goto_position",
        "Move para posição local absoluta x,y,z em metros.",
        {"x": _num(), "y": _num(), "z": _num(), "hold_sec": _num("Tempo para manter o setpoint.")},
        ("x", "y", "z"),
    ),
    _tool(
        "goto_relative",
        "Move relativo à pose atual, em metros no frame local.",
        {"dx": _num(), "dy": _num(), "dz": _num(), "hold_sec": _num()},
        ("dx", "dy", "dz"),
    ),
    _tool("set_yaw", "Define yaw absoluto em graus.", {"yaw_deg": _num()}, ("yaw_deg",)),
    _tool("rotate_yaw", "Gira yaw relativo em graus.", {"delta_deg": _num()}, ("delta_deg",)),
    _tool(
        "hover",
        "Mantém o setpoint atual por duration_sec segundos.",
        {"duration_sec": _num()},
        ("duration_sec",),
    ),
    _tool(
        "land",
        (
            "Pouso normal (AUTO.LAND). Bloqueado enquanto target_found=false — só use "
            "após search_for_target confirmar o alvo. Em emergência, prefira safe_abort "
            "(ou force=true)."
        ),
        {"force": _bool("Se true, pousa mesmo sem alvo confirmado (emergência).")},
    ),
    _tool(
        "complete_task",
        "Finaliza a tarefa com resumo e sucesso/falha.",
        {"summary": _str(), "success": {"type": "boolean"}},
        ("summary", "success"),
    ),
]
