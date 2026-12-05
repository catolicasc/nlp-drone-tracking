"""Logica pura do baseline de varredura fixa (condicao `varredura_fixa` do protocolo c01).

Sem ROS: so a grade de pontos (altura, yaw), a regra de parada e a prosa do resumo, para serem
testadas com pytest e reutilizadas pelo script scripts/baseline_varredura.py.
"""

from __future__ import annotations

from dataclasses import dataclass

# Regra de parada da varredura (Emenda 2 do protocolo c02, #130). A regra efetiva vai no `started`
# (`amostragem.baseline_regra_parada` -> manifest `config.amostragem`), para o validador e o leitor do manifest saberem a que
# regra a run obedeceu sem inferir pela data.
REGRA_PARADA_GRADE_COMPLETA = "grade_completa"          # Emenda 2: percorre a grade inteira e registra TODA confirmacao
REGRA_PARADA_PRIMEIRA_DETECCAO = "primeira_deteccao"    # regra pre-emenda (as 12 runs c02 pre-emenda); so com --stop-on-found
REGRAS_PARADA = (REGRA_PARADA_GRADE_COMPLETA, REGRA_PARADA_PRIMEIRA_DETECCAO)

# O que a politica de postura dos bracos sem VLM (`tool_defs.POLITICAS_POSTURA_SEM_VLM`) faz, em prosa, para o
# `resultado.resumo_agente`. A frase sai DAQUI e a politica efetiva vem de `confirmacao_instancia.politica_postura_sem_vlm()`:
# nunca escrita a mao no script (#127: a prosa afirmava "razao largura/altura", a politica (b), reprovada na #105, que nunca rodou).
DESCRICAO_POLITICA_POSTURA = {
    "qualquer_pessoa": "postura nao avaliada: a caixa do YOLO de maior confianca confirma",
    "classificador": "postura pelo classificador de caixa: so `lying` confirma",
}


def regra_parada(stop_on_found: bool) -> str:
    """Regra de parada declarada para a flag `stop_on_found` do baseline (padrao do script: False = grade completa)."""
    return REGRA_PARADA_PRIMEIRA_DETECCAO if stop_on_found else REGRA_PARADA_GRADE_COMPLETA


def descricao_politica_postura(politica: str) -> str:
    """Prosa da politica de postura efetiva. Politica desconhecida e erro: a prosa nao pode inventar o que a run fez."""
    if politica not in DESCRICAO_POLITICA_POSTURA:
        raise ValueError(f"politica de postura sem descricao: {politica!r} (conhecidas: {sorted(DESCRICAO_POLITICA_POSTURA)})")
    return DESCRICAO_POLITICA_POSTURA[politica]


def resumo_varredura(*, politica: str, regra: str, pontos_total: int, pontos_percorridos: int,
                     confirmacoes: list[dict]) -> str:
    """`resultado.resumo_agente` da varredura. So fatos da run: a regra de parada, quantos pontos da grade foram percorridos,
    quantas confirmacoes e onde a primeira ocorreu, e a politica de postura EFETIVA (nada sobre a vitima: o baseline nao
    sabe se a confirmacao e vitima ou pedestre; quem pontua e o gravador, pelo IoU contra o GT)."""
    base = (f"varredura_fixa: regra de parada {regra}; {pontos_percorridos}/{pontos_total} pontos da grade; "
            f"politica de postura {politica} ({descricao_politica_postura(politica)}); ")
    if not confirmacoes:
        return base + "nenhuma confirmacao"
    c = confirmacoes[0]
    return (base + f"{len(confirmacoes)} confirmacao(oes), a primeira no passo {c['passo']} "
            f"(z={c['altura_m']} m, yaw={c['yaw_deg']} graus)")


@dataclass(frozen=True)
class PontoGrade:
    indice: int
    altura_m: float
    yaw_deg: float


def alturas_validas(alturas: list[float], min_alt_m: float, max_alt_m: float) -> list[float]:
    """Mantem a ordem, remove duplicatas e recorta aos limites de voo do agente."""
    out: list[float] = []
    for a in alturas:
        z = min(max(float(a), float(min_alt_m)), float(max_alt_m))
        if all(abs(z - v) > 1e-6 for v in out):
            out.append(z)
    return out


def grade_varredura(alturas: list[float], yaw_step_deg: float, *, min_alt_m: float, max_alt_m: float) -> list[PontoGrade]:
    """Grade fixa: para cada altura (ordem dada), yaws 0, step, 2*step, ... < 360.

    8 x 45 graus em 3 alturas = 24 pontos (protocolo c01). A primeira altura e
    tambem a de decolagem.
    """
    step = float(yaw_step_deg)
    if not (0.01 <= step <= 360.0):  # NaN tambem cai aqui; passo minusculo geraria milhoes de pontos
        raise ValueError(f"yaw_step_deg invalido: {yaw_step_deg}")
    # multiplos do passo ESTRITAMENTE menores que 360 DEPOIS do arredondamento (um passo que nao divide o
    # circulo, como 110, gera 0/110/220/330; com 179,9999999 o 2o multiplo vale 359,9999998 e arredonda para
    # 360,0 = o mesmo ponto do 0: descartado)
    yaws: list[float] = []
    k = 0
    while True:
        yaw = round(k * step, 6)
        if yaw >= 360.0:
            break
        if not yaws or yaw > yaws[-1]:
            yaws.append(yaw)
        k += 1
    pontos: list[PontoGrade] = []
    for z in alturas_validas(alturas, min_alt_m, max_alt_m):
        for yaw in yaws:
            pontos.append(PontoGrade(indice=len(pontos) + 1, altura_m=z, yaw_deg=yaw))
    if not pontos:
        raise ValueError("grade vazia: verifique alturas e limites")
    return pontos


def descricao_grade(grade: list[PontoGrade], yaw_step_deg: float) -> dict:
    """Grade EFETIVA da varredura, para `config.amostragem.baseline_grade` do manifest (Emenda 2, #130, rodada 4): as alturas na ordem em que a
    grade as percorre, o passo de yaw e o total de pontos. Vai no `started` (`amostragem`); o `finished` acrescenta `grade_pontos_percorridos` e o
    gravador junta os dois (`run_manifest._campo_amostragem`), de modo que o manifest diga quantos dos `pontos` couberam no orcamento."""
    return {"alturas_m": list(dict.fromkeys(p.altura_m for p in grade)), "yaw_step_deg": float(yaw_step_deg), "pontos": len(grade)}
