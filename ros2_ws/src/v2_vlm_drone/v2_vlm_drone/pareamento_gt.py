"""Pareamento quadro <-> GT por instancia no GRAVADOR (issue #104, achado 1 da revisao da #93) — puro, so stdlib.

O agente carimba o quadro que analisou (`instancias_chave_ns` = `header.stamp` do `image_raw` em ns) e deixa de assinar
`/drone/camera/instances`; o gravador assina o topico e usa este modulo para juntar cada quadro analisado com as
`instancias` do MESMO carimbo (`cena_dinamica.chaves_candidatas`: exata, depois +-1/+-2 ns). Assim a ordem de chegada
pela ponte DDS (imagem antes ou depois do GT) nao muda o criterio com que o quadro e pontuado.

Espera limitada em tempo de SIMULACAO, medida no carimbo do proprio fluxo de GT (a mesma base da chave do quadro, sem
parede nem /clock): o quadro registrado sem par fica pendente ate (a) chegar a mensagem exata do carimbo dele (`casado`),
(b) o fluxo de GT alcancar `K + espera_s` (a janela fecha; elege-se o melhor candidato elegivel, se houver: `casado`; senao
`expirado`), ou (c) o run fechar (idem (b)). Quadro registrado quando o fluxo ja passou da espera nao fica pendente: a
resposta e imediata e e a mesma que teria depois (o resultado nao depende de quando o `tool_result` chega).

DETERMINISMO (#109, #110): o desfecho de um quadro e funcao so da SEQUENCIA de mensagens de GT, nunca da posicao do
`tool_result` entre elas. Tres regras, cada uma uma funcao pura aplicada nos DOIS caminhos (mensagem chegando com o quadro
pendente; quadro registrado depois, consultando o buffer):

1. ELEGIBILIDADE (uma so, `gt_elegivel`): uma mensagem de carimbo `g` e elegivel para o quadro `K` se `g` esta entre as
   chaves candidatas de `K` (exata, +-1, +-2 ns) E a janela de `K` ainda estava ABERTA quando a mensagem chegou: o fluxo,
   medido no carimbo, ainda nao tinha alcancado `K + espera_s` (`visto_ate_ns` = maior carimbo recebido ANTES dela).
2. SELECAO (uma so, `selecionar_gt`): entre as elegiveis vence a chave EXATA; sem exata, a aproximada recebida primeiro
   (ordem de recepcao). Por isso um quadro so se resolve na hora quando chega a mensagem exata; com apenas aproximadas ele
   espera o fechamento da janela (ou do run) para que uma exata tardia ainda possa vencer. Mensagem REPETIDA (mesmo
   carimbo) nao substitui a primeira: conserva conteudo e `visto_ate`, e uma duplicata depois da janela nao invalida um par.
3. EPOCA E RETENCAO (fronteiras da garantia, documentadas em `docs/gravacao_runs.md`):
   - Reinicio de epoca por carimbo: carimbo que recua mais que `REGRESSAO_RELOGIO_S` (Isaac reiniciado) zera o buffer; a
     PRIMEIRA mensagem da epoca nova e julgada contra o fluxo ANTERIOR (`visto_ate` = o maior carimbo da epoca velha), nao
     contra "nada": e a mesma coisa que o quadro pendente ja viu quando o fluxo antigo passou da janela dele. O
     `tool_result` so carrega o carimbo, nao a epoca: um quadro registrado depois do reinicio e atribuido a epoca corrente.
   - Reinicio de epoca por MISSAO (#112): a missao e a epoca. O gravador (`RunRecorderCore`) chama `reiniciar_epoca` ao abrir
     a run de uma missao DIFERENTE da anterior (ou de um agente novo): buffer, `visto_ate`, retencao, pendentes e desfechos
     sao descartados, de modo que nenhum quadro da missao nova case com GT da anterior, qualquer que seja o recuo do `/clock`
     (5 s, abaixo do limiar de `REGRESSAO_RELOGIO_S`, ou 11 s) ou a posicao do status. Cada descarte conta em `reinicios`.
   - Retencao (`retencao_quadros` carimbos distintos, o mais antigo recebido sai primeiro): quadro cuja candidata ja saiu do
     buffer e sem exata elegivel e `perdido`, tanto ao registrar quanto quando a saida acontece com o quadro pendente
     (nunca `casado` num caminho e `perdido` no outro). A independencia da posicao do status vale enquanto as candidatas
     do quadro estao retidas; um status que chega depois disso e `perdido` por definicao.

`perdido` = nao ha par possivel: o carimbo e mais antigo que a retencao do gravador (o GT pode ter existido e saido do
buffer antes de o `tool_result` chegar; GT nunca publicado e GT descartado nao se distinguem), ou o quadro foi analisado
sem carimbo. Contagem por QUADRO (carimbo distinto) + um `perdido` por analise sem carimbo: `analisados = casados +
perdidos + expirados`. Lista de instancias vazia e GT valido (ninguem visivel), nunca ausencia.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Iterable

from .cena_dinamica import chaves_candidatas
from .status_events import (
    GT_ESTADO_CASADO, GT_ESTADO_EXPIRADO, GT_ESTADO_PERDIDO, GT_ESTADOS, GT_FRAMES_ANALISADOS, GT_FRAMES_CASADOS,
    GT_FRAMES_EXPIRADOS, GT_FRAMES_PERDIDOS, GT_FRAMES_REINICIOS, INSTANCIAS_CHAVE_NS_CAMPO,
)

ESPERA_S_PADRAO = 2.0              # espera (s de SIMULACAO) pelas instancias de um quadro ja registrado
RETENCAO_QUADROS_PADRAO = 4096     # mensagens de GT retidas: ~4,5 min a 15 Hz, bem mais que a latencia de um passo do VLM
REGRESSAO_RELOGIO_S = 10.0         # carimbo que recua mais que isto = o Isaac reiniciou (tempo de simulacao zerou)
_NS = 1_000_000_000


@dataclass(frozen=True)
class QuadroGt:
    """Desfecho do pareamento de um quadro analisado: `chave_ns` None = analisado sem carimbo (sempre `perdido`);
    `instancias` so no estado `casado` (lista vazia = GT valido, ninguem visivel)."""
    chave_ns: int | None
    estado: str
    instancias: list[dict[str, Any]] | None = None


def chaves_dos_resultados(resultado: dict[str, Any]) -> list[int | None]:
    """Quadros que um resultado de tool de percepcao (decodificado) analisou: a chave de cada observacao da varredura/
    busca (`observations[]`) ou a do proprio resultado (`detect_person_in_frame`). Observacao com erro (`ok` falso) nao
    analisou quadro; analise sem `instancias_chave_ns` (agente sem carimbo) entra como None (vira `perdido`). Resultado
    com `ok` != True nao analisou nada."""
    if not isinstance(resultado, dict) or resultado.get("ok") is not True:
        return []
    obs = resultado.get("observations")
    itens = [o for o in obs if isinstance(o, dict) and o.get("ok", True) is not False] if isinstance(obs, list) else [resultado]
    chaves: list[int | None] = []
    for it in itens:
        chave = it.get(INSTANCIAS_CHAVE_NS_CAMPO)
        if isinstance(chave, int) and not isinstance(chave, bool):
            chaves.append(chave)
        elif it is resultado or "frame_t_wall" in it:     # percepcao rodou (tem quadro) mas sem carimbo utilizavel
            chaves.append(None)
    return chaves


def gt_elegivel(chave_quadro: int, chave_gt: int, visto_ate_ns: int | None, espera_ns: int) -> bool:
    """Regra UNICA de elegibilidade do GT de carimbo `chave_gt` para o quadro `chave_quadro` (#109): carimbo entre as
    candidatas do quadro (`cena_dinamica.chaves_candidatas`) E janela ainda aberta quando a mensagem chegou
    (`visto_ate_ns` = maior carimbo do fluxo de GT recebido antes dela, None = primeira mensagem do fluxo; a janela
    fecha quando o fluxo alcanca `chave_quadro + espera_ns`, o mesmo limite que expira o quadro pendente)."""
    if chave_gt not in chaves_candidatas(chave_quadro):
        return False
    return visto_ate_ns is None or visto_ate_ns < chave_quadro + espera_ns


@dataclass(frozen=True)
class MensagemGt:
    """Uma mensagem de GT retida: `chave` (carimbo em ns), `ordem` (ordem de RECEPCAO, desempate da selecao),
    `visto_ate_ns` (maior carimbo do fluxo recebido ANTES dela; None = primeira do fluxo; na primeira de uma epoca
    nova e o ultimo da epoca anterior) e as `instancias`."""
    chave: int
    ordem: int
    visto_ate_ns: int | None
    instancias: list[dict[str, Any]]


def selecionar_gt(chave_quadro: int, mensagens: Iterable[MensagemGt], espera_ns: int) -> MensagemGt | None:
    """Regra UNICA de SELECAO do GT de um quadro (#110, achado 13 da rodada 3 da #93), funcao pura das mensagens retidas:
    entre as elegiveis (`gt_elegivel`) vence a chave EXATA; sem exata, a aproximada recebida primeiro. Ordem total
    `(chave != exata, ordem de recepcao)`: nenhuma depende de quando o `tool_result` do quadro chegou. None = nenhuma
    elegivel. As mensagens sao as RETIDAS (uma por carimbo: a primeira recebida; ver `PareadorGt.on_instancias`)."""
    elegiveis = [m for m in mensagens if gt_elegivel(chave_quadro, m.chave, m.visto_ate_ns, espera_ns)]
    return min(elegiveis, key=lambda m: (m.chave != chave_quadro, m.ordem), default=None)


class PareadorGt:
    """Buffer de GT por carimbo + pendencias de quadros analisados. Sem relogio proprio (nada de parede): toda decisao
    de tempo sai dos carimbos das mensagens de GT. Estado do run (`pendentes`, `resultados`) e zerado em `iniciar_run`;
    o buffer de GT atravessa runs da MESMA missao/agente (quadros logo antes do `started` ainda podem ser analisados), mas e
    zerado se o carimbo recua mais que `REGRESSAO_RELOGIO_S` (Isaac reiniciado: o tempo de simulacao recomecou) ou quando o
    gravador abre a run de uma missao nova (`reiniciar_epoca`, #112)."""

    def __init__(self, espera_s: float = ESPERA_S_PADRAO, retencao_quadros: int = RETENCAO_QUADROS_PADRAO) -> None:
        if espera_s < 0 or retencao_quadros < 1:
            raise ValueError(f"espera_s >= 0 e retencao_quadros >= 1 (veio {espera_s}, {retencao_quadros})")
        self.espera_ns = round(float(espera_s) * _NS)
        self.retencao = int(retencao_quadros)
        self._buffer: dict[int, MensagemGt] = {}    # uma mensagem por carimbo: a PRIMEIRA recebida (ordem de insercao = recepcao)
        self._ordem = 0                             # contador de recepcao (nao zera na epoca: so cresce)
        self._mais_novo: int | None = None          # maior carimbo recebido (o fluxo, na epoca corrente)
        self._descartado_ate: int | None = None     # maior carimbo que saiu do buffer por retencao (epoca corrente)
        self.mensagens = 0                          # GT recebido (todo o tempo de vida, diagnostico)
        self._pendentes: set[int] = set()
        self._resultados: dict[int, QuadroGt] = {}
        self._sem_chave = 0
        self._reinicios = 0                         # descartes de epoca desde a ultima `retirar_reinicios` (#112)

    # ------------------------------------------------------------ entradas
    def iniciar_run(self) -> None:
        """Run novo: zera pendencias e desfechos; o buffer de GT fica (a menos que o gravador chame `reiniciar_epoca`:
        missao diferente da anterior)."""
        self._pendentes = set()
        self._resultados = {}
        self._sem_chave = 0

    def reiniciar_epoca(self) -> None:
        """Descarta TUDO o que pertence a epoca anterior (#112, achado 18 da rodada 4 da #93): buffer de GT, o fluxo visto
        (`_mais_novo`), a marca de retencao, pendentes e desfechos. O chamador (o gravador) o faz ao abrir a run de uma missao
        nova: o carimbo do quadro nao identifica a epoca, entao um buffer que atravessa a missao pode casar um quadro novo
        com GT antigo (recuo do `/clock` menor que `REGRESSAO_RELOGIO_S` vira "duplicata"; maior que ele e julgado contra o
        fluxo anterior). A ordem de recepcao (`_ordem`) e o contador de mensagens nao zeram. Conta em `reinicios`."""
        self._buffer.clear()
        self._mais_novo = self._descartado_ate = None
        self._pendentes = set()
        self._resultados = {}
        self._sem_chave = 0
        self._reinicios += 1

    def retirar_reinicios(self) -> int:
        """Descartes de epoca (por missao, agente novo ou recuo de carimbo) desde a ultima chamada: o gravador a faz ao fechar
        cada run, de modo que `deteccao.gt_por_frame.reinicios` = os que valeram para ESSA run (inclui o do proprio `started`)."""
        n, self._reinicios = self._reinicios, 0
        return n

    def on_instancias(self, chave_ns: int, instancias: list[dict[str, Any]]) -> None:
        """Uma mensagem de GT (`cena_dinamica.instancias_da_mensagem` do `header.stamp` = `chave_ns`): guarda (a primeira
        de cada carimbo; repetida e ignorada), avalia as pendencias que ela alcanca e as que o fluxo ja deixou para tras."""
        chave = int(chave_ns)
        self.mensagens += 1
        fluxo_anterior = self._mais_novo           # o fluxo ANTES desta mensagem: e ele que fecha a janela dos quadros
        if fluxo_anterior is not None and chave < fluxo_anterior - round(REGRESSAO_RELOGIO_S * _NS):
            self._buffer.clear()          # o tempo de simulacao recomecou: chaves antigas nao valem mais
            self._mais_novo = self._descartado_ate = None
            self._reinicios += 1
            # `fluxo_anterior` fica como `visto_ate` DESTA mensagem: ela e julgada contra o fluxo que a precedeu
        if chave not in self._buffer:
            self._buffer[chave] = MensagemGt(chave, self._ordem, fluxo_anterior, list(instancias))
            self._ordem += 1
            self._mais_novo = chave if self._mais_novo is None else max(self._mais_novo, chave)
            while len(self._buffer) > self.retencao:
                velho = next(iter(self._buffer))      # o mais antigo recebido
                del self._buffer[velho]
                self._descartado_ate = velho if self._descartado_ate is None else max(self._descartado_ate, velho)
        self._avaliar_pendentes()

    def registrar_quadro(self, chave_ns: int | None) -> QuadroGt | None:
        """Um quadro analisado pelo agente (`instancias_chave_ns` do `tool_result`; None = sem carimbo). Devolve o
        desfecho se ja e definitivo (`casado`, `perdido` ou `expirado`) ou None se ficou pendente. Quadro repetido
        (mesma chave analisada de novo) mantem o primeiro desfecho."""
        if chave_ns is None:
            self._sem_chave += 1
            return QuadroGt(None, GT_ESTADO_PERDIDO)
        chave = int(chave_ns)
        if chave in self._resultados:
            return self._resultados[chave]
        if chave in self._pendentes:
            return None
        desfecho = self._avaliar(chave)
        if desfecho is not None:
            return self._resolver(chave, desfecho)
        self._pendentes.add(chave)
        return None

    def fechar_run(self) -> list[QuadroGt]:
        """Fim do run: o que ainda esperava decide agora, como se a janela tivesse fechado (o melhor candidato elegivel
        casa; sem nenhum, expira). Devolve todos os desfechos, na ordem em que foram resolvidos, e depois os quadros sem
        carimbo (`perdido`, `chave_ns` None)."""
        for chave in sorted(self._pendentes):
            self._resolver(chave, self._avaliar(chave, fechando=True))
        return [*self._resultados.values(), *(QuadroGt(None, GT_ESTADO_PERDIDO) for _ in range(self._sem_chave))]

    # ------------------------------------------------------------ internos
    def _resolver(self, chave: int, quadro: QuadroGt) -> QuadroGt:
        self._pendentes.discard(chave)
        self._resultados[chave] = quadro
        return quadro

    def _avaliar(self, chave: int, fechando: bool = False) -> QuadroGt | None:
        """Desfecho do quadro `chave` com o buffer de AGORA, ou None (aguarda). A MESMA funcao decide no registro do
        quadro, a cada mensagem de GT e no fechamento do run: a selecao (`selecionar_gt`) e a elegibilidade nao dependem
        de qual caminho chegou primeiro.
        1. exata elegivel retida: `casado` (nada a esperar: nenhuma outra a supera);
        2. uma candidata ja saiu do buffer por retencao: `perdido` (o vencedor poderia ter sido ela);
        3. janela aberta: aguarda;
        4. janela fechada: a melhor aproximada elegivel (`casado`) ou `expirado`."""
        candidatas = (self._buffer[c] for c in chaves_candidatas(chave) if c in self._buffer)
        eleita = selecionar_gt(chave, candidatas, self.espera_ns)
        if eleita is not None and eleita.chave == chave:
            return QuadroGt(chave, GT_ESTADO_CASADO, list(eleita.instancias))
        if self._descartado_ate is not None and min(chaves_candidatas(chave)) <= self._descartado_ate:
            return QuadroGt(chave, GT_ESTADO_PERDIDO)
        if not fechando and not (self._mais_novo is not None and self._mais_novo >= chave + self.espera_ns):
            return None
        if eleita is not None:
            return QuadroGt(chave, GT_ESTADO_CASADO, list(eleita.instancias))
        return QuadroGt(chave, GT_ESTADO_EXPIRADO)

    def _avaliar_pendentes(self) -> None:
        for chave in sorted(self._pendentes):
            desfecho = self._avaliar(chave)
            if desfecho is not None:
                self._resolver(chave, desfecho)

    @property
    def pendentes(self) -> int:
        return len(self._pendentes)


# ------------------------------------------------------------------ o que o gravador persiste e o manifest le
def contagem_gt_por_frame(quadros: Iterable[dict[str, Any] | QuadroGt], reinicios: int | None = None) -> dict[str, int]:
    """`deteccao.gt_por_frame` = {analisados, casados, perdidos, expirados} a partir dos desfechos (objetos ou as
    linhas lidas de `gt_frames.jsonl`) e, com `reinicios` (#112; None = run anterior a #112, o campo fica ausente), o
    numero de descartes de epoca. Estado desconhecido e erro: nunca vira contagem silenciosa."""
    n = {GT_FRAMES_CASADOS: 0, GT_FRAMES_PERDIDOS: 0, GT_FRAMES_EXPIRADOS: 0}
    chave_de = {GT_ESTADO_CASADO: GT_FRAMES_CASADOS, GT_ESTADO_PERDIDO: GT_FRAMES_PERDIDOS, GT_ESTADO_EXPIRADO: GT_FRAMES_EXPIRADOS}
    for q in quadros:
        estado = q.estado if isinstance(q, QuadroGt) else q.get("estado")
        if estado not in GT_ESTADOS:
            raise ValueError(f"estado de quadro de GT desconhecido: {estado!r} (esperado um de {sorted(GT_ESTADOS)})")
        n[chave_de[estado]] += 1
    return {GT_FRAMES_ANALISADOS: sum(n.values()), **n, **({} if reinicios is None else {GT_FRAMES_REINICIOS: int(reinicios)})}


def instancias_por_chave(quadros: Iterable[dict[str, Any] | QuadroGt]) -> dict[int, list[dict[str, Any]]]:
    """{chave_ns: instancias} dos quadros `casado` (o que o `run_manifest` consulta por `instancias_chave_ns`); quadro
    sem GT casado fica fora (a confirmacao cai em `sem_gt_por_frame`)."""
    out: dict[int, list[dict[str, Any]]] = {}
    for q in quadros:
        d = q if isinstance(q, dict) else {"chave_ns": q.chave_ns, "estado": q.estado, "instancias": q.instancias}
        if d.get("estado") == GT_ESTADO_CASADO and isinstance(d.get("chave_ns"), int) and isinstance(d.get("instancias"), list):
            out[d["chave_ns"]] = d["instancias"]
    return out
