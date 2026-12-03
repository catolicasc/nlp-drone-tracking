"""Contrato de boot entre o app Isaac (`main.py`) e o driver de campanha (`scripts/lib/isaac_boot.sh`); issue #66.

O driver espera por condicoes DECLARADAS neste modulo, nunca por trechos de mensagens de PX4/IRA/GT que mudam
sem aviso. Modulo puro (stdlib): o teste `tests/test_isaac_boot.py` importa as constantes e as injeta no log
sintetico, de modo que escritor (app) e leitor (shell) sao testados contra a mesma fonte.

Ponto unico de "pronto" (`MARCADOR_PRONTO`): impresso por `main()` DEPOIS de `OracleVisionApp()` (mundo, pessoas,
drone Pegasus, sensores e callbacks criados; "Cena pronta.") e ANTES de `timeline.play()`. Mesmo estagio da antiga
mensagem "aguardando PX4 externo" (que o driver usava), so que agora independente de PX4_PATH/autolaunch e do
texto de log do Pegasus. "Pronto" NAO significa PLAY: o PX4 externo e iniciado pelo driver a partir daqui e o
lockstep comeca quando a timeline roda.

`MARCADOR_FATAL` e impresso por `fatal()` em qualquer caminho de abortar o boot (sessao do GT, configuracao,
`people.asset_exclude`); o driver falha rapido ao ve-lo. Excecao nao tratada (Traceback) derruba o processo e
cai no teste do pid do driver.
"""

from __future__ import annotations

from typing import NoReturn

MARCADOR_PRONTO = "[boot] PRONTO"
MARCADOR_FATAL = "[boot] FATAL"


def fatal(motivo: str, codigo: int = 2) -> NoReturn:
    """Declara a falha do boot (`[boot] FATAL: <motivo>`) e encerra o processo com `codigo`."""
    print(f"{MARCADOR_FATAL}: {motivo}", flush=True)
    raise SystemExit(codigo)


def pronto() -> None:
    """Declara que o app terminou de montar a cena e ainda nao deu PLAY (ver docstring do modulo)."""
    print(MARCADOR_PRONTO, flush=True)
