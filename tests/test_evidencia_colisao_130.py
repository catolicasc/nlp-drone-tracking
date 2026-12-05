"""`save_search_evidence` nunca sobrescreve a evidencia de outra confirmacao (rodada 3 da #130).

O diretorio era `search_<AAAAMMDD_HHMMSS>` (resolucao de 1 s de parede): duas confirmacoes no mesmo segundo gravavam no mesmo diretorio, com o
mesmo `label`, e a segunda substituia PNG e JSON da primeira. Medido nas 12 baselines pre-emenda a colisao e improvavel (mediana de 1,92 s de parede
entre confirmacoes, 0/35 intervalos < 1 s), e a pontuacao primaria nao le `search_evidence`; mas a baseline da Emenda 2 confirma ate 24 vezes por
missao e evidencia perdida nao volta. Precisa de `sensor_msgs` (WSL com ROS 2); sem ROS os testes sao pulados.
"""

from __future__ import annotations

import json
import threading
import time

import pytest

pytest.importorskip("sensor_msgs")

from sensor_msgs.msg import Image  # noqa: E402

from v2_vlm_drone import evidence  # noqa: E402


def _imagem() -> Image:
    msg = Image()
    msg.width, msg.height, msg.step, msg.encoding = 4, 2, 12, "rgb8"
    msg.data = bytes(range(24))
    return msg


@pytest.fixture()
def mesmo_segundo(monkeypatch):
    """Relogio de parede congelado: toda gravacao cai no mesmo `strftime` (o pior caso da colisao)."""
    monkeypatch.setattr(evidence.time, "strftime", lambda fmt, *a: "20261205_031500")


def _grava(base, n: int) -> dict[str, str]:
    return evidence.save_search_evidence(_imagem(), {"passo": n, "frame_t_wall": 1000.0 + n}, base_dir=base, mission_id=f"mis_{n}")


def test_a_primeira_evidencia_do_segundo_mantem_o_nome_de_sempre(tmp_path, mesmo_segundo):
    r = _grava(tmp_path, 0)
    assert r["run_dir"].endswith("search_20261205_031500")
    assert evidence.Path(r["run_dir"]).name == "search_20261205_031500"


def test_duas_confirmacoes_no_mesmo_segundo_nao_se_sobrescrevem(tmp_path, mesmo_segundo):
    a, b = _grava(tmp_path, 0), _grava(tmp_path, 1)
    assert a["run_dir"] != b["run_dir"] and b["run_dir"].endswith("search_20261205_031500_2")
    for r, n in ((a, 0), (b, 1)):
        meta = json.loads(evidence.Path(r["meta_path"]).read_text(encoding="utf-8"))
        assert (meta["passo"], meta["mission_id"]) == (n, f"mis_{n}")          # cada JSON e o da SUA confirmacao
        assert evidence.Path(r["image_path"]).is_file()


def test_24_confirmacoes_no_mesmo_segundo_dao_24_diretorios_distintos(tmp_path, mesmo_segundo):
    pastas = {_grava(tmp_path, n)["run_dir"] for n in range(24)}
    assert len(pastas) == 24 and len(list(tmp_path.iterdir())) == 24


def test_gravadores_simultaneos_nunca_recebem_o_mesmo_diretorio(tmp_path, mesmo_segundo):
    saidas: list[str] = []
    trava = threading.Lock()

    def tarefa(n: int) -> None:
        r = _grava(tmp_path, n)
        with trava:
            saidas.append(r["run_dir"])

    ths = [threading.Thread(target=tarefa, args=(n,)) for n in range(16)]
    [t.start() for t in ths]
    [t.join() for t in ths]
    assert len(set(saidas)) == 16
    metas = sorted(json.loads(evidence.Path(d, "detection.json").read_text(encoding="utf-8"))["passo"] for d in saidas)
    assert metas == list(range(16))                                           # nenhuma gravacao foi perdida


def test_segundos_diferentes_seguem_com_um_diretorio_por_segundo(tmp_path):
    a = _grava(tmp_path, 0)
    time.sleep(1.05)
    b = _grava(tmp_path, 1)
    assert a["run_dir"] != b["run_dir"] and not b["run_dir"].endswith("_2")
