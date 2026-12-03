"""O manifest registra o topico RESOLVIDO pelo ROS, nao o nome pedido (issue #110, achado 15 da rodada 3 da #93).

No no real (rclpy), `-p instances_topic:=my_boxes -r __ns:=/review` assina `/review/my_boxes`, mas o manifest registrava
`my_boxes` (rejeitado pelo agregador); `-r /review/over:=/review/actual` assinava `/review/actual` e o manifest registrava
`/review/over`. O gravador agora grava `subscription.topic_name` em `config.topico_instancias` e usa o mesmo nome no log.
Precisa de `rclpy` (WSL com `source /opt/ros/jazzy/setup.bash`); sem ele o teste e pulado.
"""

from __future__ import annotations

import json
from pathlib import Path

import pytest

rclpy = pytest.importorskip("rclpy")

from test_manifest_confirmacao import obs_c02  # noqa: E402
from test_run_manifest import _agregador, _com_deteccao  # noqa: E402
from v2_vlm_drone import v2_run_recorder  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]


class _Log:
    """Logger de mentira: guarda as mensagens do no (o logger real do rclpy nao passa pelo caplog)."""

    def __init__(self) -> None:
        self.mensagens: list[str] = []

    def info(self, msg, *a, **k):
        self.mensagens.append(str(msg))

    warn = warning = error = debug = info


def _no(monkeypatch, tmp_path, *args: str):
    """Sobe o no REAL do gravador com os argumentos ROS de linha de comando; devolve (no, log)."""
    monkeypatch.setenv("V2_PROJECT_ROOT", str(ROOT))
    log = _Log()
    monkeypatch.setattr(v2_run_recorder.RunRecorder, "get_logger", lambda self: log)
    rclpy.init(args=["--ros-args", "-p", f"runs_dir:={tmp_path / 'runs'}", "-p", "campanha:=c110", "-p", "seed:=7", *args])
    try:
        return v2_run_recorder.RunRecorder(), log
    except BaseException:
        rclpy.shutdown()
        raise


def _fechar(no) -> None:
    no.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


def _manifest_do_no(no, tmp_path):
    for i, ev in enumerate(_com_deteccao([obs_c02()])):
        no._core.on_status({k: v for k, v in ev.items() if not k.startswith("_")}, 100.0 + i, 100.0 + i)
    (m_path,) = (tmp_path / "runs" / "c110").glob("run_*/manifest.json")
    return json.loads(m_path.read_text(encoding="utf-8"))


def test_padrao_sem_namespace_nem_remap_continua_o_topico_do_sim_yaml(monkeypatch, tmp_path):
    no, log = _no(monkeypatch, tmp_path)
    try:
        assert no._core.topico_instancias == "/drone/camera/instances"
        assert not any("resolvido" in m for m in log.mensagens)                  # nada a avisar: pedido == resolvido
    finally:
        _fechar(no)


def test_nome_relativo_com_namespace_grava_o_nome_resolvido_e_o_agregador_aceita(monkeypatch, tmp_path):
    no, log = _no(monkeypatch, tmp_path, "-p", "instances_topic:=my_boxes", "-r", "__ns:=/review")
    try:
        assert no._core.topico_instancias == "/review/my_boxes"                  # antes: `my_boxes` (rejeitado pelo agregador)
        assert any("/review/my_boxes" in m and "GT por instancia em" in m for m in log.mensagens)   # o MESMO nome no log
        m = _manifest_do_no(no, tmp_path)
        assert m["config"]["topico_instancias"] == "/review/my_boxes"
        assert _agregador().validar_aditivos(m)[0] == []
    finally:
        _fechar(no)


def test_remap_do_topico_grava_o_nome_efetivo_e_nao_o_pedido(monkeypatch, tmp_path):
    no, log = _no(monkeypatch, tmp_path, "-p", "instances_topic:=/review/over", "-r", "/review/over:=/review/actual")
    try:
        assert no._core.topico_instancias == "/review/actual"                    # antes: `/review/over`
        assert any("GT por instancia em /review/actual" in m for m in log.mensagens)
        assert any("/review/over" in m and "/review/actual" in m and "resolvido" in m for m in log.mensagens)
        assert _manifest_do_no(no, tmp_path)["config"]["topico_instancias"] == "/review/actual"
    finally:
        _fechar(no)


def test_remap_simples_do_topico_do_sim_yaml(monkeypatch, tmp_path):
    no, _ = _no(monkeypatch, tmp_path, "-r", "/drone/camera/instances:=/b")
    try:
        assert no._core.topico_instancias == "/b"
    finally:
        _fechar(no)
