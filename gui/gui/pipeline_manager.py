"""Gerencia os processos do pipeline (sim, PX4, MAVROS, agente) via QProcess."""

from __future__ import annotations

import os
import platform
import subprocess
from pathlib import Path

import yaml
from PySide6.QtCore import QObject, QProcess, Signal

PROJECT_ROOT = Path(__file__).resolve().parents[2]
SCRIPTS_DIR = PROJECT_ROOT / "scripts"
# WSL2: a GUI roda no Linux (WSLg) mas o Isaac Sim roda no Windows; o passo
# "Sim" delega para scripts/win/v2_start_sim.ps1 via powershell.exe e precisa
# ser parado no host (matar o bash do WSL não encerra o kit.exe).
IS_WSL = bool(os.environ.get("WSL_DISTRO_NAME")) or "microsoft" in platform.uname().release.lower()
SIM_STEP = "Sim (Isaac)"


def _px4_is_external() -> bool:
    """True se config/sim.yaml tem px4.autolaunch: false (PX4 fora do Isaac, ex. WSL)."""
    try:
        with open(PROJECT_ROOT / "config" / "sim.yaml", encoding="utf-8") as f:
            cfg = yaml.safe_load(f) or {}
        return not bool((cfg.get("px4") or {}).get("autolaunch", True))
    except Exception:  # noqa: BLE001
        return False


def _build_pipeline() -> dict[str, Path]:
    """Ordem = ordem de start (stop é a reversa).

    PX4 externo (WSL): PX4 -> MAVROS -> Isaac (lockstep: o Isaac aguarda o PX4
    e, se o Isaac reiniciar, PX4 e MAVROS devem ser reiniciados) -> VLM local
    -> agente. Linux nativo com autolaunch: Isaac+PX4 -> MAVROS -> VLM -> agente.
    """
    steps: dict[str, Path] = {}
    if _px4_is_external():
        steps["PX4 SITL"] = SCRIPTS_DIR / "v2_start_px4.sh"
        steps["MAVROS"] = SCRIPTS_DIR / "v2_start_mavros.sh"
        steps[SIM_STEP] = SCRIPTS_DIR / "v2_start_sim.sh"
    else:
        steps["Sim (Isaac + PX4)"] = SCRIPTS_DIR / "v2_start_sim.sh"
        steps["MAVROS"] = SCRIPTS_DIR / "v2_start_mavros.sh"
    vlm = SCRIPTS_DIR / "v2_start_vlm.sh"
    if vlm.is_file():
        steps["VLM local"] = vlm
    steps["Agente VLM"] = SCRIPTS_DIR / "v2_agent.sh"
    return steps


def _stop_isaac_on_windows_host() -> str:
    """No WSL, encerra o kit.exe (Isaac Sim) no Windows via interop."""
    try:
        out = subprocess.run(
            ["powershell.exe", "-NoProfile", "-Command",
             "$p = Get-Process kit -ErrorAction SilentlyContinue; if ($p) { $p | Stop-Process -Force; 'kit.exe encerrado' } else { 'kit.exe nao estava rodando' }"],
            capture_output=True, text=True, timeout=20,
        )
        return (out.stdout or out.stderr).strip()
    except Exception as exc:  # noqa: BLE001
        return f"falha ao encerrar o Isaac no Windows: {exc}"


# nome de exibição -> script (ordem = ordem de start; stop é na ordem reversa)
PIPELINE_SCRIPTS: dict[str, Path] = _build_pipeline()


class PipelineManager(QObject):
    log_line = Signal(str, str)  # nome, linha
    state_changed = Signal(str, bool)  # nome, rodando
    failed = Signal(str, str)  # nome, motivo

    def __init__(self) -> None:
        super().__init__()
        self._processes: dict[str, QProcess] = {}

    def is_running(self, name: str) -> bool:
        proc = self._processes.get(name)
        return proc is not None and proc.state() != QProcess.NotRunning

    def start(self, name: str) -> None:
        if self.is_running(name):
            return
        script = PIPELINE_SCRIPTS.get(name)
        if script is None or not script.is_file():
            self.failed.emit(name, f"script não encontrado: {script}")
            return
        proc = QProcess(self)
        proc.setProcessChannelMode(QProcess.MergedChannels)
        proc.setWorkingDirectory(str(PROJECT_ROOT))
        proc.readyReadStandardOutput.connect(
            lambda n=name, p=proc: self._on_output(n, p)
        )
        proc.finished.connect(
            lambda code, status, n=name: self._on_finished(n, code, status)
        )
        proc.errorOccurred.connect(
            lambda err, n=name: self.failed.emit(n, f"erro QProcess: {err}")
        )
        proc.start("bash", [str(script)])
        self._processes[name] = proc
        self.state_changed.emit(name, True)
        self.log_line.emit(name, f"==> iniciado: {script.name}")

    def stop(self, name: str) -> None:
        proc = self._processes.get(name)
        if proc is None or proc.state() == QProcess.NotRunning:
            return
        if IS_WSL and name == SIM_STEP:
            self.log_line.emit(name, f"==> {_stop_isaac_on_windows_host()}")
        # SIGINT/SIGTERM permitem shutdown limpo do ROS; escala para SIGKILL
        pid = int(proc.processId())
        if pid > 0:
            os.kill(pid, 15)
        if not proc.waitForFinished(5000):
            if pid > 0:
                try:
                    os.kill(pid, 9)
                except ProcessLookupError:
                    pass
            proc.kill()
        self.state_changed.emit(name, False)

    def stop_all(self) -> None:
        # para em ordem reversa: agente -> MAVROS -> PX4 -> sim
        for name in reversed(list(PIPELINE_SCRIPTS)):
            self.stop(name)

    def _on_output(self, name: str, proc: QProcess) -> None:
        data = proc.readAllStandardOutput().data().decode("utf-8", errors="replace")
        for line in data.splitlines():
            self.log_line.emit(name, line)

    def _on_finished(self, name: str, code: int, _status) -> None:
        self.state_changed.emit(name, False)
        self.log_line.emit(name, f"==> finalizado (exit {code})")

    def shutdown(self) -> None:
        for name in list(self._processes):
            self.stop(name)
