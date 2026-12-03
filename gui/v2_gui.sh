#!/usr/bin/env bash
set -euo pipefail

PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
GUI_DIR="$PROJECT_ROOT/gui"

# shellcheck source=../scripts/lib/env.sh
source "$PROJECT_ROOT/scripts/lib/env.sh"
v2_load_dotenv
v2_source_ros

# WSL2: a janela é exibida pelo WSLg (Windows 11). Sem DISPLAY/WAYLAND_DISPLAY
# o Qt não abre; o Isaac continua no Windows (passo "Sim (Isaac)" delega para
# scripts/win/v2_start_sim.ps1). Ver docs/setup-windows-wsl.md §8.
if v2_is_wsl && [ -z "${DISPLAY:-}" ] && [ -z "${WAYLAND_DISPLAY:-}" ]; then
  echo "Erro: WSLg não disponível (DISPLAY/WAYLAND_DISPLAY vazios)." >&2
  echo "      Atualize o WSL (wsl --update) e abra um terminal novo; a GUI precisa do WSLg." >&2
  exit 1
fi

# Dependências de sistema do Qt (xcb/wayland) — só avisa, não instala sozinho.
for pkg in libxcb-cursor0 libxkbcommon-x11-0; do
  if command -v dpkg >/dev/null 2>&1 && ! dpkg -s "$pkg" >/dev/null 2>&1; then
    echo "Aviso: pacote $pkg ausente; se a janela não abrir: sudo apt install -y libxcb-cursor0 libxkbcommon-x11-0" >&2
  fi
done

# Prefere venv dedicado; se python3-venv não estiver disponível (Ubuntu),
# instala as dependências com pip --user (PEP 668 exige --break-system-packages).
if python3 -c "import PySide6" 2>/dev/null; then
  echo "==> Dependências da GUI já disponíveis no Python do sistema"
else
  echo "==> Instalando dependências da GUI (pip --user)"
  python3 -m pip install --user --break-system-packages -r "$GUI_DIR/requirements.txt"
fi

echo "==> Oracle Vision V2: GUI de controle"
v2_print_ros_network
exec python3 "$GUI_DIR/main.py" "$@"
