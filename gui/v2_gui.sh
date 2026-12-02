#!/usr/bin/env bash
set -euo pipefail

PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
GUI_DIR="$PROJECT_ROOT/gui"

# shellcheck source=../scripts/lib/env.sh
source "$PROJECT_ROOT/scripts/lib/env.sh"
v2_load_dotenv
v2_source_ros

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
