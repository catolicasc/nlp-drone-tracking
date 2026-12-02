# shellcheck shell=bash
# Adiciona dependências YOLO ao PYTHONPATH (venv isolado ou --target legado).
# Requer PROJECT_ROOT definido antes do source. Se scripts/lib/env.sh já foi
# carregado, respeita v2_yolo_venv_dir (venv fora do NTFS no WSL).

_yolo_venv_dir() {
  if [ -n "${YOLO_VENV_DIR:-}" ]; then
    echo "$YOLO_VENV_DIR"
  elif declare -F v2_yolo_venv_dir >/dev/null 2>&1; then
    v2_yolo_venv_dir
  else
    echo "${PROJECT_ROOT}/.python_deps/yolo-venv"
  fi
}

_yolo_python_site() {
  local pyver venv
  pyver="$(python3 -c 'import sys; print(f"{sys.version_info.major}.{sys.version_info.minor}")')"
  venv="$(_yolo_venv_dir)"
  echo "${venv}/lib/python${pyver}/site-packages"
}

if [ -n "${PROJECT_ROOT:-}" ]; then
  YOLO_SITE="$(_yolo_python_site)"
  if [ -d "$YOLO_SITE" ]; then
    export PYTHONPATH="${YOLO_SITE}${PYTHONPATH:+:$PYTHONPATH}"
  elif [ -d "${PROJECT_ROOT}/.python_deps/yolo-venv/lib" ]; then
    # venv legado dentro do repo
    _legacy="$(ls -d "${PROJECT_ROOT}"/.python_deps/yolo-venv/lib/python3*/site-packages 2>/dev/null | head -1)"
    [ -n "$_legacy" ] && export PYTHONPATH="${_legacy}${PYTHONPATH:+:$PYTHONPATH}"
  elif [ -d "${PROJECT_ROOT}/.python_deps/yolo" ]; then
    export PYTHONPATH="${PROJECT_ROOT}/.python_deps/yolo${PYTHONPATH:+:$PYTHONPATH}"
  fi
fi
