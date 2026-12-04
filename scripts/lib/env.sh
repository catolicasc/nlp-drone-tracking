# shellcheck shell=bash
# Ambiente comum dos scripts operacionais.
#
# Suporta duas topologias:
#   1. Linux nativo: Isaac Sim, PX4 e ROS 2 na mesma máquina (setup original).
#   2. Windows + WSL2: Isaac Sim/Pegasus no Windows; PX4 SITL, ROS 2, MAVROS e o
#      agente no WSL2 (Ubuntu 24.04). O repo fica no Windows e é acessado pelo
#      WSL via /mnt/c/...; build do colcon e venvs ficam no filesystem do WSL.
#
# Requer PROJECT_ROOT definido antes do source.

if [ -z "${PROJECT_ROOT:-}" ]; then
  echo "scripts/lib/env.sh: PROJECT_ROOT não definido" >&2
  return 1 2>/dev/null || exit 1
fi

# Carrega .env tolerando CRLF.
# PRECEDENCIA (#118, regra geral): variavel JA EXPORTADA no ambiente NUNCA e sobrescrita pelo `.env`; o `.env` so preenche o que
# falta (os segredos, como LVLM_API_KEY, continuam vindo dele). Vale para toda variavel exportada, inclusive a exportada VAZIA
# (`export YOLO_TILING=` = "quadro inteiro" e nao "ausente"). Ordem efetiva numa campanha: export do driver > `ambiente.env`
# (o driver o exporta) > `.env`. Antes (#116) so cinco `YOLO_*` prevaleciam; um `.env` com PERCEPTION_MODE, MAVROS_USE_SIM_TIME
# ou YOLO_CONFIRM_VLM trocava o braco ou o relogio da campanha em silencio. Variavel so de shell (nao exportada) nao conta.
v2_load_dotenv() {
  local f="$PROJECT_ROOT/.env" n
  [ -f "$f" ] || return 0
  local -a nomes=() valores=()
  while IFS= read -r n; do
    [[ "$n" =~ ^[A-Za-z_][A-Za-z0-9_]*$ ]] || continue   # `compgen -e` tambem lista funcoes exportadas (BASH_FUNC_x%%)
    [ "$n" = "_" ] && continue
    nomes+=("$n"); valores+=("${!n}")
  done < <(compgen -e)
  set -a
  # shellcheck source=/dev/null
  source <(sed 's/$//' "$f")
  set +a
  local i
  for i in "${!nomes[@]}"; do
    export "${nomes[$i]}=${valores[$i]}" 2>/dev/null || true   # readonly (UID, BASHOPTS...) nao muda mesmo: ignora
  done
  return 0
}

v2_is_wsl() {
  grep -qi microsoft /proc/version 2>/dev/null
}

# True se o repo está num drive do Windows montado no WSL (/mnt/c/...).
v2_on_drvfs() {
  case "$PROJECT_ROOT" in
    /mnt/[a-zA-Z]/*) return 0 ;;
    *) return 1 ;;
  esac
}

# IP do host Windows visto de dentro do WSL (gateway default da vNIC).
v2_windows_host_ip() {
  ip route 2>/dev/null | awk '/default/ {print $3; exit}'
}

# Diretório para artefatos que não devem ficar em NTFS (build colcon, venvs).
v2_data_dir() {
  if [ -n "${V2_DATA_DIR:-}" ]; then
    echo "$V2_DATA_DIR"
  elif v2_on_drvfs; then
    echo "$HOME/.local/share/nlp-drone-tracking"
  else
    echo "$PROJECT_ROOT"
  fi
}

# Base do colcon (build/, install/, log/).
v2_colcon_base() {
  if [ -n "${ROS_BUILD_BASE:-}" ]; then
    echo "$ROS_BUILD_BASE"
  elif v2_on_drvfs; then
    echo "$(v2_data_dir)/ros2_ws"
  else
    echo "$PROJECT_ROOT/ros2_ws"
  fi
}

v2_ros_install_dir() {
  echo "$(v2_colcon_base)/install"
}

# Diretório da venv do YOLO.
v2_yolo_venv_dir() {
  if [ -n "${YOLO_VENV_DIR:-}" ]; then
    echo "$YOLO_VENV_DIR"
  else
    echo "$(v2_data_dir)/.python_deps/yolo-venv"
  fi
}

# Rede ROS 2: no WSL o Isaac Sim (Windows) só é alcançado com Fast DDS +
# peer estático no IP do host (Isaac usa Zenoh por padrão; multicast não cruza
# a NAT do WSL2).
v2_setup_ros_network() {
  export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
  if v2_is_wsl; then
    export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
    if [ -z "${ROS_STATIC_PEERS:-}" ]; then
      local host
      host="$(v2_windows_host_ip)"
      [ -n "$host" ] && export ROS_STATIC_PEERS="$host"
    fi
    # Perfil Fast DDS (datagrama <= MTU, publicação assíncrona): o mesmo arquivo
    # que o launcher do Windows usa — ver comentário em config/fastdds_wsl_bridge.xml.
    if [ -z "${FASTRTPS_DEFAULT_PROFILES_FILE:-}" ] && [ -f "$PROJECT_ROOT/config/fastdds_wsl_bridge.xml" ]; then
      export FASTRTPS_DEFAULT_PROFILES_FILE="$PROJECT_ROOT/config/fastdds_wsl_bridge.xml"
    fi
  fi
}

# Source do ROS 2 (jazzy > humble) + install do workspace do projeto.
v2_source_ros() {
  ROS_DISTRO="${ROS_DISTRO:-jazzy}"
  if [ ! -f "/opt/ros/${ROS_DISTRO}/setup.bash" ]; then
    ROS_DISTRO=humble
  fi
  if [ ! -f "/opt/ros/${ROS_DISTRO}/setup.bash" ]; then
    echo "Erro: ROS 2 não encontrado em /opt/ros (jazzy/humble)." >&2
    return 1
  fi
  export ROS_DISTRO
  set +u
  # shellcheck source=/dev/null
  source "/opt/ros/${ROS_DISTRO}/setup.bash"
  local inst
  inst="$(v2_ros_install_dir)"
  if [ -f "$inst/setup.bash" ]; then
    # shellcheck source=/dev/null
    source "$inst/setup.bash"
  fi
  set -u
  v2_setup_ros_network
}

v2_print_ros_network() {
  echo "    ROS_DISTRO=${ROS_DISTRO:-?} RMW=${RMW_IMPLEMENTATION:-default} DOMAIN=${ROS_DOMAIN_ID:-0}"
  if [ -n "${ROS_STATIC_PEERS:-}" ]; then
    echo "    ROS_STATIC_PEERS=${ROS_STATIC_PEERS} (host Windows / Isaac Sim)"
  fi
  if [ -n "${FASTRTPS_DEFAULT_PROFILES_FILE:-}" ]; then
    echo "    FASTRTPS_DEFAULT_PROFILES_FILE=${FASTRTPS_DEFAULT_PROFILES_FILE}"
  fi
}

# Informa (sem falhar) se o Isaac esta publicando /clock: com /clock o agente/recorder contam orcamentos
# e TTD em tempo de SIMULACAO (manifest relogio=sim); sem ele, em parede (relogio=parede).
# NAO usamos use_sim_time:=true nos nos do projeto: os timers/sleeps do rclpy parariam com o clock do Isaac.
# Excecao medida (#106): so o MAVROS pode rodar com MAVROS_USE_SIM_TIME=true (scripts/run_mavros_px4.sh).
v2_print_clock_status() {
  if timeout 4 ros2 topic echo --once /clock >/dev/null 2>&1; then
    echo "    Relógio:    /clock ativo -> tempo de SIMULAÇÃO (orçamentos e TTD em segundos simulados)"
  else
    echo "    Relógio:    /clock não visto em 4 s -> tempo de PAREDE (fallback; suba o Isaac com ros2.publish_clock: true)"
  fi
}
