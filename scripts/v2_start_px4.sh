#!/usr/bin/env bash
# PX4 SITL (v1.14.x) conectando ao Pegasus/Isaac Sim via MAVLink TCP 4560.
#
# Usar quando config/sim.yaml tem px4.autolaunch: false (PX4 fora do processo do
# Isaac). No WSL2 o simulador está no Windows: PX4_SIM_HOSTNAME = IP do host.
#
# Uso: ./scripts/v2_start_px4.sh
# Env (opcionais, podem vir do .env):
#   PX4_PATH          raiz do PX4-Autopilot (default ~/PX4-Autopilot)
#   PX4_AIRFRAME      modelo (default gazebo-classic_iris; 'iris' se PX4 < 1.14)
#   PX4_SIM_HOSTNAME  IP do simulador (default: host Windows no WSL, 127.0.0.1 fora)
#   PX4_INSTANCE      instância (default 0)
set -euo pipefail

PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# shellcheck source=lib/env.sh
source "$PROJECT_ROOT/scripts/lib/env.sh"
v2_load_dotenv

PX4_PATH="${PX4_PATH:-$HOME/PX4-Autopilot}"
PX4_AIRFRAME="${PX4_AIRFRAME:-gazebo-classic_iris}"
PX4_INSTANCE="${PX4_INSTANCE:-0}"

if [ -z "${PX4_SIM_HOSTNAME:-}" ]; then
  if v2_is_wsl; then
    PX4_SIM_HOSTNAME="$(v2_windows_host_ip)"
  else
    PX4_SIM_HOSTNAME=127.0.0.1
  fi
fi
export PX4_SIM_HOSTNAME
export PX4_SIM_MODEL="$PX4_AIRFRAME"

BUILD_DIR="$PX4_PATH/build/px4_sitl_default"
PX4_BIN="$BUILD_DIR/bin/px4"
ETC_ROOT="$BUILD_DIR/etc"

if [ ! -x "$PX4_BIN" ] || [ ! -d "$ETC_ROOT" ]; then
  echo "Erro: PX4 SITL não compilado em $BUILD_DIR" >&2
  echo "  cd $PX4_PATH && CC=gcc-12 CXX=g++-12 make px4_sitl_default" >&2
  echo "  (Ubuntu 24.04: GCC 13 não compila o v1.14.4 — ver docs/setup-maquina-nova.md)" >&2
  exit 1
fi

# rootfs persistente (parâmetros/logs do PX4 entre execuções) — o mesmo que o
# `make px4_sitl_default none` usa.
ROOTFS="${PX4_ROOTFS:-$BUILD_DIR/rootfs}"
mkdir -p "$ROOTFS"

# Locks órfãos de execução anterior impedem o boot ("already running").
for f in "/tmp/px4_lock-${PX4_INSTANCE}" "/tmp/px4-sock-${PX4_INSTANCE}"; do
  if [ -e "$f" ]; then rm -f "$f" 2>/dev/null || echo "[px4] aviso: não removi $f (sudo rm -f $f)"; fi
done

# Overlay do px4-rc.mavlink com broadcast (-p) para o QGroundControl escutar na
# 14550 sem configurar link (mesmo ajuste do launcher Linux em
# apps/isaac_app/standalone/spawn/px4_launch_tool.py).
OVERLAY="$(mktemp -d)"
trap 'rm -rf "$OVERLAY"' EXIT
mkdir -p "$OVERLAY/init.d-posix"
sed -e '/mavlink start/{/udp_gcs_port_local/{/ -p/!s/-r 4000000 -f/-r 4000000 -f -p -o $((14550+px4_instance))/}}' \
  "$ETC_ROOT/init.d-posix/px4-rc.mavlink" > "$OVERLAY/init.d-posix/px4-rc.mavlink"
export PATH="$OVERLAY/init.d-posix:$PATH"

# Sem TTY (ex.: GUI via QProcess) roda como daemon; com TTY abre o console pxh>.
DAEMON=()
if [ ! -t 0 ]; then DAEMON=(-d); fi

echo "==> Oracle Vision V2: PX4 SITL"
echo "    PX4_PATH=$PX4_PATH"
echo "    PX4_SIM_MODEL=$PX4_SIM_MODEL  PX4_SIM_HOSTNAME=$PX4_SIM_HOSTNAME (TCP 4560)"
echo "    instância=$PX4_INSTANCE  rootfs=$ROOTFS"
echo "    MAVROS (link onboard): udp://:$((14540+PX4_INSTANCE))@127.0.0.1:$((14580+PX4_INSTANCE))   GCS/QGC: UDP $((18570+PX4_INSTANCE)) / broadcast $((14550+PX4_INSTANCE))"
echo "    Aguarde 'Simulator connected on TCP port 4560' e 'Ready for takeoff!'"
echo

cd "$ROOTFS"
exec "$PX4_BIN" "$ETC_ROOT" -s etc/init.d-posix/rcS -i "$PX4_INSTANCE" -w "$ROOTFS" "${DAEMON[@]}"
