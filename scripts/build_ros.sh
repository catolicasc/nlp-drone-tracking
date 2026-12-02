#!/usr/bin/env bash
# Compila ros2_ws (pacote v2_vlm_drone).
# No WSL com o repo em /mnt/c, build/install/log vão para o filesystem do WSL
# (~/.local/share/nlp-drone-tracking/ros2_ws) — colcon em NTFS é lento e
# --symlink-install falha. Sobrescreva com ROS_BUILD_BASE no .env.
set -euo pipefail

PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# shellcheck source=lib/env.sh
source "$PROJECT_ROOT/scripts/lib/env.sh"
v2_load_dotenv

ROS_DISTRO="${ROS_DISTRO:-jazzy}"
if [ ! -f "/opt/ros/${ROS_DISTRO}/setup.bash" ]; then
  ROS_DISTRO=humble
fi
set +u
# shellcheck source=/dev/null
source "/opt/ros/${ROS_DISTRO}/setup.bash"
set -u

COLCON_BASE="$(v2_colcon_base)"
mkdir -p "$COLCON_BASE"
export COLCON_LOG_PATH="$COLCON_BASE/log"

echo "==> colcon build (ROS_DISTRO=$ROS_DISTRO)"
echo "    src:     $PROJECT_ROOT/ros2_ws/src"
echo "    install: $COLCON_BASE/install"

cd "$PROJECT_ROOT/ros2_ws"
colcon build --symlink-install \
  --base-paths "$PROJECT_ROOT/ros2_ws/src" \
  --build-base "$COLCON_BASE/build" \
  --install-base "$COLCON_BASE/install" \
  "$@"

echo "Build ROS 2 concluído. Os scripts v2_*.sh já fazem o source de $COLCON_BASE/install."
