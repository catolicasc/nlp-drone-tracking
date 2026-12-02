#!/usr/bin/env bash
set -euo pipefail

PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
TOPIC_KIND="${1:-status}"

# shellcheck source=lib/env.sh
source "$PROJECT_ROOT/scripts/lib/env.sh"
v2_load_dotenv
v2_source_ros

case "$TOPIC_KIND" in
  doctor)
    echo "==> Rede ROS 2"
    v2_print_ros_network
    if v2_is_wsl; then
      echo "    (WSL) Isaac Sim no Windows: tópicos da câmera chegam via Fast DDS/peer estático."
    fi
    echo
    echo "==> Nós ROS"
    ros2 node list || true
    echo
    echo "==> /v2/task"
    ros2 topic info -v /v2/task || true
    echo
    echo "==> /v2/status"
    ros2 topic info -v /v2/status || true
    echo
    echo "==> /mavros/state"
    timeout 5s ros2 topic echo --once /mavros/state || true
    echo
    echo "==> /drone/camera/image_raw"
    ros2 topic info -v /drone/camera/image_raw || true
    echo
    echo "==> Taxa da câmera (5 s)"
    timeout 6s ros2 topic hz --window 20 /drone/camera/image_raw 2>/dev/null | tail -3 || true
    ;;
  status)
    exec ros2 topic echo /v2/status
    ;;
  state)
    exec ros2 topic echo /mavros/state
    ;;
  pose)
    exec ros2 topic echo /mavros/local_position/pose
    ;;
  statustext)
    exec ros2 topic echo /mavros/statustext/recv
    ;;
  camera)
    exec ros2 topic hz /drone/camera/image_raw
    ;;
  list)
    exec ros2 topic list
    ;;
  *)
    echo "Uso: $0 [doctor|status|state|pose|statustext|camera|list]"
    exit 2
    ;;
esac
