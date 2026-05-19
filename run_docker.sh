#!/usr/bin/env bash
set -euo pipefail

IMAGE_NAME="${IMAGE_NAME:-planar_arm_control:noetic}"
WORKSPACE_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

xhost +local:docker >/dev/null 2>&1 || true

docker run --rm -it \
  --name planar_arm_control_noetic \
  --network host \
  -e DISPLAY="${DISPLAY:-:0}" \
  -e QT_X11_NO_MITSHM=1 \
  -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
  -v "${WORKSPACE_DIR}/src:/root/catkin_ws/src:rw" \
  "${IMAGE_NAME}"
