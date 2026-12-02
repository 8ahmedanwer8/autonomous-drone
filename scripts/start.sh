#!/usr/bin/env bash
# Run on the host: (re)create the dev container, with GPU and display access.
set -euo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"

gui=()
if [ -n "${DISPLAY:-}" ]; then
  gui=(-e DISPLAY -e QT_X11_NO_MITSHM=1
       -e __NV_PRIME_RENDER_OFFLOAD=1 -e __GLX_VENDOR_LIBRARY_NAME=nvidia
       -v /tmp/.X11-unix:/tmp/.X11-unix:ro)
  if [ -n "${XAUTHORITY:-}" ]; then
    gui+=(-v "$XAUTHORITY:/tmp/.xauth:ro" -e XAUTHORITY=/tmp/.xauth)
  fi
fi

docker rm -f ros-drone >/dev/null 2>&1 || true
docker run -d --name ros-drone --init --hostname "$(hostname)" \
  --gpus all -e NVIDIA_DRIVER_CAPABILITIES=all --shm-size=512m \
  "${gui[@]}" \
  -v "$root/ws:/ws" -v "$root/scripts:/scripts:ro" \
  ros-drone:dev sleep infinity >/dev/null
echo "Container 'ros-drone' is running. Open a shell with: docker exec -it ros-drone bash"
