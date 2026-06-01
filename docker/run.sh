#!/usr/bin/env bash
# Start a container with the repo mounted as a colcon package and the Pi's
# serial port + GPIO chip passed through. Drops you at a shell by default, or
# runs whatever you append, e.g.:
#
#   ./docker/run.sh                              # interactive shell
#   ./docker/run.sh colcon build                 # build the workspace
#   ./docker/run.sh bash -lc \
#     'colcon build && source install/setup.bash && \
#      ros2 launch lds_ros2 lds.launch.py params:=ld14p.yaml'
#
# Env overrides:
#   CONTAINER_ENGINE  podman (default) | docker
#   SERIAL_DEV        default /dev/ttyAMA0   (the GPIO UART on a Pi 5)
#   GPIOCHIP          default /dev/gpiochip0 (RP1 on recent Pi 5 kernels; else 4)
set -euo pipefail
ENGINE="${CONTAINER_ENGINE:-podman}"
REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SERIAL_DEV="${SERIAL_DEV:-/dev/ttyAMA0}"
GPIOCHIP="${GPIOCHIP:-/dev/gpiochip0}"

ARGS=(--rm -it --net host -w /ros2_ws
      -v "$REPO_DIR":/ros2_ws/src/lds_ros2:Z)

if [ -e "$SERIAL_DEV" ]; then ARGS+=(--device "$SERIAL_DEV"); else
  echo "WARN: $SERIAL_DEV not found - set SERIAL_DEV=... (no LiDAR data without it)" >&2
fi
if [ -e "$GPIOCHIP" ]; then ARGS+=(--device "$GPIOCHIP"); else
  echo "WARN: $GPIOCHIP not found - set GPIOCHIP=... (needed only for LDS02RR/Delta-2A motor)" >&2
fi

# Rootless Podman: keep the host user's group membership (dialout, gpio) so the
# container can open the serial port and GPIO chip.
if [ "$ENGINE" = "podman" ]; then
  ARGS+=(--group-add keep-groups)
fi

exec "$ENGINE" run "${ARGS[@]}" lds_ros2:jazzy "${@:-bash}"
