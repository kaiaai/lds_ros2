#!/usr/bin/env bash
# Run commands in a persistent ROS 2 container with the repo mounted as a colcon
# package and the Pi's serial port + GPIO chip passed through. The container is
# created once and reused, so a build persists between calls:
#
#   ./docker/run.sh colcon build                 # build the workspace (persists)
#   ./docker/run.sh ros2 launch lds_ros2 lds.launch.py params:=delta_2a.yaml
#   ./docker/run.sh                              # interactive shell
#   ./docker/run.sh down                         # stop & remove the container
#
# The serial device is exposed inside the container as /dev/serial0 (the default
# in the config files), whatever the host device is.
#
# Env overrides:
#   CONTAINER_ENGINE  podman (default) | docker
#   SERIAL_DEV        host serial device (default /dev/ttyAMA0, the Pi 5 GPIO UART)
#   GPIOCHIP          host GPIO chip   (default /dev/gpiochip0; RP1 on the Pi 5)
#   NAME              container name   (default lds_ros2_dev)
set -euo pipefail
ENGINE="${CONTAINER_ENGINE:-podman}"
REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SERIAL_DEV="${SERIAL_DEV:-/dev/ttyAMA0}"
GPIOCHIP="${GPIOCHIP:-/dev/gpiochip0}"
NAME="${NAME:-lds_ros2_dev}"
IMAGE="lds_ros2:jazzy"

if [ "${1:-}" = "down" ]; then
  "$ENGINE" rm -f "$NAME" 2>/dev/null && echo "removed $NAME" || echo "no container $NAME"
  exit 0
fi

if ! "$ENGINE" image exists "$IMAGE" 2>/dev/null; then
  echo "image $IMAGE not found - build it first with ./docker/build.sh" >&2
  exit 1
fi

# (Re)create the container if it isn't already running.
if [ "$("$ENGINE" inspect -f '{{.State.Running}}' "$NAME" 2>/dev/null || echo false)" != "true" ]; then
  "$ENGINE" rm -f "$NAME" >/dev/null 2>&1 || true
  ARGS=(-d --name "$NAME" --net host -w /ros2_ws
        -v "$REPO_DIR":/ros2_ws/src/lds_ros2:Z)
  if [ -e "$SERIAL_DEV" ]; then ARGS+=(--device "$SERIAL_DEV:/dev/serial0"); else
    echo "WARN: $SERIAL_DEV not found - set SERIAL_DEV=... (no LiDAR data without it)" >&2
  fi
  if [ -e "$GPIOCHIP" ]; then ARGS+=(--device "$GPIOCHIP"); else
    echo "WARN: $GPIOCHIP not found - set GPIOCHIP=... (needed only for LDS02RR/Delta-2A motor)" >&2
  fi
  # Rootless Podman: keep the host user's dialout/gpio group membership so the
  # container can open the serial port and GPIO chip.
  if [ "$ENGINE" = "podman" ]; then ARGS+=(--group-add keep-groups); fi

  "$ENGINE" run "${ARGS[@]}" "$IMAGE" sleep infinity >/dev/null
  echo "started container $NAME ($IMAGE)"
fi

# Source ROS + the workspace overlay for every command run inside.
PRELUDE='source /opt/ros/jazzy/setup.bash; [ -f install/setup.bash ] && source install/setup.bash;'
if [ "$#" -eq 0 ]; then
  exec "$ENGINE" exec -it "$NAME" bash -lc "$PRELUDE exec bash"
else
  exec "$ENGINE" exec -it "$NAME" bash -lc "$PRELUDE $(printf '%q ' "$@")"
fi
