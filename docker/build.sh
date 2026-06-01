#!/usr/bin/env bash
# Build the ROS 2 Jazzy image for lds_ros2.
#   ./docker/build.sh            # uses podman
#   CONTAINER_ENGINE=docker ./docker/build.sh
set -euo pipefail
ENGINE="${CONTAINER_ENGINE:-podman}"
REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

"$ENGINE" build -t lds_ros2:jazzy -f "$REPO_DIR/docker/Containerfile" "$REPO_DIR"
echo "Built image lds_ros2:jazzy with $ENGINE"
