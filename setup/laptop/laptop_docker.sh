#!/usr/bin/env bash
# laptop_rviz.sh for laptops without ROS Noetic (Ubuntu 22.04 and newer): runs it in a
# Noetic Docker container. Same arguments as laptop_rviz.sh:
#   ./laptop_docker.sh <jetson-ip>            RViz with the lighter laptop config
#   ./laptop_docker.sh <jetson-ip> --guide    direction guide (run in a second terminal)
#   ./laptop_docker.sh <jetson-ip> --check    connection and topic rates only
#   ./laptop_docker.sh --shell                bash in the container
#   ./laptop_docker.sh --remove               delete the container (next run rebuilds it)
#
# Needs Docker (user in the docker group). The first run pulls the image (~3 GB) and
# installs the compressed image plugins; later runs reuse the container "noetic-laptop".
# GPU: NVIDIA cards need nvidia-container-toolkit (used when found), otherwise /dev/dri.
# Override the image with ACTIVESLAM_LAPTOP_IMAGE=<image>.
set -eo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
name=noetic-laptop
image="${ACTIVESLAM_LAPTOP_IMAGE:-osrf/ros:noetic-desktop}"

case "${1:-}" in
  ""|-h|--help) sed -n '2,13p' "$0"; exit 0 ;;
  --remove) docker rm -f "$name" >/dev/null 2>&1 && echo "Removed $name." || echo "No $name container."; exit 0 ;;
esac

command -v docker >/dev/null || { echo "Docker not found: https://docs.docker.com/engine/install/ubuntu/"; exit 1; }
docker info >/dev/null 2>&1 || { echo "Cannot talk to Docker. Add yourself to the docker group (sudo usermod -aG docker \$USER, then log in again)."; exit 1; }
[[ -n "$DISPLAY" ]] || { echo "No DISPLAY: run this from a desktop terminal."; exit 1; }

# Let local containers open windows on this X server (ignored on pure Wayland without Xwayland).
command -v xhost >/dev/null && xhost +local: >/dev/null 2>&1 || true

if ! docker container inspect "$name" >/dev/null 2>&1; then
  gpu=()
  if command -v nvidia-smi >/dev/null && docker info 2>/dev/null | grep -qi 'runtimes:.*nvidia'; then
    gpu=(--gpus all -e NVIDIA_DRIVER_CAPABILITIES=all)
  elif [[ -e /dev/dri ]]; then
    gpu=(--device /dev/dri)
  fi
  # The guide may be a symlink into the repo; mount its target so it works in the container.
  guide="$(readlink -f "$here/handheld_direction_guide.py")"
  # The chair mesh RViz uses for landmarks (package://sloam/...).
  sloam="$(readlink -f "$here/../../src/kr_3d_active_ms_slam/generic_sloam/sloam")"
  echo "Creating container $name from $image (first run only)..."
  create() {
    docker run -d --name "$name" --network host --ipc host \
      -e DISPLAY -e QT_X11_NO_MITSHM=1 -e ACTIVESLAM_GUIDE=/opt/activeslam/handheld_direction_guide.py \
      -e ACTIVESLAM_SLOAM_DIR=/opt/activeslam/sloam \
      -v /tmp/.X11-unix:/tmp/.X11-unix:ro \
      -v "$here":/laptop:ro -v "$guide":/opt/activeslam/handheld_direction_guide.py:ro \
      -v "$sloam/package.xml":/opt/activeslam/sloam/package.xml:ro -v "$sloam/resource":/opt/activeslam/sloam/resource:ro \
      "$@" "$image" sleep infinity >/dev/null
  }
  if ! create "${gpu[@]}"; then
    [[ ${#gpu[@]} -gt 0 ]] || exit 1
    docker rm -f "$name" >/dev/null 2>&1 || true
    if [[ -e /dev/dri ]]; then fallback=(--device /dev/dri); else fallback=(-e LIBGL_ALWAYS_SOFTWARE=1); fi
    echo "GPU options failed; retrying with ${fallback[*]}."
    create "${fallback[@]}"
  fi
  echo "Installing the compressed image plugins..."
  docker exec -u root "$name" bash -c 'apt-get update -qq && DEBIAN_FRONTEND=noninteractive apt-get install -y -qq ros-noetic-image-transport-plugins >/dev/null' \
    || { echo "Install failed (internet?). Fix it and run ./laptop_docker.sh --remove, then try again."; exit 1; }
fi
[[ "$(docker container inspect -f '{{.State.Running}}' "$name")" == true ]] || docker start "$name" >/dev/null

tty=(-i); [[ -t 0 && -t 1 ]] && tty=(-it)
# DISPLAY can change between logins; pass the current one each time.
if [[ "$1" == --shell ]]; then
  exec docker exec "${tty[@]}" -e DISPLAY "$name" bash
fi
exec docker exec "${tty[@]}" -e DISPLAY -e PYTHONUNBUFFERED=1 "$name" /laptop/laptop_rviz.sh "$@"
