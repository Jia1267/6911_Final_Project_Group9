#!/usr/bin/env bash
# Run the Gazebo experiment where this machine can see it, and record the window.
#
# Gazebo and turtlebot3_gazebo are not installed on the host. This builds a
# small image on osrf/ros:jazzy-simulation, opens the Gazebo GUI on the current
# display, raises that window, and writes results/gazebo/run_<time>/gazebo.mp4.
#
#   [ROS2_WS=/path/to/ws] bash ros/run_gazebo_recorded.sh [laps] [output_dir]
#
# QT_QPA_PLATFORM=xcb forces the GUI onto XWayland so the recorder can grab it
# on a Wayland desktop.
set -eo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
IMAGE="${GAZEBO_IMAGE:-6911-gazebo:jazzy}"
LAPS="${1:-2}"
# The workspace is mounted at the same path inside the container, so a
# --symlink-install build still resolves. Set ROS2_WS if it is not ~/ros2_ws.
WS="$(cd "${ROS2_WS:-$HOME/ros2_ws}" && pwd)"
OUT_ARG="${2:-}"

if ! docker image inspect "$IMAGE" >/dev/null 2>&1; then
  echo "[docker] building $IMAGE"
  docker build -t "$IMAGE" -f "$ROOT/ros/Dockerfile.gazebo" "$ROOT/ros"
fi

if [[ -z "${DISPLAY:-}" || -z "${XAUTHORITY:-}" ]]; then
  echo "[docker] DISPLAY and XAUTHORITY must be set (a logged-in desktop session)" >&2
  exit 1
fi

mkdir -p "$HOME/.gz"
INNER_ARGS="$(printf '%q' "$LAPS")"
if [[ -n "$OUT_ARG" ]]; then
  mkdir -p "$OUT_ARG"
  HOST_OUT="$(cd "$OUT_ARG" && pwd)"
  case "$HOST_OUT" in
    "$ROOT"/*) INNER_ARGS+=" $(printf '%q' "/proj/${HOST_OUT#"$ROOT"/}")" ;;
    *) echo "[docker] output dir must be inside $ROOT" >&2; exit 1 ;;
  esac
fi

echo "[docker] Gazebo GUI on $DISPLAY, TurtleBot3 waffle_pi, $LAPS laps, recording on"
docker run --rm --name slam-gazebo-run \
  --net=host \
  --ipc=host \
  --device /dev/dri \
  -e DISPLAY \
  -e XAUTHORITY=/tmp/xauth \
  -e QT_QPA_PLATFORM=xcb \
  -e GDK_BACKEND=x11 \
  -e TURTLEBOT3_MODEL=waffle_pi \
  -e ROS2_WS="$WS" \
  -e RECORD_VIDEO=1 \
  -v "$XAUTHORITY":/tmp/xauth:ro \
  -v /tmp/.X11-unix:/tmp/.X11-unix \
  -v /dev/dri:/dev/dri \
  -v "$WS":"$WS":ro \
  -v "$ROOT":/proj \
  -v "$HOME/.gz":/root/.gz \
  -w /proj/ros \
  "$IMAGE" \
  bash -lc "unset WAYLAND_DISPLAY; bash run_gazebo_experiment.sh $INNER_ARGS"
