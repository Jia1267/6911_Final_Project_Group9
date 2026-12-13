#!/usr/bin/env bash
# One-shot Gazebo experiment for the Graph-SLAM project.
#
#   bash run_gazebo_experiment.sh [laps] [output_dir]
#
# Starts landmarks.world (prob_rob_labs, the same world as Lab 5/6), the four
# colour landmark observers, records a rosbag while loop_driver.py drives the
# loop, then extracts run.npz and runs graph_slam.py on it.
# Needs the usual lab environment: ROS 2 Jazzy + ~/ros2_ws with prob_rob_labs.
set -eo pipefail

LAPS=${1:-2}
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
OUT=${2:-"$HERE/../results/gazebo/run_$(date +%Y%m%d_%H%M%S)"}
mkdir -p "$OUT"
OUT="$(cd "$OUT" && pwd)"

source /opt/ros/jazzy/setup.bash
source "${ROS2_WS:-$HOME/ros2_ws}/install/setup.bash"
export TURTLEBOT3_MODEL=waffle_pi

PIDS=()
REC_PID=""
stop_group() {  # SIGTERM a process group, wait up to $2 s, then SIGKILL
  # (SIGTERM, not SIGINT: background jobs of a non-interactive shell ignore SIGINT)
  local pid=$1
  kill -TERM -- "-$pid" 2>/dev/null || return 0
  for _ in $(seq "$2"); do kill -0 -- "-$pid" 2>/dev/null || return 0; sleep 1; done
  kill -KILL -- "-$pid" 2>/dev/null || true
}
stop_recording() {
  [[ -n "$REC_PID" ]] || return 0
  echo "[run] closing the screen recording"
  # SIGINT lets ffmpeg write the mp4 trailer. SIGKILL would leave an unplayable file.
  kill -INT "$REC_PID" 2>/dev/null || true
  for _ in $(seq 20); do
    kill -0 "$REC_PID" 2>/dev/null || break
    sleep 0.5
  done
  kill -KILL "$REC_PID" 2>/dev/null || true
  wait "$REC_PID" 2>/dev/null || true
  REC_PID=""
}
cleanup() {
  echo "[run] stopping background processes"
  stop_recording
  # newest first: the bag recorder must close its file before anything else
  for ((i=${#PIDS[@]}-1; i>=0; i--)); do stop_group "${PIDS[$i]}" 30; done
}
trap cleanup EXIT

start_bg() {   # start_bg <logname> <command...> : own process group so it can be stopped cleanly
  local log="$OUT/$1.log"; shift
  setsid "$@" >"$log" 2>&1 &
  PIDS+=($!)
}

wait_topic() {  # wait_topic <topic> <timeout_s>
  for _ in $(seq "$2"); do
    if ros2 topic list 2>/dev/null | grep -qx "$1"; then return 0; fi
    sleep 1
  done
  echo "[run] timed out waiting for $1 (see $OUT/sim.log)"; exit 1
}

# Bring the Gazebo window to the front and record just that window.
# RECORD_VIDEO=1. The window is an X11 client (QT_QPA_PLATFORM=xcb), so ffmpeg
# x11grab can see it even when the desktop itself is Wayland.
start_recording() {
  [[ "${RECORD_VIDEO:-0}" == 1 ]] || return 0
  command -v xdotool >/dev/null && command -v ffmpeg >/dev/null || {
    echo "[run] xdotool and ffmpeg are required for RECORD_VIDEO"; exit 1
  }
  echo "[run] waiting for the Gazebo window"
  local id=""
  for _ in $(seq 90); do
    id="$(xdotool search --name 'Gazebo' 2>/dev/null | head -1 || true)"
    [[ -n "$id" ]] && break
    sleep 1
  done
  local X=0 Y=0 W=1280 H=720
  if [[ -n "$id" ]]; then
    echo "[run] raising Gazebo window $id"
    xdotool windowactivate "$id" || true
    xdotool windowraise "$id" || true
    xdotool windowmove "$id" 40 40 || true
    xdotool windowsize "$id" 1280 720 || true
    sleep 1
    eval "$(xdotool getwindowgeometry --shell "$id")"
    X=${X:-0}; Y=${Y:-0}; W=${WIDTH:-1280}; H=${HEIGHT:-720}
  else
    echo "[run] Gazebo window not found; recording 1280x720 at the screen origin"
  fi
  W=$((W - W % 2)); H=$((H - H % 2))
  local video="$OUT/gazebo.mp4"
  echo "[run] recording ${W}x${H} at +${X},${Y} -> $video"
  ffmpeg -y -loglevel warning \
    -f x11grab -draw_mouse 0 -framerate 15 \
    -video_size "${W}x${H}" -i "${DISPLAY}.0+${X},${Y}" \
    -c:v libx264 -pix_fmt yuv420p -preset veryfast -crf 23 \
    "$video" >"$OUT/record.log" 2>&1 &
  REC_PID=$!
}

echo "[run] output: $OUT"
echo "[run] launching Gazebo with landmarks.world"
start_bg sim ros2 launch prob_rob_labs turtlebot3_among_landmarks_launch.py
wait_topic /tb3/ground_truth/pose 120
wait_topic /vision_red/corners 120
sleep 5
start_recording

echo "[run] starting landmark observer and rosbag"
cd "$HERE"
start_bg observer python3 landmark_observer.py --ros-args -p use_sim_time:=true
start_bg bag ros2 bag record -o "$OUT/bag" \
  /odom /tb3/ground_truth/pose /tf_static /cmd_vel \
  /landmark_red/measurement /landmark_green/measurement \
  /landmark_yellow/measurement /landmark_magenta/measurement
sleep 3

echo "[run] driving $LAPS laps (progress in $OUT/driver.log)"
python3 loop_driver.py --ros-args -p laps:="$LAPS" -p use_sim_time:=true 2>&1 | tee "$OUT/driver.log"

cleanup
PIDS=()
trap - EXIT

echo "[run] extracting factor-graph input"
python3 extract_bag.py "$OUT/bag" --out "$OUT/run.npz" | tee "$OUT/extract.log"
echo "[run] running Graph-SLAM"
python3 ../graph_slam.py --data "$OUT/run.npz" --out "$OUT" | tee "$OUT/graph_slam.log"
echo "[run] done: figures and summary in $OUT"
