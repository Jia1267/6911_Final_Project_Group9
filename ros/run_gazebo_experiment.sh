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
[ ! -e "$OUT/bag" ] || { echo "[run] $OUT/bag already exists; use a new output folder"; exit 1; }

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

# Record the live-plot window, not Gazebo. Gazebo's 3D view is OpenGL, and
# x11grab stores the empty rectangle under that window, which is a black video.
# The plot is an ordinary Tk window, so the same grab records the lines as
# they are drawn. The grab is a fixed screen rectangle: leave this window
# uncovered for the whole run.
start_recording() {
  [[ "${RECORD_VIDEO:-0}" == 1 ]] || return 0
  command -v xdotool >/dev/null && command -v ffmpeg >/dev/null || {
    echo "[run] xdotool and ffmpeg are required for RECORD_VIDEO"; exit 1
  }
  echo "[run] waiting for the Graph-SLAM live window"
  local id=""
  for _ in $(seq 60); do
    id="$(xdotool search --name 'Graph-SLAM live' 2>/dev/null | head -1 || true)"
    [[ -n "$id" ]] && break
    sleep 1
  done
  if [[ -z "$id" ]]; then
    echo "[run] live plot window not found (see $OUT/live_plot.log)"; exit 1
  fi
  echo "[run] raising live plot window $id"
  xdotool windowactivate "$id" || true
  xdotool windowraise "$id" || true
  xdotool windowmove "$id" 40 40 || true
  xdotool windowsize "$id" 1280 720 || true
  sleep 1
  eval "$(xdotool getwindowgeometry --shell "$id")"
  local OX=$X OY=$Y W=$WIDTH H=$HEIGHT
  W=$((W - W % 2)); H=$((H - H % 2))
  local video="$OUT/live_plot.mp4"
  echo "[run] recording the live plot ${W}x${H} at +${OX},${OY} -> $video"
  echo "[run] leave this window in place and uncovered; the recorder does not follow it"
  ffmpeg -y -loglevel warning \
    -f x11grab -draw_mouse 0 -framerate 15 \
    -video_size "${W}x${H}" -i "${DISPLAY}.0+${OX},${OY}" \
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

echo "[run] starting landmark observer and the live plot"
cd "$HERE"
start_bg observer python3 landmark_observer.py --ros-args -p use_sim_time:=true
start_bg live_plot python3 live_plot.py --ros-args -p use_sim_time:=true -p save:="$OUT/live_final.png"
start_recording

echo "[run] starting rosbag"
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
