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
stop_group() {  # SIGTERM a process group, wait up to $2 s, then SIGKILL
  # (SIGTERM, not SIGINT: background jobs of a non-interactive shell ignore SIGINT)
  local pid=$1
  kill -TERM -- "-$pid" 2>/dev/null || return 0
  for _ in $(seq "$2"); do kill -0 -- "-$pid" 2>/dev/null || return 0; sleep 1; done
  kill -KILL -- "-$pid" 2>/dev/null || true
}
cleanup() {
  echo "[run] stopping background processes"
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

echo "[run] output: $OUT"
echo "[run] launching Gazebo with landmarks.world"
start_bg sim ros2 launch prob_rob_labs turtlebot3_among_landmarks_launch.py
wait_topic /tb3/ground_truth/pose 120
wait_topic /vision_red/corners 120
sleep 5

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
