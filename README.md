# Graph-SLAM for Convergent Localization of Four Landmarks

A TurtleBot3 (waffle_pi) loops among the four corner landmarks of the course's
`landmarks.world`. Wheel odometry plus camera range-bearing measurements
(the Lab 5 pipeline) build a factor graph. A sparse Levenberg-Marquardt solver
then jointly estimates the trajectory and the four landmark positions.

## Folder layout

| Path | What it is |
|---|---|
| `graph_slam.py` | Factor graph, optimizer, metrics and the six figures. Pure Python (numpy, scipy, matplotlib). Runs on simulated data, or on `run.npz` extracted from a Gazebo bag. |
| `experiments.py` | Simulation sweeps (odometry noise, number of loops) for the report. |
| `summarize_runs.py` | Repeatability over all Gazebo runs → `results/gazebo/runs_summary.md`, `runs_table.csv`, `repeatability.png`. |
| `ros/landmark_observer.py` | ROS 2 node. Turns `/vision_<color>/corners` into `/landmark_<color>/measurement` for red, green, yellow and magenta, using the Lab 5 geometry. |
| `ros/live_plot.py` | ROS 2 node. **Online Graph-SLAM** while driving: builds the same factor graph from the live topics, re-solves it every 2 s from the previous solution, and shows ground truth, raw odometry, the Graph-SLAM path and landmarks, and the current pose error of both. Uses no ground truth except for drawing the errors. Saves the last frame to `live_final.png`. |
| `ros/loop_driver.py` | ROS 2 node. Drives the rectangle loop and spins a full turn at each corner. Steers on wheel odometry anchored at the spawn pose, so the true path drifts away from the planned rectangle. |
| `ros/extract_bag.py` | Bag → `run.npz`: pose nodes, odometry, bias-corrected observations in the base frame, and ground truth for evaluation. |
| `ros/run_gazebo_experiment.sh` | Runs everything end to end: Gazebo, observer, bag, driver, extraction, Graph-SLAM. Also opens the live plot. `RECORD_VIDEO=1` records the live plot window to `live_plot.mp4`. |
| `ros/run_gazebo_recorded.sh`, `ros/Dockerfile.gazebo` | The same experiment in a Docker image, for a machine without Gazebo, with screen recording on. |
| `ros/vision_geometry.py`, `ros/variance_model.json` | Copied from Lab 5: silhouette → distance/bearing, and the fitted measurement bias and variance. |
| `results/sim/` | Simulation run (figures, `landmark_results.csv`, `summary.json`). |
| `results/experiments/` | Sweep table and plots. |
| `results/gazebo/run_odom_3laps/`, `run_latest_3laps/`, `run_odom_3laps_b/`, `run_odom_3laps_c/` | The four evaluation runs: 3 laps each, driver on odometry, offline solve (figures, `summary.json`) and online Graph-SLAM (`live_final.png`). Summarized in `results/gazebo/runs_summary.md`. |
| `results/gazebo/run_video_3laps/` | 3 laps, driver on odometry, recorded for `Recording.mp4`. Only the online result (`live_final.png`, `live_plot.log`) and the logs; its bag was not recorded, so there is no offline solve. |
| `results/calibration/` | `run.npz` of the six earlier runs (driven on ground truth) used only to calibrate the odometry noise model: `python graph_slam.py --calibrate results/calibration/*/run.npz`. |
| `Recording.mp4` | Screen recording of `run_video_3laps` (Gazebo and the live Graph-SLAM window), 6× speed. |
| | Raw bags (`*.mcap`) are not in the repository; `run.npz` holds everything the solver needs. |

## Running in the lab environment (WSL Ubuntu 24.04, ROS 2 Jazzy, `~/ros2_ws` with `prob_rob_labs`)

Nothing needs building. The scripts run with `python3`, like Lab 5. They use
`prob_rob_msgs`, the `prob_rob_labs` world and vision launch, and `rosbag2_py`,
all of which are already in the lab workspace. The solver and the live window
also need SciPy, Matplotlib and Tk:

```bash
sudo apt install python3-numpy python3-scipy python3-matplotlib python3-tk
```

### One command, end to end

```bash
cd <this repository>/ros
bash run_gazebo_experiment.sh 3            # 3 laps ≈ 25 min, 2 laps ≈ 17 min; output in results/gazebo/run_<time>
```

If the workspace is not at `~/ros2_ws`, set `ROS2_WS=/path/to/ws` first.
A Gazebo window and the live Graph-SLAM window open. The script stops everything
it started when it finishes. A second argument sets the output folder; it must
not contain a `bag/` folder from an earlier run.

### In Docker, with a screen recording

On a Linux desktop without Gazebo installed:

```bash
ROS2_WS=/path/to/ros2_ws bash ros/run_gazebo_recorded.sh 3   # ROS2_WS defaults to ~/ros2_ws
```

### Step by step (five terminals)

Run this setup in every terminal:

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
export TURTLEBOT3_MODEL=waffle_pi
cd <this repository>/ros
```

Then start each part in its own terminal:

```bash
# 1  world + robot + colour vision (same launch as Lab 5/6)
ros2 launch prob_rob_labs turtlebot3_among_landmarks_launch.py
# 2  landmark measurements
python3 landmark_observer.py --ros-args -p use_sim_time:=true
# 3  optional: online Graph-SLAM window (start it before driving)
python3 live_plot.py --ros-args -p use_sim_time:=true
# 4  record
ros2 bag record -o ../results/gazebo/my_run/bag /odom /tb3/ground_truth/pose /tf_static \
  /landmark_red/measurement /landmark_green/measurement /landmark_yellow/measurement /landmark_magenta/measurement
# 5  drive (exits when done), then stop the bag and the live window with Ctrl-C
python3 loop_driver.py --ros-args -p laps:=3 -p use_sim_time:=true
```

After driving, extract the data and solve:

```bash
python3 extract_bag.py ../results/gazebo/my_run/bag --out ../results/gazebo/my_run/run.npz
python3 ../graph_slam.py --data ../results/gazebo/my_run/run.npz
```

### Without ROS (Windows or WSL)

```bash
python graph_slam.py            # simulated 3-loop run -> results/sim/
python graph_slam.py --data results/gazebo/run_odom_3laps_b/run.npz   # re-solve one Gazebo run
python graph_slam.py --calibrate results/calibration/*/run.npz         # odometry noise calibration
python experiments.py           # sweeps -> results/experiments/
python summarize_runs.py        # repeatability table over results/gazebo/*
```

## Method in brief

- **Nodes:** one SE(2) pose every 0.25 m or 10° of odometry, plus one at the
  image time of each kept landmark sighting (at most one per landmark every
  0.5 s). The four landmarks are 2D point nodes.
- **Prior:** the first pose is fixed at the known spawn pose. This removes the
  gauge freedom.
- **Odometry factors:** the relative pose between consecutive nodes. The noise
  grows with distance and rotation: σ_xy = a·d + 0.002 and σ_θ = b·|Δθ| + c·d + 0.002.
  a, b and c are calibrated against ground truth on separate runs, like the Lab 4
  odometry characterization, and then held fixed. In simulation the fit uses a
  separate simulated run. In Gazebo one fixed set (`GAZEBO_ODOM_NOISE` in
  `graph_slam.py`: a = 0.0058, b = 0.0060, c = 0.0022, the mean fit of the six
  calibration runs in `results/calibration/`) is used for every solve, online and
  offline. The four evaluation runs are not part of the calibration.
- **Observation factors:** range and bearing from the robot base. Each camera
  measurement is first bias-corrected with the Lab 5 model, and that model's
  variance is used. Measurements outside its calibrated range
  (1.1–9.8 m, |bearing| ≤ 0.46 rad) are dropped. The measurement is then
  moved from the camera optical frame to `base_footprint` using `/tf_static`.
- **Data association:** given by color, so it is known.
- **Solver:** sparse Levenberg-Marquardt with an analytic Jacobian and wrapped
  angle residuals.
- **Online solver:** `live_plot.py` re-solves the growing graph every 2 s, starting
  from the previous solution carried forward along odometry (at most 20 LM
  iterations, about 0.3 s for ~1500 poses). After the drive, `graph_slam.py`
  solves the recorded graph in batch.
- **Evaluation:** ground truth is used only for evaluation. Neither the driver nor
  the solvers use it. The ground-truth stream sometimes pairs a stamp with the
  wrong pose (about 50 of 40,000 samples per run). `extract_bag.py` drops samples
  that imply more than 0.6 m/s, and the noise calibration rejects factors beyond 4σ.
- **Convergence figures:** landmark error is plotted against pose index, with a
  mark where each landmark is seen again after the robot has left it. Pose error
  is plotted against distance along the ground-truth path
  (`5_pose_error_vs_distance.png`). `6_first_circuit_vs_full.png` compares the
  first circuit with the full run. The iteration plot is the batch solver on the
  finished graph.
