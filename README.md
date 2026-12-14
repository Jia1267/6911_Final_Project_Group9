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
| `results/gazebo/run_odom_3laps/` | 3 laps, driver on odometry, online Graph-SLAM (`live_final.png`). |
| `results/gazebo/run_20261213_172156/` | 3 laps, driver on ground truth, screen recording `gazebo.mp4`. |
| `results/gazebo/run_20261213_175952/`, `run_2laps/`, `run_verify/`, `run_final_check/`, `run_grading_check/` | Five 2-lap repeat runs (driver on ground truth); `run_20261213_175952` has the screen recording `gazebo_recording.webm`. |
| | Raw bags (`*.mcap`) are not in the repository; `run.npz` holds everything the solver needs. |

## Results (7 Gazebo runs)

Full table: [`results/gazebo/runs_summary.md`](results/gazebo/runs_summary.md); figure:
`results/gazebo/repeatability.png` (regenerate with `python summarize_runs.py`).

| | red | green | yellow | magenta | trajectory RMSE |
|---|---|---|---|---|---|
| odometry only (all runs) | 0.6–1.3 m | 0.8–1.7 m | 1.6–2.3 m | 1.7–2.5 m | 0.81–1.25 m |
| Graph-SLAM, 2 laps (5 runs, mean ± std) | 2.2 ± 0.6 cm | 2.9 ± 1.2 cm | 9.7 ± 4.5 cm | 9.1 ± 4.0 cm | 4.8 ± 1.8 cm |
| Graph-SLAM, 3 laps, driver on ground truth | 1.5 cm | 0.1 cm | 1.9 cm | 1.5 cm | 1.3 cm |
| Graph-SLAM, 3 laps, driver on odometry (batch / online) | 2.5 / 2.4 cm | 3.8 / 3.4 cm | 8.5 / 4.8 cm | 6.0 / 2.5 cm | 4.9 cm |

- The right pair (red, green) is seen early, before odometry has drifted, and is
  stable at 1–4 cm. The left pair is about 11 m from the start, is first seen
  after half a lap, and is tied to the rest of the map only through the long
  straight legs, so it varies most between runs (1.5–16 cm).
- A third lap lowers the left pair's error in both 3-lap runs. Each revisit adds
  constraints; the error is not guaranteed to fall monotonically, and in the
  iteration plots it can rise for one or two LM steps while the cost falls.
- With the driver on odometry the true path rotates away from the planned
  rectangle by up to 2.4 m; Graph-SLAM still follows it to within 5 cm RMSE.

## Running in the lab environment (WSL Ubuntu 24.04, ROS 2 Jazzy, `~/ros2_ws` with `prob_rob_labs`)

Nothing needs building. The scripts run with `python3`, like Lab 5. They use
`prob_rob_msgs`, the `prob_rob_labs` world and vision launch, and `rosbag2_py`,
all of which are already in the lab workspace.

### One command, end to end

```bash
cd "/mnt/f/F/School/Columbia/Fall26/Topics/Final Project/ros"
bash run_gazebo_experiment.sh 2            # 2 laps ≈ 20 min; output in results/gazebo/run_<time>
```

If the workspace is not at `~/ros2_ws`, set `ROS2_WS=/path/to/ws` first.
A Gazebo window opens. The script stops everything it started when it finishes.

### In Docker, with a screen recording

On a Linux desktop without Gazebo installed:

```bash
ROS2_WS=/path/to/ros2_ws bash ros/run_gazebo_recorded.sh 3   # ROS2_WS defaults to ~/ros2_ws
```

### Step by step (four terminals)

Run this setup in every terminal:

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
export TURTLEBOT3_MODEL=waffle_pi
cd "/mnt/f/F/School/Columbia/Fall26/Topics/Final Project/ros"
```

Then start each part in its own terminal:

```bash
# 1  world + robot + colour vision (same launch as Lab 5/6)
ros2 launch prob_rob_labs turtlebot3_among_landmarks_launch.py
# 2  landmark measurements
python3 landmark_observer.py --ros-args -p use_sim_time:=true
# 3  record
ros2 bag record -o ../results/gazebo/my_run/bag /odom /tb3/ground_truth/pose /tf_static \
  /landmark_red/measurement /landmark_green/measurement /landmark_yellow/measurement /landmark_magenta/measurement
# 4  drive (exits when done), then stop the bag with Ctrl-C
python3 loop_driver.py --ros-args -p laps:=2 -p use_sim_time:=true
# 5  optional: online Graph-SLAM window
python3 live_plot.py --ros-args -p use_sim_time:=true
```

After driving, extract the data and solve:

```bash
python3 extract_bag.py ../results/gazebo/my_run/bag --out ../results/gazebo/my_run/run.npz
python3 ../graph_slam.py --data ../results/gazebo/my_run/run.npz
```

### Without ROS (Windows or WSL)

```bash
python graph_slam.py            # simulated 3-loop run -> results/sim/
python graph_slam.py --data results/gazebo/run_20261213_172156/run.npz --out results/gazebo/run_20261213_172156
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
  grows with distance and rotation: σ_xy = a·d and σ_θ = b·|Δθ| + c·d. a, b and c
  are fitted against ground truth. In simulation the fit uses a separate run;
  in Gazebo it uses the run itself, like the Lab 4 odometry characterization.
- **Observation factors:** range and bearing from the robot base. Each camera
  measurement is first bias-corrected with the Lab 5 model, and that model's
  variance is used. Measurements outside its calibrated range
  (1.1–9.8 m, |bearing| ≤ 0.46 rad) are dropped. The measurement is then
  moved from the camera optical frame to `base_footprint` using `/tf_static`.
- **Data association:** given by color, so it is known.
- **Solver:** sparse Levenberg-Marquardt with an analytic Jacobian and wrapped
  angle residuals.
- **Online solver:** `live_plot.py` re-solves the growing graph every 2 s, starting
  from the previous solution carried forward along odometry (a few LM iterations,
  ≤ 0.2 s for ~1500 poses). It uses a fixed odometry noise model fitted on earlier
  runs. After the drive, `graph_slam.py` solves the recorded graph in batch.
- **Evaluation:** ground truth is used only for evaluation and, in the offline
  solve, for the odometry noise fit. The driver does not use it. The ground-truth stream sometimes pairs a stamp with the wrong pose
  (about 50 of 40,000 samples per run). `extract_bag.py` drops samples that imply
  more than 0.6 m/s, and the calibration rejects factors beyond 4σ.
- **Convergence figures:** landmark error is plotted against pose index, with a
  mark where each landmark is seen again after the robot has left it. Pose error
  is plotted against distance along the ground-truth path
  (`5_pose_error_vs_distance.png`). `6_first_circuit_vs_full.png` compares the
  first circuit with the full run. The iteration plot is the batch solver on the
  finished graph: its cost falls every iteration, and the landmark error can rise
  first.
