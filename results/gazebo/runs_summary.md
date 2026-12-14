# Gazebo runs: Graph-SLAM landmark and trajectory error

Landmark error in cm, trajectory RMSE in m. "Odometry only" places every sighting with raw odometry and averages them. Online = the live solver in live_plot.py at the end of the run.

| run | laps | steering | red | green | yellow | magenta | trajectory RMSE (odometry → SLAM) | online r/g/y/m |
|---|---|---|---|---|---|---|---|---|
| run_20261213_175952 | 2 | ground truth | 3.1 | 3.1 | 16.1 | 15.3 | 0.84 → 0.075 | — |
| run_2laps | 2 | ground truth | 1.4 | 1.9 | 3.6 | 3.7 | 0.81 → 0.025 | — |
| run_final_check | 2 | ground truth | 1.8 | 3.7 | 8.8 | 8.2 | 0.82 → 0.048 | — |
| run_grading_check | 2 | ground truth | 2.7 | 4.5 | 13.3 | 11.5 | 0.85 → 0.057 | — |
| run_verify | 2 | ground truth | 1.9 | 1.4 | 6.8 | 6.7 | 0.83 → 0.033 | — |
| run_20261213_172156 | 3 | ground truth | 1.5 | 0.1 | 1.9 | 1.5 | 1.20 → 0.013 | — |
| run_latest_3laps | 3 | odometry | 2.0 | 2.0 | 4.5 | 2.6 | 1.23 → 0.021 | 0.8/3.1/10.0/8.1 |
| run_odom_3laps | 3 | odometry | 2.5 | 3.8 | 8.5 | 6.0 | 1.25 → 0.049 | 2.4/3.4/4.8/2.5 |

## Mean ± std per group

| group | runs | red | green | yellow | magenta | odometry-only landmarks (m) | SLAM trajectory RMSE (m) |
|---|---|---|---|---|---|---|---|
| 2 laps, steer on ground truth | 5 | 2.2 ± 0.6 | 2.9 ± 1.2 | 9.7 ± 4.5 | 9.1 ± 4.0 | 0.60–1.85 | 0.048 ± 0.018 |
| 3 laps, steer on ground truth | 1 | 1.5 | 0.1 | 1.9 | 1.5 | 1.26–2.42 | 0.013 |
| 3 laps, steer on odometry | 2 | 2.2 ± 0.3 | 2.9 ± 0.9 | 6.5 ± 2.0 | 4.3 ± 1.7 | 1.28–2.46 | 0.035 ± 0.014 |
| all runs | 8 | 2.1 ± 0.6 | 2.6 ± 1.4 | 8.0 ± 4.6 | 6.9 ± 4.4 | 0.60–2.46 | 0.040 ± 0.019 |
