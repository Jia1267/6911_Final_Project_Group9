# Gazebo runs: Graph-SLAM landmark and trajectory error

Landmark error in cm, trajectory RMSE in m. "Odometry only" places every sighting with raw odometry and averages them. Online = the live solver in live_plot.py at the end of the run.

| run | laps | steering | red | green | yellow | magenta | trajectory RMSE (odometry → SLAM) | online r/g/y/m |
|---|---|---|---|---|---|---|---|---|
| run_latest_3laps | 3 | odometry | 2.0 | 2.1 | 4.7 | 2.8 | 1.23 → 0.022 | 0.8/3.1/10.0/8.1 |
| run_odom_3laps | 3 | odometry | 2.5 | 3.9 | 8.9 | 6.3 | 1.25 → 0.051 | 2.4/3.4/4.8/2.5 |
| run_odom_3laps_b | 3 | odometry | 2.4 | 2.3 | 6.1 | 5.9 | 1.24 → 0.032 | 3.2/4.9/13.8/12.3 |
| run_odom_3laps_c | 3 | odometry | 0.6 | 5.3 | 6.0 | 3.6 | 1.26 → 0.042 | 3.1/5.4/9.0/6.5 |

## Mean ± std per group

| group | runs | red | green | yellow | magenta | odometry-only landmarks (m) | SLAM trajectory RMSE (m) |
|---|---|---|---|---|---|---|---|
| 3 laps, steer on odometry | 4 | 1.9 ± 0.8 | 3.4 ± 1.3 | 6.4 ± 1.5 | 4.7 ± 1.5 | 1.28–2.48 | 0.037 ± 0.011 |
