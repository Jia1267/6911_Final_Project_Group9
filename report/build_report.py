#!/usr/bin/env python3
"""Build report/Final_Report.docx from the results folders.

    python build_report.py [--gazebo ../results/gazebo/run_2laps]
"""

import argparse
import csv
import json
from pathlib import Path

from docx import Document
from docx.enum.text import WD_ALIGN_PARAGRAPH
from docx.shared import Inches, Pt

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
NAMES = ['red', 'green', 'yellow', 'magenta']
GT = {'red': (8.5, -5.0), 'green': (8.5, 5.0), 'yellow': (-11.5, 5.0), 'magenta': (-11.5, -5.0)}


def table(doc, header, rows):
    t = doc.add_table(rows=1, cols=len(header))
    t.style = 'Light Grid Accent 1'
    for c, h in zip(t.rows[0].cells, header):
        c.text = h
    for r in rows:
        for c, v in zip(t.add_row().cells, r):
            c.text = str(v)
    doc.add_paragraph()


def figure(doc, path, caption, width=6.3):
    doc.add_picture(str(path), width=Inches(width))
    doc.paragraphs[-1].alignment = WD_ALIGN_PARAGRAPH.CENTER
    p = doc.add_paragraph(caption)
    p.alignment = WD_ALIGN_PARAGRAPH.CENTER
    p.runs[0].italic = True
    p.runs[0].font.size = Pt(9)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--gazebo', default=str(ROOT / 'results' / 'gazebo' / 'run_2laps'))
    ap.add_argument('--repeat', nargs='*', default=[str(ROOT / 'results' / 'gazebo' / r)
                                                    for r in ('run_verify', 'run_final_check')],
                    help='further independent Gazebo runs, reported as a repeatability check')
    args = ap.parse_args()
    gz = Path(args.gazebo)
    S = json.loads((gz / 'summary.json').read_text(encoding='utf-8'))
    sim = json.loads((ROOT / 'results' / 'sim' / 'summary.json').read_text(encoding='utf-8'))
    exp = list(csv.DictReader(open(ROOT / 'results' / 'experiments' / 'table.csv', encoding='utf-8')))
    extract = (gz / 'extract.log').read_text(encoding='utf-8').strip().splitlines()
    meas_line = next((l for l in extract if l.startswith('measurement error')), '')
    kept_line = next((l for l in extract if 'observations kept' in l), '')
    lm = S['landmarks']
    on = S['odom_noise']

    doc = Document()
    doc.styles['Normal'].font.name = 'Calibri'
    doc.styles['Normal'].font.size = Pt(11)
    doc.add_heading('Graph-SLAM Implementation for Convergent Localization of Four Landmarks', 0)
    doc.add_paragraph('Final project report · TurtleBot3 (waffle_pi), ROS 2 Jazzy, Gazebo · Author: ________')

    doc.add_heading('Abstract', 1)
    errs = [lm[n]['err_slam'] for n in NAMES]
    doc.add_paragraph(
        f'A TurtleBot3 drove two loops among four colored, stationary landmarks in Gazebo. '
        f'It recorded wheel odometry and camera range-bearing measurements. A factor graph of '
        f'{S["poses"]} robot poses and 4 landmarks, with {S["poses"] - 1} odometry factors and '
        f'{S["observations"]} range-bearing factors, was solved by sparse Levenberg-Marquardt. '
        f'Estimated landmark positions are {min(errs) * 100:.1f}–{max(errs) * 100:.1f} cm from ground truth, '
        f'compared with {min(lm[n]["err_odom_avg"] for n in NAMES):.2f}–'
        f'{max(lm[n]["err_odom_avg"] for n in NAMES):.2f} m when the same measurements are placed with '
        f'raw odometry. Trajectory RMSE falls from {S["odom_rmse"]:.2f} m (odometry) to '
        f'{S["slam_rmse"] * 100:.1f} cm. Ground truth is used only for evaluation and for '
        f'calibrating the odometry noise model.')

    doc.add_heading('1  Objective', 1)
    doc.add_paragraph(
        'The goal is to estimate the positions of four identifiable landmarks from noisy odometry '
        'and noisy observations. When the robot revisits landmarks, the additional constraints '
        'should jointly refine the trajectory and the map. The questions are how accurate the final '
        'estimates are, and how the error behaves as observations accumulate and as the optimizer iterates.')

    doc.add_heading('2  System design', 1)
    doc.add_heading('2.1  Simulation environment', 2)
    doc.add_paragraph(
        'The world is the course\'s landmarks.world (prob_rob_labs). Four 0.5 m-tall colored cylinders '
        'stand at red (8.5, −5), green (8.5, 5), yellow (−11.5, 5) and magenta (−11.5, −5) m; the cyan '
        'cylinder at the origin is not used. The robot spawns at (−1.5, 0) with the course\'s noisy '
        'dynamics: wheel slip 0.06, sensor noise ×2 and command noise 0.005. loop_driver.py drives a '
        '13 m × 5 m rectangle with corners (5, ±2.5) and (−8, ±2.5) at 0.2 m/s. The camera only '
        'detects landmarks within about ±0.45 rad of its axis, so the robot spins a full turn at every '
        'corner. The driver steers on the Gazebo pose, which is allowed in simulation only; '
        'the estimator never receives that pose.')
    doc.add_heading('2.2  Sensing', 2)
    doc.add_paragraph(
        'Odometry: /odom from the differential-drive plugin. '
        'Observations: landmark_observer.py reuses the Lab 5 pipeline for all four colors. The '
        'color-filtered corner features give the cylinder\'s pixel height and symmetry axis. '
        'Distance = h·f_y /(pixel height·cos θ) and bearing θ = atan((c_x − u)/f_x). Incomplete '
        'silhouettes are rejected. Data association is known from the color.')
    doc.add_paragraph(
        'Each measurement is bias-corrected and weighted with the Lab 5 empirical noise model '
        '(binned by distance and |bearing|). Measurements outside the model\'s calibrated range '
        '(1.1–9.8 m, |bearing| ≤ 0.46 rad) are discarded rather than extrapolated. The corrected camera '
        f'measurement is moved to base_footprint with the static camera transform from /tf_static. '
        f'In the Gazebo run: {kept_line}. Compared with ground truth, the corrected measurements have '
        f'{meas_line.split(": ", 1)[1] if meas_line else "n/a"} (mean ± std).')
    doc.add_heading('2.3  Data recording', 2)
    doc.add_paragraph(
        'ros2 bag records /odom, /tb3/ground_truth/pose, /tf_static and the four '
        '/landmark_<color>/measurement topics, so every run can be replayed offline. extract_bag.py '
        'converts a bag into the factor-graph input (run.npz).')

    doc.add_heading('3  Graph-SLAM formulation', 1)
    doc.add_paragraph('State: x = (x₀ … x_{N−1}, l₁ … l₄), with poses x_i = (x, y, θ) ∈ SE(2) and landmarks l_j ∈ ℝ².')
    for s in (
        'Pose nodes: a new pose every 0.25 m or 10° of odometry motion, and also one at the image '
        'time of each kept sighting (at most one per landmark every 0.5 s). Each observation therefore '
        'belongs to the pose at the instant the image was taken. Initial values come from odometry.',
        'Prior: x₀ is fixed to the known spawn pose (σ = 1 mm / 1 mrad). This removes the gauge freedom.',
        'Odometry factor: e = (x_i ⊖ x_{i+1}) − z_odo, with the angle wrapped. The noise model is '
        'σ_xy = a·d and σ_θ = b·|Δθ| + c·d, plus 2 mm / 2 mrad floors. a, b and c are fitted to per-factor '
        'odometry errors against ground truth, as in the Lab 4 odometry characterization. '
        f'For this run: a = {on["trans_frac"]:.4f}, b = {on["rot_frac"]:.4f}, c = {on["rot_per_m"]:.4f}.',
        'Observation factor: e = (‖l_j − p_i‖ − r, wrap(atan2(l_j − p_i) − θ_i − β)), weighted by the '
        'Lab 5 variances. Landmarks are initialized from their first sighting.',
        'Solver: minimize ½Σ‖e‖²_Σ with Levenberg-Marquardt. The Jacobian is analytic and sparse; '
        'each step solves (JᵀJ + λ diag JᵀJ) δ = −Jᵀe with a sparse direct solver. λ adapts by ×10 / ÷10. '
        'Iteration stops when the relative cost decrease is below 1e-9. The implementation is '
        'graph_slam.py, about 400 lines, numpy and scipy only.'):
        doc.add_paragraph(s, style='List Bullet')

    doc.add_heading('4  Results in Gazebo', 1)
    doc.add_paragraph(
        f'Two loops gave {S["poses"]} pose nodes and {S["observations"]} observations. The final batch '
        f'solve converged in {S["iterations"]} iterations, with the cost falling from {S["cost0"]:.3g} to {S["cost"]:.3g}.')
    table(doc, ['Landmark', 'Ground truth (m)', 'Estimate (m)', 'Observations',
                'First sighting', 'Odometry average', 'Graph-SLAM'],
          [[n, f'({GT[n][0]}, {GT[n][1]})', f'({lm[n]["est"][0]:.3f}, {lm[n]["est"][1]:.3f})', lm[n]['obs'],
            f'{lm[n]["err_first"]:.3f}', f'{lm[n]["err_odom_avg"]:.3f}', f'{lm[n]["err_slam"]:.3f}']
           for n in NAMES])
    doc.add_paragraph(
        'The last three columns are Euclidean landmark errors in m. "First sighting" places the landmark '
        'from its first observation and the odometry pose at that moment. "Odometry average" averages '
        'all sightings placed with raw odometry, i.e. mapping without SLAM. '
        f'Trajectory RMSE: odometry {S["odom_rmse"]:.3f} m, Graph-SLAM {S["slam_rmse"]:.3f} m.')
    figure(doc, gz / '3_trajectory.png',
           'Figure 1. Ground truth, raw odometry and the Graph-SLAM trajectory; landmark ground truth (□), '
           'odometry-only estimates (×) and Graph-SLAM estimates (★).')
    figure(doc, gz / '1_convergence_vs_observations.png',
           'Figure 2. Landmark error against the number of observations of that landmark. The graph is '
           're-solved every 40 poses, warm-started from the previous solution.', 5.5)
    figure(doc, gz / '2_convergence_vs_iterations.png',
           'Figure 3. Final batch solve from the raw-odometry initial guess: landmark error and total '
           'weighted cost at each Levenberg-Marquardt iteration.')
    figure(doc, gz / '4_factor_graph.png',
           'Figure 4. Optimized factor graph: pose nodes, the odometry chain, and a subsample of the '
           'range-bearing factors.')

    runs = [S] + [json.loads((Path(r) / 'summary.json').read_text(encoding='utf-8'))
                  for r in args.repeat if (Path(r) / 'summary.json').exists()]
    if len(runs) > 1:
        doc.add_heading('4.1  Repeatability', 2)
        doc.add_paragraph(
            f'The same script was run {len(runs)} times; the simulator noise differs from run to run. '
            'The table gives Graph-SLAM landmark errors and trajectory RMSE in m, and the fitted '
            'odometry noise parameters for each run:')
        table(doc, ['Run'] + NAMES + ['Traj. RMSE SLAM', 'Traj. RMSE odom', 'a', 'b', 'c'],
              [[f'Run {i + 1}'] + [f'{X["landmarks"][n]["err_slam"]:.3f}' for n in NAMES] +
               [f'{X["slam_rmse"]:.3f}', f'{X["odom_rmse"]:.3f}'] +
               [f'{X["odom_noise"][k]:.4f}' for k in ('trans_frac', 'rot_frac', 'rot_per_m')]
               for i, X in enumerate(runs)])
        worst = max(X['landmarks'][n]['err_slam'] for X in runs for n in NAMES)
        doc.add_paragraph(
            f'Every landmark is within {worst * 100:.0f} cm in every run. The left pair (yellow, magenta) '
            'always has the larger error, which points to the geometry limit discussed in Section 6. '
            'The fitted odometry parameters agree across runs to within a few percent. So calibrating '
            'on one run and solving another would give practically the same noise model.')

    doc.add_heading('5  Simulation study', 1)
    doc.add_paragraph(
        'graph_slam.py also contains a unicycle simulation of the same world and route. It uses the same '
        'Lab 5 measurement model and a wheel-odometry error model with a systematic 0.5 % rotation-scale '
        'bias. The odometry noise model is calibrated on a separate simulated run. A nominal 3-loop run '
        f'reached a mean landmark error of '
        f'{sum(sim["landmarks"][n]["err_slam"] for n in NAMES) / 4:.3f} m and trajectory RMSE '
        f'{sim["slam_rmse"]:.3f} m, against {sim["odom_rmse"]:.2f} m for odometry. experiments.py repeats each '
        'setting over 5 seeds:')
    table(doc, ['Sweep', 'Loops', 'Odometry noise ×', 'Landmark error SLAM (m)', 'Landmark error odometry (m)',
                'Trajectory RMSE SLAM (m)', 'Trajectory RMSE odometry (m)'],
          [[r['sweep'], r['loops'], r['odom_noise_scale'],
            f'{float(r["lm_slam_mean"]):.3f} ± {float(r["lm_slam_std"]):.3f}',
            f'{float(r["lm_odom_mean"]):.2f}',
            f'{float(r["traj_slam_mean"]):.3f} ± {float(r["traj_slam_std"]):.3f}',
            f'{float(r["traj_odom_mean"]):.2f}'] for r in exp])
    figure(doc, ROOT / 'results' / 'experiments' / 'loops_sweep.png',
           'Figure 5. Effect of revisiting the landmarks (simulation, mean ± std over 5 seeds).', 5.2)
    figure(doc, ROOT / 'results' / 'experiments' / 'noise_sweep.png',
           'Figure 6. Effect of odometry noise (simulation, 3 loops).', 5.2)

    doc.add_heading('6  Discussion', 1)
    for s in (
        'Revisits matter. Without SLAM, odometry error grows with every loop, and so does the error of '
        'landmarks placed with odometry (Figure 5, orange). With Graph-SLAM, a second loop more than '
        'halves the landmark error and reduces its spread across seeds. Later loops add little because '
        'the measurement noise, not the odometry, then limits accuracy.',
        'Convergence is not monotonic, as the proposal anticipated. During Levenberg-Marquardt the '
        'weighted cost decreases at every accepted step, but individual landmark errors first grow and '
        'only then collapse (Figure 3). The early steps mostly rotate and stretch the odometry chain to '
        'satisfy the very precise bearings, and the landmarks move with it. Likewise, in Figure 2 a '
        'landmark\'s error can jump when an observation of a different landmark closes a loop and '
        'shifts the trajectory.',
        'Map geometry limits accuracy. Measurements are only usable up to 9.8 m, so no pose sees both '
        'the left pair (yellow, magenta) and the right pair (red, green). The two pairs are connected '
        'only through 13 m of odometry along the long edges. Every run leaves the left pair with the '
        'larger error: the robot reaches it only after a long edge, so its first estimate already '
        'carries the accumulated drift of the first loop.',
        'Systematic errors must be modeled. In a first processing of Run 1 that ignored the 7.6 cm '
        'camera offset, the range measurements had a −7.5 cm bias and the landmark errors were 2–12 cm. '
        'With the camera transform applied they fell to '
        f'{min(errs) * 100:.1f}–{max(errs) * 100:.1f} cm. Likewise, an odometry noise model five times too large in '
        'simulation stopped the error from improving with more loops; calibration fixed this.'):
        doc.add_paragraph(s, style='List Bullet')

    doc.add_heading('7  Limitations', 1)
    for s in (
        'The odometry noise parameters for each Gazebo run are fitted on that run. They agree across '
        'runs (Section 4.1), but strictly a separate calibration run should be used, as in the simulation study.',
        'The ground-truth pose stream occasionally pairs a timestamp with the wrong pose (40–60 of '
        'about 40,000 samples per run). extract_bag.py drops samples that imply a speed above 0.6 m/s, '
        'and the odometry calibration rejects factors beyond 4σ.',
        'The driver steers on ground truth, so the route is the same on every lap. With an '
        'odometry-steered robot the route itself would drift.',
        'Each landmark has a unique color, so data association is given. With identical landmarks, '
        'association would be the hard part.',
        'The Lab 5 measurement model covers only 1.1–9.8 m and |bearing| ≤ 0.46 rad. Sightings outside '
        'that range were discarded.'):
        doc.add_paragraph(s, style='List Bullet')

    doc.add_heading('8  Conclusion', 1)
    doc.add_paragraph(
        'Graph-SLAM with camera range-bearing factors and wheel-odometry factors recovered all four '
        f'landmarks to within {max(errs) * 100:.1f} cm and the trajectory to {S["slam_rmse"] * 100:.1f} cm RMSE in Gazebo. '
        'Odometry alone placed the landmarks up to '
        f'{max(lm[n]["err_odom_avg"] for n in NAMES):.1f} m off. Revisiting landmarks is what makes '
        'the estimate converge, and correctly calibrated noise models matter as much as the optimizer.')

    doc.add_heading('Appendix: reproducing the results', 1)
    for s in ('cd "Final Project/ros" && bash run_gazebo_experiment.sh 2    # Gazebo run, about 20 min',
              'python graph_slam.py                                          # simulation',
              'python experiments.py                                         # sweeps',
              'python report/build_report.py                                 # this report'):
        p = doc.add_paragraph(s)
        p.runs[0].font.name = 'Consolas'; p.runs[0].font.size = Pt(9)
    doc.add_paragraph('See README.md for the step-by-step version and the file layout.')

    out = HERE / 'Final_Report.docx'
    doc.save(out)
    print(f'wrote {out}')


if __name__ == '__main__':
    main()
