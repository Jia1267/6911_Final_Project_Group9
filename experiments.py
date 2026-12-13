#!/usr/bin/env python3
"""Simulation sweeps for the report (no ROS needed).

  A. odometry noise x{0.5, 1, 2, 4}, 3 loops
  B. number of loops 1, 2, 3, 4 (revisits), nominal noise
Each setting is repeated over several seeds; mean ± std is reported.
Writes results/experiments/{table.csv, noise_sweep.png, loops_sweep.png}.
"""

import csv
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

from graph_slam import GT_LM, HERE, first_sighting, odom_average, rmse, simulate, solve

SEEDS = range(5)


def trial(loops, scale, seed):
    data = simulate(loops, rng=np.random.default_rng(seed), odom_scale=scale)
    poses, lm, _ = solve(data)
    naive = odom_average(data['odom'], data['obs'])
    first, _ = first_sighting(data['odom'], data['obs'])
    err = lambda P: float(np.mean(np.linalg.norm(P - GT_LM, axis=1)))
    return dict(lm_slam=err(lm), lm_odom=err(naive), lm_first=err(first),
                traj_slam=rmse(poses, data['gt']), traj_odom=rmse(data['odom'], data['gt']),
                obs=len(data['obs']))


def sweep(name, settings):
    rows = []
    for loops, scale in settings:
        rs = [trial(loops, scale, s) for s in SEEDS]
        row = dict(sweep=name, loops=loops, odom_noise_scale=scale)
        for k in rs[0]:
            v = np.array([r[k] for r in rs])
            row[k + '_mean'], row[k + '_std'] = float(v.mean()), float(v.std())
        rows.append(row)
        print(f'{name}: loops={loops} noise x{scale}: landmark err '
              f'{row["lm_slam_mean"]:.3f}±{row["lm_slam_std"]:.3f} m (odom-only {row["lm_odom_mean"]:.2f}), '
              f'traj RMSE {row["traj_slam_mean"]:.3f} m (odom {row["traj_odom_mean"]:.2f})')
    return rows


def plot(rows, xkey, xlabel, path, title):
    x = [r[xkey] for r in rows]
    fig, ax = plt.subplots(figsize=(6.5, 4))
    for key, lab, c in (('lm_odom', 'landmarks: raw odometry average', 'tab:orange'),
                        ('lm_slam', 'landmarks: Graph-SLAM', 'tab:blue'),
                        ('traj_odom', 'trajectory RMSE: raw odometry', 'tab:red'),
                        ('traj_slam', 'trajectory RMSE: Graph-SLAM', 'tab:green')):
        ax.errorbar(x, [r[key + '_mean'] for r in rows], yerr=[r[key + '_std'] for r in rows],
                    fmt='o-' if 'lm' in key else 's--', color=c, capsize=3, label=lab)
    ax.set(xlabel=xlabel, ylabel='error (m)', yscale='log', title=title)
    ax.set_xticks(x)
    ax.grid(True, which='both', alpha=0.3); ax.legend(fontsize=8)
    fig.tight_layout(); fig.savefig(path, dpi=150, bbox_inches='tight'); plt.close(fig)


def main():
    out = HERE / 'results' / 'experiments'
    out.mkdir(parents=True, exist_ok=True)
    a = sweep('noise', [(3, s) for s in (0.5, 1, 2, 4)])
    b = sweep('loops', [(n, 1) for n in (1, 2, 3, 4)])
    with open(out / 'table.csv', 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(a[0]))
        w.writeheader(); w.writerows(a + b)
    plot(a, 'odom_noise_scale', 'odometry noise scale (× nominal)', out / 'noise_sweep.png',
         f'Effect of odometry noise (3 loops, {len(SEEDS)} seeds)')
    plot(b, 'loops', 'loops driven', out / 'loops_sweep.png',
         f'Effect of revisiting landmarks (nominal noise, {len(SEEDS)} seeds)')
    print(f'written to {out}')


if __name__ == '__main__':
    main()
