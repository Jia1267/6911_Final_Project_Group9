#!/usr/bin/env python3
"""Repeatability across Gazebo runs.

    python summarize_runs.py [results/gazebo]

Reads every <run>/summary.json (written by graph_slam.py) and the first line of
<run>/driver.log (laps, and whether the driver steered on ground truth or on
odometry). Writes, in the results folder:
  runs_table.csv      one row per run
  runs_summary.md     the same table plus mean ± std per group of runs
  repeatability.png   landmark error of every run, odometry-only vs Graph-SLAM
"""

import csv
import json
import re
import sys
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

from graph_slam import COLORS, NAMES

ROOT = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(__file__).resolve().parent / 'results' / 'gazebo'


def run_info(d):
    s = json.loads((d / 'summary.json').read_text(encoding='utf-8'))
    head = (d / 'driver.log').read_text(encoding='utf-8').splitlines()[0] if (d / 'driver.log').exists() else ''
    m = re.search(r'(\d+) laps', head)
    online = None
    log = d / 'live_plot.log'
    if log.exists():
        m2 = re.findall(r'landmark error \(cm\) (.*?);', log.read_text(encoding='utf-8'))
        if m2:
            online = {k: float(v) / 100 for k, v in (p.split('=') for p in m2[-1].split(', '))}
    return dict(run=d.name, laps=int(m.group(1)) if m else None,
                steer='odometry' if 'odometry' in head else 'ground truth',
                poses=s['poses'], obs=s['observations'],
                odom_rmse=s['odom_rmse'], slam_rmse=s['slam_rmse'],
                slam={n: s['landmarks'][n]['err_slam'] for n in NAMES},
                odom={n: s['landmarks'][n]['err_odom_avg'] for n in NAMES},
                lap1={n: s['landmarks'][n].get('err_slam_first_circuit') for n in NAMES},
                online=online)


def pm(mean, std, n, fmt):
    return fmt(mean) if n < 2 else f'{fmt(mean)} ± {fmt(std)}'


def main():
    runs = sorted((run_info(d) for d in ROOT.iterdir() if (d / 'summary.json').exists()),
                  key=lambda r: (r['steer'], r['laps'] or 0, r['run']))
    if not runs:
        sys.exit(f'no summary.json under {ROOT}')

    with open(ROOT / 'runs_table.csv', 'w', newline='', encoding='utf-8') as f:
        w = csv.writer(f)
        w.writerow(['run', 'laps', 'steering', 'poses', 'observations', 'odom_rmse_m', 'slam_rmse_m']
                   + [f'{n}_slam_m' for n in NAMES] + [f'{n}_odom_avg_m' for n in NAMES]
                   + [f'{n}_online_m' for n in NAMES])
        for r in runs:
            w.writerow([r['run'], r['laps'], r['steer'], r['poses'], r['obs'],
                        f"{r['odom_rmse']:.4f}", f"{r['slam_rmse']:.4f}"]
                       + [f"{r['slam'][n]:.4f}" for n in NAMES] + [f"{r['odom'][n]:.4f}" for n in NAMES]
                       + [f"{r['online'][n]:.4f}" if r['online'] else '' for n in NAMES])

    cm = lambda v: f'{100 * v:.1f}'  # noqa: E731
    lines = ['# Gazebo runs: Graph-SLAM landmark and trajectory error', '',
             'Landmark error in cm, trajectory RMSE in m. "Odometry only" places every sighting with raw '
             'odometry and averages them. Online = the live solver in live_plot.py at the end of the run.', '',
             '| run | laps | steering | ' + ' | '.join(NAMES) + ' | trajectory RMSE (odometry → SLAM) | online ' +
             '/'.join(n[0] for n in NAMES) + ' |',
             '|---|---|---|' + '---|' * len(NAMES) + '---|---|']
    for r in runs:
        online = '/'.join(cm(r['online'][n]) for n in NAMES) if r['online'] else '—'
        lines.append(f"| {r['run']} | {r['laps']} | {r['steer']} | "
                     + ' | '.join(cm(r['slam'][n]) for n in NAMES)
                     + f" | {r['odom_rmse']:.2f} → {r['slam_rmse']:.3f} | {online} |")
    lines += ['', '## Mean ± std per group', '',
              '| group | runs | ' + ' | '.join(NAMES) + ' | odometry-only landmarks (m) | SLAM trajectory RMSE (m) |',
              '|---|---|' + '---|' * len(NAMES) + '---|---|']
    groups = {}
    for r in runs:
        groups.setdefault((r['laps'], r['steer']), []).append(r)
    if len(groups) > 1:
        groups[('all', 'all')] = runs
    for (laps, steer), rs in groups.items():
        e = np.array([[r['slam'][n] for n in NAMES] for r in rs])
        o = np.array([[r['odom'][n] for n in NAMES] for r in rs])
        t = np.array([r['slam_rmse'] for r in rs])
        name = 'all runs' if laps == 'all' else f'{laps} laps, steer on {steer}'
        lines.append(f'| {name} | {len(rs)} | '
                     + ' | '.join(pm(m, s, len(rs), cm) for m, s in zip(e.mean(0), e.std(0)))
                     + f' | {o.min():.2f}–{o.max():.2f} | {pm(t.mean(), t.std(), len(rs), lambda v: f"{v:.3f}")} |')
    (ROOT / 'runs_summary.md').write_text('\n'.join(lines) + '\n', encoding='utf-8')
    print('\n'.join(lines))

    fig, ax = plt.subplots(figsize=(8, 4.4))
    for li, n in enumerate(NAMES):
        for j, r in enumerate(runs):
            dx = (j - (len(runs) - 1) / 2) * 0.06
            mk = 'o' if r['laps'] == 2 else 's' if r['laps'] == 3 else '^'
            ax.plot(li + dx - 0.2, r['odom'][n], mk, color='0.6', mfc='none', ms=6)
            ax.plot(li + dx + 0.2, r['slam'][n], mk, color=COLORS[n], ms=6)
    for laps, mk in ((2, 'o'), (3, 's')):
        if any(r['laps'] == laps for r in runs):
            ax.plot([], [], mk, color='0.3', label=f'{laps} laps')
    ax.plot([], [], 'o', color='0.6', mfc='none', label='odometry only (left)')
    ax.plot([], [], 'o', color='0.3', label='Graph-SLAM (right)')
    ax.set_xticks(range(len(NAMES)), NAMES)
    ax.set(yscale='log', ylabel='landmark position error (m)',
           title=f'Landmark error in {len(runs)} Gazebo runs')
    ax.grid(True, which='both', axis='y', alpha=0.3)
    ax.legend(fontsize=8, loc='upper left', bbox_to_anchor=(1.01, 1))
    fig.tight_layout()
    fig.savefig(ROOT / 'repeatability.png', dpi=150, bbox_inches='tight')
    print(f'wrote {ROOT / "runs_table.csv"}, runs_summary.md, repeatability.png')


if __name__ == '__main__':
    main()
