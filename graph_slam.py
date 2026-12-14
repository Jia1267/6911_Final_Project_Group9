#!/usr/bin/env python3
"""Graph-SLAM for the four corner landmarks of landmarks.world.

Two data sources, same optimizer and plots:
  python3 graph_slam.py                         # simulated run (no ROS needed)
  python3 graph_slam.py --data results/gazebo/run.npz   # from ros/extract_bag.py

Factor graph: SE(2) robot poses + 2D landmark positions, with
  * one prior on the first pose (the known spawn pose; fixes the gauge),
  * odometry factors between consecutive poses,
  * range-bearing factors from a pose to a landmark.
Solved with a hand-written sparse Levenberg-Marquardt (numpy + scipy only).
Measurement noise comes from the Lab 5 empirical model (variance_model.json).
"""

import argparse
import csv
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import scipy.sparse as sp
from scipy.sparse.linalg import spsolve

HERE = Path(__file__).resolve().parent
DEFAULT_MODEL = HERE / 'ros' / 'variance_model.json'

# landmarks.world; landmark_5 (cyan at the origin) is not part of this project.
NAMES = ['red', 'green', 'yellow', 'magenta']
GT_LM = np.array([(8.5, -5.0), (8.5, 5.0), (-11.5, 5.0), (-11.5, -5.0)])
COLORS = {'red': 'tab:red', 'green': 'tab:green', 'yellow': 'goldenrod', 'magenta': 'm'}
START = np.array([-1.5, 0.0, 0.0])            # spawn pose in the launch file
WAYPOINTS = [(5.0, -2.5), (5.0, 2.5), (-8.0, 2.5), (-8.0, -2.5)]

# Odometry factor noise model: std grows with distance and rotation travelled.
ODOM_NOISE = dict(trans_frac=0.05, rot_frac=0.05, rot_per_m=0.05, floor_xy=0.005, floor_th=0.005)
# Gazebo odometry, calibrated once on the six calibration runs (driven on ground
# truth): python3 graph_slam.py --calibrate results/calibration/*/run.npz
# (mean fit a=0.00579, b=0.00595, c=0.00221, rounded to two significant digits).
# Held fixed for every Gazebo solve, online and offline; the evaluation runs are
# not part of the calibration.
GAZEBO_ODOM_NOISE = dict(trans_frac=0.0058, rot_frac=0.0060, rot_per_m=0.0022,
                         floor_xy=0.002, floor_th=0.002)


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def between(a, b):
    """Pose b expressed in the frame of pose a."""
    c, s = math.cos(a[2]), math.sin(a[2])
    dx, dy = b[0] - a[0], b[1] - a[1]
    return np.array([c * dx + s * dy, -s * dx + c * dy, wrap(b[2] - a[2])])


def compose(a, d):
    c, s = math.cos(a[2]), math.sin(a[2])
    return np.array([a[0] + c * d[0] - s * d[1], a[1] + s * d[0] + c * d[1], wrap(a[2] + d[2])])


def calibrate_odom(odom, gt, floor=0.002):
    """Fit the odometry noise model to per-factor errors against ground truth.

    sigma_xy = a*dist, sigma_th = b*|dth| + c*dist, fitted on squared errors
    (the cross term is dropped so the fit stays a non-negative least squares).
    """
    from scipy.optimize import nnls
    d, th, exy, eth = [], [], [], []
    for i in range(len(odom) - 1):
        zo, zg = between(odom[i], odom[i + 1]), between(gt[i], gt[i + 1])
        d.append(math.hypot(zo[0], zo[1])); th.append(abs(zo[2]))
        exy.append((zo[0] - zg[0]) ** 2 + (zo[1] - zg[1]) ** 2); eth.append(wrap(zo[2] - zg[2]) ** 2)
    d, th, exy, eth = map(np.array, (d, th, exy, eth))
    ok = np.ones(len(d), bool)
    for _ in range(3):   # fit, drop factors beyond 4 sigma (ground-truth glitches), refit
        a = math.sqrt(exy[ok].sum() / max(2 * (d[ok] ** 2).sum(), 1e-12))
        (b2, c2), _ = nnls(np.column_stack([th[ok] ** 2, d[ok] ** 2]), eth[ok])
        sxy2 = 2 * (a * d + floor) ** 2
        sth2 = (math.sqrt(b2) * th + math.sqrt(c2) * d + floor) ** 2
        ok = (exy <= 16 * sxy2) & (eth <= 16 * sth2)
    return dict(trans_frac=a, rot_frac=math.sqrt(b2), rot_per_m=math.sqrt(c2),
                floor_xy=floor, floor_th=floor)


def odom_variance(rel, p=ODOM_NOISE):
    dist = math.hypot(rel[0], rel[1])
    sx = p['trans_frac'] * dist + p['floor_xy']
    sth = p['rot_frac'] * abs(rel[2]) + p['rot_per_m'] * dist + p['floor_th']
    return np.array([sx, sx, sth]) ** 2


# ---------------------------------------------------------------- noise model
class MeasurementModel:
    """Lab 5 binned camera model: mean error (bias) and variance per cell."""

    def __init__(self, path=DEFAULT_MODEL):
        m = json.loads(Path(path).read_text(encoding='utf-8'))
        self.bins = m['bins']
        self.dmin, self.dmax = m['distance_data_min_m'], m['distance_data_max_m']
        self.bmax = m['abs_bearing_data_max_rad']

    def covered(self, d, b):
        return self.dmin <= d <= self.dmax and abs(b) <= self.bmax

    def cell(self, d, b):
        d = min(max(d, self.dmin), self.dmax - 1e-9)
        b = max(min(b, self.bmax - 1e-9), -self.bmax + 1e-9)
        for c in self.bins:
            if (c['distance_min'] <= d < c['distance_max'] and
                    c['abs_bearing_min'] <= abs(b) < c['abs_bearing_max']):
                return c
        raise ValueError(f'no bin for d={d:.2f} b={b:.3f}')

    def corrupt(self, d, b, rng):
        c = self.cell(d, b)
        return (d + c['distance_mean_error_m'] + rng.normal(0, math.sqrt(c['distance_variance_m2'])),
                b + c['bearing_mean_error_rad'] + rng.normal(0, math.sqrt(c['bearing_variance_rad2'])))

    def correct(self, d, b):
        """Remove the fitted bias. Returns (d, b, var_d, var_b) or None if outside the model."""
        if not self.covered(d, b):
            return None
        c = self.cell(d, b)
        d2, b2 = d - c['distance_mean_error_m'], b - c['bearing_mean_error_rad']
        c2 = self.cell(d2, b2)
        return d2, b2, c2['distance_variance_m2'], c2['bearing_variance_rad2']


# ----------------------------------------------------------------- simulation
SIM_ODOM_ERR = dict(ds_frac=0.03, dth_frac=0.02, dth_per_m=0.02, dth_bias=0.005)


def simulate(loops=3, model=None, rng=None, odom_scale=1.0, dt=0.1, v=0.3, w=0.6,
             kf_dist=0.25, kf_angle=math.radians(10), calibrate=True):
    """Drive the waypoint loop with a unicycle; return the same dict as load_data().

    With calibrate=True the odometry noise model is fitted on a separate
    simulated run (different seed), as one would characterise odometry first.
    """
    model = model or MeasurementModel()
    rng = rng or np.random.default_rng(0)
    if calibrate:
        cal = simulate(loops, model, np.random.default_rng(int(rng.integers(1 << 31)) + 1),
                       odom_scale, dt, v, w, kf_dist, kf_angle, calibrate=False)
        noise = calibrate_odom(cal['odom'], cal['gt'])
    err = {k: v_ * odom_scale for k, v_ in SIM_ODOM_ERR.items()}
    true, odom = START.copy(), START.copy()
    gt, od, obs = [true.copy()], [odom.copy()], []
    last = odom.copy()

    def observe(k, pose):
        for li, (lx, ly) in enumerate(GT_LM):
            dx, dy = lx - pose[0], ly - pose[1]
            d, b = math.hypot(dx, dy), wrap(math.atan2(dy, dx) - pose[2])
            if not model.covered(d, b):
                continue                       # outside camera range / FOV
            r = model.correct(*model.corrupt(d, b, rng))
            if r is not None:
                obs.append((k, li, *r))

    observe(0, true)

    def step(vc, wc):
        nonlocal last
        vt, wt = vc * (1 + rng.normal(0, 0.02)), wc + rng.normal(0, 0.01)
        ds, dth = vt * dt, wt * dt
        true[:] = [true[0] + ds * math.cos(true[2] + dth / 2),
                   true[1] + ds * math.sin(true[2] + dth / 2), wrap(true[2] + dth)]
        mds = ds + rng.normal(0, err['ds_frac'] * abs(ds))
        mth = dth * (1 + err['dth_bias']) + rng.normal(
            0, err['dth_frac'] * abs(dth) + err['dth_per_m'] * abs(ds) + 1e-12)
        odom[:] = [odom[0] + mds * math.cos(odom[2] + mth / 2),
                   odom[1] + mds * math.sin(odom[2] + mth / 2), wrap(odom[2] + mth)]
        rel = between(last, odom)
        if math.hypot(rel[0], rel[1]) >= kf_dist or abs(rel[2]) >= kf_angle:
            gt.append(true.copy()); od.append(odom.copy()); last = odom.copy()
            observe(len(od) - 1, true)

    # The simulated driver steers on ground truth, like ros/loop_driver.py.
    for _ in range(loops):
        for wx, wy in WAYPOINTS:
            while abs(e := wrap(math.atan2(wy - true[1], wx - true[0]) - true[2])) > 0.03:
                step(0.0, math.copysign(w, e))
            while math.hypot(wx - true[0], wy - true[1]) > 0.1:
                e = wrap(math.atan2(wy - true[1], wx - true[0]) - true[2])
                step(v, max(-w, min(w, 1.5 * e)))
            turned = 0.0
            while turned < 2 * math.pi:        # scan spin: camera FOV is only ~±0.45 rad
                step(0.0, w); turned += w * dt
    data = dict(odom=np.array(od), gt=np.array(gt),
                obs=np.array(obs, dtype=float).reshape(-1, 6), start=START.copy())
    if calibrate:
        data['odom_noise'] = noise
    return data


def load_data(path):
    """Load run.npz. Ground truth is kept for evaluation only."""
    z = np.load(path)
    data = dict(odom=z['odom'], gt=z['gt'], obs=z['obs'], start=z['start'])
    data['odom_noise'] = dict(GAZEBO_ODOM_NOISE)
    return data


# ------------------------------------------------------------------ optimizer
class FactorGraph:
    """State x = [x0 y0 th0 ... x_{N-1} y_{N-1} th_{N-1}, l0x l0y ... l3x l3y]."""

    PRIOR_SIGMA = np.array([1e-3, 1e-3, 1e-3])

    def __init__(self, odom, obs, start, odom_noise=ODOM_NOISE):
        self.N = len(odom)
        self.start = start
        self.odo = [(i, i + 1, between(odom[i], odom[i + 1])) for i in range(self.N - 1)]
        self.odo = [(i, j, z, odom_variance(z, odom_noise)) for i, j, z in self.odo]
        self.obs = obs
        self.m_rows = 3 + 3 * len(self.odo) + 2 * len(obs)
        self.n_vars = 3 * self.N + 2 * len(NAMES)

    def linearize(self, x):
        rows, cols, vals = [], [], []
        r = np.empty(self.m_rows)

        def add(row, col, val, w):
            rows.append(row); cols.append(col); vals.append(val * w)

        w = 1 / self.PRIOR_SIGMA
        e = x[0:3] - self.start
        e[2] = wrap(e[2])
        r[0:3] = e * w
        for k in range(3):
            add(k, k, 1.0, w[k])
        row = 3
        for i, j, z, var in self.odo:
            pi, pj = x[3 * i:3 * i + 3], x[3 * j:3 * j + 3]
            c, s = math.cos(pi[2]), math.sin(pi[2])
            dx, dy = pj[0] - pi[0], pj[1] - pi[1]
            e = np.array([c * dx + s * dy, -s * dx + c * dy, pj[2] - pi[2]]) - z
            e[2] = wrap(e[2])
            w = 1 / np.sqrt(var)
            r[row:row + 3] = e * w
            I, J = 3 * i, 3 * j
            for col, val in ((I, -c), (I + 1, -s), (I + 2, -s * dx + c * dy), (J, c), (J + 1, s)):
                add(row, col, val, w[0])
            for col, val in ((I, s), (I + 1, -c), (I + 2, -c * dx - s * dy), (J, -s), (J + 1, c)):
                add(row + 1, col, val, w[1])
            add(row + 2, I + 2, -1.0, w[2]); add(row + 2, J + 2, 1.0, w[2])
            row += 3
        for k, li, zd, zb, vd, vb in self.obs:
            k, li = int(k), int(li)
            p = x[3 * k:3 * k + 3]
            L = 3 * self.N + 2 * li
            dx, dy = x[L] - p[0], x[L + 1] - p[1]
            q = dx * dx + dy * dy
            d = math.sqrt(q)
            wd, wb = 1 / math.sqrt(vd), 1 / math.sqrt(vb)
            r[row] = (d - zd) * wd
            r[row + 1] = wrap(math.atan2(dy, dx) - p[2] - zb) * wb
            P = 3 * k
            for col, val in ((P, -dx / d), (P + 1, -dy / d), (L, dx / d), (L + 1, dy / d)):
                add(row, col, val, wd)
            for col, val in ((P, dy / q), (P + 1, -dx / q), (P + 2, -1.0), (L, -dy / q), (L + 1, dx / q)):
                add(row + 1, col, val, wb)
            row += 2
        return sp.csr_matrix((vals, (rows, cols)), shape=(self.m_rows, self.n_vars)), r

    def optimize(self, x0, max_iter=50, callback=None):
        x = x0.copy()
        J, r = self.linearize(x)
        cost, lam = 0.5 * r @ r, 1e-4
        if callback:
            callback(0, x, cost)
        for it in range(1, max_iter + 1):
            H, g = (J.T @ J).tocsc(), J.T @ r
            # Unobserved landmarks have zero rows; the +1e-9 keeps H solvable.
            D = sp.diags(H.diagonal() + 1e-9)
            while True:
                dx = spsolve(H + lam * D, -g)
                xn = x + dx
                xn[2:3 * self.N:3] = wrap(xn[2:3 * self.N:3])
                Jn, rn = self.linearize(xn)
                cn = 0.5 * rn @ rn
                if cn < cost:
                    lam = max(lam / 10, 1e-9)
                    break
                lam *= 10
                if lam > 1e10:
                    return x
            done = (cost - cn) < 1e-9 * cost or np.max(np.abs(dx)) < 1e-7
            x, J, r, cost = xn, Jn, rn, cn
            if callback:
                callback(it, x, cost)
            if done:
                break
        return x


def project(pose, zd, zb):
    return pose[0] + zd * math.cos(pose[2] + zb), pose[1] + zd * math.sin(pose[2] + zb)


def first_sighting(poses, obs):
    lm = np.zeros((len(NAMES), 2)); seen = np.zeros(len(NAMES), bool)
    for k, li, zd, zb, *_ in obs:
        li = int(li)
        if not seen[li]:
            lm[li] = project(poses[int(k)], zd, zb); seen[li] = True
    return lm, seen


def odom_average(poses, obs):
    """Baseline without SLAM: mean of all sightings placed with raw odometry."""
    acc = np.zeros((len(NAMES), 2)); n = np.zeros(len(NAMES))
    for k, li, zd, zb, *_ in obs:
        acc[int(li)] += project(poses[int(k)], zd, zb); n[int(li)] += 1
    return acc / np.maximum(n, 1)[:, None]


def solve(data, n=None, pose_init=None, callback=None, odom_noise=None):
    """Batch Graph-SLAM over the first n poses. Returns poses, landmarks, seen mask."""
    n = n or len(data['odom'])
    odom = data['odom'][:n]
    obs = data['obs'][data['obs'][:, 0] < n]
    init = odom if pose_init is None else pose_init[:n]
    lm0, seen = first_sighting(init, obs)
    g = FactorGraph(odom, obs, data['start'], odom_noise or data.get('odom_noise', ODOM_NOISE))
    x = g.optimize(np.concatenate([init.ravel(), lm0.ravel()]), callback=callback)
    return x[:3 * n].reshape(n, 3), x[3 * n:].reshape(-1, 2), seen


def rmse(poses, gt):
    return math.sqrt(np.mean(np.sum((poses[:, :2] - gt[:, :2]) ** 2, axis=1)))


def path_distance(poses):
    """Arc length of a pose sequence, in meters, starting at 0."""
    step = np.linalg.norm(np.diff(poses[:, :2], axis=0), axis=1)
    return np.concatenate([[0.0], np.cumsum(step)])


def circuit_end_index(poses, reach=0.45):
    """Pose index where the robot reaches the first waypoint for the second time.

    Waypoints are visited in order. The spin at the fourth corner is included;
    the second arrival at the first corner is the start of the next circuit.
    """
    wi, armed, hits = 0, True, []
    for i, p in enumerate(poses):
        wx, wy = WAYPOINTS[wi % len(WAYPOINTS)]
        dist = math.hypot(p[0] - wx, p[1] - wy)
        if armed and dist < reach:
            hits.append(i)
            wi += 1
            armed = False
            if len(hits) == len(WAYPOINTS) + 1:
                return hits[-1]
        elif dist > reach * 2.2:
            armed = True
    return None


def return_sightings(obs, min_gap=80):
    """Pose index of the first sighting after each landmark's longest gap."""
    marks = {}
    for li, name in enumerate(NAMES):
        k = np.sort(obs[obs[:, 1] == li, 0].astype(int))
        if len(k) < 2:
            continue
        gaps = np.diff(k)
        j = int(np.argmax(gaps))
        if gaps[j] >= min_gap:
            marks[name] = int(k[j + 1])
    return marks


def prefix_odom_error(odom, obs, n):
    """Odometry-average landmark error using only poses and sightings before n."""
    seen_obs = obs[obs[:, 0] < n]
    naive = odom_average(odom[:n], seen_obs)
    _, seen = first_sighting(odom[:n], seen_obs)
    err = np.linalg.norm(naive - GT_LM, axis=1)
    return np.where(seen, err, np.nan)


# --------------------------------------------------------------------- report
def run(data, out, snapshot=40, label=''):
    out = Path(out); out.mkdir(parents=True, exist_ok=True)
    odom, gt, obs = data['odom'], data['gt'], data['obs']
    N = len(odom)
    counts = np.bincount(obs[:, 1].astype(int), minlength=len(NAMES))
    print(f'{label}{N} pose nodes, {N - 1} odometry factors, {len(obs)} observations '
          f'({", ".join(f"{n}={c}" for n, c in zip(NAMES, counts))})')
    print('odometry noise model: ' + ', '.join(
        f'{k}={v:.4f}' for k, v in data.get('odom_noise', ODOM_NOISE).items()))

    # Re-solve along the path, and also exactly at each return sighting and at
    # the end of the first circuit, so those events land on a sample.
    # A driver that steers on ground truth passes the corners on the true path;
    # one that steers on odometry passes them on the odometry path.
    circuit_n = circuit_end_index(gt)
    if circuit_n is None:
        circuit_n = circuit_end_index(odom)
    returns = return_sightings(obs)
    schedule = list(range(snapshot, N, snapshot)) + [N]
    if circuit_n is not None and snapshot < circuit_n < N:
        schedule.append(circuit_n)
    # solve(n) uses observations at poses < n, so n = k + 1 includes the return sighting.
    schedule += [k + 1 for k in returns.values() if snapshot < k + 1 <= N]
    snaps, est, prev = [], None, 0
    for n in sorted(set(schedule)):
        init = odom[:n].copy()
        if est is not None:
            init[:prev] = est
            for k in range(prev, n):
                init[k] = compose(init[k - 1], between(odom[k - 1], odom[k]))
        if not np.any(obs[:, 0] < n):
            continue
        est, lm, seen = solve(data, n, init)
        prev = n
        nobs = np.bincount(obs[obs[:, 0] < n, 1].astype(int), minlength=len(NAMES))
        snaps.append((n, nobs, np.where(seen, np.linalg.norm(lm - GT_LM, axis=1), np.nan)))

    # Final batch from raw odometry, recording each iteration.
    hist = []
    poses, lm, _ = solve(data, callback=lambda it, x, c: hist.append(
        (it, c, np.linalg.norm(x[3 * N:].reshape(-1, 2) - GT_LM, axis=1))))
    first, _ = first_sighting(odom, obs)
    naive = odom_average(odom, obs)

    lap1 = next((s[2] for s in snaps if circuit_n is not None and s[0] == circuit_n), None)
    odom_lap1 = prefix_odom_error(odom, obs, circuit_n) if circuit_n else None
    res = dict(odom_noise=data.get('odom_noise', ODOM_NOISE),
               poses=N, observations=len(obs), iterations=len(hist) - 1,
               odom_rmse=rmse(odom, gt), slam_rmse=rmse(poses, gt),
               odom_final_m=float(np.linalg.norm(odom[-1, :2] - gt[-1, :2])),
               slam_final_m=float(np.linalg.norm(poses[-1, :2] - gt[-1, :2])),
               first_circuit_pose=circuit_n,
               return_sighting_pose=returns,
               cost0=hist[0][1], cost=hist[-1][1], landmarks={})
    print(f'\n{"landmark":9s} {"obs":>5s} {"first-sight":>12s} {"odom-avg":>10s} '
          f'{"slam lap1":>10s} {"graph-slam":>11s}  (error, m)')
    rows = []
    for li, name in enumerate(NAMES):
        e = [float(np.linalg.norm(P[li] - GT_LM[li])) for P in (first, naive, lm)]
        e1 = float(lap1[li]) if lap1 is not None and math.isfinite(float(lap1[li])) else None
        eo1 = (float(odom_lap1[li]) if odom_lap1 is not None and math.isfinite(float(odom_lap1[li]))
               else None)
        res['landmarks'][name] = dict(obs=int(counts[li]), est=lm[li].tolist(),
                                      err_first=e[0], err_odom_avg=e[1], err_slam=e[2],
                                      err_odom_first_circuit=eo1, err_slam_first_circuit=e1)
        rows.append([name, counts[li], *GT_LM[li], *np.round(lm[li], 4), *np.round(e, 4),
                     '' if eo1 is None or not math.isfinite(eo1) else round(eo1, 4),
                     '' if e1 is None or not math.isfinite(e1) else round(e1, 4)])
        lap1_txt = f'{e1:10.3f}' if e1 is not None and math.isfinite(e1) else f'{"—":>10s}'
        print(f'{name:9s} {counts[li]:5d} {e[0]:12.3f} {e[1]:10.3f} {lap1_txt} {e[2]:11.3f}')
    print(f'\ntrajectory RMSE: odometry {res["odom_rmse"]:.3f} m -> graph-slam {res["slam_rmse"]:.3f} m')
    print(f'error at the last pose: odometry {res["odom_final_m"]:.3f} m -> '
          f'graph-slam {res["slam_final_m"]:.3f} m')
    if circuit_n is not None:
        print(f'first circuit ends at pose {circuit_n}; return sightings at '
              + ', '.join(f'{n}={k}' for n, k in returns.items()))
    print(f'final solve: {res["iterations"]} LM iterations, cost {res["cost0"]:.3g} -> {res["cost"]:.3g}')
    with open(out / 'landmark_results.csv', 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['landmark', 'observations', 'gt_x', 'gt_y', 'est_x', 'est_y',
                    'err_first_sighting_m', 'err_odom_average_m', 'err_graph_slam_m',
                    'err_odom_first_circuit_m', 'err_graph_slam_first_circuit_m'])
        w.writerows(rows)
    (out / 'summary.json').write_text(json.dumps(res, indent=2))
    plot_all(out, data, poses, lm, naive, snaps, hist, counts, returns, circuit_n, lap1, odom_lap1)
    print(f'results written to {out}')
    return res


def plot_all(out, data, poses, lm, naive, snaps, hist, counts, returns, circuit_n, lap1, odom_lap1):
    odom, gt, obs = data['odom'], data['gt'], data['obs']
    legend = dict(fontsize=8, loc='upper left', bbox_to_anchor=(1.01, 1))

    fig, ax = plt.subplots(figsize=(8, 4.6))
    for li, name in enumerate(NAMES):
        pts = [(s[0], s[2][li]) for s in snaps if s[1][li] > 0 and np.isfinite(s[2][li])]
        if pts:
            ax.plot(*zip(*pts), 'o-', ms=3, color=COLORS[name], label=name)
    ax.set(xlabel='pose index along the trajectory', ylabel='landmark position error (m)',
           title='Landmark error while the robot is still driving')
    ax.grid(True, alpha=0.3); ax.legend(fontsize=8)
    for name, idx in returns.items():
        ax.axvline(idx, color=COLORS[name], ls=':', lw=1)
        ax.text(idx, ax.get_ylim()[1], f' {name} returns', rotation=90, va='top', ha='right',
                fontsize=7, color=COLORS[name])
    fig.tight_layout(); fig.savefig(out / '1_convergence_vs_observations.png', dpi=150, bbox_inches='tight'); plt.close(fig)

    fig, (a1, a2) = plt.subplots(1, 2, figsize=(10, 4.2))
    its = [h[0] for h in hist]
    for li, name in enumerate(NAMES):
        a1.plot(its, [h[2][li] for h in hist], 'o-', color=COLORS[name], label=name)
    a1.set(xlabel='LM iteration', ylabel='landmark error (m)', yscale='log',
           title='Landmark error on the finished graph')
    a1.grid(True, which='both', alpha=0.3); a1.legend(fontsize=8)
    a2.semilogy(its, [h[1] for h in hist], 'ko-')
    a2.set(xlabel='LM iteration', ylabel='cost ½‖r‖²', title='Weighted cost of the same solve')
    a2.grid(True, which='both', alpha=0.3)
    fig.suptitle('Batch solver on the finished graph', fontsize=11)
    fig.tight_layout(); fig.savefig(out / '2_convergence_vs_iterations.png', dpi=150, bbox_inches='tight'); plt.close(fig)

    dist = path_distance(gt)
    fig, ax = plt.subplots(figsize=(8, 4.4))
    ax.plot(dist, np.linalg.norm(odom[:, :2] - gt[:, :2], axis=1), color='tab:orange',
            label='raw odometry')
    ax.plot(dist, np.linalg.norm(poses[:, :2] - gt[:, :2], axis=1), color='tab:blue',
            label='Graph-SLAM')
    if circuit_n is not None:
        ax.axvline(dist[circuit_n], color='0.35', ls='--', lw=1, label='second circuit starts')
    ax.set(xlabel='distance along the ground-truth path (m)', ylabel='pose position error (m)',
           title='Pose position error against distance travelled')
    ax.grid(True, alpha=0.3); ax.legend(fontsize=8)
    fig.tight_layout(); fig.savefig(out / '5_pose_error_vs_distance.png', dpi=150, bbox_inches='tight'); plt.close(fig)

    if lap1 is not None and odom_lap1 is not None:
        full_odom = np.array([np.linalg.norm(naive[li] - GT_LM[li]) for li in range(len(NAMES))])
        full_slam = np.array([np.linalg.norm(lm[li] - GT_LM[li]) for li in range(len(NAMES))])
        fig, ax = plt.subplots(figsize=(8, 4.4))
        x = np.arange(len(NAMES))
        w = 0.18
        for shift, series, color, lab in (
                (-1.5 * w, odom_lap1, 'tab:orange', 'odometry, first circuit'),
                (-0.5 * w, lap1, 'tab:cyan', 'Graph-SLAM, first circuit'),
                (0.5 * w, full_odom, 'tab:red', 'odometry, full run'),
                (1.5 * w, full_slam, 'tab:blue', 'Graph-SLAM, full run')):
            ax.bar(x + shift, series, w, color=color, label=lab)
        ax.set_xticks(x, NAMES)
        ax.set(ylabel='landmark position error (m)',
               title='Landmark error after the first circuit and after the full run')
        ax.grid(True, axis='y', alpha=0.3); ax.legend(fontsize=8)
        fig.tight_layout(); fig.savefig(out / '6_first_circuit_vs_full.png', dpi=150, bbox_inches='tight'); plt.close(fig)

    fig, ax = plt.subplots(figsize=(10, 5.5))
    ax.plot(gt[:, 0], gt[:, 1], 'k-', lw=1.5, label='ground truth')
    ax.plot(odom[:, 0], odom[:, 1], '-', color='tab:orange', lw=1,
            label=f'raw odometry (RMSE {rmse(odom, gt):.2f} m)')
    ax.plot(poses[:, 0], poses[:, 1], '--', color='tab:blue', lw=1.2,
            label=f'Graph-SLAM (RMSE {rmse(poses, gt):.2f} m)')
    for li, name in enumerate(NAMES):
        ax.plot(*GT_LM[li], 's', ms=12, mfc='none', mec=COLORS[name], mew=2)
        ax.plot(*naive[li], 'x', ms=9, color=COLORS[name])
        ax.plot(*lm[li], '*', ms=13, color=COLORS[name])
    ax.plot([], [], 'ks', mfc='none', label='landmark ground truth')
    ax.plot([], [], 'kx', label='landmark from raw odometry')
    ax.plot([], [], 'k*', label='landmark Graph-SLAM')
    ax.set_aspect('equal'); ax.grid(alpha=0.3); ax.legend(**legend)
    ax.set(xlabel='x (m)', ylabel='y (m)', title='Trajectory and landmark estimates')
    fig.tight_layout(); fig.savefig(out / '3_trajectory.png', dpi=150, bbox_inches='tight'); plt.close(fig)

    fig, ax = plt.subplots(figsize=(10, 5.5))
    step = max(1, len(obs) // 60)
    for k, li, *_ in obs[::step]:
        k, li = int(k), int(li)
        ax.plot([poses[k, 0], lm[li, 0]], [poses[k, 1], lm[li, 1]], '-',
                color=COLORS[NAMES[li]], lw=0.5, alpha=0.35)
    ax.plot(poses[:, 0], poses[:, 1], '-', color='0.4', lw=0.8)
    ax.plot(poses[:, 0], poses[:, 1], 'o', ms=2, color='tab:blue')
    for li, name in enumerate(NAMES):
        ax.plot(*lm[li], 'o', ms=14, color=COLORS[name], mec='k')
        ax.annotate(f'{name}\n{counts[li]} obs', lm[li], textcoords='offset points',
                    xytext=(0, 14), ha='center', fontsize=8)
    ax.plot([], [], 'o', ms=4, color='tab:blue', label=f'pose nodes ({len(poses)})')
    ax.plot([], [], '-', color='0.4', label=f'odometry factors ({len(poses) - 1})')
    ax.plot([], [], '-', color='0.6', label=f'observation factors ({len(obs)}; 1 in {step} drawn)')
    ax.set_aspect('equal'); ax.grid(alpha=0.3); ax.legend(**legend)
    ax.set(xlabel='x (m)', ylabel='y (m)', title='Optimized factor graph')
    fig.tight_layout(); fig.savefig(out / '4_factor_graph.png', dpi=150, bbox_inches='tight'); plt.close(fig)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--data', help='run.npz from ros/extract_bag.py (omit to simulate)')
    ap.add_argument('--loops', type=int, default=3, help='simulation only')
    ap.add_argument('--seed', type=int, default=1, help='simulation only')
    ap.add_argument('--snapshot', type=int, default=40, help='poses between incremental solves')
    ap.add_argument('--out', help='output folder (default results/sim or next to --data)')
    ap.add_argument('--calibrate', nargs='+', metavar='RUN_NPZ',
                    help='fit the odometry noise model on these runs and print the mean')
    args = ap.parse_args()
    if args.calibrate:
        fits = []
        for path in args.calibrate:
            z = np.load(path)
            fits.append(calibrate_odom(z['odom'], z['gt']))
            print(path + ': ' + ', '.join(f'{k}={v:.4f}' for k, v in fits[-1].items()))
        print('mean: ' + ', '.join(f'{k}={np.mean([f[k] for f in fits]):.4f}' for k in fits[0]))
        return
    if args.data:
        data = load_data(args.data)
        out = args.out or Path(args.data).parent
    else:
        data = simulate(args.loops, rng=np.random.default_rng(args.seed))
        out = args.out or HERE / 'results' / 'sim'
    run(data, out, args.snapshot)


if __name__ == '__main__':
    main()
