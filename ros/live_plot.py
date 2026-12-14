#!/usr/bin/env python3
"""Online Graph-SLAM with a live plot, while the robot is driving.

The node builds the same factor graph as extract_bag.py + graph_slam.py, but
incrementally from the live topics, and re-solves it every few seconds with
the previous solution as the starting point:
  * pose nodes every 0.25 m or 10 deg of odometry, plus one at the image time of
    each kept landmark sighting (one per landmark per 0.5 s);
  * odometry anchored at the known spawn pose, with a fixed noise model
    (calibrated offline on earlier runs, like the Lab 4 characterization);
  * measurements bias-corrected with the Lab 5 model and moved from the camera
    to base_footprint with /tf_static.
Ground truth is used only to draw the black path and the error curves.

Left: ground truth, raw odometry, Graph-SLAM path, landmark estimates, and the
range-bearing rays drawn from the current Graph-SLAM pose.
Right: position error of the current pose, raw odometry against Graph-SLAM.

The window title is "Graph-SLAM live". run_gazebo_experiment.sh records that
window when RECORD_VIDEO=1. Parameter `save` writes the last frame to a PNG
when the node stops.
"""

import math
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
from graph_slam import (COLORS, GT_LM, NAMES, START, FactorGraph,  # noqa: E402
                        MeasurementModel, between, compose, first_sighting)
from extract_bag import camera_in_base  # noqa: E402

import matplotlib  # noqa: E402
matplotlib.use('TkAgg')      # graph_slam selects Agg; the live window needs Tk
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import rclpy  # noqa: E402
from geometry_msgs.msg import PoseStamped, Vector3Stamped  # noqa: E402
from matplotlib.collections import LineCollection  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from rclpy.executors import ExternalShutdownException  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile  # noqa: E402
from tf2_msgs.msg import TFMessage  # noqa: E402

# Fitted on the earlier Gazebo runs (summary.json "odom_noise"); fixed here so the
# online solver never looks at ground truth.
ODOM_NOISE = dict(trans_frac=0.0058, rot_frac=0.0060, rot_per_m=0.0022,
                  floor_xy=0.002, floor_th=0.002)
KF_DIST, KF_ANGLE, MIN_OBS_GAP = 0.25, math.radians(10), 0.5


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def stamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


class LivePlot(Node):
    def __init__(self):
        super().__init__('slam_live_plot')
        self.period = float(self.declare_parameter('solve_period', 2.0).value)
        self.save = str(self.declare_parameter('save', '').value)
        self.model = MeasurementModel()
        # raw data
        self.odom_t, self.odom_p = [], []        # world-anchored odometry history
        self.anchor = None                       # first raw odometry pose
        self.kf_times = []
        self.obs = []                            # (t, li, range, bearing, var_r, var_b), base frame
        self.last_kept = {li: -1e9 for li in range(len(NAMES))}
        self.cam = None
        self.pending = []                        # sightings newer than the latest odometry
        # estimates
        self.sol_t = self.sol_p = None           # solved node times and poses
        self.lm = None                           # 4 x 2 landmark estimates
        self.seen = np.zeros(len(NAMES), bool)
        self.n_solves, self.solve_ms, self.dirty, self.next_solve = 0, 0.0, False, 0.0
        self.sol_o_last = None                   # odometry at the last solved node
        self.next_draw = 0.0
        # drawing
        self.gt = None
        self.gt_xy, self.err_odom, self.err_slam = [], [], []
        self.rays = []
        self.dist = 0.0
        self._fig()
        self.create_subscription(Odometry, '/odom', self.on_odom, 50)
        self.create_subscription(PoseStamped, '/tb3/ground_truth/pose', self.on_gt, 50)
        latched = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(TFMessage, '/tf_static', self.on_tf_static, latched)
        for li, color in enumerate(NAMES):
            self.create_subscription(
                Vector3Stamped, f'/landmark_{color}/measurement',
                lambda msg, li=li: self.on_meas(li, msg), 10)
        self.get_logger().info('live Graph-SLAM window is open')

    # ------------------------------------------------------------------ window
    def _fig(self):
        plt.ion()
        self.fig, (self.ax_map, self.ax_err) = plt.subplots(1, 2, figsize=(6.4, 3.6), dpi=100)
        self.fig.canvas.manager.set_window_title('Graph-SLAM live')
        a = self.ax_map
        self.gt_line, = a.plot([], [], color='k', lw=1.2, label='ground truth')
        self.odom_line, = a.plot([], [], color='tab:orange', lw=1.0, label='raw odometry')
        self.slam_line, = a.plot([], [], color='tab:blue', lw=1.2, label='Graph-SLAM')
        for (x, y), name in zip(GT_LM, NAMES):
            a.plot(x, y, 's', ms=8, mfc='none', mec=COLORS[name], mew=1.5)
        self.lm_art = a.scatter(np.zeros(4), np.zeros(4), marker='*', s=90,
                                c=[COLORS[n] for n in NAMES], edgecolors='k', linewidths=0.5,
                                zorder=5)
        self.lm_art.set_visible(False)
        self.ray_art = LineCollection([], linewidths=0.7, alpha=0.5)
        a.add_collection(self.ray_art)
        a.set(xlim=(-14, 11), ylim=(-8, 8), aspect='equal', xlabel='x (m)', ylabel='y (m)',
              title='Map')
        a.grid(alpha=0.3)
        a.plot([], [], 's', ms=6, mfc='none', mec='0.3', label='true landmark')
        a.plot([], [], '*', ms=8, color='0.3', label='Graph-SLAM landmark')
        a.legend(fontsize=6, loc='upper center', bbox_to_anchor=(0.5, -0.24), ncol=3,
                 frameon=False)
        self.err_odom_line, = self.ax_err.plot([], [], color='tab:orange', label='raw odometry')
        self.err_slam_line, = self.ax_err.plot([], [], color='tab:blue', label='Graph-SLAM')
        self.ax_err.set(xlim=(0, 70), ylim=(0, 2.0), xlabel='distance along ground truth (m)',
                        ylabel='position error of the current pose (m)',
                        title='Error while driving')
        self.ax_err.grid(alpha=0.3)
        self.ax_err.legend(fontsize=8, loc='upper left')
        self.status = self.fig.suptitle('waiting for the first pose', fontsize=10)
        self.fig.tight_layout()
        self.fig.subplots_adjust(top=0.80, bottom=0.27)   # two-line status, map legend
        self.fig.show()
        win = self.fig.canvas.manager.window
        win.update_idletasks()
        width, height = 640, 400
        x = max(0, win.winfo_screenwidth() - width - 24)
        y = max(0, win.winfo_screenheight() - height - 72)
        win.geometry(f'{width}x{height}+{x}+{y}')
        self.fig.canvas.flush_events()

    # --------------------------------------------------------------- callbacks
    def on_tf_static(self, msg):
        if self.cam is None:
            cam = camera_in_base([msg])
            if cam is not None:
                self.cam = cam
                self.get_logger().info(f'camera in base_footprint: x={cam[0]:.3f} '
                                       f'y={cam[1]:.3f} yaw={cam[2]:.3f}')

    def on_odom(self, msg):
        # /odom starts at (0, 0, 0); anchor its first pose at the known spawn pose.
        p = msg.pose.pose
        raw = np.array([p.position.x, p.position.y, yaw_of(p.orientation)])
        if self.anchor is None:
            self.anchor = raw
        pose = compose(START, between(self.anchor, raw))
        t = stamp(msg)
        if self.odom_t and t <= self.odom_t[-1]:
            return
        self.odom_t.append(t); self.odom_p.append(pose)
        if not self.kf_times:
            self.kf_times.append(t); self.kf_pose = pose
        else:
            rel = between(self.kf_pose, pose)
            if math.hypot(rel[0], rel[1]) >= KF_DIST or abs(rel[2]) >= KF_ANGLE:
                self.kf_times.append(t); self.kf_pose = pose; self.dirty = True
        self.flush_pending()

    def on_gt(self, msg):
        p = msg.pose
        x, y = p.position.x, p.position.y
        if self.gt is not None:
            step = math.hypot(x - self.gt[0], y - self.gt[1])
            if step >= 0.6:          # same jump filter as extract_bag.py
                return
            self.dist += step
        self.gt = (x, y)
        if self.gt_xy and math.hypot(x - self.gt_xy[-1][0], y - self.gt_xy[-1][1]) < 0.02:
            return
        self.gt_xy.append((x, y))
        if self.odom_p:
            o = self.odom_p[-1]
            self.err_odom.append((self.dist, math.hypot(o[0] - x, o[1] - y)))
            s = self.current_slam()
            if s is not None:
                self.err_slam.append((self.dist, math.hypot(s[0] - x, s[1] - y)))

    def on_meas(self, li, msg):
        t = stamp(msg)
        if self.cam is None or not self.odom_t or t < self.odom_t[0]:
            return
        # The image is often newer than the latest odometry message: wait for it.
        self.pending.append((li, t, msg.vector.x, msg.vector.y))
        self.flush_pending()

    def flush_pending(self):
        if not self.pending:
            return
        ready = [m for m in self.pending if m[1] <= self.odom_t[-1]]
        self.pending = [m for m in self.pending if m[1] > self.odom_t[-1]]
        for m in ready:
            self.keep(*m)

    def keep(self, li, t, d, b):
        if t - self.last_kept[li] < MIN_OBS_GAP:
            return
        r = self.model.correct(d, b)
        if r is None:
            return
        d, b, vd, vb = r
        cx, cy, cth = self.cam
        px, py = cx + d * math.cos(cth + b), cy + d * math.sin(cth + b)
        self.obs.append((t, li, math.hypot(px, py), math.atan2(py, px), vd, vb))
        self.last_kept[li] = t
        self.dirty = True
        s = self.current_slam()
        x, y, th = s if s is not None else self.odom_p[-1]
        rb, bb = self.obs[-1][2:4]
        self.rays.append((NAMES[li], x, y, x + rb * math.cos(th + bb), y + rb * math.sin(th + bb)))
        self.rays = self.rays[-80:]

    # ------------------------------------------------------------------- solve
    def odom_at(self, times):
        t, p = np.array(self.odom_t), np.array(self.odom_p)
        th = np.unwrap(p[:, 2])
        return np.column_stack([np.interp(times, t, p[:, 0]), np.interp(times, t, p[:, 1]),
                                np.interp(times, t, th)])

    def current_slam(self):
        """Latest solved node, carried forward to now with odometry."""
        if self.sol_p is None or not self.odom_p:
            return None
        return compose(self.sol_p[-1], between(self.sol_o_last, self.odom_p[-1]))

    def solve(self):
        if not self.obs or len(self.odom_t) < 2:
            return
        t0 = time.perf_counter()
        t_obs = [o[0] for o in self.obs]
        times = np.unique(np.round(np.concatenate([self.kf_times, t_obs]), 6))
        index = {t: i for i, t in enumerate(times)}
        odom = self.odom_at(times)
        obs = np.array([(index[round(o[0], 6)], *o[1:]) for o in self.obs], float)
        # Warm start: carry each previous node's correction forward along odometry.
        init = odom.copy()
        if self.sol_p is not None:
            o_prev = self.odom_at(self.sol_t)
            j = np.searchsorted(self.sol_t, times, side='right') - 1
            for i, k in enumerate(j):
                if k >= 0:
                    init[i] = compose(self.sol_p[k], between(o_prev[k], odom[i]))
        lm0, seen = first_sighting(init, obs)
        if self.lm is not None:
            lm0[self.seen] = self.lm[self.seen]
        g = FactorGraph(odom, obs, START, ODOM_NOISE)
        x = g.optimize(np.concatenate([init.ravel(), lm0.ravel()]), max_iter=20)
        n = len(times)
        self.sol_t, self.sol_p = times, x[:3 * n].reshape(n, 3)
        self.sol_o_last = odom[-1]
        self.lm, self.seen = x[3 * n:].reshape(-1, 2), seen
        self.n_solves += 1
        self.solve_ms = 1000 * (time.perf_counter() - t0)

    # -------------------------------------------------------------------- draw
    def draw(self):
        if self.gt_xy:
            self.gt_line.set_data(*zip(*self.gt_xy))
        if self.odom_p:
            p = np.array(self.odom_p[::5])
            self.odom_line.set_data(p[:, 0], p[:, 1])
        if self.sol_p is not None:
            p = self.sol_p
            cur = self.current_slam()
            self.slam_line.set_data(np.append(p[:, 0], cur[0]), np.append(p[:, 1], cur[1]))
            lm = np.where(self.seen[:, None], self.lm, np.nan)
            self.lm_art.set_offsets(lm)
            self.lm_art.set_visible(True)
        for line, data in ((self.err_odom_line, self.err_odom), (self.err_slam_line, self.err_slam)):
            if data:
                line.set_data(*zip(*data))
        if self.err_odom:
            top = max(e for _, e in self.err_odom)
            self.ax_err.set_xlim(0, max(70, self.err_odom[-1][0] + 2))
            self.ax_err.set_ylim(0, max(2.0, top * 1.1))
        if self.rays:
            self.ray_art.set_segments([[(r[1], r[2]), (r[3], r[4])] for r in self.rays])
            self.ray_art.set_colors([COLORS[r[0]] for r in self.rays])
        eo = f'{self.err_odom[-1][1]:.2f} m' if self.err_odom else '—'
        es = f'{self.err_slam[-1][1]:.2f} m' if self.err_slam else '—'
        lm_txt = '  '.join(f'{n[0]} {100 * e:.0f}' if s else f'{n[0]} —'
                           for n, e, s in zip(NAMES, self.landmark_errors(), self.seen))
        self.status.set_text(f'current pose error: odometry {eo}, Graph-SLAM {es}\n'
                             f'landmark error (cm): {lm_txt}    solve #{self.n_solves}: '
                             f'{len(self.sol_t) if self.sol_t is not None else 0} poses, '
                             f'{len(self.obs)} obs, {self.solve_ms:.0f} ms')
        self.fig.canvas.draw_idle()
        self.fig.canvas.flush_events()

    def landmark_errors(self):
        if self.lm is None:
            return [float('nan')] * len(NAMES)
        return list(np.linalg.norm(self.lm - GT_LM, axis=1))

    def tick(self):
        now = time.monotonic()
        if self.dirty and now >= self.next_solve:
            self.dirty = False
            self.solve()
            self.next_solve = time.monotonic() + self.period
        if now >= self.next_draw:        # redraw at 5 Hz; the rest of the time, read messages
            self.draw()
            self.next_draw = time.monotonic() + 0.2

    def finish(self):
        if self.dirty:
            self.solve()
            self.draw()
        if self.lm is not None:
            errs = ', '.join(f'{n}={100 * e:.1f}' for n, e in zip(NAMES, self.landmark_errors()))
            last = self.err_slam[-1][1] if self.err_slam else float('nan')
            # print, not the ROS logger: after SIGTERM the context is already shut down
            print(f'online Graph-SLAM after {self.n_solves} solves: landmark '
                  f'error (cm) {errs}; current pose error {last:.3f} m', flush=True)
        if self.save:
            self.fig.savefig(self.save, dpi=150)
            print(f'saved {self.save}', flush=True)


def main():
    rclpy.init()
    node = LivePlot()
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.01)
            node.tick()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.finish()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
