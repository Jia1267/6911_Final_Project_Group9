#!/usr/bin/env python3
"""Live plot of the data collected while the robot is driving.

Left: raw odometry, ground truth, and the range-bearing rays as they arrive.
Right: odometry position error against distance travelled.
The window title is "Graph-SLAM live". run_gazebo_experiment.sh records that
window when RECORD_VIDEO=1. It is a normal Tk window, so the capture is the
pixels on screen, unlike the Gazebo 3D view.
"""

import math

import matplotlib
matplotlib.use('TkAgg')
import matplotlib.pyplot as plt
import rclpy
from geometry_msgs.msg import PoseStamped, Vector3Stamped
from matplotlib.collections import LineCollection
from nav_msgs.msg import Odometry
from rclpy.node import Node

NAMES = ('red', 'green', 'yellow', 'magenta')
COLORS = {'red': 'tab:red', 'green': 'tab:green', 'yellow': 'goldenrod', 'magenta': 'm'}
GT_LM = ((8.5, -5.0), (8.5, 5.0), (-11.5, 5.0), (-11.5, -5.0))


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class LivePlot(Node):
    def __init__(self):
        super().__init__('slam_live_plot')
        self.odom_xy = []
        self.gt_xy = []
        self.err = []          # (arc length along ground truth, odom error)
        self.rays = []         # (color, x0, y0, x1, y1)
        self.counts = {c: 0 for c in NAMES}
        self.pose = None       # latest odometry x, y, yaw, in the world frame
        self.anchor = None     # (world start pose, first odometry pose)
        self.gt = None
        self.dist = 0.0
        self._fig()
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(PoseStamped, '/tb3/ground_truth/pose', self.on_gt, 50)
        for color in NAMES:
            self.create_subscription(
                Vector3Stamped, f'/landmark_{color}/measurement',
                lambda msg, color=color: self.on_meas(color, msg), 10)
        self.get_logger().info('live plot window is open')

    def _fig(self):
        plt.ion()
        self.fig, (self.ax_map, self.ax_err) = plt.subplots(
            1, 2, figsize=(6.4, 3.6), dpi=100)
        self.fig.canvas.manager.set_window_title('Graph-SLAM live')
        self.odom_line, = self.ax_map.plot([], [], color='tab:orange', lw=1.2, label='raw odometry')
        self.gt_line, = self.ax_map.plot([], [], color='k', lw=1.2, label='ground truth')
        for (x, y), name in zip(GT_LM, NAMES):
            self.ax_map.plot(x, y, 's', ms=8, mfc='none', mec=COLORS[name], mew=1.5)
        self.ray_art = LineCollection([], linewidths=0.7, alpha=0.55)
        self.ax_map.add_collection(self.ray_art)
        self.ax_map.set(xlim=(-14, 11), ylim=(-8, 8), aspect='equal',
                        xlabel='x (m)', ylabel='y (m)',
                        title='Path and range-bearing rays')
        self.ax_map.grid(alpha=0.3)
        self.ax_map.legend(fontsize=8, loc='upper right')
        self.err_line, = self.ax_err.plot([], [], color='tab:orange')
        self.ax_err.set(xlim=(0, 70), ylim=(0, 2.0),
                        xlabel='distance along ground truth (m)',
                        ylabel='odometry position error (m)',
                        title='Odometry drift while driving')
        self.ax_err.grid(alpha=0.3)
        self.status = self.fig.suptitle('waiting for the first pose', fontsize=11)
        self.fig.tight_layout()
        self.fig.show()
        win = self.fig.canvas.manager.window
        win.update_idletasks()
        width, height = 640, 400
        x = max(0, win.winfo_screenwidth() - width - 24)
        y = max(0, win.winfo_screenheight() - height - 72)
        win.geometry(f'{width}x{height}+{x}+{y}')
        self.fig.canvas.flush_events()

    def _push(self, store, x, y, gap=0.02):
        if store and math.hypot(x - store[-1][0], y - store[-1][1]) < gap:
            return False
        store.append((x, y))
        return True

    def on_odom(self, msg):
        # /odom starts at (0, 0, 0); the robot spawns elsewhere. Anchor the first
        # odometry pose at the ground-truth pose, as extract_bag.py does.
        p = msg.pose.pose
        raw = (p.position.x, p.position.y, yaw_of(p.orientation))
        if self.anchor is None:
            if self.gt is None:
                return
            self.anchor = (self.gt, raw)
        (gx, gy, gth), (ox, oy, oth) = self.anchor
        c, s = math.cos(oth), math.sin(oth)
        dx, dy = raw[0] - ox, raw[1] - oy
        lx, ly = c * dx + s * dy, -s * dx + c * dy      # motion in the first odom frame
        c, s = math.cos(gth), math.sin(gth)
        self.pose = (gx + c * lx - s * ly, gy + s * lx + c * ly, gth + raw[2] - oth)
        self._push(self.odom_xy, self.pose[0], self.pose[1])

    def on_gt(self, msg):
        p = msg.pose
        x, y = p.position.x, p.position.y
        if self.gt is not None:
            step = math.hypot(x - self.gt[0], y - self.gt[1])
            if step < 0.6:          # same jump filter as extract_bag.py
                self.dist += step
        self.gt = (x, y, yaw_of(p.orientation))
        if self._push(self.gt_xy, x, y) and self.pose is not None:
            err = math.hypot(self.pose[0] - x, self.pose[1] - y)
            self.err.append((self.dist, err))

    def on_meas(self, color, msg):
        if self.pose is None:
            return
        x, y, th = self.pose
        d, b = msg.vector.x, msg.vector.y
        if not math.isfinite(d) or d <= 0 or d > 12:
            return
        ang = th + b
        self.rays.append((color, x, y, x + d * math.cos(ang), y + d * math.sin(ang)))
        self.rays = self.rays[-80:]
        self.counts[color] += 1

    def draw(self):
        if self.odom_xy:
            xs, ys = zip(*self.odom_xy)
            self.odom_line.set_data(xs, ys)
        if self.gt_xy:
            xs, ys = zip(*self.gt_xy)
            self.gt_line.set_data(xs, ys)
        if self.err:
            xs, ys = zip(*self.err)
            self.err_line.set_data(xs, ys)
            self.ax_err.set_xlim(0, max(70, xs[-1] + 2))
            self.ax_err.set_ylim(0, max(2.0, max(ys) * 1.1))
        if self.rays:
            self.ray_art.set_segments([[(r[1], r[2]), (r[3], r[4])] for r in self.rays])
            self.ray_art.set_colors([COLORS[r[0]] for r in self.rays])
        counts = ', '.join(f'{c}={n}' for c, n in self.counts.items())
        now = f'{self.err[-1][1]:.2f} m' if self.err else '—'
        self.status.set_text(f'odometry error now {now}    measurements  {counts}')
        self.fig.canvas.draw_idle()
        self.fig.canvas.flush_events()


def main():
    rclpy.init()
    node = LivePlot()
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
            node.draw()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
