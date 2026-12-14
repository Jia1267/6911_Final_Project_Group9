#!/usr/bin/env python3
"""Gazebo-only driver: loop a rectangle among the four landmarks.

At every corner the robot spins a full turn, because the camera only sees
landmarks within about ±0.45 rad of its axis. Steering uses wheel odometry
only, anchored at the known spawn pose, so nothing in the run uses ground
truth except the evaluation. Odometry drifts, so the real path drifts away
from the planned rectangle; that drift is what Graph-SLAM has to correct.

Parameters: laps (int, default 2), speed (m/s, 0.2), turn_rate (rad/s, 0.3).
Exits by itself when the last lap is done.
"""

import math
import time

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node

WAYPOINTS = [(5.0, -2.5), (5.0, 2.5), (-8.0, 2.5), (-8.0, -2.5)]
START = (-1.5, 0.0, 0.0)     # spawn pose in the launch file; /odom starts at (0, 0, 0)


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def clamp(v, lim):
    return max(-lim, min(lim, v))


class LoopDriver(Node):
    def __init__(self):
        super().__init__('slam_loop_driver')
        self.laps = int(self.declare_parameter('laps', 2).value)
        self.v = float(self.declare_parameter('speed', 0.2).value)
        self.w = float(self.declare_parameter('turn_rate', 0.3).value)
        self.pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.pose = None
        self.plan = []
        for _ in range(self.laps):
            for wp in WAYPOINTS:
                self.plan += [('face', wp), ('drive', wp), ('spin', None)]
        self.index = 0
        self.spun = 0.0
        self.last_yaw = None
        self.done = False
        self.t0 = time.monotonic()
        self.create_timer(0.05, self.tick)
        self.get_logger().info(f'{self.laps} laps, {len(self.plan)} steps; steering on odometry; waiting for /odom')

    def on_odom(self, msg):
        p = msg.pose.pose
        x, y, th = p.position.x, p.position.y, yaw(p.orientation)
        c, s = math.cos(START[2]), math.sin(START[2])
        self.pose = (START[0] + c * x - s * y, START[1] + s * x + c * y, wrap(START[2] + th))

    def send(self, v=0.0, w=0.0):
        cmd = TwistStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.header.frame_id = 'base_footprint'
        cmd.twist.linear.x, cmd.twist.angular.z = v, w
        self.pub.publish(cmd)

    def advance(self):
        kind, wp = self.plan[self.index]
        self.get_logger().info(f'step {self.index + 1}/{len(self.plan)} {kind} done '
                               f'at ({self.pose[0]:.2f}, {self.pose[1]:.2f}), '
                               f'{time.monotonic() - self.t0:.0f} s')
        self.index += 1
        self.spun, self.last_yaw = 0.0, None
        if self.index == len(self.plan):
            self.send()
            self.done = True

    def tick(self):
        if self.done or self.pose is None:
            return
        x, y, th = self.pose
        kind, wp = self.plan[self.index]
        if kind == 'face':
            e = wrap(math.atan2(wp[1] - y, wp[0] - x) - th)
            if abs(e) < 0.03:
                self.send(); self.advance(); return
            self.send(0.0, clamp(1.5 * e, self.w))
        elif kind == 'drive':
            dist = math.hypot(wp[0] - x, wp[1] - y)
            if dist < 0.1:
                self.send(); self.advance(); return
            e = wrap(math.atan2(wp[1] - y, wp[0] - x) - th)
            self.send(min(self.v, 0.8 * dist + 0.05), clamp(1.5 * e, self.w))
        else:  # spin one full turn counter-clockwise
            if self.last_yaw is not None:
                self.spun += wrap(th - self.last_yaw)
            self.last_yaw = th
            if self.spun >= 2 * math.pi:
                self.send(); self.advance(); return
            self.send(0.0, self.w)


def main():
    rclpy.init()
    node = LoopDriver()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
        node.get_logger().info('all laps finished')
    except KeyboardInterrupt:
        pass
    finally:
        node.send()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
