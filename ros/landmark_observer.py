#!/usr/bin/env python3
"""Range-bearing measurements for the four corner landmarks (Lab 5 method).

Subscribes to /vision_<color>/corners (from landmark_vision_launch.py) and the
camera info, and publishes for each color
    /landmark_<color>/measurement  geometry_msgs/Vector3Stamped
        x = distance (m), y = bearing (rad, + = left), z = pixel height,
expressed in the camera optical frame; the header stamp is the image stamp.
Incomplete or near-edge silhouettes publish nothing (see vision_geometry.py).
"""

import rclpy
from geometry_msgs.msg import Vector3Stamped
from prob_rob_msgs.msg import Point2DArrayStamped
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo

from vision_geometry import landmark_pixels, project_landmark

COLORS = ('red', 'green', 'yellow', 'magenta')


class LandmarkObserver(Node):
    def __init__(self):
        super().__init__('slam_landmark_observer')
        self.height = float(self.declare_parameter('landmark_height_m', 0.5).value)
        self.camera_height = float(self.declare_parameter('camera_height_m', 0.103).value)
        self.optical_frame = self.declare_parameter(
            'camera_optical_frame', 'camera_rgb_optical_frame').value
        info_topic = self.declare_parameter('camera_info_topic', '/camera/camera_info').value
        self.info = None
        self.count = {c: 0 for c in COLORS}
        self.pubs = {c: self.create_publisher(Vector3Stamped, f'/landmark_{c}/measurement', 10)
                     for c in COLORS}
        self.create_subscription(CameraInfo, info_topic, self.on_info, 10)
        for c in COLORS:
            self.create_subscription(Point2DArrayStamped, f'/vision_{c}/corners',
                                     lambda msg, c=c: self.on_corners(c, msg), 10)
        self.create_timer(10.0, self.report)
        self.get_logger().info('Waiting for camera info and /vision_<color>/corners')

    def on_info(self, msg):
        if msg.width and msg.height and msg.p[0] > 0 and msg.p[5] > 0:
            self.info = msg

    def on_corners(self, color, msg):
        if self.info is None:
            return
        p = self.info.p
        blob = landmark_pixels(((pt.x, pt.y) for pt in msg.points),
                               self.info.width, self.info.height, p[0], p[5],
                               p[6], self.height, self.camera_height)
        result = project_landmark(blob, p[0], p[5], p[2], self.height)
        if result is None:
            return
        m = Vector3Stamped()
        m.header = msg.header
        m.header.frame_id = self.optical_frame
        m.vector.x = result.distance_m
        m.vector.y = result.bearing_rad
        m.vector.z = result.pixel.height
        self.pubs[color].publish(m)
        self.count[color] += 1

    def report(self):
        self.get_logger().info('measurements so far: ' +
                               ', '.join(f'{c}={n}' for c, n in self.count.items()))


def main():
    rclpy.init()
    node = LandmarkObserver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
