"""Pure geometry for Lab 5 camera landmark measurements.

Image coordinates increase rightward and downward. A positive bearing is left
of the camera forward axis, matching the lab handout.
"""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class PixelLandmark:
    center_x: float
    height: float
    width: float
    corners: int


@dataclass(frozen=True)
class Measurement:
    distance_m: float
    bearing_rad: float
    pixel: PixelLandmark


def landmark_pixels(points, image_width, image_height, fx, fy,
                    principal_y=None, landmark_height_m=None,
                    camera_height_m=None):
    """Estimate vertical extent and symmetry axis; reject incomplete blobs.

    Points are Shi-Tomasi corner coordinates from the color-filtered image.
    The two horizontal extremes estimate the symmetry axis, while vertical
    extremes estimate the height. A near-edge or implausibly thin/wide blob
    is dropped because one side of the cylinder may be missing.
    """
    pts = [(float(x), float(y)) for x, y in points
           if math.isfinite(float(x)) and math.isfinite(float(y))]
    if len(pts) < 4 or image_width <= 0 or image_height <= 0 or fx <= 0 or fy <= 0:
        return None
    xs = [p[0] for p in pts]
    ys = [p[1] for p in pts]
    xmin, xmax = min(xs), max(xs)
    ymin, ymax = min(ys), max(ys)
    width, height = xmax - xmin, ymax - ymin
    if width < 3 or height < 6:
        return None
    if xmin < 2 or xmax > image_width - 3 or ymin < 2 or ymax > image_height - 3:
        return None
    # Physical diameter/height = 0.2/0.5. Perspective and corners shift the
    # observed ratio, so these bounds are deliberately broad.
    aspect = width / height
    if not 0.20 * fx / fy <= aspect <= 0.95 * fx / fy:
        return None
    band = max(3.0, .10*height)
    top = [x for x, y in pts if y <= ymin+band]
    bottom = [x for x, y in pts if y >= ymax-band]
    if (len(top) < 2 or len(bottom) < 2 or
            max(top)-min(top) < .25*width or
            max(bottom)-min(bottom) < .25*width):
        return None
    if (principal_y is not None and landmark_height_m is not None
            and camera_height_m is not None):
        if not 0 < camera_height_m < landmark_height_m:
            return None
        # With an upright cylinder on level ground, the projected top and
        # bottom must straddle the principal row in a known proportion. This
        # catches a clipped top that ordinary bounding-box aspect can miss.
        expected_bottom = (principal_y +
                           camera_height_m / landmark_height_m * height)
        expected_top = (principal_y -
                        (landmark_height_m-camera_height_m) /
                        landmark_height_m * height)
        tolerance = max(8.0, .15*height)
        if abs(ymax-expected_bottom) > tolerance or abs(ymin-expected_top) > tolerance:
            return None
    return PixelLandmark((xmin + xmax) / 2, height, width, len(pts))


def project_landmark(pixel, fx, fy, cx, landmark_height_m):
    if pixel is None or fx <= 0 or fy <= 0 or landmark_height_m <= 0:
        return None
    theta = math.atan((cx - pixel.center_x) / fx)
    distance = landmark_height_m * fy / (pixel.height * math.cos(theta))
    if not math.isfinite(distance) or distance <= 0:
        return None
    return Measurement(distance, theta, pixel)


def wrapped_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def quat_multiply(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw*bx + ax*bw + ay*bz - az*by,
            aw*by - ax*bz + ay*bw + az*bx,
            aw*bz + ax*by - ay*bx + az*bw,
            aw*bw - ax*bx - ay*by - az*bz)


def quat_rotate(q, v):
    x, y, z, w = q
    qv = (v[0], v[1], v[2], 0.0)
    rotated = quat_multiply(quat_multiply(q, qv), (-x, -y, -z, w))
    return rotated[:3]


def true_measurement(base_position_world, base_quat_world,
                     camera_position_base, camera_quat_base,
                     landmark_position_world):
    """Use the ground-truth base pose and base->camera optical TF."""
    offset_world = quat_rotate(base_quat_world, camera_position_base)
    camera_world = tuple(a+b for a, b in zip(base_position_world, offset_world))
    q_world_camera = quat_multiply(base_quat_world, camera_quat_base)
    q_camera_world = (-q_world_camera[0], -q_world_camera[1],
                      -q_world_camera[2], q_world_camera[3])
    relative_world = tuple(a-b for a, b in zip(landmark_position_world, camera_world))
    x, _, z = quat_rotate(q_camera_world, relative_world)
    if z <= 0:
        return None
    return math.hypot(x, z), math.atan2(-x, z)
