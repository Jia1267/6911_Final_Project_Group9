#!/usr/bin/env python3
"""Turn a recorded rosbag into the factor-graph input file run.npz.

    python3 extract_bag.py <bag_dir> [--out run.npz] [--min-obs-gap 0.5]

Reads /odom, /tb3/ground_truth/pose, /landmark_<color>/measurement and
/tf_static. Pose nodes are created
  * every 0.25 m or 10 deg of odometry motion, and
  * at the image time of each kept landmark measurement (one per landmark per
    --min-obs-gap seconds), so a measurement is attached to the pose at the
    instant the image was taken, not to a nearby keyframe.
Node poses are interpolated from wheel odometry. Ground truth is interpolated
at the same times and stored for evaluation only.

Each measurement is bias-corrected with the Lab 5 model (camera frame), then
moved from the camera to base_footprint using the camera offset from /tf_static.
"""

import argparse
import math
import subprocess
import sys
from pathlib import Path

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
from graph_slam import GT_LM, NAMES, MeasurementModel, between, compose, wrap  # noqa: E402
from vision_geometry import quat_multiply, quat_rotate  # noqa: E402


def stamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def read_bag(path):
    reader = rosbag2_py.SequentialReader()
    path = Path(path)
    storage = 'mcap' if any(path.glob('*.mcap')) or path.suffix == '.mcap' else 'sqlite3'
    if path.is_dir() and not (path / 'metadata.yaml').exists():
        # recorder was killed before closing the bag: rebuild its index first
        print(f'{path} has no metadata.yaml; running ros2 bag reindex')
        subprocess.run(['ros2', 'bag', 'reindex', str(path), '-s', storage], check=True)
    reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id=storage),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()}
    while reader.has_next():
        topic, raw, t_ns = reader.read_next()
        if topic in types:
            yield topic, deserialize_message(raw, types[topic]), t_ns * 1e-9


def camera_in_base(tf_static, base='base_footprint', camera='camera_rgb_optical_frame'):
    """Return (x, y, yaw of the optical axis) of the camera in the base frame."""
    parent = {}
    for msg in tf_static:
        for tf in msg.transforms:
            r, t = tf.transform.rotation, tf.transform.translation
            # this simulation publishes frame ids with a leading '/'
            parent[tf.child_frame_id.lstrip('/')] = (tf.header.frame_id.lstrip('/'),
                                                     (t.x, t.y, t.z), (r.x, r.y, r.z, r.w))
    chain, f = [], camera
    while f != base:
        if f not in parent:
            return None
        chain.append(parent[f]); f = parent[f][0]
    pos, q = (0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0)     # camera -> base, built child-up
    for _, t, r in chain:
        pos = tuple(a + b for a, b in zip(quat_rotate(r, pos), t))
        q = quat_multiply(r, q)
    fwd = quat_rotate(q, (0.0, 0.0, 1.0))               # optical z axis = viewing direction
    return pos[0], pos[1], math.atan2(fwd[1], fwd[0])


def interp_poses(t_src, poses, t):
    th = np.unwrap(poses[:, 2])
    return np.column_stack([np.interp(t, t_src, poses[:, 0]), np.interp(t, t_src, poses[:, 1]),
                            wrap(np.interp(t, t_src, th))])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bag')
    ap.add_argument('--out', help='default: <bag>/../run.npz')
    ap.add_argument('--min-obs-gap', type=float, default=0.5, help='s between kept sightings of one landmark')
    ap.add_argument('--kf-dist', type=float, default=0.25)
    ap.add_argument('--kf-angle', type=float, default=math.radians(10))
    ap.add_argument('--model', default=str(HERE / 'variance_model.json'))
    args = ap.parse_args()

    odom, gt, meas, tf_static = [], [], {c: [] for c in NAMES}, []
    for topic, msg, _ in read_bag(args.bag):
        if topic == '/odom':
            p = msg.pose.pose
            odom.append((stamp(msg), p.position.x, p.position.y, yaw(p.orientation)))
        elif topic == '/tb3/ground_truth/pose':
            p = msg.pose
            gt.append((stamp(msg), p.position.x, p.position.y, yaw(p.orientation)))
        elif topic == '/tf_static':
            tf_static.append(msg)
        elif topic.startswith('/landmark_') and topic.endswith('/measurement'):
            c = topic.split('_', 1)[1].split('/')[0]
            if c in meas:
                meas[c].append((stamp(msg), msg.vector.x, msg.vector.y))
    odom, gt = np.array(sorted(odom)), np.array(sorted(gt))
    # The ground-truth stream occasionally pairs a stamp with the wrong pose (a jump of
    # 0.1-0.2 m within a few tens of ms). Drop samples that imply an impossible speed.
    keep, last = [0], gt[0]
    for i in range(1, len(gt)):
        dt = gt[i, 0] - last[0]
        if dt > 0 and math.hypot(gt[i, 1] - last[1], gt[i, 2] - last[2]) <= 0.6 * dt + 0.01:
            keep.append(i); last = gt[i]
    if len(keep) < len(gt):
        print(f'dropped {len(gt) - len(keep)} inconsistent ground-truth samples (speed > 0.6 m/s)')
    gt = gt[keep]
    print(f'read {len(odom)} odom, {len(gt)} ground-truth, ' +
          ', '.join(f'{c}={len(v)}' for c, v in meas.items()) + ' measurements')
    if len(odom) < 2 or len(gt) < 2:
        sys.exit('bag is missing /odom or /tb3/ground_truth/pose')

    cam = camera_in_base(tf_static)
    if cam is None:
        print('WARNING: base_footprint -> camera_rgb_optical_frame not in /tf_static; '
              'assuming the camera is at the robot origin')
        cam = (0.0, 0.0, 0.0)
    print(f'camera in base_footprint: x={cam[0]:.3f} y={cam[1]:.3f} yaw={cam[2]:.3f}')

    t_lo, t_hi = max(odom[0, 0], gt[0, 0]), min(odom[-1, 0], gt[-1, 0])
    # Odometry frame -> world: anchor the first odometry pose at the known start pose.
    start = interp_poses(gt[:, 0], gt[:, 1:], [t_lo])[0]
    o0 = interp_poses(odom[:, 0], odom[:, 1:], [t_lo])[0]
    odom_w = np.array([compose(start, between(o0, p)) for p in odom[:, 1:]])

    # Node times: odometry keyframes + kept measurement times.
    times, last = [t_lo], o0
    for t, *p in odom:
        if t_lo < t <= t_hi:
            rel = between(last, p)
            if math.hypot(rel[0], rel[1]) >= args.kf_dist or abs(rel[2]) >= args.kf_angle:
                times.append(t); last = np.array(p)
    kept = []
    for li, c in enumerate(NAMES):
        prev = -1e9
        for t, d, b in sorted(meas[c]):
            if t_lo <= t <= t_hi and t - prev >= args.min_obs_gap:
                kept.append((t, li, d, b)); prev = t
    times = np.unique(np.round(np.concatenate([times, [k[0] for k in kept]]), 6))
    index = {t: i for i, t in enumerate(times)}

    model = MeasurementModel(args.model)
    poses_o = interp_poses(odom[:, 0], odom_w, times)
    poses_g = interp_poses(gt[:, 0], gt[:, 1:], times)
    obs, dropped, err = [], 0, []
    for t, li, d, b in kept:
        r = model.correct(d, b)
        if r is None:
            dropped += 1
            continue
        d, b, vd, vb = r
        # camera-frame (d, b) -> point in base frame -> range-bearing from base origin
        px = cam[0] + d * math.cos(cam[2] + b)
        py = cam[1] + d * math.sin(cam[2] + b)
        rb, bb = math.hypot(px, py), math.atan2(py, px)
        k = index[round(t, 6)]
        obs.append((k, li, rb, bb, vd, vb))
        g = poses_g[k]
        lx, ly = GT_LM[li]
        err.append((rb - math.hypot(lx - g[0], ly - g[1]),
                    wrap(bb - (math.atan2(ly - g[1], lx - g[0]) - g[2]))))
    err = np.array(err)
    print(f'{len(times)} pose nodes, {len(obs)} observations kept '
          f'({dropped} outside the Lab 5 model range)')
    if len(err):
        print(f'measurement error vs ground truth after bias correction: '
              f'range {err[:, 0].mean():+.3f} ± {err[:, 0].std():.3f} m, '
              f'bearing {err[:, 1].mean():+.4f} ± {err[:, 1].std():.4f} rad')

    out = Path(args.out) if args.out else Path(args.bag).resolve().parent / 'run.npz'
    np.savez(out, odom=poses_o, gt=poses_g, obs=np.array(obs).reshape(-1, 6),
             start=start, times=times, camera=np.array(cam), meas_error=err)
    print(f'wrote {out}')


if __name__ == '__main__':
    main()
