#!/usr/bin/env python3
"""Estimate map -> base_link from fresh odom clouds, then seed GICP once.

Use --dry-run to inspect both hypotheses without publishing. For a known
symmetric field use --preset or specify a complete spawn ROI in map coordinates.
"""
import argparse
import math
import os
from pathlib import Path
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import read_points_numpy
from tf2_ros import Buffer, TransformException, TransformListener

from pose_match_3d import find_matches, rotate, verified_match
from prepare_3d_map import read_pcd


DEFAULT_SESSION = Path(__file__).resolve().parents[1] / 'maps3d' / 'corridor_20261211_040302'
DEFAULT_PCD = Path(os.getenv('NAV2027_MAP3D_SESSION', DEFAULT_SESSION)) / 'map_3d_clean.pcd'
SIDE_PRESETS = {
    'arena_spawn': (0.00, -0.40, 2.2),
    'rmul2027_red': (7.50, 2.05, 2.2),
    'rmul2027_blue': (1.50, -7.45, 2.2),
}


def arguments():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--pcd', default=DEFAULT_PCD)
    parser.add_argument('--cloud-topic', default='/cloud_registered_odom')
    parser.add_argument('--min-pts', type=int, default=35000)
    parser.add_argument('--collect-sec', type=float, default=2.5)
    parser.add_argument('--angle-step', type=int, default=3)
    parser.add_argument('--preset', choices=sorted(SIDE_PRESETS))
    parser.add_argument('--roi-x', type=float)
    parser.add_argument('--roi-y', type=float)
    parser.add_argument('--roi-radius', type=float)
    parser.add_argument('--dry-run', action='store_true')
    args = parser.parse_args()
    if not (0 < args.collect_sec < math.inf and args.min_pts >= 500):
        parser.error('need a positive timeout and at least 500 live points')
    default = SIDE_PRESETS[args.preset] if args.preset else (None, None, None)
    roi = tuple(v if v is not None else d for v, d in zip(
        (args.roi_x, args.roi_y, args.roi_radius), default))
    if roi in ((None, None, None), (None, None, 0.0)):
        args.roi = None
    elif any(v is None or not math.isfinite(v) for v in roi) or roi[2] <= 0:
        parser.error('provide a complete spawn ROI with a positive radius')
    else:
        args.roi = roi
    return args


class Initializer(Node):
    def __init__(self, args):
        super().__init__('auto_init_pose_3d')
        self.args = args
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.clouds = []
        self.count = self.last_stamp = 0
        self.create_subscription(PointCloud2, args.cloud_topic, self.on_cloud,
                                 qos_profile_sensor_data)
        self.pub = None if args.dry_run else self.create_publisher(
            PoseWithCovarianceStamped, '/initialpose', 10)

    def fresh(self, stamp):
        age = self.get_clock().now().nanoseconds - stamp
        return stamp > 0 and -100_000_000 <= age <= 500_000_000

    def on_cloud(self, msg):
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        if (msg.header.frame_id != 'odom' or not msg.width or
                stamp <= self.last_stamp or not self.fresh(stamp)):
            return
        if self.count < self.args.min_pts or len(self.clouds) < 3:
            cloud = read_points_numpy(msg, field_names=['x', 'y', 'z'], skip_nans=True)
            if len(cloud) == 0:
                return
            self.clouds.append(cloud)
            self.count += len(cloud)
        self.last_stamp = stamp

    def pose(self):
        try:
            tf = self.buffer.lookup_transform('odom', 'base_link', Time())
        except TransformException:
            return None
        if not self.fresh(Time.from_msg(tf.header.stamp).nanoseconds):
            return None
        p, q = tf.transform.translation, tf.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
        return np.array([p.x, p.y, yaw]) if np.isfinite([p.x, p.y, yaw]).all() else None

    def run(self, prior):
        end = time.monotonic() + self.args.collect_sec
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            if (self.count >= self.args.min_pts and len(self.clouds) >= 3
                    and self.fresh(self.last_stamp) and self.pose() is not None):
                break
        else:
            raise ValueError(f'insufficient fresh odom data ({self.count} points, '
                             f'{len(self.clouds)} clouds, need recent odom -> base_link)')
        start = self.pose()
        if start is None:
            raise ValueError('stale odom -> base_link')
        before = self.last_stamp
        matches = find_matches(np.concatenate(self.clouds), prior, start[:2],
                               self.args.angle_step, self.args.roi)
        for rank, m in enumerate(matches[:2], 1):
            heading = math.degrees(math.remainder(m.yaw + start[2], math.tau))
            print(f'[auto_init_pose_3d] #{rank} base=({m.x:.3f},{m.y:.3f},{heading:.1f}deg) '
                  f'med3D={m.median:.3f}m <15cm={m.hit15:.1%} <30cm={m.hit30:.1%}', flush=True)
        best = verified_match(matches)
        mx, my, yaw = best.map_from_odom(start[:2])

        # Matching can take several seconds. Drain old callbacks and require a
        # new sample before composing the result with the current odometry.
        end = time.monotonic() + 3.0
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.03)
            now = self.pose()
            if (self.last_stamp > before and self.fresh(self.last_stamp) and now is not None
                    and (self.pub is None or self.pub.get_subscription_count())):
                break
        else:
            raise ValueError('missing fresh cloud/TF or /initialpose subscriber after matching')
        bx, by = rotate(now[:2], yaw) + [mx, my]
        heading = math.remainder(yaw + now[2], math.tau)
        if self.args.roi:
            x, y, radius = self.args.roi
            if math.hypot(bx - x, by - y) > radius:
                raise ValueError('robot moved outside spawn ROI')
        print(f'[auto_init_pose_3d] map->odom=({mx:.3f},{my:.3f},{math.degrees(yaw):.2f}deg) '
              f'map->base_link=({bx:.3f},{by:.3f},{math.degrees(heading):.2f}deg)', flush=True)
        if self.pub is None:
            return
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = float(bx)
        msg.pose.pose.position.y = float(by)
        msg.pose.pose.orientation.z = math.sin(heading / 2)
        msg.pose.pose.orientation.w = math.cos(heading / 2)
        self.pub.publish(msg)
        print('[auto_init_pose_3d] published /initialpose', flush=True)
        until = time.monotonic() + 0.2
        while time.monotonic() < until:
            rclpy.spin_once(self, timeout_sec=0.05)


def main():
    args = arguments()
    prior, *_ = read_pcd(args.pcd)
    rclpy.init()
    node = Initializer(args)
    try:
        node.run(prior)
    except ValueError as exc:
        raise SystemExit(f'[auto_init_pose_3d] refused initialization: {exc}') from exc
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
