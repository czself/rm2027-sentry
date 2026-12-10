#!/usr/bin/env python3
"""Global 2D scan-to-map relocalization with a Gaussian likelihood field.

Coarse search: 15 cm position grid x 4 deg yaw, top-15 distinct seeds.
Fine search : 2.5 cm / 1 deg around each seed.
Ranking     : 10 cm inlier ratio first, mean Gaussian likelihood second.

After publishing /initialpose the tool waits up to 4 s for TF map->base_link
and (if present) /gicp_healthy, then prints the final pose and the measured
/scan-to-map 10 cm inlier ratio.  It never publishes /cmd_vel.
"""

import math
import time

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformException, TransformListener

SIGMA_M = 0.12
COARSE_STEP_M = 0.15
COARSE_YAW_DEG = 4.0
COARSE_RAYS = 120
FINE_XY_STEP_M = 0.025
FINE_XY_HALF_M = 0.10
FINE_YAW_STEP_DEG = 1.0
FINE_YAW_HALF_DEG = 3.0
TOP_SEEDS = 15
INLIER_DIST_M = 0.10
MIN_RANGE_M = 0.35
MAX_RANGE_M = 12.0


def quat_to_yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def angle_diff(a, b):
    return math.atan2(math.sin(a - b), math.cos(a - b))


class Relocalizer(Node):

    def __init__(self):
        super().__init__('corridor_relocalizer')
        map_qos = QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL)
        scan_qos = QoSProfile(
            depth=5, reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE)
        health_qos = QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map_msg = None
        self.scan_msg = None
        self.gicp_healthy = None
        self.create_subscription(OccupancyGrid, '/map', self._map_cb, map_qos)
        self.create_subscription(LaserScan, '/scan', self._scan_cb, scan_qos)
        self.create_subscription(Bool, '/gicp_healthy', self._health_cb,
                                 health_qos)
        self.pub_init = self.create_publisher(
            PoseWithCovarianceStamped, '/initialpose', 10)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

    def _map_cb(self, msg):
        self.map_msg = msg

    def _scan_cb(self, msg):
        self.scan_msg = msg

    def _health_cb(self, msg):
        self.gicp_healthy = bool(msg.data)

    def wait_data(self, timeout=15.0):
        t0 = time.time()
        while time.time() - t0 < timeout:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.map_msg is not None and self.scan_msg is not None:
                return True
        return False

    @staticmethod
    def _scan_rays(scan, step=1):
        angles = scan.angle_min + np.arange(len(scan.ranges)) * scan.angle_increment
        ranges = np.asarray(scan.ranges, dtype=np.float32)
        keep = (np.isfinite(ranges)
                & (ranges >= max(scan.range_min, MIN_RANGE_M))
                & (ranges <= min(scan.range_max, MAX_RANGE_M)))
        angles = angles[keep][::step]
        ranges = ranges[keep][::step]
        return ranges * np.cos(angles), ranges * np.sin(angles)

    @staticmethod
    def _score(poses, dx, dy, likelihood, dist_m, res, ox, oy, w, h):
        """Return mean likelihood and 10 cm inlier ratio for each pose."""
        n = poses.shape[0]
        scores = np.zeros(n, dtype=np.float32)
        inliers = np.zeros(n, dtype=np.float32)
        nr = len(dx)
        if nr == 0 or n == 0:
            return scores, inliers
        chunk = max(1, min(n, 4000))
        for start in range(0, n, chunk):
            block = poses[start:start + chunk]
            yaw = block[:, 2][:, None]
            c, s = np.cos(yaw), np.sin(yaw)
            rx = c * dx[None, :] - s * dy[None, :]
            ry = s * dx[None, :] + c * dy[None, :]
            gx = np.floor((block[:, 0][:, None] + rx - ox) / res).astype(np.int32)
            gy = np.floor((block[:, 1][:, None] + ry - oy) / res).astype(np.int32)
            inb = (gx >= 0) & (gx < w) & (gy >= 0) & (gy < h)
            gxc = np.clip(gx, 0, w - 1)
            gyc = np.clip(gy, 0, h - 1)
            lik = np.where(inb, likelihood[gyc, gxc], 0.0)
            d = np.where(inb, dist_m[gyc, gxc], 1e3)
            scores[start:start + chunk] = lik.mean(axis=1)
            inliers[start:start + chunk] = (d <= INLIER_DIST_M).mean(axis=1)
        return scores, inliers

    def run(self):
        if not self.wait_data():
            print('ERROR: timeout waiting for /map and /scan')
            return 1

        m = self.map_msg
        w, h = m.info.width, m.info.height
        res = m.info.resolution
        ox = m.info.origin.position.x
        oy = m.info.origin.position.y
        grid = np.array(m.data, dtype=np.int8).reshape(h, w)
        occ = (grid >= 50).astype(np.uint8)
        free = (grid >= 0) & (grid < 20)
        dist_px = cv2.distanceTransform(1 - occ, cv2.DIST_L2, 5)
        dist_m = (dist_px * res).astype(np.float32)
        likelihood = np.exp(-0.5 * (dist_m / SIGMA_M) ** 2).astype(np.float32)
        print('Map %dx%d @ %.3fm | occupied=%d free=%d'
              % (w, h, res, int(occ.sum()), int(free.sum())))

        dx_c, dy_c = self._scan_rays(self.scan_msg,
                                     max(1, len(self.scan_msg.ranges) // COARSE_RAYS))
        dx_f, dy_f = self._scan_rays(self.scan_msg, 1)
        if len(dx_c) < 40:
            print('ERROR: too few valid scan rays (%d)' % len(dx_c))
            return 1

        # Candidate positions on a 15 cm grid over free cells.
        ys, xs = np.nonzero(free & (dist_m >= 0.10))
        step_cells = max(1, int(round(COARSE_STEP_M / res)))
        keep = (ys % step_cells == 0) & (xs % step_cells == 0)
        cand_x = (xs[keep] + 0.5) * res + ox
        cand_y = (ys[keep] + 0.5) * res + oy
        print('coarse candidates=%d | coarse rays=%d | fine rays=%d'
              % (len(cand_x), len(dx_c), len(dx_f)))

        yaws = np.deg2rad(np.arange(-180.0, 180.0, COARSE_YAW_DEG))
        seeds = []
        for yaw in yaws:
            poses = np.column_stack([cand_x, cand_y,
                                     np.full(len(cand_x), yaw, dtype=np.float64)])
            score, inlier = self._score(poses, dx_c, dy_c, likelihood,
                                        dist_m, res, ox, oy, w, h)
            order = np.lexsort((-score, -inlier))[:5]
            for i in order:
                seeds.append((float(inlier[i]), float(score[i]),
                              float(cand_x[i]), float(cand_y[i]), float(yaw)))
        seeds.sort(key=lambda t: (-t[0], -t[1]))

        distinct = []
        for seed in seeds:
            _, _, x, y, yaw = seed
            if all(math.hypot(x - sx, y - sy) > 0.30
                   or abs(angle_diff(yaw, syaw)) > 0.20
                   for _, _, sx, sy, syaw in distinct):
                distinct.append(seed)
            if len(distinct) >= TOP_SEEDS:
                break
        print('distinct coarse seeds=%d' % len(distinct))

        off_xy = np.arange(-FINE_XY_HALF_M, FINE_XY_HALF_M + 1e-9,
                           FINE_XY_STEP_M)
        off_yaw = np.deg2rad(np.arange(-FINE_YAW_HALF_DEG,
                                       FINE_YAW_HALF_DEG + 1e-9,
                                       FINE_YAW_STEP_DEG))
        refined = []
        for _, _, sx, sy, syaw in distinct:
            XX, YY = np.meshgrid(sx + off_xy, sy + off_xy)
            poses = []
            for dyaw in off_yaw:
                yaw = syaw + dyaw
                for x, y in zip(XX.ravel(), YY.ravel()):
                    poses.append((x, y, yaw))
            poses = np.asarray(poses, dtype=np.float64)
            score, inlier = self._score(poses, dx_f, dy_f, likelihood,
                                        dist_m, res, ox, oy, w, h)
            order = np.lexsort((-score, -inlier))[:1]
            i = int(order[0])
            refined.append((float(inlier[i]), float(score[i]),
                            float(poses[i, 0]), float(poses[i, 1]),
                            float(poses[i, 2])))
        refined.sort(key=lambda t: (-t[0], -t[1]))
        for i, (inlier, score, x, y, yaw) in enumerate(refined[:3]):
            print('  cand#%d: inlier=%.1f%% score=%.3f x=%.3f y=%.3f yaw=%.1fdeg'
                  % (i + 1, 100.0 * inlier, score, x, y,
                     math.degrees(yaw)))

        best_inlier, best_score, bx, by, byaw = refined[0]
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.pose.pose.position.x = bx
        msg.pose.pose.position.y = by
        msg.pose.pose.orientation.z = math.sin(byaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(byaw / 2.0)
        msg.pose.covariance[0] = 0.04
        msg.pose.covariance[7] = 0.04
        msg.pose.covariance[35] = 0.03
        for _ in range(3):
            msg.header.stamp = self.get_clock().now().to_msg()
            self.pub_init.publish(msg)
            for _ in range(3):
                rclpy.spin_once(self, timeout_sec=0.05)

        # Wait up to 4 s for the new pose to reach TF / GICP health.
        t0 = time.time()
        tf_pose = None
        while time.time() - t0 < 4.0:
            rclpy.spin_once(self, timeout_sec=0.1)
            try:
                tf = self.tf_buffer.lookup_transform('map', 'base_link',
                                                     Time())
                tx = tf.transform.translation.x
                ty = tf.transform.translation.y
                tyaw = quat_to_yaw(tf.transform.rotation)
                if (math.hypot(tx - bx, ty - by) < 0.50
                        and abs(angle_diff(tyaw, byaw)) < 0.35):
                    tf_pose = (tx, ty, tyaw)
            except TransformException:
                pass
            healthy_ok = (self.gicp_healthy is None or self.gicp_healthy)
            if tf_pose is not None and healthy_ok:
                break

        print('best pose: inlier=%.1f%% score=%.3f x=%.3f y=%.3f yaw=%.1fdeg'
              % (100.0 * best_inlier, best_score, bx, by,
                 math.degrees(byaw)))
        if self.gicp_healthy is not None:
            print('/gicp_healthy =', self.gicp_healthy)
        if tf_pose is not None:
            tx, ty, tyaw = tf_pose
            print('TF map->base_link: x=%.3f y=%.3f yaw=%.1fdeg'
                  % (tx, ty, math.degrees(tyaw)))
            # Measure the final /scan-to-map inlier ratio at the TF pose.
            poses = np.array([[tx, ty, tyaw]], dtype=np.float64)
            _, inlier = self._score(poses, dx_f, dy_f, likelihood, dist_m,
                                    res, ox, oy, w, h)
            print('final /scan-to-map 10cm inlier ratio: %.1f%%'
                  % (100.0 * inlier[0]))
        else:
            print('WARN: TF map->base_link did not converge within 4 s')
        return 0


def main():
    rclpy.init()
    node = Relocalizer()
    rc = node.run()
    node.destroy_node()
    rclpy.shutdown()
    raise SystemExit(rc)


if __name__ == '__main__':
    main()