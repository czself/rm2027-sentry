#!/usr/bin/env python3
"""Wait for fresh, consecutive accepted GICP registrations and a usable TF."""

import argparse
import json
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, QoSProfile,
                       ReliabilityPolicy)
from rclpy.time import Time
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformException, TransformListener


class GicpReadiness(Node):
    def __init__(self, consecutive, quality_timeout, health_timeout,
                 require_nav_inputs, node_name='wait_for_gicp_readiness'):
        super().__init__(node_name)
        self.required = consecutive
        self.quality_timeout = quality_timeout
        self.health_timeout = health_timeout
        self.health = None
        self.health_wall = 0.0
        self.quality_wall = 0.0
        self.accepted_sequence = 0
        self.last_accepted_total = -1
        self.last_rejected_total = -1
        self.odom_stamp = self.scan_stamp = 0
        self.last_reason = 'awaiting_registration'
        self.require_nav_inputs = require_nav_inputs
        self.scan_wall = 0.0
        self.scan_sequence = 0
        self.odom_wall = 0.0
        self.map_received = False
        health_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        scan_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Bool, '/gicp_healthy', self.on_health, health_qos)
        self.create_subscription(String, '/gicp_quality', self.on_quality, 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, scan_qos)
        self.create_subscription(Odometry, '/odometry', self.on_odometry, 10)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, map_qos)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

    def stamp_fresh(self, stamp_ns, limit, future=0.1):
        age = (self.get_clock().now().nanoseconds - stamp_ns) * 1e-9
        return stamp_ns > 0 and -future <= age <= limit

    @staticmethod
    def stamp_ns(msg):
        stamp = msg.header.stamp
        if stamp.sec < 0 or not 0 <= stamp.nanosec < 1_000_000_000:
            return 0
        return stamp.sec * 1_000_000_000 + stamp.nanosec

    def on_health(self, message):
        now = time.monotonic()
        if not message.data or now - self.health_wall > self.health_timeout:
            self.accepted_sequence = 0
            self.last_reason = 'health_gap_or_failure'
        self.health = bool(message.data)
        self.health_wall = now

    def on_scan(self, message):
        now = time.monotonic()
        stamp = self.stamp_ns(message)
        if (message.header.frame_id != 'base_link' or not self.stamp_fresh(stamp, 1.0)
                or stamp <= self.scan_stamp or not 0 < message.angle_increment < math.inf
                or not 0 <= message.range_min < message.range_max < math.inf
                or not any(message.range_min <= r <= message.range_max
                           for r in message.ranges)):
            self.scan_sequence = 0
            return
        if now - self.scan_wall > 1.0 or stamp - self.scan_stamp > 1_000_000_000:
            self.scan_sequence = 0
        self.scan_wall, self.scan_stamp = now, stamp
        self.scan_sequence += 1

    def on_odometry(self, message):
        stamp = self.stamp_ns(message)
        pose = message.pose.pose
        p, q = pose.position, pose.orientation
        if (message.header.frame_id == 'odom' and message.child_frame_id == 'base_link'
                and self.stamp_fresh(stamp, 0.5) and stamp > self.odom_stamp
                and all(math.isfinite(v) for v in (p.x, p.y, p.z))
                and abs(sum(v * v for v in (q.x, q.y, q.z, q.w)) - 1.0) < 0.01):
            self.odom_wall, self.odom_stamp = time.monotonic(), stamp
        else:
            self.odom_wall = 0.0

    def on_map(self, message):
        # Static, transient-local map data need not have a recent header.
        self.map_received = (
            message.header.frame_id == 'map' and 0 < message.info.resolution < math.inf
            and message.info.width > 0 and message.info.height > 0
            and len(message.data) == message.info.width * message.info.height
            and 0 in message.data)

    def on_quality(self, message):
        now = time.monotonic()
        if now - self.quality_wall > self.quality_timeout:
            self.accepted_sequence = 0
        self.quality_wall = now
        try:
            quality = json.loads(message.data)
        except (TypeError, ValueError):
            quality = None
        if not isinstance(quality, dict):
            self.accepted_sequence = 0
            self.last_reason = 'invalid_quality_json'
            return
        accepted = quality.get('accepted_total')
        rejected = quality.get('rejected_total')
        if (quality.get('accepted') is not True or quality.get('converged') is not True
                or type(accepted) is not int or accepted < 1
                or type(rejected) is not int or rejected < 0):
            self.accepted_sequence = 0
            self.last_reason = str(quality.get('reason') or 'invalid_or_rejected_registration')
            return
        if (accepted, rejected) == (self.last_accepted_total, self.last_rejected_total):
            self.accepted_sequence = 0
            self.last_reason = 'duplicate_registration'
            return
        # A gap, an unseen rejection or a node restart begins a new streak.
        if accepted != self.last_accepted_total + 1 or rejected != self.last_rejected_total:
            self.accepted_sequence = 0
        self.last_accepted_total = accepted
        self.last_rejected_total = rejected
        self.accepted_sequence += 1
        self.last_reason = 'awaiting_consecutive_registrations'
        if self.accepted_sequence <= self.required:
            print('GICP accepted sequence %d/%d (accepted_total=%d)' %
                  (self.accepted_sequence, self.required, accepted), flush=True)

    def transform_ready(self, parent, child):
        try:
            tf = self.tf_buffer.lookup_transform(parent, child, Time())
        except TransformException:
            self.last_reason = f'{parent}_to_{child}_unavailable'
            return False
        # The GICP broadcaster timestamps map->odom at scan time + 100 ms.
        if not self.stamp_fresh(self.stamp_ns(tf), 0.5, 0.15 if parent == 'map' else 0.1):
            self.last_reason = f'{parent}_to_{child}_stale'
            return False
        return True

    def ready(self):
        now = time.monotonic()
        if self.health is not True or now - self.health_wall > self.health_timeout:
            self.accepted_sequence = 0
            if self.health is True:
                self.last_reason = 'health_stream_stale'
            return False
        if now - self.quality_wall > self.quality_timeout:
            self.accepted_sequence = 0
            self.last_reason = 'quality_stream_stale'
            return False
        if self.accepted_sequence < self.required or not self.transform_ready('map', 'odom'):
            return False
        if self.require_nav_inputs:
            return self.navigation_inputs_ready()
        self.last_reason = ''
        return True

    def navigation_inputs_ready(self):
        """Check the inputs shared by the GICP and AMCL navigation stacks."""
        now = time.monotonic()
        if (self.scan_sequence < 3 or now - self.scan_wall > 1.0
                or not self.stamp_fresh(self.scan_stamp, 1.0)):
            self.last_reason = 'fresh_scan_missing'
            return False
        if not self.map_received:
            self.last_reason = 'map_data_missing'
            return False
        if (not self.odom_wall or now - self.odom_wall > 0.5
                or not self.stamp_fresh(self.odom_stamp, 0.5)):
            self.last_reason = 'odometry_stale'
            return False
        if not (self.transform_ready('odom', 'base_link') and
                self.transform_ready('map', 'base_link')):
            return False
        self.last_reason = ''
        return True


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--label', default='nav3d')
    parser.add_argument('--timeout', type=float, default=90.0)
    parser.add_argument('--consecutive', type=int, default=5)
    parser.add_argument('--quality-timeout', type=float, default=1.5)
    parser.add_argument('--health-timeout', type=float, default=0.5)
    parser.add_argument('--require-nav-inputs', action='store_true',
                        help='also require fresh /scan, /odometry, /map, and map->base_link TF')
    args = parser.parse_args()
    if args.consecutive < 1 or not all(0 < t < math.inf for t in (
            args.timeout, args.quality_timeout, args.health_timeout)):
        parser.error('timeouts must be positive and consecutive must be at least one')

    rclpy.init()
    node = GicpReadiness(args.consecutive, args.quality_timeout,
                         args.health_timeout, args.require_nav_inputs)
    deadline = time.monotonic() + args.timeout
    last_status = 0.0
    result = 2
    try:
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
            if node.ready():
                print('[%s] GICP accepted sequence %d, healthy heartbeat, '
                      'map->odom and required navigation inputs are fresh; gate passed' %
                      (args.label, args.consecutive), flush=True)
                result = 0
                break
            now = time.monotonic()
            if now - last_status >= 5.0:
                last_status = now
                print('[%s] waiting: accepted_sequence=%d/%d reason=%s health=%s scan_sequence=%d' %
                      (args.label, node.accepted_sequence, args.consecutive,
                       node.last_reason,
                       str(node.health) if node.health is not None else 'unknown',
                       node.scan_sequence),
                      flush=True)
        if result != 0:
            print('[%s] GICP readiness timed out; Nav2 must remain stopped' %
                  args.label, flush=True)
    except KeyboardInterrupt:
        result = 130
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return result


if __name__ == '__main__':
    raise SystemExit(main())
