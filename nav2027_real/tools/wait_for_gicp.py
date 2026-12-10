#!/usr/bin/env python3
"""Wait for fresh, consecutive accepted GICP registrations and a usable TF."""

import argparse
import json
import time

import rclpy
from rclpy.duration import Duration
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
                 require_nav_inputs):
        super().__init__('wait_for_gicp_readiness')
        self.required = consecutive
        self.quality_timeout = quality_timeout
        self.health_timeout = health_timeout
        self.health = None
        self.health_wall = 0.0
        self.quality_wall = 0.0
        self.accepted_sequence = 0
        self.last_accepted_total = -1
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

    def on_health(self, message):
        self.health = bool(message.data)
        self.health_wall = time.monotonic()

    def on_scan(self, message):
        valid = (message.header.frame_id == 'base_link' and
                 len(message.ranges) > 0 and message.angle_increment > 0.0)
        if valid:
            self.scan_wall = time.monotonic()
            self.scan_sequence += 1
        else:
            self.scan_sequence = 0

    def on_odometry(self, message):
        if (message.header.frame_id == 'odom' and
                message.child_frame_id == 'base_link' and
                (message.header.stamp.sec != 0 or
                 message.header.stamp.nanosec != 0)):
            self.odom_wall = time.monotonic()

    def on_map(self, message):
        if (message.header.frame_id == 'map' and
                message.info.width > 0 and message.info.height > 0 and
                len(message.data) == message.info.width * message.info.height):
            self.map_received = True

    def on_quality(self, message):
        self.quality_wall = time.monotonic()
        try:
            quality = json.loads(message.data)
        except (TypeError, ValueError):
            self.accepted_sequence = 0
            self.last_reason = 'invalid_quality_json'
            return

        accepted = quality.get('accepted') is True
        accepted_total = quality.get('accepted_total')
        if not accepted:
            self.accepted_sequence = 0
            self.last_reason = str(quality.get('reason') or 'registration_rejected')
            return
        if not isinstance(accepted_total, int) or accepted_total <= self.last_accepted_total:
            self.accepted_sequence = 0
            self.last_reason = 'accepted_total_not_increasing'
            return

        self.last_accepted_total = accepted_total
        self.accepted_sequence += 1
        self.last_reason = ''
        print('GICP accepted sequence %d/%d (accepted_total=%d)' %
              (self.accepted_sequence, self.required, accepted_total), flush=True)

    def ready(self):
        now = time.monotonic()
        if self.accepted_sequence < self.required:
            return False
        if now - self.quality_wall > self.quality_timeout:
            self.accepted_sequence = 0
            self.last_reason = 'quality_stream_stale'
            return False
        if self.health is not True or now - self.health_wall > self.health_timeout:
            return False
        try:
            self.tf_buffer.lookup_transform(
                'map', 'odom', Time(), timeout=Duration(seconds=0.05))
        except TransformException:
            self.last_reason = 'map_to_odom_unavailable'
            return False
        if self.require_nav_inputs:
            if self.scan_sequence < 3 or now - self.scan_wall > 1.0:
                self.last_reason = 'fresh_scan_missing'
                return False
            if not self.map_received:
                self.last_reason = 'map_data_missing'
                return False
            if self.odom_wall == 0.0 or now - self.odom_wall > 0.5:
                self.last_reason = 'odometry_stale'
                return False
            try:
                self.tf_buffer.lookup_transform(
                    'map', 'base_link', Time(), timeout=Duration(seconds=0.05))
            except TransformException:
                self.last_reason = 'map_to_base_link_unavailable'
                return False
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
    if args.timeout <= 0 or args.consecutive < 1 or args.quality_timeout <= 0 or args.health_timeout <= 0:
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
