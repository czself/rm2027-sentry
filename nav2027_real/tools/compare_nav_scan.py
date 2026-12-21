#!/usr/bin/env python3
"""Check isolated near returns for costmap marking only.

The real /scan and collision_monitor are untouched. A missing return is never
used as a clearing ray. Do not use the marking stream as a safety sensor.
"""
from copy import deepcopy
import math
import numpy as np


def global_speckles(ranges, increment, previous_ranges):
    """Drop transient singletons in the observed near-body noise band only."""
    if (previous_ranges is None or len(previous_ranges) != len(ranges)
            or len(ranges) < 8 or not 0 < increment < .03):
        return []
    r = np.asarray(ranges)
    candidates = np.flatnonzero((r > .355) & (r <= .42))
    if not len(candidates):
        return []
    # Test actual point separation, including rays across the +/- pi seam.
    # Keep even a pair, isolated returns repeated in the next scan, and groups
    # spanning missing bins. The previous scan is from before this filter.
    def points(values):
        idx = np.flatnonzero(np.isfinite(values) & (values > 0))
        a = idx * increment
        return values[idx, None] * np.column_stack((np.cos(a), np.sin(a)))

    support = np.vstack((points(r), points(np.asarray(previous_ranges))))
    remove = []
    for i in candidates:
        xy = r[i] * np.array([math.cos(i * increment), math.sin(i * increment)])
        if np.count_nonzero(np.sum((support - xy)**2, axis=1) <= .14**2) == 1:
            remove.append(int(i))
    return remove


def isolated_bins(ranges, angle_min, increment, cloud, previous, previous_ranges=None):
    """Find weak, isolated scan minima with no matching nearby 3D returns."""
    r = np.asarray(ranges)
    if (previous is None or len(cloud) == 0 or len(r) < 8
            or not np.isfinite(angle_min) or not 0 < increment < .03):
        return []
    # An empty near crop can come from a valid scan in open space. Only the
    # global planner can use this case, with a measured farther return.
    empty_crop = len(previous) == 0
    if empty_crop and (previous_ranges is None or len(previous_ranges) != len(r)
                       or len(cloud) != 1):
        return []
    candidates = np.flatnonzero((r > .355) & (r < .67))
    if not candidates.size:
        return []
    x, y, z, intensity = cloud.T
    radius = np.hypot(x, y)
    bins = np.floor((np.arctan2(y, x) - angle_min) / increment).astype(int)
    weak = []
    for i in candidates:
        if i < 3 or i+3 >= len(r):
            continue
        if empty_crop and not (.36 < r[i] < .41 and np.isfinite(previous_ranges[i])
                               and previous_ranges[i] > r[i] + .20):
            continue
        sides = r[i+np.array([[-3, -2, -1], [1, 2, 3]])]
        if not np.all(np.any(np.isfinite(sides) & (sides > r[i]+.08), axis=1)):
            continue
        match = np.flatnonzero((bins == i) & (np.abs(radius - r[i]) < .0002))
        if len(match) != 1:
            continue
        j = match[0]
        if not (0 < intensity[j] <= 5 and .12 <= z[j] <= .35):
            continue
        xy = cloud[j, :2]
        if np.count_nonzero(np.sum((cloud[:, :2] - xy)**2, axis=1) < .065**2) != 1:
            continue
        if not empty_crop and np.any(np.sum((previous[:, :2] - xy)**2, axis=1) < .065**2):
            continue
        weak.append(int(i))
    return weak


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import LaserScan, PointCloud2

    class CompareScan(Node):
        def __init__(self):
            super().__init__('compare_navigation_returns')
            topic = self.declare_parameter('marking_topic', '/nav_probe/scan').value
            if topic not in ('/scan_marking', '/nav_probe/scan'):
                raise ValueError('Invalid marking topic')
            self.pub = self.create_publisher(LaserScan, topic, 3)
            self.global_pub = None
            if topic == '/scan_marking' and self.declare_parameter('split_global', False).value:
                self.global_pub = self.create_publisher(LaserScan, '/scan_marking_global', 3)
            self.prev_scan = None
            self.pending = {}
            self.last_stamp = 0
            self.prev = None
            self.frames = self.hits = self.matched = 0
            self.create_subscription(PointCloud2, '/cloud_registered_body_scan',
                                     self.receive, qos_profile_sensor_data)
            self.create_subscription(LaserScan, '/scan_marking_input', self.receive, qos_profile_sensor_data)

        def publish_both(self, scan, global_only_bins=()):
            self.pub.publish(scan)
            if self.global_pub is not None:
                if global_only_bins:
                    scan = deepcopy(scan)
                    for i in global_only_bins:
                        scan.ranges[i] = math.nan
                self.global_pub.publish(scan)

        def receive(self, msg):
            stamp = Time.from_msg(msg.header.stamp).nanoseconds
            if msg.header.frame_id != 'base_link' or stamp <= self.last_stamp:
                return
            self.pending.setdefault(stamp, {})[type(msg)] = msg
            for t in sorted(list(self.pending)):
                pair = self.pending[t]
                if LaserScan in pair and PointCloud2 in pair:
                    self.compare(t, pair[LaserScan], pair[PointCloud2])
                elif stamp-t > 150_000_000 or len(self.pending) > 4:
                    self.prev = None
                    if LaserScan in pair:
                        self.publish_both(pair[LaserScan])
                else:
                    break
                del self.pending[t]
                self.last_stamp = t

        def compare(self, stamp, scan, cloud):
            fields = [(f.name, f.offset, f.datatype) for f in cloud.fields]
            if (cloud.point_step != 16 or cloud.is_bigendian
                    or cloud.row_step != cloud.width*16
                    or fields != [('x', 0, 7), ('y', 4, 7), ('z', 8, 7), ('intensity', 12, 7)]):
                self.prev = None
                self.publish_both(scan)
                return
            pts = np.frombuffer(cloud.data, dtype='<f4').reshape(-1, 4)
            pts = pts[np.isfinite(pts).all(axis=1) & (pts[:, 2] >= .12) & (pts[:, 2] <= 1.2)
                      & (np.abs(pts[:, 0]) < .8) & (np.abs(pts[:, 1]) < .8)]
            last = self.prev if 0 < stamp-self.last_stamp < 180_000_000 else None
            prev = self.prev_scan
            paired = (self.global_pub is not None and last is not None
                      and prev is not None and prev.angle_min == scan.angle_min
                      and prev.angle_increment == scan.angle_increment)
            prior = prev.ranges if paired and not len(last) else None
            idx = isolated_bins(scan.ranges, scan.angle_min, scan.angle_increment, pts, last, prior)
            # Never discard a group of near returns. Each of at most two
            # candidates must independently pass all spatial and time checks.
            if len(idx) > 2:
                idx = []
            # Keep the existing local marking policy in the open-space case.
            if prior is None:
                for i in idx:
                    scan.ranges[i] = math.nan
            global_only = set(idx) if prior is not None else set()
            if paired:
                global_only.update(global_speckles(scan.ranges, scan.angle_increment, prev.ranges))
            self.publish_both(scan, global_only)
            self.frames += 1
            self.hits += len(idx)
            self.matched += int(bool(idx))
            self.prev = pts
            self.prev_scan = scan
            if self.frames % 100 == 0:
                print('frames', self.frames, 'changed_frames', self.matched,
                      'isolated_points', self.hits, flush=True)

    rclpy.init()
    n = CompareScan()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
