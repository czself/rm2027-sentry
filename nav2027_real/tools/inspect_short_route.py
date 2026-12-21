#!/usr/bin/env python3
"""Inspect time-matched laser returns along one short, straight map segment.

Read-only. Never publishes a velocity, changes the collision monitor, or sends
a goal. Hold counts are retrospective statistics, not motion permits.
"""
import argparse
from collections import deque
import json
import math
from pathlib import Path
import time

import numpy as np


def measure(points, pose, target, margin=0.475):
    """Return one row per scan point ahead of the current pose inside the margin."""
    points = np.asarray(points, dtype=float)
    pose, target = np.asarray(pose, dtype=float), np.asarray(target, dtype=float)
    if (points.ndim != 2 or points.shape[1] != 2 or not len(points)
            or pose.shape != (3,) or target.shape != (2,)
            or not all(np.isfinite(v).all() for v in (points, pose, target))
            or not 0 < margin < math.inf):
        raise ValueError('missing or non-finite scan, pose, target or margin')
    delta = target - pose[:2]
    length = np.linalg.norm(delta)
    if not 0.001 < length < math.inf:
        raise ValueError('no segment to inspect')
    forward = delta / length
    rel = points - pose[:2]
    along = rel @ forward
    side = rel @ np.array([-forward[1], forward[0]])
    # Beyond the goal, use Euclidean distance to the end cap, not an infinite line.
    distance = np.hypot(side, along - along.clip(0, length))
    ahead = along > 0
    if not ahead.any():
        raise ValueError('no forward returns')
    idx = np.flatnonzero(ahead & (distance < margin))
    bearing = np.arctan2(rel[idx, 1], rel[idx, 0]) - pose[2]
    bearing = np.degrees(np.arctan2(np.sin(bearing), np.cos(bearing)))
    ranges = np.linalg.norm(rel[idx], axis=1)
    return float(distance[ahead].min()), np.column_stack(
        (points[idx], bearing, ranges, distance[idx], along[idx], side[idx]))


def analyze(points, poses, target, stamps=None):
    """Report every first-frame stop and whether evidence persists in later scans."""
    if (points.ndim != 2 or points.shape[1] != 3 or poses.ndim != 2
            or poses.shape[1] != 3 or len(poses) == 0):
        raise ValueError('expected N x 3 map points (x,y,frame) and M x 3 poses')
    frames = points[:, 2]
    if (not np.isfinite(frames).all() or np.any(frames != np.floor(frames))
            or np.any(np.diff(frames) < 0) or np.any(frames < 0)
            or np.any(frames >= len(poses))):
        raise ValueError('invalid frame indices')
    if stamps is not None and (
            stamps.shape != (len(poses),) or not np.issubdtype(stamps.dtype, np.integer)
            or np.any(stamps <= 0) or np.any(stamps[1:] <= stamps[:-1])):
        raise ValueError('invalid scan stamps')
    offsets = np.searchsorted(frames, np.arange(len(poses)+1))
    events, minimum = [], math.inf
    hit_count = streak = max_streak = hold = hold_frames = gaps = 0
    for i, pose in enumerate(poses):
        if stamps is not None and i and stamps[i] - stamps[i-1] > 250_000_000:
            gaps += 1
            streak = 0
            if hold:
                hold = 3
        nearest, hits = measure(points[offsets[i]:offsets[i+1], :2], pose, target)
        minimum = min(minimum, nearest)
        if len(hits):
            hit_count += 1
            streak += 1
            max_streak = max(max_streak, streak)
            hold = 3
            events.append({
                'frame': i, 'stamp_ns': int(stamps[i]) if stamps is not None else None,
                'pose': pose.tolist(), 'points': hits.tolist(),
                'repeat_or_cluster': bool(streak > 1 or len(hits) > 1),
                'inside_42cm_now': bool(np.any(hits[:, 3] <= .42)),
            })
        else:
            streak = 0
            hold = max(hold - 1, 0)
        if hold:
            hold_frames += 1
    return {
        'target': list(map(float, target)), 'frames': len(poses), 'hit_frames': hit_count,
        'max_consecutive_hits': max_streak, 'min_segment_distance_m': minimum,
        'frames_with_repeat_or_cluster': sum(e['repeat_or_cluster'] for e in events),
        'frames_inside_42cm_now': sum(e['inside_42cm_now'] for e in events),
        'hold_frames_if_three_clear_required': hold_frames,
        'timestamp_gaps_over_250ms': gaps if stamps is not None else None,
        'columns': ['map_x', 'map_y', 'bearing_deg', 'range_m', 'segment_distance_m',
                    'along_m', 'left_m'], 'events': events,
    }


def capture(seconds):
    # Keep ROS imports local so saved arrays can be inspected on a laptop.
    import rclpy
    from rclpy.time import Time
    from tf2_ros import TransformException
    from wait_for_gicp import GicpReadiness

    class Observer(GicpReadiness):
        def __init__(self):
            self.queue = deque()
            super().__init__(5, 1.5, .5, True, node_name='inspect_short_route')

        def on_scan(self, msg):
            super().on_scan(msg)
            if self.scan_sequence:
                self.queue.append(msg)

    rclpy.init()
    node = Observer()
    points, poses, stamps = [], [], []
    try:
        end = time.monotonic() + 10.
        while not node.ready() and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.03)
        if not node.ready():
            raise RuntimeError('no reliable pose: ' + node.last_reason)
        node.queue.clear()
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.025)
            if not node.ready():
                raise RuntimeError('lost navigation inputs: ' + node.last_reason)
            while node.queue:
                msg = node.queue[0]
                stamp = node.stamp_ns(msg)
                if not node.stamp_fresh(stamp, .35):
                    raise RuntimeError('no time-matched transform for recent scan')
                try:
                    tf = node.tf_buffer.lookup_transform(
                        'map', 'base_link', Time.from_msg(msg.header.stamp)).transform
                except TransformException:
                    break
                node.queue.popleft()
                t, q = tf.translation, tf.rotation
                yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
                r = np.asarray(msg.ranges, dtype=float)
                valid = np.isfinite(r) & (r >= msg.range_min) & (r <= msg.range_max)
                a = yaw + msg.angle_min + np.flatnonzero(valid)*msg.angle_increment
                points.append(np.column_stack((t.x+r[valid]*np.cos(a),
                                               t.y+r[valid]*np.sin(a),
                                               np.full(len(a), len(poses)))))
                poses.append((t.x, t.y, yaw))
                stamps.append(stamp)
        if len(stamps) < 3:
            raise RuntimeError('not enough time-matched scans')
        return np.vstack(points), np.asarray(poses), np.asarray(stamps, dtype=np.int64)
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('x', type=float)
    parser.add_argument('y', type=float)
    source = parser.add_mutually_exclusive_group()
    source.add_argument('--replay', type=Path, help='saved NPZ instead of live ROS input')
    source.add_argument('--seconds', type=float, default=15.)
    parser.add_argument('--save', type=Path, help='save input arrays to a new NPZ')
    parser.add_argument('--report', type=Path, help='save all hits to a new JSON file')
    args = parser.parse_args()
    if not all(math.isfinite(v) for v in (args.x, args.y)) or not 1 <= args.seconds <= 300:
        parser.error('finite goal and 1..300 seconds required')
    if args.replay:
        with np.load(args.replay, allow_pickle=False) as data:
            points, poses, stamps = data['points'], data['pose'], data.get('stamps')
    else:
        points, poses, stamps = capture(args.seconds)
    result = analyze(points, poses, [args.x, args.y], stamps)
    if args.save:
        with args.save.open('xb') as f:
            np.savez_compressed(f, points=points, pose=poses,
                                **({'stamps': stamps} if stamps is not None else {}))
    if args.report:
        with args.report.open('x', encoding='utf-8') as f:
            json.dump(result, f, indent=2, allow_nan=False)
    print(json.dumps({k: v for k, v in result.items() if k not in ('events', 'columns')}))


if __name__ == '__main__':
    main()
