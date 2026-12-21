#!/usr/bin/env python3
"""Minimal synchronized read-only recorder for the next authorized nav test.

Records receive-time monotonic timestamps for the velocity chain, scan near
points, planned/reference paths, odometry, TF samples, action status, safety
flags and collision monitor log events so planning/tracking/smoothing/
speed-scale causes can be aligned.

Path topics verified on the live stack:
  /plan          global path from planner_server (RELIABLE, VOLATILE)
  /plan_smoothed global path from smoother_server (RELIABLE, VOLATILE)
  /local_plan    controller local reference path (RELIABLE, VOLATILE)
  /path is Point-LIO mapping trajectory, not a Nav2 planning path.

Optional --check-gates reuses the same subscriptions and reports live gates:
wait (bounded) for discovery plus the first message of /nav_active,
/gicp_healthy and raw /scan, then collect a real-time 2 s window. Stop-zone
points are computed in the raw /scan callback from the live YAML PolygonStop.
Missing channels are reported separately from False. On failure it prints a
clear report and exits non-zero; on success it keeps recording read-only.

Usage:
    python3 tools/record_motion_trace.py --out /tmp/nav_trace.jsonl [--duration 60]
    python3 tools/record_motion_trace.py --out /tmp/nav_trace.jsonl --check-gates
    python3 tools/record_motion_trace.py --out /tmp/obstacles.jsonl --scan-max-m 3.5 --costmaps

Costmap records contain a full OccupancyGrid or a rectangular update, with
signed int8 values in row-major order. Decode data_zlib_b64 with
zlib.decompress(base64.b64decode(...)). Apply updates to the last full grid
for the same topic, using x/y cell offsets. Header time is publication time,
not proof of when a particular scan was integrated.
"""
import argparse
import base64
import json
import math
import os
import time
import zlib

import rclpy
from action_msgs.msg import GoalStatusArray
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry, Path
from rcl_interfaces.msg import Log
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String
import tf2_ros

VEL_TOPICS = ("/cmd_vel_nav", "/cmd_vel_spin", "/cmd_vel_smoothed",
              "/cmd_vel_guarded", "/cmd_vel")
PATH_TOPICS = ("/plan", "/plan_smoothed", "/local_plan")
LOG_NODES = ("collision_monitor", "bt_navigator", "controller_server",
             "planner_server", "behavior_server", "spin_cmd_mixer")
GATE_KEYS = ("nav_active", "gicp_healthy", "scan")
GATE_WINDOW_S = 2.0
SCAN_FRESH_S = 0.35
SCAN_HEADER_MAX_AGE_S = 0.35
BOOL_FRESH_S = 0.5
STOP_POINT_LIMIT = 3
DEFAULT_DISCOVERY_TIMEOUT_S = 8.0
DEFAULT_PARAMS_YAML = os.path.normpath(os.path.join(
    os.path.dirname(os.path.abspath(__file__)),
    "..", "nav2", "nav2_params_corridor_real.yaml"))


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def load_stop_polygon(path):
    import yaml
    with open(path, "r") as f:
        data = yaml.safe_load(f)
    pts = data["collision_monitor"]["ros__parameters"]["PolygonStop"]["points"]
    if pts and isinstance(pts[0], (list, tuple)):
        xy = [(float(p[0]), float(p[1])) for p in pts]
    else:
        if len(pts) < 6 or len(pts) % 2 != 0:
            raise ValueError("PolygonStop points must be flat pairs")
        xy = [(float(pts[i]), float(pts[i + 1])) for i in range(0, len(pts), 2)]
    if len(xy) < 3:
        raise ValueError("PolygonStop needs at least 3 vertices")
    return xy


def point_in_polygon(x, y, poly):
    inside = False
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        if (y1 > y) != (y2 > y):
            x_cross = (x2 - x1) * (y - y1) / (y2 - y1) + x1
            if x < x_cross:
                inside = not inside
    return inside


def classify_scan_frame(ranges, angle_min, angle_increment, frame, stamp_s,
                        now_s, polygon, range_min, range_max, scan_max_m=0.85):
    """Validate one raw scan frame; invalid frames must never count as 0 points."""
    rmin = float(range_min)
    rmax = float(range_max)
    n = len(ranges)
    valid_ranges = 0
    near = []
    for i, r in enumerate(ranges):
        in_range = (math.isfinite(r) and r > 0.0 and
                    rmin <= r <= rmax)
        if in_range:
            valid_ranges += 1
        if math.isfinite(r) and 0.10 <= r <= scan_max_m:
            bearing = math.degrees(angle_min + i * angle_increment)
            near.append([round(bearing, 2), round(float(r), 3)])
    header_age = now_s - stamp_s
    reason = None
    if n == 0:
        reason = "empty_frame"
    elif valid_ranges == 0:
        reason = "no_valid_ranges"
    elif frame != "base_link":
        reason = "frame_not_base_link"
    elif (not math.isfinite(header_age) or
          abs(header_age) > SCAN_HEADER_MAX_AGE_S):
        reason = "stale_header"
    stop_points = None
    if reason is None and polygon is not None:
        stop_points = 0
        for i, r in enumerate(ranges):
            if not (math.isfinite(r) and r > 0.0 and rmin <= r <= rmax):
                continue
            a = angle_min + i * angle_increment
            if point_in_polygon(r * math.cos(a), r * math.sin(a), polygon):
                stop_points += 1
    return {"valid": reason is None, "reason": reason,
            "stop_points": stop_points, "frame": frame,
            "header_age": header_age, "n_ranges": n,
            "valid_ranges": valid_ranges, "near": near}


class TraceRecorder(Node):
    def __init__(self, out_path, stop_polygon=None, scan_max_m=0.85, costmaps=False):
        super().__init__("nav_motion_trace_recorder")
        self.out = open(out_path, "w", buffering=1)
        self.counts = {}
        self.last_path = {}
        self.stop_polygon = stop_polygon
        self.scan_max_m = scan_max_m
        self.gate_first_seen = {k: None for k in GATE_KEYS}
        self.gate_seen = {k: 0 for k in GATE_KEYS}
        self.gate_window_start = None
        self.gate_samples = {k: [] for k in GATE_KEYS}
        self.gate_scan_bad_frames = 0
        self.gate_scan_last_frame = None
        self.buf = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.buf, self, spin_thread=False)
        self.t0 = time.monotonic()

        best_effort = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        for topic in VEL_TOPICS:
            self.create_subscription(
                Twist, topic,
                lambda msg, t=topic: self.on_twist(t, msg), best_effort)
        self.create_subscription(
            LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
        self.create_subscription(
            Odometry, "/odometry", self.on_odom, best_effort)
        path_qos = QoSProfile(
            depth=10, reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE)
        for topic in PATH_TOPICS:
            self.create_subscription(
                Path, topic,
                lambda msg, t=topic: self.on_path(t, msg), path_qos)
        self.create_subscription(
            GoalStatusArray, "/navigate_to_pose/_action/status",
            lambda m: self.on_status("/navigate_to_pose", m), best_effort)
        self.create_subscription(
            GoalStatusArray, "/follow_path/_action/status",
            lambda m: self.on_status("/follow_path", m), best_effort)
        self.create_subscription(
            Bool, "/nav_active", self.on_nav_active, 10)
        self.create_subscription(
            Bool, "/gicp_healthy", self.on_gicp_healthy, 10)
        if costmaps:
            from map_msgs.msg import OccupancyGridUpdate
            from nav_msgs.msg import OccupancyGrid
            for topic in ("/scan_marking_input", "/scan_marking", "/scan_marking_global"):
                self.create_subscription(LaserScan, topic,
                    lambda m, t=topic: self.on_scan(m, t), qos_profile_sensor_data)
            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            for layer in ("global", "local"):
                topic = f"/{layer}_costmap/costmap"
                self.create_subscription(OccupancyGrid, topic,
                    lambda m, t=topic: self.on_grid(t, m, True), latched)
                self.create_subscription(OccupancyGridUpdate, topic + "_updates",
                    lambda m, t=topic: self.on_grid(t, m, False), path_qos)
            self.create_subscription(String, "/sentry_decision/state",
                lambda m: self.emit("/sentry_decision/state", {"data": m.data}), 10)
        self.create_subscription(Log, "/rosout", self.on_log, 50)
        self.create_timer(0.05, self.on_tf)

    def emit(self, kind, data, received=None):
        mono, wall = received or (time.monotonic(), time.time())
        self.out.write(json.dumps(
            {"t": round(mono - self.t0, 6),
             "wall": round(wall, 6),
             "src": kind, "d": data},
            separators=(",", ":")) + "\n")
        self.counts[kind] = self.counts.get(kind, 0) + 1

    def on_grid(self, topic, msg, full):
        received = time.monotonic(), time.time()
        stamp = msg.header.stamp
        info = msg.info if full else msg
        data = dict(stamp_ns=stamp.sec * 10**9 + stamp.nanosec,
                    stamp=stamp.sec + stamp.nanosec * 1e-9,
                    frame=msg.header.frame_id, full=full,
                    width=info.width, height=info.height,
                    x=0 if full else msg.x, y=0 if full else msg.y,
                    data_zlib_b64=base64.b64encode(zlib.compress(
                        msg.data.tobytes(), 1)).decode("ascii"))
        if full:
            origin = info.origin
            data.update(resolution=info.resolution,
                        origin=[origin.position.x, origin.position.y,
                                yaw_from_quat(origin.orientation)])
        self.emit("costmap:" + topic, data, received)

    def _gate_note(self, key, now, sample):
        self.gate_seen[key] += 1
        if self.gate_first_seen[key] is None:
            self.gate_first_seen[key] = now
            if all(v is not None for v in self.gate_first_seen.values()):
                self.gate_window_start = now
                self.gate_samples = {k: [] for k in GATE_KEYS}
        if self.gate_window_start is not None:
            if now - self.gate_window_start <= GATE_WINDOW_S:
                self.gate_samples[key].append((now, sample))

    def on_nav_active(self, msg):
        value = bool(msg.data)
        self._gate_note("nav_active", time.monotonic(), value)
        self.emit("/nav_active", {"data": value})

    def on_gicp_healthy(self, msg):
        value = bool(msg.data)
        self._gate_note("gicp_healthy", time.monotonic(), value)
        self.emit("/gicp_healthy", {"data": value})

    def on_twist(self, topic, msg):
        self.emit("twist:" + topic, {
            "vx": float(msg.linear.x), "vy": float(msg.linear.y),
            "wz": float(msg.angular.z)})

    def on_scan(self, msg, source="scan"):
        received = time.monotonic(), time.time()
        frame = str(msg.header.frame_id)
        stamp_s = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        now_s = self.get_clock().now().nanoseconds * 1e-9
        scan = classify_scan_frame(
            msg.ranges, float(msg.angle_min), float(msg.angle_increment),
            frame, stamp_s, now_s, self.stop_polygon if source == "scan" else None,
            float(msg.range_min), float(msg.range_max), self.scan_max_m)
        if source == "scan" and self.stop_polygon is not None:
            self.gate_scan_last_frame = frame
            self._gate_note("scan", time.monotonic(), scan)
        data = {
            "stamp": stamp_s,
            "stamp_ns": msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec,
            "scan_max_m": self.scan_max_m,
            "frame": frame,
            "angle_min_deg": round(math.degrees(float(msg.angle_min)), 3),
            "angle_inc_deg": round(math.degrees(float(msg.angle_increment)), 4),
            "near": scan["near"]}
        if scan["stop_points"] is not None:
            data["stop_points"] = scan["stop_points"]
        self.emit(source, data, received)

    def on_path(self, topic, msg):
        xy = [[round(float(p.pose.position.x), 5),
               round(float(p.pose.position.y), 5)] for p in msg.poses]
        key = (msg.header.frame_id, tuple((p[0], p[1]) for p in xy))
        changed = self.last_path.get(topic) != key
        self.last_path[topic] = key
        self.emit("path:" + topic, {
            "stamp_ns": int(msg.header.stamp.sec) * 10**9 + int(msg.header.stamp.nanosec),
            "stamp": msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9,
            "frame": msg.header.frame_id,
            "n": len(xy),
            "changed": changed,
            "xy": xy})

    def on_odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        tw = msg.twist.twist
        self.emit("odom", {
            "stamp": msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9,
            "x": float(p.x), "y": float(p.y), "yaw": round(yaw_from_quat(q), 5),
            "vx": float(tw.linear.x), "vy": float(tw.linear.y),
            "wz": float(tw.angular.z)})

    def on_status(self, action, msg):
        statuses = [[s.status, s.goal_info.stamp.sec + s.goal_info.stamp.nanosec * 1e-9]
                    for s in msg.status_list]
        goal_uuids = [bytes(s.goal_info.goal_id.uuid).hex()
                      for s in msg.status_list]
        if statuses:
            self.emit("action:" + action, {
                "statuses": statuses,
                "goal_uuids": goal_uuids})

    def on_log(self, msg):
        if msg.name in LOG_NODES:
            self.emit("log", {"node": msg.name, "level": int(msg.level),
                              "msg": msg.msg})

    def on_tf(self):
        for target, source in (("map", "base_link"), ("odom", "base_link")):
            try:
                tf = self.buf.lookup_transform(target, source, rclpy.time.Time())
            except Exception:
                continue
            tr, rot = tf.transform.translation, tf.transform.rotation
            self.emit(f"tf:{target}->{source}", {
                "x": float(tr.x), "y": float(tr.y),
                "yaw": round(yaw_from_quat(rot), 5),
                "stamp": tf.header.stamp.sec + tf.header.stamp.nanosec * 1e-9})

    def gate_evaluate(self, now, discovery_timeout=False):
        lines = []
        reasons = []
        if discovery_timeout:
            missing = [k for k in GATE_KEYS if self.gate_first_seen[k] is None]
            reasons.append("discovery_timeout")
            lines.append("[gates] FAIL discovery_timeout after %.2fs missing=%s"
                         % (now - self.t0, ",".join(missing) or "none"))
        for key in ("nav_active", "gicp_healthy"):
            samples = self.gate_samples[key]
            n = len(samples)
            if self.gate_first_seen[key] is None:
                lines.append("[gates] %s=missing n=0" % key)
                reasons.append(key + "_missing")
            elif self.gate_window_start is None:
                lines.append("[gates] %s=received_not_evaluated n=%d"
                             % (key, self.gate_seen[key]))
                reasons.append(key + "_not_evaluated")
            elif n == 0:
                lines.append("[gates] %s=missing window_samples=0" % key)
                reasons.append(key + "_missing")
            else:
                false_n = sum(1 for _, v in samples if not v)
                age = now - samples[-1][0]
                fresh = age <= BOOL_FRESH_S
                state = "False" if false_n > 0 else "True"
                lines.append(
                    "[gates] %s=%s n=%d false_samples=%d age=%.3fs fresh=%s (limit=%.2fs)"
                    % (key, state, n, false_n, age, fresh, BOOL_FRESH_S))
                if false_n > 0:
                    reasons.append(key + "_false")
                if not fresh:
                    reasons.append(key + "_stale")
        samples = self.gate_samples["scan"]
        n = len(samples)
        if self.gate_first_seen["scan"] is None:
            lines.append("[gates] scan=missing frames=0")
            reasons.append("scan_missing")
        elif self.gate_window_start is None:
            lines.append("[gates] scan=received_not_evaluated frames=%d"
                         % self.gate_seen["scan"])
            reasons.append("scan_not_evaluated")
        elif n == 0:
            lines.append("[gates] scan=missing window_frames=0")
            reasons.append("scan_missing")
        else:
            valid = [(t, s) for t, s in samples if s["valid"]]
            invalid = [(t, s) for t, s in samples if not s["valid"]]
            age = now - samples[-1][0]
            fresh = age <= SCAN_FRESH_S
            if valid:
                stop_max = max(s["stop_points"] for _, s in valid)
                stop_state = str(stop_max)
            else:
                stop_max = None
                stop_state = "invalid"
            last = samples[-1][1]
            lines.append(
                "[gates] scan_PolygonStop_max_points=%s frames=%d valid_frames=%d "
                "invalid_frames=%d age=%.3fs fresh=%s (limit=%.2fs) frame=%s "
                "header_age=%.3fs limit_points=%d"
                % (stop_state, n, len(valid), len(invalid), age, fresh,
                   SCAN_FRESH_S, self.gate_scan_last_frame,
                   float(last["header_age"]), STOP_POINT_LIMIT))
            for _, s in invalid:
                reasons.append("scan_" + str(s["reason"]))
            if stop_max is not None and stop_max > STOP_POINT_LIMIT:
                reasons.append("stop_points_exceeded")
            if not fresh:
                reasons.append("scan_stale")
        lines.append("[gates] %s%s"
                     % ("PASS" if not reasons else "FAIL reasons=",
                        "" if not reasons else ",".join(sorted(set(reasons)))))
        return lines, not reasons

    def close(self):
        self.out.close()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--scan-max-m", type=float, default=0.85,
                    help="maximum recorded scan range in metres (default 0.85)")
    ap.add_argument("--costmaps", action="store_true",
                    help="record marking scans, local/global grids, updates and decision state")
    ap.add_argument("--duration", type=float, default=0.0,
                    help="seconds to record after gates pass (0 = until Ctrl-C)")
    ap.add_argument("--check-gates", action="store_true",
                    help="require bounded discovery + fresh 2s live gate window")
    ap.add_argument("--discovery-timeout", type=float,
                    default=DEFAULT_DISCOVERY_TIMEOUT_S,
                    help="bounded wait for first nav_active/gicp_healthy/scan")
    ap.add_argument("--params-yaml", default=DEFAULT_PARAMS_YAML,
                    help="live Nav2 YAML containing PolygonStop points")
    args = ap.parse_args()
    if not math.isfinite(args.scan_max_m) or args.scan_max_m < 0.36:
        ap.error("--scan-max-m must be finite and at least 0.36")

    stop_polygon = None
    if args.check_gates:
        try:
            stop_polygon = load_stop_polygon(args.params_yaml)
        except Exception as exc:
            print("[gates] FAIL config: cannot load PolygonStop from %s: %s"
                  % (args.params_yaml, exc), flush=True)
            raise SystemExit(2)

    rclpy.init()
    node = TraceRecorder(args.out, stop_polygon=stop_polygon,
                         scan_max_m=args.scan_max_m, costmaps=args.costmaps)
    gate_passed = not args.check_gates
    exit_code = 0
    try:
        if args.check_gates:
            record_start = None
            gate_decided = False
            while rclpy.ok():
                rclpy.spin_once(node, timeout_sec=0.05)
                now = time.monotonic()
                if not gate_decided:
                    if node.gate_window_start is None:
                        if now - node.t0 >= args.discovery_timeout:
                            lines, ok = node.gate_evaluate(
                                now, discovery_timeout=True)
                            print("\n".join(lines), flush=True)
                            gate_decided = True
                            gate_passed = False
                            break
                        continue
                    if now - node.gate_window_start < GATE_WINDOW_S:
                        continue
                    lines, ok = node.gate_evaluate(now)
                    print("[gates] all_three_first_received_at=+%.3fs window=%.2fs"
                          % (node.gate_window_start - node.t0, GATE_WINDOW_S),
                          flush=True)
                    print("\n".join(lines), flush=True)
                    gate_decided = True
                    gate_passed = ok
                    if not ok:
                        break
                    record_start = now
                if (gate_decided and gate_passed and args.duration > 0.0 and
                        now - record_start >= args.duration):
                    break
        else:
            start = time.monotonic()
            while rclpy.ok():
                rclpy.spin_once(node, timeout_sec=0.05)
                if args.duration > 0.0 and time.monotonic() - start >= args.duration:
                    break
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        print(f"[trace] wrote {args.out} counts={node.counts}", flush=True)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    if args.check_gates and not gate_passed:
        exit_code = 1
    raise SystemExit(exit_code)


if __name__ == "__main__":
    main()
