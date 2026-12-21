#!/usr/bin/env python3
"""Read-only ROS2 Humble static-obstacle planning probe.

Only subscribes to scan/costmap/TF topics and sends ComputePathToPose planning
requests. It never publishes velocity commands, NavigateToPose goals, parameters,
map clears, or service start/stop requests.

Usage:
  python3 tools/probe_static_obstacle.py --out run.jsonl --x 1.2 --y -2.3
"""

import argparse
import json
import math
import queue
import threading
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose
from nav2_msgs.msg import Costmap
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
import tf2_ros

SCAN_TOPICS = ("/scan", "/scan_marking")
COSTMAP_TOPICS = ("/global_costmap/costmap_raw", "/local_costmap/costmap_raw")
GLOBAL_COSTMAP = "/global_costmap/costmap_raw"
TF_TIMEOUT_S = 0.20
BASELINE_CLEAR_FRAMES = 5
SCAN_OCCLUSION_POINTS = 5
LETHAL_COST = 254


def stamp_to_sec(stamp):
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def rotate_xy(q, x, y):
    qx, qy, qz, qw = q
    xr = (1.0 - 2.0 * (qy * qy + qz * qz)) * x + \
        2.0 * (qx * qy - qz * qw) * y
    yr = 2.0 * (qx * qy + qz * qw) * x + \
        (1.0 - 2.0 * (qx * qx + qz * qz)) * y
    return xr, yr


def quat_tuple(rotation):
    return (rotation.x, rotation.y, rotation.z, rotation.w)


def exact_transform(tf_buffer, target_frame, source_frame, stamp):
    """Lookup TF at the message stamp only; never fall back to latest TF."""
    if target_frame == source_frame:
        return (0.0, 0.0, 0.0, 0.0, 0.0, 1.0), None
    try:
        tf = tf_buffer.lookup_transform(
            target_frame, source_frame, Time.from_msg(stamp),
            timeout=Duration(seconds=TF_TIMEOUT_S))
    except Exception as exc:  # noqa: BLE001
        return None, str(exc)
    t = tf.transform.translation
    r = tf.transform.rotation
    return (float(t.x), float(t.y), float(r.x), float(r.y),
            float(r.z), float(r.w)), None


def apply_transform(transform, x, y):
    tx, ty, qx, qy, qz, qw = transform
    rx, ry = rotate_xy((qx, qy, qz, qw), x, y)
    return tx + rx, ty + ry


class JsonlLogger:
    def __init__(self, path):
        self._file = open(path, "w", encoding="utf-8")
        self._lock = threading.Lock()

    def emit(self, record):
        data = {"log_time": time.time()}
        data.update(record)
        line = json.dumps(data, ensure_ascii=False)
        with self._lock:
            self._file.write(line + "\n")
            self._file.flush()

    def close(self):
        with self._lock:
            self._file.flush()
            self._file.close()


class ProbeNode(Node):
    def __init__(self, args, logger, state, state_lock):
        super().__init__("probe_static_obstacle")
        self.args = args
        self.logger = logger
        self.state = state
        self.state_lock = state_lock
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.scan_queue = queue.Queue()
        self.costmap_queue = queue.Queue()
        self.scan_group = ReentrantCallbackGroup()
        self.costmap_group = ReentrantCallbackGroup()
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        for topic in SCAN_TOPICS:
            self.create_subscription(
                LaserScan, topic, self._make_scan_cb(topic), qos,
                callback_group=self.scan_group)
        for topic in COSTMAP_TOPICS:
            self.create_subscription(
                Costmap, topic, self._make_costmap_cb(topic), qos,
                callback_group=self.costmap_group)
        self.plan_client = ActionClient(
            self, ComputePathToPose, "compute_path_to_pose")

    def _make_scan_cb(self, topic):
        def callback(msg):
            # Callbacks only enqueue; TF work and JSONL I/O stay off the ROS callbacks.
            self.scan_queue.put(
                (topic, time.time(), time.monotonic(), msg))
        return callback

    def _make_costmap_cb(self, topic):
        def callback(msg):
            self.costmap_queue.put(
                (topic, time.time(), time.monotonic(), msg))
        return callback

    def process_scan(self, topic, recv_wall, recv_mono, msg):
        proc_wall = time.time()
        proc_mono = time.monotonic()
        source_time = stamp_to_sec(msg.header.stamp)
        frame_id = (msg.header.frame_id or "").strip() or "base_link"
        transform, error = exact_transform(
            self.tf_buffer, "map", frame_id, msg.header.stamp)
        if transform is None:
            self._record_skip(
                "scan", topic, source_time, recv_wall, recv_mono,
                proc_wall, proc_mono, frame_id,
                "tf_exact_stamp_unavailable: " + error)
            return

        rmin = float(msg.range_min)
        rmax = float(msg.range_max)
        angle_min = float(msg.angle_min)
        angle_inc = float(msg.angle_increment)
        roi_r2 = float(self.args.radius) ** 2
        roi_points = 0
        valid_ranges = 0
        nearest = None
        finite_scan_args = (
            math.isfinite(rmin) and math.isfinite(rmax) and
            math.isfinite(angle_min) and math.isfinite(angle_inc))
        if not finite_scan_args:
            self._record_skip(
                "scan", topic, source_time, recv_wall, recv_mono,
                proc_wall, proc_mono, frame_id, "invalid_scan_metadata")
            return
        for i, r in enumerate(msg.ranges):
            r = float(r)
            if (not math.isfinite(r) or r <= 0.0 or
                    r < rmin or r > rmax):
                continue
            valid_ranges += 1
            theta = angle_min + float(i) * angle_inc
            bx = r * math.cos(theta)
            by = r * math.sin(theta)
            mx, my = apply_transform(transform, bx, by)
            dx = mx - float(self.args.x)
            dy = my - float(self.args.y)
            d2 = dx * dx + dy * dy
            if d2 <= roi_r2:
                roi_points += 1
                dist = math.sqrt(d2)
                if nearest is None or dist < nearest:
                    nearest = dist

        record = {
            "event": "scan",
            "topic": topic,
            "source_time": source_time,
            "recv_time": recv_wall,
            "recv_mono": recv_mono,
            "process_time": proc_wall,
            "frame_id": frame_id,
            "total_ranges": len(msg.ranges),
            "valid_ranges": valid_ranges,
            "roi_points": roi_points,
            "roi_min_dist_m": nearest,
            "roi_radius_m": float(self.args.radius),
        }
        self.logger.emit(record)
        self._update_scan_trigger(topic, source_time, recv_wall, proc_wall,
                                  roi_points, nearest)

    def process_costmap(self, topic, recv_wall, recv_mono, msg):
        proc_wall = time.time()
        proc_mono = time.monotonic()
        source_time = stamp_to_sec(msg.header.stamp)
        frame_id = (msg.header.frame_id or "").strip()
        if not frame_id:
            self._record_skip(
                "costmap", topic, source_time, recv_wall, recv_mono,
                proc_wall, proc_mono, "", "empty_frame_id")
            return
        if frame_id == "map":
            transform = (0.0, 0.0, 0.0, 0.0, 0.0, 1.0)
            error = None
        else:
            # Transform ROI center from map into the costmap frame at msg stamp.
            transform, error = exact_transform(
                self.tf_buffer, frame_id, "map", msg.header.stamp)
        if transform is None:
            self._record_skip(
                "costmap", topic, source_time, recv_wall, recv_mono,
                proc_wall, proc_mono, frame_id,
                "tf_map_to_costmap_exact_stamp_unavailable: " + error)
            return

        meta = msg.metadata
        resolution = float(meta.resolution)
        size_x = int(meta.size_x)
        size_y = int(meta.size_y)
        data = msg.data
        if (not math.isfinite(resolution) or resolution <= 0.0 or
                size_x <= 0 or size_y <= 0 or
                len(data) != size_x * size_y):
            self._record_skip(
                "costmap", topic, source_time, recv_wall, recv_mono,
                proc_wall, proc_mono, frame_id, "invalid_costmap_grid")
            return

        cx, cy = apply_transform(
            transform, float(self.args.x), float(self.args.y))
        origin = meta.origin
        ox = float(origin.position.x)
        oy = float(origin.position.y)
        oq = quat_tuple(origin.orientation)
        # Undo grid-origin rotation to get ROI center in grid-local coordinates.
        inv_q = (-oq[0], -oq[1], -oq[2], oq[3])
        local_cx, local_cy = rotate_xy(inv_q, cx - ox, cy - oy)
        radius = float(self.args.radius)
        r_eps = radius + 1e-9
        i0 = max(0, int(math.floor((local_cx - radius) / resolution - 0.5)))
        i1 = min(size_x - 1,
                 int(math.ceil((local_cx + radius) / resolution - 0.5)))
        j0 = max(0, int(math.floor((local_cy - radius) / resolution - 0.5)))
        j1 = min(size_y - 1,
                 int(math.ceil((local_cy + radius) / resolution - 0.5)))
        roi_cells = 0
        lethal_254 = 0
        for j in range(j0, j1 + 1):
            cell_y = (j + 0.5) * resolution
            row = j * size_x
            for i in range(i0, i1 + 1):
                cell_x = (i + 0.5) * resolution
                if math.hypot(cell_x - local_cx, cell_y - local_cy) <= r_eps:
                    roi_cells += 1
                    if int(data[row + i]) == LETHAL_COST:
                        lethal_254 += 1
        record = {
            "event": "costmap",
            "topic": topic,
            "source_time": source_time,
            "recv_time": recv_wall,
            "recv_mono": recv_mono,
            "process_time": proc_wall,
            "frame_id": frame_id,
            "size_x": size_x,
            "size_y": size_y,
            "resolution": resolution,
            "roi_cells": roi_cells,
            "roi_lethal_254_cells": lethal_254,
            "roi_radius_m": radius,
        }
        self.logger.emit(record)
        if topic == GLOBAL_COSTMAP:
            self._update_global_trigger(
                source_time, recv_wall, proc_wall, lethal_254)

    def _record_skip(self, kind, topic, source_time, recv_wall, recv_mono,
                     proc_wall, proc_mono, frame_id, reason):
        self.logger.emit({
            "event": "skip",
            "kind": kind,
            "topic": topic,
            "source_time": source_time,
            "recv_time": recv_wall,
            "recv_mono": recv_mono,
            "process_time": proc_wall,
            "frame_id": frame_id,
            "reason": reason,
        })

    def _update_scan_trigger(self, topic, source_time, recv_wall, proc_wall,
                             roi_points, nearest):
        with self.state_lock:
            self.state["scan_frames"] += 1
            if topic != "/scan":
                return
            streak = self.state["clear_streak"].get(topic, 0)
            if roi_points >= SCAN_OCCLUSION_POINTS:
                self.state["clear_streak"][topic] = 0
                if (self.state["baseline_done"] and
                        topic in self.state["baseline_clear_topics"] and
                        not self.state["scan_occluded"]):
                    self.state["scan_occluded"] = True
                    info = {
                        "topic": topic,
                        "source_time": source_time,
                        "recv_time": recv_wall,
                        "detected_time": proc_wall,
                        "roi_points": roi_points,
                        "roi_min_dist_m": nearest,
                    }
                    self.state["scan_occlusion"] = info
                    self.logger.emit(
                        dict({"event": "scan_occlusion"}, **info))
                    print(
                        "[probe] scan_occlusion topic=%s source_time=%.3f "
                        "recv_time=%.3f detected_time=%.3f roi_points=%d "
                        "roi_min_dist_m=%s" % (
                            topic, source_time, recv_wall, proc_wall,
                            roi_points,
                            "None" if nearest is None else "%.3f" % nearest),
                        flush=True)
            else:
                streak += 1
                self.state["clear_streak"][topic] = streak
                if (self.state["baseline_done"] and
                        streak >= BASELINE_CLEAR_FRAMES):
                    self.state["baseline_clear_topics"].add(topic)

    def _update_global_trigger(self, source_time, recv_wall, proc_wall,
                               lethal_254):
        with self.state_lock:
            self.state["global_costmap_frames"] += 1
            self.state["latest_global_lethal"] = lethal_254
            scan_occlusion = self.state["scan_occlusion"]
            if (self.state["baseline_done"] and
                    self.state["scan_occluded"] and
                    scan_occlusion is not None and
                    source_time >= scan_occlusion["source_time"] and
                    not self.state["trigger_ready"] and
                    not self.state["trigger_sent"]):
                baseline = self.state["baseline_global_lethal"]
                if baseline is None:
                    baseline = 0
                if lethal_254 > baseline:
                    info = {
                        "topic": GLOBAL_COSTMAP,
                        "source_time": source_time,
                        "recv_time": recv_wall,
                        "detected_time": proc_wall,
                        "roi_lethal_254_cells": lethal_254,
                        "baseline_global_roi_lethal_254_cells": baseline,
                    }
                    self.state["trigger_ready"] = True
                    self.state["trigger_info"] = info
                    self.logger.emit(
                        dict({"event": "global_roi_lethal_added"}, **info))
                    print(
                        "[probe] global_roi_lethal_added source_time=%.3f "
                        "recv_time=%.3f detected_time=%.3f "
                        "roi_lethal_254_cells=%d baseline=%d" % (
                            source_time, recv_wall, proc_wall,
                            lethal_254, baseline),
                        flush=True)


def wait_future(future, timeout_s):
    deadline = time.monotonic() + timeout_s
    while not future.done() and time.monotonic() < deadline:
        time.sleep(0.02)
    return future.done()


def send_plan_request(node, args, kind, logger, state, state_lock):
    goal = ComputePathToPose.Goal()
    goal.goal = PoseStamped()
    goal.goal.header.frame_id = "map"
    goal.goal.header.stamp = node.get_clock().now().to_msg()
    goal.goal.pose.position.x = float(args.goal_x)
    goal.goal.pose.position.y = float(args.goal_y)
    goal.goal.pose.orientation.w = 1.0
    goal.start = PoseStamped()
    goal.start.header.frame_id = "map"
    goal.start.header.stamp = goal.goal.header.stamp
    goal.start.pose.orientation.w = 1.0
    goal.planner_id = "GridBased"
    goal.use_start = False

    send_wall = time.time()
    send_mono = time.monotonic()
    record = {
        "event": "action",
        "kind": kind,
        "planner_id": "GridBased",
        "use_start": False,
        "goal": [float(args.goal_x), float(args.goal_y)],
        "send_time": send_wall,
        "send_mono": send_mono,
        "accepted": False,
        "success": False,
        "status": None,
        "error_code": None,
        "error_msg": "",
        "receive_time": None,
        "path_xy": [],
        "path_point_count": 0,
        "min_dist_to_roi_m": None,
        "goal_error_m": None,
    }
    try:
        goal_future = node.plan_client.send_goal_async(goal)
        if not wait_future(goal_future, 8.0):
            record["error_msg"] = "goal_response_timeout"
        else:
            goal_handle = goal_future.result()
            accepted = bool(goal_handle is not None and goal_handle.accepted)
            record["accepted"] = accepted
            if not accepted:
                record["error_msg"] = "goal_rejected"
            else:
                result_future = goal_handle.get_result_async()
                if not wait_future(result_future, 15.0):
                    record["error_msg"] = "result_timeout"
                else:
                    response = result_future.result()
                    record["receive_time"] = time.time()
                    record["status"] = int(response.status)
                    result = response.result
                    if result is not None:
                        record["error_code"] = int(
                            getattr(result, "error_code", 0))
                        record["error_msg"] = str(
                            getattr(result, "error_msg", ""))
                        path = result.path
                        xy = [[float(p.pose.position.x),
                               float(p.pose.position.y)]
                              for p in path.poses]
                        record["path_xy"] = xy
                        record["path_point_count"] = len(xy)
                        if xy:
                            record["min_dist_to_roi_m"] = min(
                                math.hypot(px - float(args.x),
                                           py - float(args.y))
                                for px, py in xy)
                            record["goal_error_m"] = math.hypot(
                                xy[-1][0] - float(args.goal_x),
                                xy[-1][1] - float(args.goal_y))
                        record["success"] = bool(
                            record["status"] == GoalStatus.STATUS_SUCCEEDED and
                            record["error_code"] == 0 and xy)
    except Exception as exc:  # noqa: BLE001
        record["error_msg"] = "action_exception: " + str(exc)

    if record["receive_time"] is None:
        record["receive_time"] = time.time()
    logger.emit(record)
    with state_lock:
        state["actions"][kind] = record
    return record


def print_action_result(kind, record):
    print(
        "[probe] %s action status=%s accepted=%s success=%s "
        "receive_time=%.3f point_count=%d min_dist_to_roi_m=%s "
        "goal_error_m=%s" % (
            kind, record["status"], record["accepted"], record["success"],
            record["receive_time"], record["path_point_count"],
            "None" if record["min_dist_to_roi_m"] is None
            else "%.3f" % record["min_dist_to_roi_m"],
            "None" if record["goal_error_m"] is None
            else "%.6f" % record["goal_error_m"]),
        flush=True)
    if record["path_xy"]:
        print(
            "[probe] %s path_xy=%s" % (
                kind, json.dumps(record["path_xy"], separators=(",", ":"))),
            flush=True)
    if not record["success"]:
        print(
            "[probe] %s planning did not return a successful path: %s" % (
                kind, record["error_msg"]),
            flush=True)


def main():
    parser = argparse.ArgumentParser(
        description="Read-only ComputePathToPose static-obstacle probe.")
    parser.add_argument("--out", required=True, help="Output JSONL path")
    parser.add_argument("--x", type=float, required=True,
                        help="Obstacle ROI center X in map frame")
    parser.add_argument("--y", type=float, required=True,
                        help="Obstacle ROI center Y in map frame")
    parser.add_argument("--radius", type=float, default=0.25,
                        help="ROI radius in metres (default 0.25)")
    parser.add_argument("--duration", type=float, default=90.0,
                        help="Monitoring window after baseline READY seconds")
    parser.add_argument("--goal-x", type=float, default=2.25,
                        help="Planning goal X in map frame")
    parser.add_argument("--goal-y", type=float, default=-4.60,
                        help="Planning goal Y in map frame")
    args = parser.parse_args()

    logger = JsonlLogger(args.out)
    state_lock = threading.Lock()
    state = {
        "scan_frames": 0,
        "global_costmap_frames": 0,
        "clear_streak": {topic: 0 for topic in SCAN_TOPICS},
        "baseline_done": False,
        "baseline_clear_topics": set(),
        "baseline_global_lethal": None,
        "latest_global_lethal": None,
        "scan_occluded": False,
        "scan_occlusion": None,
        "trigger_ready": False,
        "trigger_info": None,
        "trigger_sent": False,
        "actions": {},
    }
    logger.emit({
        "event": "run_start",
        "args": {
            "out": args.out, "x": args.x, "y": args.y,
            "radius": args.radius, "duration": args.duration,
            "goal_x": args.goal_x, "goal_y": args.goal_y,
        },
    })
    rclpy.init()
    node = ProbeNode(args, logger, state, state_lock)
    stop_event = threading.Event()

    def scan_worker():
        while not stop_event.is_set():
            try:
                topic, recv_wall, recv_mono, msg = \
                    node.scan_queue.get(timeout=0.05)
            except queue.Empty:
                continue
            try:
                node.process_scan(topic, recv_wall, recv_mono, msg)
            except Exception as exc:  # noqa: BLE001
                node._record_skip(
                    "scan", topic, stamp_to_sec(msg.header.stamp),
                    recv_wall, recv_mono, time.time(), time.monotonic(),
                    (msg.header.frame_id or "").strip(),
                    "process_exception: " + str(exc))

    def costmap_worker():
        while not stop_event.is_set():
            try:
                topic, recv_wall, recv_mono, msg = \
                    node.costmap_queue.get(timeout=0.05)
            except queue.Empty:
                continue
            try:
                node.process_costmap(topic, recv_wall, recv_mono, msg)
            except Exception as exc:  # noqa: BLE001
                node._record_skip(
                    "costmap", topic, stamp_to_sec(msg.header.stamp),
                    recv_wall, recv_mono, time.time(), time.monotonic(),
                    (msg.header.frame_id or "").strip(),
                    "process_exception: " + str(exc))

    scan_thread = threading.Thread(target=scan_worker, daemon=True)
    costmap_thread = threading.Thread(target=costmap_worker, daemon=True)
    scan_thread.start()
    costmap_thread.start()
    executor = MultiThreadedExecutor(num_threads=6)
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    exit_code = 0
    try:
        discover_deadline = time.monotonic() + 15.0
        while (not node.plan_client.server_is_ready() and
               time.monotonic() < discover_deadline and rclpy.ok()):
            time.sleep(0.05)
        if not node.plan_client.server_is_ready():
            print("[probe] compute_path_to_pose action server unavailable",
                  flush=True)
            raise SystemExit(1)

        # Warm up subscriptions, TF and action discovery before the baseline.
        warmup_deadline = time.monotonic() + 2.0
        while time.monotonic() < warmup_deadline and rclpy.ok():
            time.sleep(0.05)

        baseline = send_plan_request(
            node, args, "baseline", logger, state, state_lock)
        print_action_result("baseline", baseline)
        if not baseline["success"]:
            exit_code = 1
        else:
            with state_lock:
                state["baseline_done"] = True
                if state["latest_global_lethal"] is None:
                    state["baseline_global_lethal"] = 0
                else:
                    state["baseline_global_lethal"] = \
                        state["latest_global_lethal"]
                for topic in SCAN_TOPICS:
                    if state["clear_streak"].get(topic, 0) >= \
                            BASELINE_CLEAR_FRAMES:
                        state["baseline_clear_topics"].add(topic)
                baseline_lethal = state["baseline_global_lethal"]
            print(
                "[probe] READY baseline_min_dist_to_roi_m=%s "
                "baseline_global_roi_lethal_254=%d warmup_s=2.0" % (
                    "None" if baseline["min_dist_to_roi_m"] is None
                    else "%.3f" % baseline["min_dist_to_roi_m"],
                    baseline_lethal),
                flush=True)
            logger.emit({
                "event": "ready",
                "baseline_min_dist_to_roi_m":
                    baseline["min_dist_to_roi_m"],
                "baseline_global_roi_lethal_254": baseline_lethal,
            })

            run_deadline = time.monotonic() + float(args.duration)
            while rclpy.ok() and time.monotonic() < run_deadline:
                with state_lock:
                    should_send = (
                        state["trigger_ready"] and
                        not state["trigger_sent"])
                    if should_send:
                        state["trigger_sent"] = True
                        trigger_info = dict(state["trigger_info"])
                if should_send:
                    print(
                        "[probe] trigger_request_sent kind=trigger "
                        "scan_occlusion_time=%.3f "
                        "global_lethal_time=%.3f send_time=%.3f" % (
                            state["scan_occlusion"]["detected_time"],
                            trigger_info["detected_time"], time.time()),
                        flush=True)
                    trigger = send_plan_request(
                        node, args, "trigger", logger, state, state_lock)
                    print_action_result("trigger", trigger)
                    if not trigger["success"]:
                        exit_code = 1
                    break
                time.sleep(0.05)
            else:
                if rclpy.ok():
                    print("[probe] duration elapsed; no trigger plan requested",
                          flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        stop_event.set()
        executor.shutdown()
        spin_thread.join(timeout=1.0)
        scan_thread.join(timeout=1.0)
        costmap_thread.join(timeout=1.0)
        with state_lock:
            summary = {
                "event": "run_end",
                "scan_frames": state["scan_frames"],
                "global_costmap_frames": state["global_costmap_frames"],
                "baseline_done": state["baseline_done"],
                "scan_occluded": state["scan_occluded"],
                "trigger_ready": state["trigger_ready"],
                "trigger_sent": state["trigger_sent"],
                "baseline_global_lethal": state["baseline_global_lethal"],
                "latest_global_lethal": state["latest_global_lethal"],
                "scan_occlusion": state["scan_occlusion"],
                "trigger_info": state["trigger_info"],
                "actions": list(state["actions"].keys()),
            }
        logger.emit(summary)
        logger.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    if exit_code:
        raise SystemExit(exit_code)


if __name__ == "__main__":
    main()
