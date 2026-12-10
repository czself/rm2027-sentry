#!/usr/bin/env python3
"""Navigate to a defense waypoint with cruising spin, then hold position with high-speed spin
and automatic anti-drift recentering (through Nav2 + collision_monitor).

When holding at (x, y) with idle_spin_wz (e.g. 5.5 rad/s):
  - If /nav_active==False or /gicp_healthy==False -> immediately suppress spin & pause safely.
  - While dist(robot, (x, y)) <= drift_thresh (default 0.25 m) -> stay in pure high-speed spin.
  - If dist > drift_thresh (slow wheel-scrub drift or enemy bump) -> trigger Nav2 NavigateToPose
    back to (x, y) while spinning at spin_wz (3.4 rad/s), then seamlessly resume idle_spin_wz.
"""

import argparse
import math
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import Bool, Float32
import tf2_ros


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--x", type=float, required=True, help="Target / hold X in map frame")
    ap.add_argument("--y", type=float, required=True, help="Target / hold Y in map frame")
    ap.add_argument("--spin-wz", type=float, default=3.4, help="Cruising spin rate (rad/s)")
    ap.add_argument("--idle-spin-wz", type=float, default=5.5, help="Stationary defense spin rate (rad/s)")
    ap.add_argument("--drift-thresh", type=float, default=0.25, help="Auto-recenter trigger radius (m)")
    ap.add_argument("--hold-sec", type=float, default=0.0, help="Hold duration after arrival (0=indefinite until Ctrl-C)")
    ap.add_argument("--nav-timeout", type=float, default=30.0)
    args = ap.parse_args()

    rclpy.init()
    node = Node("sentry_hold_guard")
    buf = tf2_ros.Buffer()
    tf2_ros.TransformListener(buf, node, spin_thread=True)

    pub_spin = node.create_publisher(Float32, "/nav_spin_wz", 10)
    pub_idle = node.create_publisher(Float32, "/nav_idle_spin_wz", 10)

    state = {"na": None, "gh": None}
    node.create_subscription(Bool, "/nav_active", lambda m: state.__setitem__("na", bool(m.data)), 10)
    node.create_subscription(Bool, "/gicp_healthy", lambda m: state.__setitem__("gh", bool(m.data)), 10)

    client = ActionClient(node, NavigateToPose, "navigate_to_pose")
    if not client.wait_for_server(timeout_sec=6.0):
        raise SystemExit("navigate_to_pose action server unavailable")

    t0 = time.monotonic()
    while time.monotonic() - t0 < 3.0:
        rclpy.spin_once(node, timeout_sec=0.05)
        if state["na"] is not None and state["gh"] is not None and buf.can_transform("map", "base_link", rclpy.time.Time()):
            break

    def get_xy():
        tf = buf.lookup_transform("map", "base_link", rclpy.time.Time())
        return tf.transform.translation.x, tf.transform.translation.y

    def set_spin(spin_wz, idle_wz):
        pub_spin.publish(Float32(data=float(spin_wz)))
        pub_idle.publish(Float32(data=float(idle_wz)))

    def navigate_to_hold(reason):
        if not (state["na"] and state["gh"]):
            print(f"[hold_guard] skip {reason}: nav_active={state.get(chr(110)+chr(97))} gicp={state.get(chr(103)+chr(104))}", flush=True)
            return False
        set_spin(args.spin_wz, args.idle_spin_wz)
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = node.get_clock().now().to_msg()
        goal.pose.pose.position.x = args.x
        goal.pose.pose.position.y = args.y
        goal.pose.pose.orientation.w = 1.0
        sx, sy = get_xy()
        print(f"[hold_guard] {reason}: ({sx:.2f},{sy:.2f}) -> ({args.x:.2f},{args.y:.2f}) dist={math.hypot(args.x-sx, args.y-sy):.2f}m", flush=True)
        fut = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(node, fut, timeout_sec=5.0)
        gh = fut.result()
        if gh is None or not gh.accepted:
            print("[hold_guard] goal rejected", flush=True)
            return False
        rfut = gh.get_result_async()
        ts = time.monotonic()
        while not rfut.done():
            rclpy.spin_once(node, timeout_sec=0.05)
            if not (state["na"] and state["gh"]):
                gh.cancel_goal_async()
                set_spin(0.0, 0.0)
                print("[hold_guard] safety pause during move", flush=True)
                return False
            if time.monotonic() - ts > args.nav_timeout:
                gh.cancel_goal_async()
                print("[hold_guard] move timeout", flush=True)
                return False
        fx, fy = get_xy()
        err = math.hypot(args.x - fx, args.y - fy)
        print(f"[hold_guard] arrived status={rfut.result().status} elapsed={time.monotonic()-ts:.1f}s err={err*100:.1f}cm", flush=True)
        return rfut.result().status == 4

    recenter_count = 0
    try:
        # Initial transit to defense point
        navigate_to_hold("INITIAL_GO")
        t_hold_start = time.monotonic()
        last_log = 0.0
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            now = time.monotonic()
            if args.hold_sec > 0.0 and (now - t_hold_start) >= args.hold_sec:
                break
            if not (state["na"] and state["gh"]):
                set_spin(0.0, 0.0)
                continue
            x, y = get_xy()
            dist = math.hypot(args.x - x, args.y - y)
            if dist > args.drift_thresh:
                recenter_count += 1
                print(f"[hold_guard] drift={dist*100:.1f}cm > {args.drift_thresh*100:.0f}cm -> RECENTER #{recenter_count}", flush=True)
                navigate_to_hold(f"RECENTER_{recenter_count}")
            else:
                set_spin(args.spin_wz, args.idle_spin_wz)
                if now - last_log >= 2.0:
                    print(f"[hold_guard] holding ({x:.2f},{y:.2f}) drift={dist*100:.1f}cm idle_wz={args.idle_spin_wz:.1f}", flush=True)
                    last_log = now
    except KeyboardInterrupt:
        pass
    finally:
        for _ in range(3):
            set_spin(0.0, 0.0)
            time.sleep(0.05)
        print(f"[hold_guard] stopped cleanly (recenter_count={recenter_count})", flush=True)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
