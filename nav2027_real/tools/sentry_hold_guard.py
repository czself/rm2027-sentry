#!/usr/bin/env python3
"""Navigate to a defense waypoint with cruising spin, then hold position with high-speed spin
and automatic anti-drift recentering (through Nav2 + collision_monitor).

When holding at (x, y) with idle_spin_wz (e.g. 5.5 rad/s):
  - If /nav_active==False or /gicp_healthy==False -> clear both spin settings and exit.
  - While dist(robot, (x, y)) <= drift_thresh (default 0.25 m) -> stay in pure high-speed spin.
  - If dist > drift_thresh (slow wheel-scrub drift or enemy bump) -> trigger Nav2 NavigateToPose
    back to (x, y) while spinning at spin_wz (3.4 rad/s), then seamlessly resume idle_spin_wz.
"""

import argparse
import math
import os
import sys
import time
import uuid

import rclpy
from action_msgs.srv import CancelGoal
from rcl_interfaces.srv import SetParametersAtomically
from rclpy.parameter import Parameter
from unique_identifier_msgs.msg import UUID
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Float32
import tf2_ros

TARGET_TOLERANCE_M = 0.05
TF_MAX_AGE_S = 0.5


def set_mixer_rates(node, client, cruise, idle):
    """Update both rates in one acknowledged request to the running mixer."""
    if not client.wait_for_service(timeout_sec=3.0):
        return False
    request = SetParametersAtomically.Request(parameters=[
        Parameter("spin_wz", value=float(cruise)).to_parameter_msg(),
        Parameter("idle_spin_wz", value=float(idle)).to_parameter_msg(),
    ])
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=1.5)
    return future.done() and future.result() is not None and future.result().result.successful


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--x", type=float, default=None, help="Target / hold X in map frame")
    ap.add_argument("--y", type=float, default=None, help="Target / hold Y in map frame")
    ap.add_argument("--waypoints", type=str, default=None, help="Semicolon-separated x,y waypoints for multi-leg patrol")
    ap.add_argument("--spin-wz", type=float, default=3.4, help="Cruising spin rate (rad/s)")
    ap.add_argument("--idle-spin-wz", type=float, default=5.5, help="Stationary defense spin rate (rad/s)")
    ap.add_argument("--drift-thresh", type=float, default=0.25, help="Auto-recenter trigger radius (m)")
    ap.add_argument("--hold-sec", type=float, default=0.0, help="Hold duration after arrival (0=indefinite until Ctrl-C)")
    ap.add_argument("--nav-timeout", type=float, default=30.0)
    ap.add_argument("--gate-stdin", action="store_true",
                    help="Wait for an exact '[gates] PASS' line on stdin before motion")
    args = ap.parse_args()

    rclpy.init()
    node = Node("sentry_hold_guard")
    buf = tf2_ros.Buffer()
    # Process TF, action results and the final command in the same executor.
    listener = tf2_ros.TransformListener(buf, node, spin_thread=False)

    mixer = node.create_client(SetParametersAtomically, "/spin_cmd_mixer/set_parameters_atomically")
    # Topic fallback is only for clearing the rates on a lost service reply.
    pub_spin = node.create_publisher(Float32, "/nav_spin_wz", 10)
    pub_idle = node.create_publisher(Float32, "/nav_idle_spin_wz", 10)

    state = {"na": None, "gh": None}
    last_output = None
    last_spin = None
    # Independent monotonic timestamps for the arrival/hold handoff.
    timeline = {"arrival": None, "translation_zero": None, "hold_request": None,
                "first_full": None, "exit": None, "final_zero": None}

    def on_output(msg):
        nonlocal last_output
        stamp = time.monotonic()
        speed = math.hypot(msg.linear.x, msg.linear.y)
        spin = abs(msg.angular.z)
        last_output = (stamp, speed, spin)
        req = timeline["hold_request"]
        target = abs(args.idle_spin_wz)
        if (timeline["first_full"] is None and req is not None and
                target > 1e-4 and stamp >= req and spin >= target - 0.02):
            timeline["first_full"] = stamp
            print(f"[hold_guard] first full idle spin {spin:.2f} rad/s at "
                  f"+{stamp - timeline['arrival']:.3f}s after arrival "
                  f"(+{stamp - req:.3f}s after hold request)", flush=True)

    node.create_subscription(Twist, "/cmd_vel", on_output, QoSProfile(
        depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
    node.create_subscription(Bool, "/nav_active", lambda m: state.__setitem__("na", bool(m.data)), 10)
    node.create_subscription(Bool, "/gicp_healthy", lambda m: state.__setitem__("gh", bool(m.data)), 10)

    client = ActionClient(node, NavigateToPose, "navigate_to_pose")
    client_created_at = time.monotonic()
    cancel_client = node.create_client(CancelGoal, "/navigate_to_pose/_action/cancel_goal")
    if args.gate_stdin:
        expected = b"[gates] PASS\n"
        gate_buf = b""
        gate_deadline = time.monotonic() + 8.0
        try:
            gate_fd = sys.stdin.fileno()
            os.set_blocking(gate_fd, False)
        except (AttributeError, OSError, ValueError) as exc:
            raise SystemExit(f"gate stdin setup failed: {exc}")
        while len(gate_buf) < len(expected):
            remaining = gate_deadline - time.monotonic()
            if remaining <= 0.0:
                raise SystemExit("gate stdin timeout before PASS")
            rclpy.spin_once(node, timeout_sec=min(0.05, remaining))
            try:
                chunk = os.read(gate_fd, len(expected) - len(gate_buf))
            except BlockingIOError:
                continue
            except OSError as exc:
                raise SystemExit(f"gate stdin read failed: {exc}")
            if not chunk:
                raise SystemExit("gate stdin EOF before PASS")
            gate_buf += chunk
            if not expected.startswith(gate_buf):
                raise SystemExit(f"gate stdin rejected input: {gate_buf!r}")
        if not (client.server_is_ready() and cancel_client.service_is_ready() and
                mixer.service_is_ready() and
                buf.can_transform("map", "base_link", rclpy.time.Time()) and
                state["na"] is True and state["gh"] is True):
            raise SystemExit("gate checks failed after PASS")
        elapsed = time.monotonic() - client_created_at
        print(f"[hold_guard] gate stdin PASS client_to_release={elapsed:.3f}s", flush=True)
    else:
        if not client.wait_for_server(timeout_sec=6.0):
            raise SystemExit("navigate_to_pose action server unavailable")

        t0 = time.monotonic()
        while time.monotonic() - t0 < 6.0:
            rclpy.spin_once(node, timeout_sec=0.05)
            if state["na"] is not None and state["gh"] is not None and buf.can_transform("map", "base_link", rclpy.time.Time()):
                break

    def get_xy():
        tf = buf.lookup_transform("map", "base_link", rclpy.time.Time())
        return tf.transform.translation.x, tf.transform.translation.y

    def sample_map_pose():
        """Return (x, y, tf_stamp_s, age_s, reason); x is None when unverifiable."""
        try:
            tf = buf.lookup_transform("map", "base_link", rclpy.time.Time())
        except Exception:
            return None, None, None, None, "TF missing"
        stamp = tf.header.stamp.sec + tf.header.stamp.nanosec * 1e-9
        now = node.get_clock().now().nanoseconds * 1e-9
        age = now - stamp
        x, y = tf.transform.translation.x, tf.transform.translation.y
        if not (math.isfinite(stamp) and math.isfinite(age) and
                math.isfinite(x) and math.isfinite(y) and
                -0.05 <= age <= TF_MAX_AGE_S):
            reason = f"TF stale age={age:.3f}s" if math.isfinite(age) else "TF stale"
            return None, None, stamp, age, reason
        return float(x), float(y), float(stamp), float(age), ""

    def sample_goal_error(gx, gy):
        x, y, stamp, age, reason = sample_map_pose()
        if x is None:
            return None, None, None, None, reason
        return math.hypot(gx - x, gy - y), stamp, age, (x, y), ""

    def log_goal_error(label, gx, gy):
        err, stamp, age, pos, reason = sample_goal_error(gx, gy)
        if err is None:
            print(f"[hold_guard] acceptance {label}: UNVERIFIABLE ({reason})", flush=True)
            return None, None, None
        print(f"[hold_guard] acceptance {label}: err={err*100:.2f}cm "
              f"tf_stamp={stamp:.3f} age={age:.3f}s xy=({pos[0]:.3f},{pos[1]:.3f})", flush=True)
        return err, stamp, age

    def new_acceptance(gx, gy):
        return {"gx": float(gx), "gy": float(gy), "action_status": None,
                "action_error": None, "action_tf_stamp": None,
                "after_zero_error": None, "after_zero_tf_stamp": None,
                "translation_zero_observed": False,
                "translation_zero_stamp": None,
                "hold_entry": None, "hold_entry_tf_stamp": None,
                "hold_max_error": None, "hold_max_error_tf_stamp": None,
                "hold_max_shift": None, "hold_max_shift_tf_stamp": None,
                "hold_valid_samples": 0, "hold_invalid_samples": 0,
                "hold_last_tf_stamp": None}

    def update_hold_acceptance(acc):
        x, y, stamp, age, reason = sample_map_pose()
        if x is None:
            acc["hold_invalid_samples"] += 1
            return
        acc["hold_valid_samples"] += 1
        acc["hold_last_tf_stamp"] = stamp
        err = math.hypot(acc["gx"] - x, acc["gy"] - y)
        if acc["hold_max_error"] is None or err > acc["hold_max_error"]:
            acc["hold_max_error"] = err
            acc["hold_max_error_tf_stamp"] = stamp
        if acc["hold_entry"] is not None:
            shift = math.hypot(x - acc["hold_entry"][0], y - acc["hold_entry"][1])
            if acc["hold_max_shift"] is None or shift > acc["hold_max_shift"]:
                acc["hold_max_shift"] = shift
                acc["hold_max_shift_tf_stamp"] = stamp

    def fmt_cm(value):
        return "UNVERIFIABLE" if value is None else f"{value*100:.2f}cm"

    def print_acceptance(leg_idx, acc):
        if acc is None:
            return
        status = acc["action_status"]
        action_err = acc["action_error"]
        if status == 4 and action_err is not None:
            verdict = "PASS" if action_err <= TARGET_TOLERANCE_M else "FAIL"
        elif status != 4:
            verdict = "NOT_APPLICABLE"
        else:
            verdict = "UNVERIFIABLE"
        print(f"[hold_guard] ACCEPTANCE leg={leg_idx} nav2_status={status} "
              f"target=({acc['gx']:.3f},{acc['gy']:.3f}) "
              f"action_err={fmt_cm(action_err)} action_tf_stamp={acc['action_tf_stamp']} "
              f"tolerance={TARGET_TOLERANCE_M*100:.1f}cm target_verdict={verdict}", flush=True)
        if status == 4 and action_err is not None and action_err > TARGET_TOLERANCE_M:
            print(f"[hold_guard] TARGET_ACCEPTANCE_FAIL leg={leg_idx} "
                  f"action_err={action_err*100:.2f}cm > {TARGET_TOLERANCE_M*100:.1f}cm", flush=True)
        zero_obs = acc["translation_zero_observed"]
        zero_verdict = ("UNVERIFIABLE" if not zero_obs else
                        "UNVERIFIABLE" if acc["after_zero_error"] is None else
                        "PASS" if acc["after_zero_error"] <= TARGET_TOLERANCE_M else "FAIL")
        print(f"[hold_guard] ACCEPTANCE_AFTER_ZERO leg={leg_idx} "
              f"command_zero_observed={zero_obs} "
              f"zero_stamp={acc['translation_zero_stamp']} "
              f"after_zero_err={fmt_cm(acc['after_zero_error'])} "
              f"after_zero_tf_stamp={acc['after_zero_tf_stamp']} "
              f"verdict={zero_verdict} chassis_stop=not_measured", flush=True)
        entry_s = (f"({acc['hold_entry'][0]:.3f},{acc['hold_entry'][1]:.3f})"
                   if acc["hold_entry"] is not None else "UNVERIFIABLE")
        shift_s = ("UNVERIFIABLE" if acc["hold_entry"] is None
                   else fmt_cm(acc["hold_max_shift"]))
        valid, invalid = acc["hold_valid_samples"], acc["hold_invalid_samples"]
        hold_err_verdict = ("UNVERIFIABLE" if valid == 0 or
                            acc["hold_max_error"] is None else
                            "PASS" if acc["hold_max_error"] <= TARGET_TOLERANCE_M else "FAIL")
        if valid > 0 and invalid > 0:
            hold_err_verdict += f"(contains_unverifiable={invalid})"
        print(f"[hold_guard] HOLD_ACCEPTANCE leg={leg_idx} entry_pose={entry_s} "
              f"entry_tf_stamp={acc['hold_entry_tf_stamp']} "
              f"max_target_err={fmt_cm(acc['hold_max_error'])} "
              f"max_err_tf_stamp={acc['hold_max_error_tf_stamp']} "
              f"target_verdict={hold_err_verdict} "
              f"max_shift_from_entry={shift_s} "
              f"shift_tf_stamp={acc['hold_max_shift_tf_stamp']} "
              f"valid_samples={valid} invalid_samples={invalid} "
              f"last_tf_stamp={acc['hold_last_tf_stamp']}", flush=True)

    acc_state = {"acc": None, "leg": 0, "printed": True}

    def set_spin(spin_wz, idle_wz):
        nonlocal last_spin
        if last_spin == (spin_wz, idle_wz):
            return
        last_spin = None
        if not set_mixer_rates(node, mixer, spin_wz, idle_wz):
            pub_idle.publish(Float32(data=0.0))
            pub_spin.publish(Float32(data=0.0))
            if spin_wz or idle_wz:
                print("[hold_guard] 混合节点未确认转速，未发起下一段", flush=True)
                raise SystemExit(2)
            print("[hold_guard] 转速清零未获确认，已发备用清零消息", flush=True)
            return
        last_spin = (spin_wz, idle_wz)
        print(f"[hold_guard] mixer ack cruise={spin_wz:.2f} idle={idle_wz:.2f}", flush=True)
        if (idle_wz and timeline["arrival"] is not None and
                timeline["hold_request"] is None):
            timeline["hold_request"] = time.monotonic()
            req = timeline["hold_request"]
            print(f"[hold_guard] hold request ack at "
                  f"+{req - timeline['arrival']:.3f}s after arrival", flush=True)

    def finish_spin():
        # The mixer settings are not the collision monitor's final output.
        requested = time.monotonic()
        if not rclpy.ok():
            return False
        set_spin(0.0, 0.0)
        while rclpy.ok() and time.monotonic() - requested < 2.0:
            if last_output is not None:
                stamp, speed, spin = last_output
                if stamp >= requested and speed <= 1e-5 and spin <= 1e-5:
                    timeline["final_zero"] = stamp
                    detail = ""
                    if timeline["exit"] is not None:
                        detail += f" (+{stamp - timeline['exit']:.3f}s after exit)"
                    if timeline["arrival"] is not None:
                        detail += f" (+{stamp - timeline['arrival']:.3f}s after arrival)"
                    print(f"[hold_guard] /cmd_vel zero after {stamp-requested:.3f}s{detail}", flush=True)
                    return last_spin == (0.0, 0.0)
            rclpy.spin_once(node, timeout_sec=0.02)
        return False

    if args.waypoints:
        wp_list = [tuple(float(v) for v in pair.split(",")) for pair in args.waypoints.split(";") if pair.strip()]
    else:
        assert args.x is not None and args.y is not None, "Specify --x/--y or --waypoints"
        wp_list = [(args.x, args.y)]

    def navigate_to_hold(gx, gy, reason):
        if not (state["na"] and state["gh"]):
            print(f"[hold_guard] skip {reason}: nav_active={state.get(chr(110)+chr(97))} gicp={state.get(chr(103)+chr(104))}", flush=True)
            return False
        # CRITICAL: Keep idle_spin_wz=0.0 during transit/recenter so braking/collision-stop truly stops!
        set_spin(args.spin_wz, 0.0)
        if not (state["na"] and state["gh"]):
            set_spin(0.0, 0.0)
            return False
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = node.get_clock().now().to_msg()
        goal.pose.pose.position.x = gx
        goal.pose.pose.position.y = gy
        goal.pose.pose.orientation.w = 1.0
        sx, sy = get_xy()
        print(f"[hold_guard] {reason}: ({sx:.2f},{sy:.2f}) -> ({gx:.2f},{gy:.2f}) dist={math.hypot(gx-sx, gy-sy):.2f}m", flush=True)
        if not cancel_client.service_is_ready():
            set_spin(0.0, 0.0)
            print("[hold_guard] cancellation service unavailable", flush=True)
            return False
        goal_id = UUID(uuid=list(uuid.uuid4().bytes))
        uuid_hex = bytes(goal_id.uuid).hex()
        send_time = time.time()
        accept_time = None

        def log_goal(event, status=None, **extra):
            parts = [f"[hold_guard] {event} uuid={uuid_hex}",
                     f"label={reason}", f"target=({gx:.3f},{gy:.3f})",
                     f"send_time={send_time:.3f}"]
            if accept_time is not None:
                parts.append(f"accept_time={accept_time:.3f}")
            if status is not None:
                parts.append(f"terminal_status={status}")
            parts.append(f"time={time.time():.3f}")
            for key, value in extra.items():
                parts.append(f"{key}={value}")
            print(" ".join(parts), flush=True)

        log_goal("GOAL_SEND")
        fut = client.send_goal_async(goal, goal_uuid=goal_id)
        deadline = time.monotonic() + 4.0
        while not fut.done() and time.monotonic() < deadline and state["na"] and state["gh"]:
            rclpy.spin_once(node, timeout_sec=0.02)
        gh = fut.result() if fut.done() else None
        accepted = bool(gh is not None and gh.accepted)
        if accepted:
            accept_time = time.time()
        log_goal("GOAL_ACCEPT", accepted=accepted)
        if gh is None or not gh.accepted or not (state["na"] and state["gh"]):
            if gh is None:
                log_goal("GOAL_ACK_LOST", accepted=accepted)
            elif not gh.accepted:
                log_goal("GOAL_REJECTED", accepted=accepted)
            else:
                log_goal("GOAL_PERMIT_LOST", accepted=accepted)
            set_spin(0.0, 0.0)
            if gh is None or gh.accepted:
                # The server may have accepted this request even if the reply was lost.
                log_goal("GOAL_CANCEL_REQUESTED",
                         reason="ack_lost" if gh is None else "permit_lost")
                req = CancelGoal.Request()
                req.goal_info.goal_id = goal_id
                cancel = cancel_client.call_async(req)
                rclpy.spin_until_future_complete(node, cancel, timeout_sec=1.0)
                if not cancel.done() or not cancel.result() or cancel.result().return_code != 0:
                    print("[hold_guard] cancellation unconfirmed, use emergency stop", flush=True)
            print("[hold_guard] goal rejected, acknowledgement lost or permit lost", flush=True)
            return False
        rfut = gh.get_result_async()
        ts = time.monotonic()
        while not rfut.done():
            rclpy.spin_once(node, timeout_sec=0.05)
            if not (state["na"] and state["gh"]):
                log_goal("GOAL_CANCEL_REQUESTED", reason="safety_pause")
                gh.cancel_goal_async()
                set_spin(0.0, 0.0)
                print("[hold_guard] safety pause during move", flush=True)
                return False
            if time.monotonic() - ts > args.nav_timeout:
                log_goal("GOAL_CANCEL_REQUESTED", reason="move_timeout")
                set_spin(0.0, 0.0)
                gh.cancel_goal_async()
                print("[hold_guard] move timeout", flush=True)
                return False
        t_arrival = time.monotonic()
        timeline["arrival"] = t_arrival
        status = int(rfut.result().status)
        log_goal("GOAL_TERMINAL", status=status,
                 elapsed=f"{t_arrival - ts:.3f}")
        acc = acc_state["acc"]
        leg_idx = acc_state["leg"]
        err0, stamp0, age0, pos0, reason0 = sample_goal_error(gx, gy)
        err_text = (f"{err0*100:.1f}cm" if err0 is not None
                    else f"UNVERIFIABLE({reason0})")
        print(f"[hold_guard] arrived status={status} elapsed={t_arrival-ts:.1f}s err={err_text}", flush=True)
        if acc is not None:
            acc["action_status"] = status
            err_a, stamp_a, _ = log_goal_error(f"leg{leg_idx}_action_complete", gx, gy)
            if err_a is not None:
                if acc["action_error"] is None or err_a > acc["action_error"]:
                    acc["action_error"] = err_a
                    acc["action_tf_stamp"] = stamp_a
                if status == 4 and err_a > TARGET_TOLERANCE_M:
                    print(f"[hold_guard] TARGET_ACCEPTANCE_FAIL leg={leg_idx} "
                          f"action_err={err_a*100:.2f}cm > {TARGET_TOLERANCE_M*100:.1f}cm", flush=True)
        if status != 4:
            return False
        # Only a post-arrival /cmd_vel sample with zero translation proves the
        # command reached zero; a missing output is never treated as evidence.
        brake_deadline = min(ts + args.nav_timeout, time.monotonic() + 1.0)
        zero_obs = None
        while rclpy.ok():
            if (last_output is not None and last_output[0] >= t_arrival and
                    last_output[1] <= 1e-5):
                zero_obs = last_output
                break
            if not (state["na"] and state["gh"]):
                set_spin(0.0, 0.0)
                print("[hold_guard] 平移未结束或接管丢失，退出驻守", flush=True)
                return False
            if time.monotonic() >= brake_deadline:
                set_spin(0.0, 0.0)
                if acc is not None:
                    acc["translation_zero_observed"] = False
                print("[hold_guard] translation zero UNVERIFIABLE: no post-arrival "
                      "/cmd_vel output observed", flush=True)
                return False
            rclpy.spin_once(node, timeout_sec=0.02)
        timeline["translation_zero"] = zero_obs[0]
        if acc is not None:
            acc["translation_zero_observed"] = True
            acc["translation_zero_stamp"] = zero_obs[0]
        print(f"[hold_guard] translation zero observed (command only, "
              f"chassis_stop=not_measured) at "
              f"+{zero_obs[0] - t_arrival:.3f}s after arrival", flush=True)
        err_z, stamp_z, _ = log_goal_error(f"leg{leg_idx}_after_translation_zero", gx, gy)
        if acc is not None and err_z is not None:
            acc["after_zero_error"] = err_z
            acc["after_zero_tf_stamp"] = stamp_z
        return True

    recenter_count = 0
    try:
        for leg_idx, (gx, gy) in enumerate(wp_list, 1):
            for key in timeline:
                timeline[key] = None
            acc = new_acceptance(gx, gy)
            acc_state.update({"acc": acc, "leg": leg_idx, "printed": False})
            print(f"=== LEG {leg_idx}/{len(wp_list)}: ({gx:.2f}, {gy:.2f}) ===", flush=True)
            if not navigate_to_hold(gx, gy, f"LEG{leg_idx}_GO"):
                print_acceptance(leg_idx, acc)
                acc_state["printed"] = True
                raise SystemExit(2)
            # Capture the hold entry pose once, before the stationary spin starts.
            hx, hy, hstamp, hage, hreason = sample_map_pose()
            if hx is not None:
                acc["hold_entry"] = (hx, hy)
                acc["hold_entry_tf_stamp"] = hstamp
                print(f"[hold_guard] hold entry pose=({hx:.3f},{hy:.3f}) "
                      f"tf_stamp={hstamp:.3f} age={hage:.3f}s", flush=True)
            else:
                print(f"[hold_guard] hold entry pose UNVERIFIABLE ({hreason})", flush=True)
            t_hold_start = time.monotonic()
            last_log = 0.0
            while rclpy.ok():
                rclpy.spin_once(node, timeout_sec=0.1)
                update_hold_acceptance(acc)
                now = time.monotonic()
                if not (state["na"] and state["gh"]):
                    set_spin(0.0, 0.0)
                    raise SystemExit(2)
                if args.hold_sec > 0.0 and (now - t_hold_start) >= args.hold_sec:
                    break
                x, y = get_xy()
                dist = math.hypot(gx - x, gy - y)
                if dist > args.drift_thresh:
                    recenter_count += 1
                    print(f"[hold_guard] drift={dist*100:.1f}cm > {args.drift_thresh*100:.0f}cm -> RECENTER #{recenter_count}", flush=True)
                    if not navigate_to_hold(gx, gy, f"RECENTER_{recenter_count}"):
                        set_spin(0.0, 0.0)
                        raise SystemExit(2)
                else:
                    set_spin(args.spin_wz, args.idle_spin_wz)
                    if now - last_log >= 2.0:
                        print(f"[hold_guard] holding ({x:.2f},{y:.2f}) drift={dist*100:.1f}cm idle_wz={args.idle_spin_wz:.1f}", flush=True)
                        last_log = now
            print_acceptance(leg_idx, acc)
            acc_state["printed"] = True
    except KeyboardInterrupt:
        pass
    finally:
        timeline["exit"] = time.monotonic()
        if acc_state["acc"] is not None and not acc_state["printed"]:
            print_acceptance(acc_state["leg"], acc_state["acc"])
            acc_state["printed"] = True
        if timeline["arrival"] is not None:
            print(f"[hold_guard] exit at +{timeline['exit'] - timeline['arrival']:.3f}s after arrival", flush=True)
            if timeline["hold_request"] is not None:
                print(f"[hold_guard] hold window {timeline['exit'] - timeline['hold_request']:.3f}s", flush=True)
            if timeline["first_full"] is not None:
                print(f"[hold_guard] effective full-speed time {timeline['exit'] - timeline['first_full']:.3f}s", flush=True)
        confirmed = finish_spin()
        print(f"[hold_guard] zero_confirmed={confirmed} recenter_count={recenter_count}", flush=True)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    if not confirmed:
        raise SystemExit(2)


if __name__ == "__main__":
    main()
