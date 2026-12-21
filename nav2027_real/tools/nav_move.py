#!/usr/bin/env python3
"""Send a Nav2 NavigateToPose goal relative to the current base_link pose.

Usage:
    python3 nav_move.py <dx_m> [dy_m]

Coordinate convention (ROS REP-103 base_link):
    dx > 0 -> forward, dx < 0 -> backward
    dy > 0 -> left,    dy < 0 -> right
The goal orientation is kept equal to the current base_link yaw, so the
chassis moves purely by translation.

Safety:
    Requires fresh C board feedback, the live collision monitor, and either
    GICP or AMCL. A lost permit cancels this goal and never starts it again.
    Cancellation is best effort. The operator must retain emergency stop.
    It never publishes /cmd_vel itself; it only observes it.
Exit codes:
    0 success, 1 navigation failure, 2 /nav_active not True,
    3 TF / action server / argument problem.
"""

import argparse
import math
import signal
import time
import uuid

import rclpy
from rclpy.action import ActionClient
from rclpy.signals import SignalHandlerOptions
from action_msgs.srv import CancelGoal
from unique_identifier_msgs.msg import UUID
from rclpy.time import Time
from std_msgs.msg import Bool
from geometry_msgs.msg import Twist
from nav2_msgs.action import NavigateToPose
from wait_for_gicp import GicpReadiness

NAV_TIMEOUT = 0.2

try:
    from nav2_msgs.msg import CollisionMonitorState
    HAVE_CM_STATE = True
except Exception:  # pragma: no cover - depends on the installed nav2_msgs
    CollisionMonitorState = None
    HAVE_CM_STATE = False


def quat_to_yaw(q):
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


STATUS_NAMES = {
    4: "SUCCEEDED",
    5: "CANCELED",
    6: "ABORTED",
}


class NavMove(GicpReadiness):
    def __init__(self, dx_m: float, dy_m: float):
        super().__init__(5, 1.5, 0.5, True, node_name='nav_move_test')
        self.mode = None
        self.nav_wall = self.nav_since = self.next_graph_check = 0.0
        self.in_flight = False
        self.abort_reason = ''
        self.dx_m = dx_m
        self.dy_m = dy_m
        self.nav_active = None
        self.odom = None
        self.max_vx = 0.0
        self.max_vy = 0.0
        self.cmd_count = 0
        self.nav_active_false = 0

        self.cm_msgs = 0
        self.cm_triggers = 0
        self.cm_last_action = 0
        self.cm_last_polygon = ""

        self.create_subscription(Bool, "/nav_active", self._nav_cb, 10)
        self.create_subscription(Twist, "/cmd_vel", self._cmd_cb, 10)
        if HAVE_CM_STATE:
            self.create_subscription(
                CollisionMonitorState,
                "/collision_monitor_state",
                self._cm_state_cb,
                10,
            )

        self.client = ActionClient(self, NavigateToPose, "/navigate_to_pose")
        self.cancel_client = self.create_client(
            CancelGoal, '/navigate_to_pose/_action/cancel_goal')

    def _nav_cb(self, msg):
        now = time.monotonic()
        gap = self.nav_active is not True or now - self.nav_wall > NAV_TIMEOUT
        if gap or not msg.data:
            self.nav_since = now
            if self.in_flight:
                self.abort_reason = 'C board NAV lost or stale'
        if not msg.data and self.in_flight:
            self.nav_active_false += 1
        self.nav_active = bool(msg.data)
        self.nav_wall = now

    def on_odometry(self, msg):
        super().on_odometry(msg)
        if self.odom_wall:
            self.odom = msg

    def _cmd_cb(self, msg):
        self.cmd_count += 1
        self.max_vx = max(self.max_vx, abs(float(msg.linear.x)))
        self.max_vy = max(self.max_vy, abs(float(msg.linear.y)))

    def _cm_state_cb(self, msg):
        # CollisionMonitorState: action_type 0=DO_NOTHING, 1=STOP,
        # 2=SLOWDOWN, 3=APPROACH.
        self.cm_msgs += 1
        self.cm_last_action = int(msg.action_type)
        self.cm_last_polygon = str(msg.polygon_name)
        if int(msg.action_type) != 0:
            self.cm_triggers += 1

    def get_map_pose(self):
        tf = self.tf_buffer.lookup_transform(
            "map", "base_link", Time())
        t = tf.transform.translation
        yaw = quat_to_yaw(tf.transform.rotation)
        return t.x, t.y, yaw

    def _spin_for(self, seconds):
        end = time.monotonic() + seconds
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def _routing_error(self):
        # Never treat a diagnostic run as real travel, even if /nav_active is true.
        outputs = self.get_publishers_info_by_topic('/cmd_vel')
        if len(outputs) != 1 or outputs[0].node_name != 'collision_monitor':
            return 'expected one collision_monitor publishing /cmd_vel'
        if self.count_publishers('/nav_active') != 1:
            return 'expected one /nav_active source'
        amcl = self.count_publishers('/amcl_pose')
        gicp = (self.count_publishers('/gicp_healthy'),
                self.count_publishers('/gicp_quality'))
        if amcl == 1 and gicp == (0, 0):
            mode = 'amcl'
        elif amcl == 0 and gicp == (1, 1):
            mode = 'gicp'
        else:
            return 'ambiguous or missing localization source'
        if self.mode is not None and self.mode != mode:
            return 'localization source changed'
        self.mode = mode
        return ''

    def permit_error(self):
        if self.abort_reason:
            return self.abort_reason
        now = time.monotonic()
        if self.nav_active is not True or now - self.nav_wall > NAV_TIMEOUT:
            return 'C board NAV inactive or stale'
        if now - self.nav_since < NAV_TIMEOUT:
            return 'waiting for continuous NAV feedback'
        # Graph queries are more expensive than timestamp checks.
        if now >= self.next_graph_check:
            error = self._routing_error()
            if error:
                return error
            self.next_graph_check = now + 0.2
        if self.mode == 'gicp':
            if not self.ready():
                return self.last_reason or 'GICP gate closed'
        elif self.mode != 'amcl' or not self.navigation_inputs_ready():
            return self.last_reason or 'navigation inputs unavailable'
        if not self.stamp_fresh(self.scan_stamp, 0.35):
            return 'scan stale'
        if not self.stamp_fresh(self.odom_stamp, 0.35):
            return 'odometry stale'
        return ''

    def wait_ready(self, timeout=9.0):
        end = time.monotonic() + timeout
        reason = 'no feedback'
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.03)
            if self.nav_active is False:
                return 'C board NAV inactive'
            reason = self.permit_error()
            if not reason:
                return ''
        return reason

    def _cancel(self, goal_id, handle, result):
        # A lost goal acknowledgement must never lead to canceling other goals.
        if handle is None:
            request = CancelGoal.Request()
            request.goal_info.goal_id = goal_id
            cancel = self.cancel_client.call_async(request)
        else:
            cancel = handle.cancel_goal_async()
        rclpy.spin_until_future_complete(self, cancel, timeout_sec=1.0)
        if not cancel.done() or not cancel.result() or cancel.result().return_code != 0:
            print('WARNING: cancellation not acknowledged. Use emergency stop.')
        if result is not None:
            rclpy.spin_until_future_complete(self, result, timeout_sec=2.0)
        if not (result and result.done() and result.result() and
                result.result().status in STATUS_NAMES):
            print('WARNING: no terminal state. Use emergency stop and check Nav2.')

    def _run_goal(self, goal, timeout_s):
        goal_id = UUID(uuid=list(uuid.uuid4().bytes))
        handle = result = None
        t_send = last_print = time.monotonic()
        self.in_flight = True
        try:
            sent = self.client.send_goal_async(goal, goal_uuid=goal_id)
            while rclpy.ok():
                rclpy.spin_once(self, timeout_sec=0.02)
                now = time.monotonic()
                if handle is None and sent.done():
                    handle = sent.result()
                    if handle is None or not handle.accepted:
                        self.abort_reason = 'goal rejected or missing handle'
                        break
                    result = handle.get_result_async()
                self.abort_reason = self.permit_error()
                if self.abort_reason:
                    break
                if result and result.done():
                    return result.result()
                if handle is None and now - t_send > 3.0:
                    self.abort_reason = 'goal acknowledgement timeout'
                    break
                if now - t_send > timeout_s:
                    self.abort_reason = 'goal execution timeout'
                    break
                if now - last_print > 1.0:
                    last_print = now
                    cx, cy, _ = self.get_map_pose()
                    p = goal.pose.pose.position
                    print("  t=%.1fs map=(%.3f,%.3f) rem=%.1fcm" %
                          (now - t_send, cx, cy, math.hypot(p.x-cx, p.y-cy)*100))
        finally:
            self.in_flight = False
            if (rclpy.ok() and (handle is None or handle.accepted) and
                    not (result and result.done() and result.result() and
                         result.result().status in STATUS_NAMES)):
                print('CANCEL:', self.abort_reason or 'interrupted', flush=True)
                self._cancel(goal_id, handle, result)
        if self.abort_reason:
            print('ABORT:', self.abort_reason)
        return result.result() if result and result.done() else None

    def run(self):
        if not math.isfinite(math.hypot(self.dx_m, self.dy_m)):
            print("ABORT: displacement must be finite.")
            return 3
        if not self.client.wait_for_server(timeout_sec=5.0):
            print("ABORT: /navigate_to_pose action server not available.")
            return 3
        reason = self.wait_ready()
        if reason:
            print('ABORT:', reason)
            return 2 if self.nav_active is not True else 3

        try:
            sx, sy, syaw = self.get_map_pose()
        except Exception as exc:
            print("ABORT: cannot read map->base_link: %s" % exc)
            return 3

        ox0 = self.odom.pose.pose.position.x
        oy0 = self.odom.pose.pose.position.y
        oyaw0 = quat_to_yaw(self.odom.pose.pose.orientation)

        # base_link +x = forward, +y = left; project into the map frame.
        gx = sx + self.dx_m * math.cos(syaw) - self.dy_m * math.sin(syaw)
        gy = sy + self.dx_m * math.sin(syaw) + self.dy_m * math.cos(syaw)

        dist = math.hypot(self.dx_m, self.dy_m)
        print("START map: (%.3f, %.3f, %.1fdeg)"
              % (sx, sy, math.degrees(syaw)))
        print("GOAL  map: (%.3f, %.3f, %.1fdeg)  [dx=%+.1f cm forward, dy=%+.1f cm left, |d|=%.1f cm]"
              % (gx, gy, math.degrees(syaw), self.dx_m * 100.0,
                 self.dy_m * 100.0, dist * 100.0))

        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = gx
        goal.pose.pose.position.y = gy
        goal.pose.pose.orientation.z = math.sin(syaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(syaw / 2.0)

        # Do not send on a permit that expired during pose acquisition.
        reason = self.permit_error()
        if reason or not self.client.server_is_ready():
            print('ABORT:', reason or 'Nav2 unavailable')
            return 3
        t_send = time.monotonic()
        result = self._run_goal(goal, max(25.0, 12.0 + dist * 12.0))
        elapsed = time.monotonic() - t_send
        status = result.status if result else -1
        sname = STATUS_NAMES.get(status, "STATUS_%d" % status)

        self._spin_for(0.5)

        try:
            ex, ey, eyaw = self.get_map_pose()
            tf_ok = True
        except Exception:
            ex = ey = eyaw = float("nan")
            tf_ok = False

        ox1 = self.odom.pose.pose.position.x
        oy1 = self.odom.pose.pose.position.y
        oyaw1 = quat_to_yaw(self.odom.pose.pose.orientation)

        if tf_ok:
            dmx, dmy = ex - sx, ey - sy
            map_fwd = dmx * math.cos(syaw) + dmy * math.sin(syaw)
            map_lat = -dmx * math.sin(syaw) + dmy * math.cos(syaw)
            goal_err = math.hypot(gx - ex, gy - ey)
        else:
            map_fwd = map_lat = goal_err = float("nan")

        dox, doy = ox1 - ox0, oy1 - oy0
        odom_fwd = dox * math.cos(oyaw0) + doy * math.sin(oyaw0)
        odom_lat = -dox * math.sin(oyaw0) + doy * math.cos(oyaw0)
        dyaw = math.degrees(math.atan2(
            math.sin(oyaw1 - oyaw0), math.cos(oyaw1 - oyaw0)))

        print("RESULT: %s in %.2fs | cmd_vel_cnt=%d max_vx=%.3f max_vy=%.3f | nav_active_false_samples=%d"
              % (sname, elapsed, self.cmd_count, self.max_vx, self.max_vy,
                 self.nav_active_false))
        print("MAP  travel: fwd=%+.2fcm lat=%+.2fcm | goal_err=%.2fcm"
              % (map_fwd * 100.0, map_lat * 100.0, goal_err * 100.0))
        print("ODOM travel: fwd=%+.2fcm lat=%+.2fcm dyaw=%+.2fdeg (dist=%.2fcm)"
              % (odom_fwd * 100.0, odom_lat * 100.0, dyaw,
                 math.hypot(dox, doy) * 100.0))
        if HAVE_CM_STATE:
            if self.cm_msgs:
                print("COLLISION: state_msgs=%d trigger_count=%d last_action=%d last_polygon=%s"
                      % (self.cm_msgs, self.cm_triggers, self.cm_last_action,
                         self.cm_last_polygon or "<none>"))
            else:
                print("COLLISION: no /collision_monitor_state messages "
                      "(this Nav2 1.1.18 build may not publish it)")
        else:
            print("COLLISION: nav2_msgs/CollisionMonitorState not importable")

        return 0 if status == 4 and tf_ok and not self.abort_reason else 1


def main():
    parser = argparse.ArgumentParser(
        description="Send a Nav2 goal dx forward / dy left of current base_link.")
    parser.add_argument("dx", type=float, help="forward displacement in metres")
    parser.add_argument("dy", type=float, nargs="?", default=0.0,
                        help="left displacement in metres (default 0)")
    args = parser.parse_args()

    # Keep the ROS context alive during SIGINT/SIGTERM for targeted cancellation.
    def interrupt(_signum, _frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, interrupt)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = NavMove(args.dx, args.dy)
    try:
        rc = node.run()
    except KeyboardInterrupt:
        rc = 130
    finally:
        node.client.destroy()
        node.destroy_node()
        rclpy.shutdown()
    raise SystemExit(rc)


if __name__ == "__main__":
    main()
