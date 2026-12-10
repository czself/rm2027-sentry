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
    The tool refuses to send a goal unless /nav_active is True.
    It never publishes /cmd_vel itself; it only observes it.
Exit codes:
    0 success, 1 navigation failure, 2 /nav_active not True,
    3 TF / action server / argument problem.
"""

import argparse
import math
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import Bool
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from nav2_msgs.action import NavigateToPose
from tf2_ros import Buffer, TransformListener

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


class NavMove(Node):
    def __init__(self, dx_m: float, dy_m: float):
        super().__init__("nav_move_test")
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
        self.create_subscription(Odometry, "/odometry", self._odom_cb, 10)
        self.create_subscription(Twist, "/cmd_vel", self._cmd_cb, 10)
        if HAVE_CM_STATE:
            self.create_subscription(
                CollisionMonitorState,
                "/collision_monitor_state",
                self._cm_state_cb,
                10,
            )

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.client = ActionClient(self, NavigateToPose, "/navigate_to_pose")

    def _nav_cb(self, msg):
        self.nav_active = bool(msg.data)

    def _odom_cb(self, msg):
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
        end = time.time() + seconds
        while rclpy.ok() and time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def wait_ready(self, timeout=4.0):
        end = time.time() + timeout
        while rclpy.ok() and time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            if (self.nav_active is not None and self.odom is not None):
                try:
                    self.get_map_pose()
                    return True
                except Exception:
                    pass
        return False

    def run(self):
        if not self.wait_ready():
            print("ABORT: timeout waiting for /nav_active, /odometry, or map->base_link TF.")
            return 3

        if self.nav_active is not True:
            print("ABORT: /nav_active is %s (not True). Flip RC to NAV mode first."
                  % self.nav_active)
            return 2

        if not self.client.wait_for_server(timeout_sec=5.0):
            print("ABORT: /navigate_to_pose action server not available.")
            return 3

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

        t_send = time.time()
        send_fut = self.client.send_goal_async(goal)
        while rclpy.ok() and not send_fut.done():
            rclpy.spin_once(self, timeout_sec=0.05)
        gh = send_fut.result()
        if not gh or not gh.accepted:
            print("ABORT: goal rejected by bt_navigator")
            return 1

        res_fut = gh.get_result_async()
        last_print = time.time()
        timeout_s = max(25.0, 12.0 + dist * 12.0)
        while rclpy.ok() and not res_fut.done():
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.nav_active is not True:
                self.nav_active_false += 1
            if time.time() - last_print > 1.0:
                last_print = time.time()
                try:
                    cx, cy, cyaw = self.get_map_pose()
                    rem = math.hypot(gx - cx, gy - cy)
                    print("  t=%.1fs map=(%.3f,%.3f,%.1fdeg) rem=%.1fcm nav_active=%s"
                          % (time.time() - t_send, cx, cy,
                             math.degrees(cyaw), rem * 100.0, self.nav_active))
                except Exception:
                    pass
            if time.time() - t_send > timeout_s:
                print("TIMEOUT %.0fs -> cancelling goal" % timeout_s)
                gh.cancel_goal_async()
                break

        elapsed = time.time() - t_send
        result = res_fut.result() if res_fut.done() else None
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

        return 0 if status == 4 else 1


def main():
    parser = argparse.ArgumentParser(
        description="Send a Nav2 goal dx forward / dy left of current base_link.")
    parser.add_argument("dx", type=float, help="forward displacement in metres")
    parser.add_argument("dy", type=float, nargs="?", default=0.0,
                        help="left displacement in metres (default 0)")
    args = parser.parse_args()

    rclpy.init()
    node = NavMove(args.dx, args.dy)
    try:
        rc = node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()
    raise SystemExit(rc)


if __name__ == "__main__":
    main()