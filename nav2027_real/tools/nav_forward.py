#!/usr/bin/env python3
"""Send a Nav2 NavigateToPose goal +dist_m straight ahead of current base_link."""
import math
import sys
import time
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import Bool
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from nav2_msgs.action import NavigateToPose
from tf2_ros import Buffer, TransformListener


def quat_to_yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class NavForward(Node):
    def __init__(self, dist_m: float):
        super().__init__("nav_forward_test")
        self.dist_m = dist_m
        self.nav_active = None
        self.odom = None
        self.max_vx = 0.0
        self.max_vy = 0.0
        self.cmd_count = 0
        self.create_subscription(Bool, "/nav_active", self._nav_cb, 10)
        self.create_subscription(Odometry, "/odometry", self._odom_cb, 10)
        self.create_subscription(Twist, "/cmd_vel", self._cmd_cb, 10)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.client = ActionClient(self, NavigateToPose, "/navigate_to_pose")

    def _nav_cb(self, m):
        self.nav_active = bool(m.data)

    def _odom_cb(self, m):
        self.odom = m

    def _cmd_cb(self, m):
        self.cmd_count += 1
        self.max_vx = max(self.max_vx, abs(m.linear.x))
        self.max_vy = max(self.max_vy, abs(m.linear.y))

    def get_map_pose(self):
        tf = self.tf_buffer.lookup_transform("map", "base_link", rclpy.time.Time())
        t = tf.transform.translation
        yaw = quat_to_yaw(tf.transform.rotation)
        return t.x, t.y, yaw

    def run(self):
        t0 = time.time()
        while time.time() - t0 < 3.0:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.nav_active is not None and self.odom is not None:
                try:
                    self.get_map_pose()
                    break
                except Exception:
                    pass

        if self.nav_active is not True:
            print(f"ABORT: /nav_active is {self.nav_active} (not True). Flip RC to NAV mode first.")
            return 2

        if not self.client.wait_for_server(timeout_sec=5.0):
            print("ABORT: /navigate_to_pose action server not available.")
            return 1

        sx, sy, syaw = self.get_map_pose()
        ox0 = self.odom.pose.pose.position.x
        oy0 = self.odom.pose.pose.position.y
        oyaw0 = quat_to_yaw(self.odom.pose.pose.orientation)

        gx = sx + self.dist_m * math.cos(syaw)
        gy = sy + self.dist_m * math.sin(syaw)
        print(f"START map: ({sx:.3f}, {sy:.3f}, {math.degrees(syaw):.1f}deg)")
        print(f"GOAL  map: ({gx:.3f}, {gy:.3f}, {math.degrees(syaw):.1f}deg)  [+{self.dist_m*100:.1f} cm]")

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
        while rclpy.ok() and not res_fut.done():
            rclpy.spin_once(self, timeout_sec=0.05)
            if time.time() - last_print > 1.0:
                last_print = time.time()
                try:
                    cx, cy, cyaw = self.get_map_pose()
                    rem = math.hypot(gx - cx, gy - cy)
                    print(f"  t={time.time()-t_send:.1f}s map=({cx:.3f},{cy:.3f}) rem={rem*100:.1f}cm nav_active={self.nav_active}")
                except Exception:
                    pass
            if time.time() - t_send > 25.0:
                print("TIMEOUT 25s -> cancelling goal")
                gh.cancel_goal_async()
                break

        elapsed = time.time() - t_send
        status = res_fut.result().status if res_fut.done() and res_fut.result() else -1
        status_names = {4: "SUCCEEDED", 5: "CANCELED", 6: "ABORTED"}
        sname = status_names.get(status, f"STATUS_{status}")

        # Let robot settle 0.5s
        t_set = time.time()
        while time.time() - t_set < 0.5:
            rclpy.spin_once(self, timeout_sec=0.05)

        ex, ey, eyaw = self.get_map_pose()
        ox1 = self.odom.pose.pose.position.x
        oy1 = self.odom.pose.pose.position.y
        oyaw1 = quat_to_yaw(self.odom.pose.pose.orientation)

        # Map frame displacement along initial heading
        dmx, dmy = ex - sx, ey - sy
        map_fwd = dmx * math.cos(syaw) + dmy * math.sin(syaw)
        map_lat = -dmx * math.sin(syaw) + dmy * math.cos(syaw)
        goal_err = math.hypot(gx - ex, gy - ey)

        # Point-LIO odom displacement along initial odom heading
        dox, doy = ox1 - ox0, oy1 - oy0
        odom_fwd = dox * math.cos(oyaw0) + doy * math.sin(oyaw0)
        odom_lat = -dox * math.sin(oyaw0) + doy * math.cos(oyaw0)
        dyaw = math.degrees(math.atan2(math.sin(oyaw1 - oyaw0), math.cos(oyaw1 - oyaw0)))

        print(f"RESULT: {sname} in {elapsed:.2f}s | cmd_vel_cnt={self.cmd_count} max_vx={self.max_vx:.3f} max_vy={self.max_vy:.3f}")
        print(f"MAP  travel: fwd={map_fwd*100:+.2f}cm lat={map_lat*100:+.2f}cm | goal_err={goal_err*100:.2f}cm")
        print(f"ODOM travel: fwd={odom_fwd*100:+.2f}cm lat={odom_lat*100:+.2f}cm dyaw={dyaw:+.2f}deg (dist={math.hypot(dox, doy)*100:.2f}cm)")
        return 0 if status == 4 else 1


def main():
    dist = float(sys.argv[1]) if len(sys.argv) > 1 else 0.80
    rclpy.init()
    node = NavForward(dist)
    rc = node.run()
    node.destroy_node()
    rclpy.shutdown()
    raise SystemExit(rc)


if __name__ == "__main__":
    main()
