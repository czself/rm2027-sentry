#!/usr/bin/env python3
"""Inject chassis spin + spin-translation phase-lead decoupling upstream of velocity_smoother.

Pipeline:
  controller_server (cmd_vel_nav) -> spin_cmd_mixer (cmd_vel_spin)
    -> velocity_smoother (cmd_vel_smoothed) -> safety gate (cmd_vel_guarded)
    -> collision_monitor (/cmd_vel)

Features:
  - spin_wz (/nav_spin_wz): cruising spin rate while translating (e.g. 3.4 rad/s, 100W friendly)
  - idle_spin_wz (/nav_idle_spin_wz): high-speed stationary defense spin when holding position
    (e.g. 5.5 rad/s), ONLY active when /nav_active==True and /gicp_healthy==True.
  - phase_lead_s: rotates (vx, vy) by -wz * phase_lead_s to cancel serial+wheel phase lag during spin.
"""

import math
import time

import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from geometry_msgs.msg import Twist
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from std_msgs.msg import Bool, Float32

MAX_ABS_SPIN_WZ = 6.5
NAV_TIMEOUT_S = 0.20
GICP_TIMEOUT_S = 0.30


class SpinCmdMixer(Node):
    def __init__(self):
        super().__init__("spin_cmd_mixer")
        self.declare_parameter("input_topic", "cmd_vel_nav")
        self.declare_parameter("output_topic", "cmd_vel_spin")
        self.declare_parameter("spin_topic", "/nav_spin_wz")
        self.declare_parameter("idle_spin_topic", "/nav_idle_spin_wz")
        self.declare_parameter("spin_wz", 0.0)
        self.declare_parameter("idle_spin_wz", 0.0)
        self.declare_parameter("spin_when_idle", False)
        self.declare_parameter("moving_threshold", 0.015)
        self.declare_parameter("phase_lead_s", 0.0)
        self.declare_parameter("idle_hold_delay_s", 0.25)

        self.spin_wz = self._clamp(float(self.get_parameter("spin_wz").value))
        self.idle_spin_wz = self._clamp(float(self.get_parameter("idle_spin_wz").value))
        self.spin_when_idle = bool(self.get_parameter("spin_when_idle").value)
        self.moving_threshold = float(self.get_parameter("moving_threshold").value)
        self.phase_lead_s = max(0.0, min(0.25, float(self.get_parameter("phase_lead_s").value)))
        self.idle_hold_delay_s = max(0.05, float(self.get_parameter("idle_hold_delay_s").value))

        self.nav_active = False
        self.gicp_healthy = False
        self.nav_stamp = self.health_stamp = -math.inf
        self.enabled = False
        self.interrupted = False
        self.enabled_since_ns = 0
        self.idle_armed = True
        self.last_moving_time = 0.0
        self.last_cmd_time = 0.0
        # True only while the mixer's own idle spin is the last published command.
        self.hold_active = False

        in_topic = self.get_parameter("input_topic").value
        out_topic = self.get_parameter("output_topic").value
        spin_topic = self.get_parameter("spin_topic").value
        idle_spin_topic = self.get_parameter("idle_spin_topic").value

        self.pub = self.create_publisher(Twist, out_topic, 1)
        self.create_subscription(Twist, in_topic, self.on_cmd, 1)
        # The smoother can ramp for several more cycles after a zero input.
        # Gate its output too, keeping collision_monitor the only final writer.
        self.guarded = self.create_publisher(Twist, 'cmd_vel_guarded', 1)
        self.create_subscription(Twist, 'cmd_vel_smoothed', self.on_smoothed, 1)
        for action in ('navigate_to_pose', 'navigate_through_poses'):
            self.create_subscription(GoalStatusArray, f'/{action}/_action/status',
                                     self.on_goal_status, 10)
        self.create_subscription(Float32, spin_topic, self.on_spin_topic, 10)
        self.create_subscription(Float32, idle_spin_topic, self.on_idle_spin_topic, 10)
        self.create_subscription(Bool, "/nav_active", self.on_nav_active, 10)
        self.create_subscription(Bool, "/gicp_healthy", self.on_gicp_healthy, 10)
        self.add_on_set_parameters_callback(self.on_params)
        self.create_timer(0.01, self.watchdog)
        self.create_timer(0.05, self.on_idle_timer)
        self.get_logger().info(
            f"{in_topic} -> {out_topic} (spin_wz={self.spin_wz:.2f}, "
            f"idle_spin_wz={self.idle_spin_wz:.2f}, phase_lead_s={self.phase_lead_s:.3f})"
        )

    @staticmethod
    def _clamp(val):
        if not math.isfinite(val):
            return 0.0
        return max(-MAX_ABS_SPIN_WZ, min(MAX_ABS_SPIN_WZ, val))

    def on_params(self, params):
        idle_before = self._effective_idle_wz()
        for p in params:
            if p.name == "spin_wz":
                self.spin_wz = self._clamp(float(p.value))
            elif p.name == "idle_spin_wz":
                self.idle_spin_wz = self._clamp(float(p.value))
                self.idle_armed = self.watchdog()
            elif p.name == "spin_when_idle":
                self.spin_when_idle = bool(p.value)
                self.idle_armed = self.watchdog()
            elif p.name == "moving_threshold":
                self.moving_threshold = max(0.0, float(p.value))
            elif p.name == "phase_lead_s":
                self.phase_lead_s = max(0.0, min(0.25, float(p.value)))
        self._release_hold_if_idle_ended(idle_before, "parameters")
        return SetParametersResult(successful=True)

    def on_spin_topic(self, msg):
        idle_before = self._effective_idle_wz()
        self.spin_wz = self._clamp(float(msg.data))
        self.get_logger().info(f"Updated spin_wz via topic: {self.spin_wz:.2f} rad/s")
        self._release_hold_if_idle_ended(idle_before, "spin topic")

    def on_idle_spin_topic(self, msg):
        idle_before = self._effective_idle_wz()
        self.idle_spin_wz = self._clamp(float(msg.data))
        self.idle_armed = self.watchdog()
        self.get_logger().info(f"Updated idle_spin_wz via topic: {self.idle_spin_wz:.2f} rad/s")
        self._release_hold_if_idle_ended(idle_before, "idle topic")

    def on_nav_active(self, msg):
        self.watchdog()
        self.nav_active = bool(msg.data)
        self.nav_stamp = time.monotonic()
        self.watchdog()

    def on_gicp_healthy(self, msg):
        self.watchdog()
        self.gicp_healthy = bool(msg.data)
        self.health_stamp = time.monotonic()
        self.watchdog()

    def watchdog(self):
        now = time.monotonic()
        ready = (self.nav_active and self.gicp_healthy
                 and now - self.nav_stamp < NAV_TIMEOUT_S
                 and now - self.health_stamp < GICP_TIMEOUT_S)
        if ready != self.enabled:
            self.enabled = ready
            if ready:
                self.enabled_since_ns = self.get_clock().now().nanoseconds
            else:
                self.interrupted = True
                self.idle_armed = False
                self.hold_active = False
                self.last_cmd_time = self.last_moving_time = 0.0
                self.pub.publish(Twist())
                self.guarded.publish(Twist())
        return ready and not self.interrupted

    def on_goal_status(self, msg):
        # RC bounce or a late result must never revive the interrupted goal.
        if not self.interrupted or not self.enabled:
            return
        for status in msg.status_list:
            stamp = status.goal_info.stamp
            if (status.status == GoalStatus.STATUS_EXECUTING and
                    stamp.sec * 10**9 + stamp.nanosec > self.enabled_since_ns):
                self.interrupted = False
                self.last_moving_time = time.monotonic()
                return

    def on_smoothed(self, msg):
        allowed = self.watchdog() and (self.last_cmd_time or self.hold_active)
        self.guarded.publish(msg if allowed else Twist())

    def _release_hold_if_idle_ended(self, idle_before, reason):
        # While holding, the mixer itself keeps republishing idle spin upstream.
        # Once idle ends without a newer driving command, send one zero request
        # immediately so velocity_smoother starts braking instead of waiting for
        # velocity_timeout with the old idle command as its last input.
        if abs(idle_before) <= 1e-4 or abs(self._effective_idle_wz()) > 1e-4:
            return
        if not self.hold_active:
            return
        self.hold_active = False
        self.pub.publish(Twist())
        self.get_logger().info(
            f"hold ended ({reason}): sent immediate zero upstream to smoother"
        )

    def _effective_idle_wz(self):
        if not self.watchdog() or not self.idle_armed:
            return 0.0
        if abs(self.idle_spin_wz) > 1e-4:
            return self.idle_spin_wz
        if self.spin_when_idle and abs(self.spin_wz) > 1e-4:
            return self.spin_wz
        return 0.0

    def on_cmd(self, msg):
        if not self.watchdog():
            self.pub.publish(Twist())
            return
        now = time.monotonic()
        self.last_cmd_time = now
        out = Twist()
        vx = msg.linear.x if math.isfinite(msg.linear.x) else 0.0
        vy = msg.linear.y if math.isfinite(msg.linear.y) else 0.0
        wz = msg.angular.z if math.isfinite(msg.angular.z) else 0.0
        moving = math.hypot(vx, vy) > self.moving_threshold

        if moving:
            self.last_moving_time = now
            self.hold_active = False
            wz_out = self.spin_wz if abs(self.spin_wz) > 1e-4 else wz
            if abs(wz_out) > 1e-4 and self.phase_lead_s > 0.0:
                ang = -wz_out * self.phase_lead_s
                ca, sa = math.cos(ang), math.sin(ang)
                out.linear.x = ca * vx - sa * vy
                out.linear.y = sa * vx + ca * vy
            else:
                out.linear.x = vx
                out.linear.y = vy
            out.angular.z = wz_out
        else:
            out.linear.x = 0.0
            out.linear.y = 0.0
            idle_wz = self._effective_idle_wz()
            if abs(idle_wz) > 1e-4:
                out.angular.z = idle_wz
                self.hold_active = True
            else:
                out.angular.z = wz
                self.hold_active = False
        self.pub.publish(out)

    def on_idle_timer(self):
        idle_wz = self._effective_idle_wz()
        if abs(idle_wz) <= 1e-4:
            return
        now = time.monotonic()
        if (now - self.last_moving_time) < self.idle_hold_delay_s:
            return
        if (now - self.last_cmd_time) < 0.12:
            return
        out = Twist()
        out.angular.z = idle_wz
        self.hold_active = True
        self.pub.publish(out)


def main():
    rclpy.init()
    node = SpinCmdMixer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
