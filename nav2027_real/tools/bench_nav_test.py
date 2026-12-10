#!/usr/bin/env python3
"""C 板 NAV 台架工具：发 /cmd_vel 并实时观察 /nav_active。

安全约束：
- 平移速度 |v| <= 0.3 m/s，旋转 |wz| <= 0.5 rad/s，超出自动限幅；
- 20 Hz 发布；
- 正常结束、Ctrl+C 或 SIGTERM 都会先发 0.5 s 零速。

用法：
  python3 bench_nav_test.py --axis vx --speed 0.1 --duration 3
  python3 bench_nav_test.py --axis vy --speed 0.1 --duration 3
  python3 bench_nav_test.py --axis wz --speed 0.3 --duration 3
  python3 bench_nav_test.py --axis stop --duration 1
"""

import argparse
import math
import signal
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Bool

MAX_LINEAR_MPS = 0.3
MAX_ANGULAR_RPS = 0.5
PUBLISH_RATE_HZ = 20.0
STOP_HOLD_S = 0.5


def clamp_speed(axis: str, speed: float) -> float:
    if not math.isfinite(speed):
        raise ValueError("--speed must be finite")
    if axis == "stop":
        return 0.0
    limit = MAX_ANGULAR_RPS if axis == "wz" else MAX_LINEAR_MPS
    if abs(speed) > limit:
        print(
            f"[warn] --speed {speed} exceeds bench limit {limit}; clamped",
            flush=True,
        )
        return math.copysign(limit, speed)
    return speed


class BenchNav(Node):
    def __init__(self) -> None:
        super().__init__("bench_nav_test")
        self.publisher = self.create_publisher(Twist, "/cmd_vel", 10)
        self.nav_active = None
        self.create_subscription(Bool, "/nav_active", self._on_nav_active, 10)

    def _on_nav_active(self, msg: Bool) -> None:
        if self.nav_active != msg.data:
            self.nav_active = msg.data
            print(f"[nav_active] {self.nav_active}", flush=True)

    def spin_once(self) -> None:
        rclpy.spin_once(self, timeout_sec=0.0)

    def publish_for(self, twist: Twist, duration_s: float) -> None:
        period = 1.0 / PUBLISH_RATE_HZ
        end = time.monotonic() + duration_s
        next_tick = time.monotonic()
        while time.monotonic() < end:
            self.publisher.publish(twist)
            self.spin_once()
            next_tick += period
            delay = next_tick - time.monotonic()
            if delay > 0.0:
                time.sleep(delay)
            else:
                next_tick = time.monotonic()


def build_twist(axis: str, speed: float) -> Twist:
    twist = Twist()
    if axis == "vx":
        twist.linear.x = speed
    elif axis == "vy":
        twist.linear.y = speed
    elif axis == "wz":
        twist.angular.z = speed
    return twist


def parse_args(argv):
    parser = argparse.ArgumentParser(
        description="C 板 NAV 台架测试：发 /cmd_vel 并观察 /nav_active"
    )
    parser.add_argument("--axis", choices=("vx", "vy", "wz", "stop"), default="vx")
    parser.add_argument("--speed", type=float, default=0.1)
    parser.add_argument("--duration", type=float, default=3.0, help="秒")
    args = parser.parse_args(argv)
    if not math.isfinite(args.duration) or args.duration <= 0.0:
        parser.error("--duration must be finite and > 0")
    args.speed = clamp_speed(args.axis, args.speed)
    return args


def main(argv=None) -> int:
    args = parse_args(argv)

    def _on_term(_signum, _frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, _on_term)

    rclpy.init(args=[])
    node = BenchNav()
    zero = Twist()

    print(
        f"[bench] axis={args.axis} speed={args.speed} duration={args.duration}s "
        f"rate={PUBLISH_RATE_HZ:.0f}Hz limits: |v|<={MAX_LINEAR_MPS} m/s, "
        f"|wz|<={MAX_ANGULAR_RPS} rad/s",
        flush=True,
    )

    try:
        # 先 spin 一小段，让 /nav_active 的初始状态打印出来。
        settle_end = time.monotonic() + 0.2
        while time.monotonic() < settle_end:
            node.spin_once()
            time.sleep(0.01)

        node.publish_for(build_twist(args.axis, args.speed), args.duration)
    except KeyboardInterrupt:
        print("[bench] interrupted, sending zero", flush=True)
    finally:
        print(f"[bench] zero-speed hold {STOP_HOLD_S}s", flush=True)
        try:
            node.publish_for(zero, STOP_HOLD_S)
        finally:
            node.destroy_node()
            rclpy.shutdown()

    return 0


if __name__ == "__main__":
    sys.exit(main())