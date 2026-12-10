#!/usr/bin/env python3
"""从 ROS2 image_raw 话题保存标定图像，不依赖远端 OpenCV。

远程小主机使用方法：
  source /opt/ros/humble/setup.bash
  source /home/myself/ros_ws/install/setup.bash
  python3 ros_capture_ppm.py --duration 60 --interval 0.5

输出是 PPM，方便拉回本机后用 OpenCV 做棋盘角点检测和标定。
"""

import argparse
import time
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description="ROS2 标定图像采集")
    parser.add_argument("--topic", default="/image_raw")
    parser.add_argument("--output", default="calib_images")
    parser.add_argument("--duration", type=float, default=60.0)
    parser.add_argument("--interval", type=float, default=0.5)
    args = parser.parse_args()

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image

    output = Path(args.output)
    output.mkdir(parents=True, exist_ok=True)

    class Collector(Node):
        def __init__(self):
            super().__init__("calibration_ppm_collector")
            self.count = 0
            self.last_save = 0.0
            self.last_shape = None
            self.create_subscription(
                Image, args.topic, self.on_image, qos_profile_sensor_data)

        def on_image(self, msg):
            now = time.monotonic()
            if now - self.last_save < args.interval:
                return
            encoding = msg.encoding.lower()
            if encoding not in ("rgb8", "bgr8"):
                self.get_logger().warning(
                    f"skip unsupported encoding={msg.encoding}")
                return

            width = int(msg.width)
            height = int(msg.height)
            row_bytes = width * 3
            raw = bytes(msg.data)
            if len(raw) < int(msg.step) * height:
                self.get_logger().warning("skip short image buffer")
                return

            payload = b"".join(
                raw[y * int(msg.step): y * int(msg.step) + row_bytes]
                for y in range(height))
            if encoding == "bgr8":
                converted = bytearray(payload)
                for i in range(0, len(converted), 3):
                    converted[i], converted[i + 2] = (
                        converted[i + 2], converted[i])
                payload = bytes(converted)

            header = (b"P6\n" + f"{width} {height}".encode() +
                      b"\n255\n")
            path = output / f"calib_{self.count:04d}.ppm"
            path.write_bytes(header + payload)
            self.count += 1
            self.last_save = now
            self.last_shape = (width, height, msg.encoding)
            self.get_logger().info(
                f"saved {path.name} {width}x{height} {msg.encoding}")

    rclpy.init()
    node = Collector()
    deadline = time.monotonic() + args.duration
    try:
        while time.monotonic() < deadline and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        print(f"COLLECTED={node.count} SHAPE={node.last_shape} DIR={output}")
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
