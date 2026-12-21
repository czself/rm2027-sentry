#!/usr/bin/env python3
"""Expand /map cells onto a 0.01 m grid and publish /map_1cm."""

from array import array
import math

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy


class FineStaticMap(Node):
    def __init__(self):
        super().__init__('fine_static_map')
        qos = QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.publisher = self.create_publisher(
            OccupancyGrid, '/map_1cm', qos)
        self.subscription = self.create_subscription(
            OccupancyGrid, '/map', self.on_map, qos)

    def on_map(self, msg):
        resolution = float(msg.info.resolution)
        width = int(msg.info.width)
        height = int(msg.info.height)
        if not math.isfinite(resolution) or resolution <= 0.0:
            self.get_logger().error(
                f'invalid /map resolution {resolution}; not publishing')
            return
        ratio = resolution / 0.01
        factor = int(round(ratio))
        if factor < 1 or abs(ratio - factor) > 1e-6:
            self.get_logger().error(
                f'invalid /map resolution {resolution}: not an integer '
                'multiple of 0.01 m; not publishing')
            return
        if width <= 0 or height <= 0 or len(msg.data) != width * height:
            self.get_logger().error(
                f'invalid /map shape {width}x{height} '
                f'data={len(msg.data)}; not publishing')
            return

        source = np.asarray(msg.data, dtype=np.int8).reshape(
            (height, width))
        expanded = np.repeat(
            np.repeat(source, factor, axis=0), factor, axis=1)
        payload = array('b')
        payload.frombytes(expanded.astype(np.int8, copy=False).tobytes())

        out = OccupancyGrid()
        out.header.frame_id = msg.header.frame_id
        out.header.stamp = msg.header.stamp
        out.info.map_load_time = msg.info.map_load_time
        out.info.resolution = 0.01
        out.info.width = width * factor
        out.info.height = height * factor
        out.info.origin = msg.info.origin
        out.data = payload
        self.publisher.publish(out)
        self.get_logger().info(
            f'/map_1cm published dimensions={out.info.width}x'
            f'{out.info.height} (source {width}x{height}, factor={factor})')


def main():
    rclpy.init()
    node = FineStaticMap()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
