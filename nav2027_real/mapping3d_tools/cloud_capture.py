#!/usr/bin/env python3
"""Capture world-frame LIO scans into bounded chunks and a voxel PCD map."""
import argparse
import json
import os
from pathlib import Path
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2, PointField


def decode(msg):
    fields = {f.name: f for f in msg.fields}
    names = [n for n in ('x', 'y', 'z', 'intensity') if n in fields]
    if not all(n in fields and fields[n].datatype == PointField.FLOAT32
               for n in ('x', 'y', 'z')):
        raise ValueError('expected float32 XYZ')
    endian = '>' if msg.is_bigendian else '<'
    dtype = np.dtype({'names': names,
                      'formats': [endian + 'f4'] * len(names),
                      'offsets': [fields[n].offset for n in names],
                      'itemsize': msg.point_step})
    raw = np.ndarray((msg.height, msg.width), dtype=dtype, buffer=msg.data,
                     strides=(msg.row_step, msg.point_step))
    out = np.zeros((msg.height * msg.width, 4), dtype='<f4')
    for i, name in enumerate(('x', 'y', 'z', 'intensity')):
        if name in names:
            out[:, i] = raw[name].ravel()
    return out[np.isfinite(out).all(axis=1)]


def voxel(points, size):
    if not len(points):
        return points
    keys = np.floor(points[:, :3] / size).astype(np.int64)
    _, indices = np.unique(keys, axis=0, return_index=True)
    return points[np.sort(indices)]


def write_pcd(path, points):
    header = ('# .PCD v0.7\nVERSION 0.7\nFIELDS x y z intensity\n'
              'SIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\n'
              f'WIDTH {len(points)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n'
              f'POINTS {len(points)}\nDATA binary\n')
    tmp = path.with_suffix(path.suffix + '.tmp')
    with tmp.open('wb') as stream:
        stream.write(header.encode('ascii'))
        stream.write(np.asarray(points, dtype='<f4').tobytes())
        stream.flush()
        os.fsync(stream.fileno())
    tmp.replace(path)


class Capture(Node):
    def __init__(self, output, voxel_size=0.05, self_radius=0.40,
                 max_map_points=4_000_000, chunk_points=200_000):
        super().__init__('nav3d_cloud_capture')
        self.output = Path(output)
        (self.output / 'chunks').mkdir(parents=True, exist_ok=True)
        self.pending = []
        self.pending_points = 0
        self.map_points = np.empty((0, 4), dtype='<f4')
        self.voxel_size = float(voxel_size)
        self.self_radius = float(self_radius)
        self.max_map_points = int(max_map_points)
        self.chunk_points = int(chunk_points)
        self.robot_xy = None
        self.self_filtered = 0
        self.scans = self.chunk_count = self.total_points = 0
        self.started = time.time()
        self.last_stamp = None
        qos = QoSProfile(depth=20, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.sub = self.create_subscription(PointCloud2, '/cloud_registered',
                                            self.receive, qos)
        self.odom_sub = self.create_subscription(
            Odometry, '/aft_mapped_to_init', self.receive_odom, qos)
        self.pub = self.create_publisher(
            PointCloud2, '/mapping3d/map',
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.timer = self.create_timer(5.0, self.flush)

    def receive_odom(self, msg):
        p = msg.pose.pose.position
        self.robot_xy = (float(p.x), float(p.y))

    def receive(self, msg):
        if msg.header.frame_id != 'camera_init':
            raise ValueError(f'unexpected frame: {msg.header.frame_id}')
        points = decode(msg)
        if self.robot_xy is not None and len(points):
            rx, ry = self.robot_xy
            r2 = (points[:, 0] - rx) ** 2 + (points[:, 1] - ry) ** 2
            keep = r2 >= self.self_radius ** 2
            self.self_filtered += int(np.count_nonzero(~keep))
            points = points[keep]
        self.pending.append(points)
        self.pending_points += len(points)
        self.total_points += len(points)
        self.scans += 1
        self.last_stamp = msg.header.stamp
        if self.pending_points >= self.chunk_points:
            self.flush()

    def flush(self):
        if not self.pending:
            return
        points = np.concatenate(self.pending)
        self.pending.clear()
        self.pending_points = 0
        self.chunk_count += 1
        write_pcd(self.output / 'chunks' / f'scan_{self.chunk_count:06d}.pcd', points)
        self.map_points = voxel(np.concatenate((self.map_points, points)), self.voxel_size)
        while len(self.map_points) > self.max_map_points:
            self.voxel_size *= 1.25
            self.map_points = voxel(self.map_points, self.voxel_size)
            self.get_logger().warn(
                'map point cap reached; voxel -> %.3f m (%d points)'
                % (self.voxel_size, len(self.map_points)))
        write_pcd(self.output / 'map_3d.pcd', self.map_points)
        status = {'frame': 'camera_init', 'scans': self.scans,
                  'chunks': self.chunk_count, 'raw_world_points': self.total_points,
                  'map_points': len(self.map_points), 'voxel_m': self.voxel_size,
                  'self_radius_m': self.self_radius,
                  'self_filtered_points': self.self_filtered,
                  'robot_xy': list(self.robot_xy) if self.robot_xy else None,
                  'elapsed_s': round(time.time() - self.started, 1),
                  'updated_unix': time.time(),
                  'stamp_sec': self.last_stamp.sec,
                  'bbox_min': self.map_points[:, :3].min(axis=0).tolist() if len(self.map_points) else [],
                  'bbox_max': self.map_points[:, :3].max(axis=0).tolist() if len(self.map_points) else []}
        tmp = self.output / 'capture_status.json.tmp'
        tmp.write_text(json.dumps(status, indent=2))
        tmp.replace(self.output / 'capture_status.json')
        if rclpy.ok():
            msg = PointCloud2()
            msg.header.frame_id = 'camera_init'
            msg.header.stamp = self.last_stamp
            msg.height, msg.width = 1, len(self.map_points)
            msg.fields = [PointField(name=n, offset=i * 4,
                                     datatype=PointField.FLOAT32, count=1)
                          for i, n in enumerate(('x', 'y', 'z', 'intensity'))]
            msg.point_step, msg.row_step = 16, len(self.map_points) * 16
            msg.is_dense = True
            msg.data = self.map_points.tobytes()
            self.pub.publish(msg)
        if rclpy.ok():
            self.get_logger().info(json.dumps(status))
        else:
            print(json.dumps(status), flush=True)


def self_test():
    import tempfile
    msg = PointCloud2()
    msg.height, msg.width = 2, 2
    msg.point_step, msg.row_step = 20, 48
    msg.is_bigendian = True
    msg.fields = [PointField(name=n, offset=i * 4, datatype=7, count=1)
                  for i, n in enumerate(('x', 'y', 'z', 'intensity'))]
    buf = bytearray(96)
    view = np.ndarray((2, 2, 4), dtype='>f4', buffer=buf, strides=(48, 20, 4))
    expected = np.array([[1, 2, 3, 4], [1.01, 2, 3, 8],
                         [np.nan, 0, 0, 0], [-1, -2, -3, 2]], dtype='f4')
    view[:] = expected.reshape(2, 2, 4)
    msg.data = bytes(buf)
    result = decode(msg)
    np.testing.assert_allclose(result, expected[[0, 1, 3]])
    assert len(voxel(result, 0.1)) == 2
    with tempfile.TemporaryDirectory() as folder:
        path = Path(folder) / 'test.pcd'
        write_pcd(path, result)
        payload = path.read_bytes().split(b'DATA binary\n', 1)[1]
        np.testing.assert_array_equal(np.frombuffer(payload, dtype='<f4').reshape(-1, 4), result)
    print('PASS: padded big-endian PointCloud2, finite filtering, voxel merge and binary PCD')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output')
    parser.add_argument('--voxel', type=float, default=0.05,
                        help='voxel size in metres (default 0.05)')
    parser.add_argument('--self-radius', type=float, default=0.40,
                        help='drop points closer than this XY radius to the robot')
    parser.add_argument('--max-map-points', type=int, default=4_000_000)
    parser.add_argument('--chunk-points', type=int, default=200_000)
    parser.add_argument('--self-test', action='store_true')
    args = parser.parse_args()
    if args.self_test:
        self_test()
        return
    if not args.output:
        parser.error('--output is required')
    rclpy.init()
    node = Capture(args.output, voxel_size=args.voxel,
                   self_radius=args.self_radius,
                   max_map_points=args.max_map_points,
                   chunk_points=args.chunk_points)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.flush()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
