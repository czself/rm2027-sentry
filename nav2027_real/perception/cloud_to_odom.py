#!/usr/bin/env python3
"""Republish Point-LIO's body-frame cloud in the odom frame.

`point_lio` publishes /cloud_registered_body in the moving `body` frame.
small_gicp_relocalization needs the registered scan expressed in `odom`, so
this node looks up TF(odom -> body), filters self-occlusion / range outliers,
transforms the points with numpy and publishes /cloud_registered_odom.

The node only reads TF and point clouds; it never publishes TF and never
touches /cmd_vel.
"""

from collections import deque
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       ReliabilityPolicy)
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2, PointField
from tf2_ros import Buffer, TransformException, TransformListener

FLOAT32 = 7
FLOAT64 = 8


def outside_footprint(points, half_x, half_y, margin=0.0):
    """Keep finite points outside the axis-aligned chassis footprint in base_link."""
    finite = np.isfinite(points).all(axis=1)
    return (finite
            & (np.abs(points[:, 0]) > half_x + margin)
            | finite & (np.abs(points[:, 1]) > half_y + margin))


def quaternion_matrix(q):
    """Return the 3x3 rotation matrix for a normalized quaternion."""
    x, y, z, w = q
    norm = x * x + y * y + z * z + w * w
    if norm < 1e-12:
        return np.eye(3)
    s = 1.0 / norm
    xx, yy, zz = x * x * s, y * y * s, z * z * s
    xy, xz, yz = x * y * s, x * z * s, y * z * s
    wx, wy, wz = w * x * s, w * y * s, w * z * s
    return np.array([
        [1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz), 2.0 * (xz + wy)],
        [2.0 * (xy + wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx)],
        [2.0 * (xz - wy), 2.0 * (yz + wx), 1.0 - 2.0 * (xx + yy)],
    ])


class CloudToOdom(Node):

    def __init__(self):
        super().__init__('cloud_to_odom')
        self.declare_parameter('input_topic', '/cloud_registered_body')
        self.declare_parameter('output_topic', '/cloud_registered_odom')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('body_frame', 'body')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('scan_output_topic', '/cloud_registered_body_scan')
        self.declare_parameter('near_output_topic', '')
        self.declare_parameter('near_min_height', 0.12)
        self.declare_parameter('near_max_height', 1.2)
        self.declare_parameter('footprint_half_x', 0.30)
        self.declare_parameter('footprint_half_y', 0.32)
        self.declare_parameter('footprint_margin', 0.02)
        self.declare_parameter('min_radius', 0.35)
        self.declare_parameter('max_radius', 15.0)
        self.declare_parameter('tf_timeout', 0.20)

        self.input_topic = self.get_parameter('input_topic').value
        self.output_topic = self.get_parameter('output_topic').value
        self.scan_output_topic = self.get_parameter('scan_output_topic').value
        self.near_output_topic = self.get_parameter('near_output_topic').value
        self.near_min_height = float(
            self.get_parameter('near_min_height').value)
        self.near_max_height = float(
            self.get_parameter('near_max_height').value)
        self.odom_frame = self.get_parameter('odom_frame').value
        self.body_frame = self.get_parameter('body_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.footprint_half_x = float(self.get_parameter('footprint_half_x').value)
        self.footprint_half_y = float(self.get_parameter('footprint_half_y').value)
        self.footprint_margin = float(self.get_parameter('footprint_margin').value)
        self.min_radius = float(self.get_parameter('min_radius').value)
        self.max_radius = float(self.get_parameter('max_radius').value)
        self.tf_timeout = float(self.get_parameter('tf_timeout').value)
        if not 0 < self.tf_timeout <= 0.5:
            raise ValueError('tf_timeout must be in (0, 0.5] seconds')
        self.pending = deque(maxlen=5)
        self.last_stamp = 0

        # point_lio offers /cloud_registered_body RELIABLE (depth 20).  A
        # BEST_EFFORT subscriber is compatible with both RELIABLE and
        # BEST_EFFORT publishers, so the bridge keeps working if the cloud is
        # republished later.
        sub_qos = QoSProfile(
            depth=5, history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE)
        # small_gicp_relocalization subscribes with the default RELIABLE QoS.
        pub_qos = QoSProfile(
            depth=5, history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_timer(0.01, self.flush_pending)
        self.publisher = self.create_publisher(
            PointCloud2, self.output_topic, pub_qos)
        self.scan_publisher = self.create_publisher(
            PointCloud2, self.scan_output_topic, pub_qos)
        self.near_publisher = None
        if self.near_output_topic:
            self.near_publisher = self.create_publisher(
                PointCloud2, self.near_output_topic, pub_qos)
        self.subscription = self.create_subscription(
            PointCloud2, self.input_topic, self.on_cloud, sub_qos)
        self.get_logger().info(
            '%s -> %s (odom=%s body=%s radius=[%.2f, %.2f] m)' % (
                self.input_topic, self.output_topic, self.odom_frame,
                self.body_frame, self.min_radius, self.max_radius))
        self.get_logger().info(
            'scan cloud %s in %s; removing returns inside footprint '
            'half=(%.2f, %.2f) margin=%.2f m'
            % (self.scan_output_topic, self.base_frame, self.footprint_half_x,
               self.footprint_half_y, self.footprint_margin))

    def _xyz(self, msg):
        if msg.row_step != msg.width * msg.point_step:
            raise ValueError('unsupported point cloud row padding')
        order = '>' if msg.is_bigendian else '<'
        by_name = {f.name: f for f in msg.fields}
        missing = [name for name in ('x', 'y', 'z') if name not in by_name]
        if missing:
            raise ValueError('missing point fields: %s' % missing)
        formats = []
        offsets = []
        for name in ('x', 'y', 'z'):
            field = by_name[name]
            if field.datatype == FLOAT32:
                formats.append(order + 'f4')
            elif field.datatype == FLOAT64:
                formats.append(order + 'f8')
            else:
                raise ValueError('%s has unsupported datatype %d'
                                 % (name, field.datatype))
            offsets.append(field.offset)
        dtype = np.dtype({
            'names': ['x', 'y', 'z'],
            'formats': formats,
            'offsets': offsets,
            'itemsize': msg.point_step,
        })
        count = msg.width * msg.height
        arr = np.frombuffer(msg.data, dtype=dtype, count=count)
        return np.column_stack(
            [arr['x'], arr['y'], arr['z']]).astype(np.float64)

    def _intensity(self, msg):
        """Preserve point intensity for the installed scan converter."""
        count = msg.width * msg.height
        field = next((f for f in msg.fields if f.name == 'intensity'), None)
        if field is None:
            return np.zeros(count, dtype=np.float64)
        if field.datatype == FLOAT32:
            scalar_format = 'f4'
        elif field.datatype == FLOAT64:
            scalar_format = 'f8'
        else:
            raise ValueError('intensity has unsupported datatype %d'
                             % field.datatype)
        byte_order = '>' if msg.is_bigendian else '<'
        dtype = np.dtype({
            'names': ['intensity'],
            'formats': [byte_order + scalar_format],
            'offsets': [field.offset],
            'itemsize': msg.point_step,
        })
        values = np.frombuffer(msg.data, dtype=dtype, count=count)['intensity']
        return np.nan_to_num(values.astype(np.float64), copy=False)

    def _make_xyz_cloud(self, points, stamp, frame, intensity=None):
        out = PointCloud2()
        out.header.stamp = stamp
        out.header.frame_id = frame
        out.height = 1
        out.width = int(points.shape[0])
        out.fields = [
            PointField(name='x', offset=0, datatype=FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=FLOAT32, count=1),
        ]
        out.is_bigendian = False
        if intensity is None:
            out.point_step = 12
            out.row_step = out.point_step * out.width
            out.is_dense = True
            out.data = points.astype('<f4').tobytes()
            return out

        values = np.asarray(intensity, dtype=np.float32).reshape(-1)
        if values.size != out.width:
            raise ValueError('intensity length does not match point count')
        values = np.nan_to_num(values, copy=False)
        out.fields.append(
            PointField(name='intensity', offset=12, datatype=FLOAT32, count=1))
        out.point_step = 16
        out.row_step = out.point_step * out.width
        out.is_dense = True
        packed = np.empty((out.width, 4), dtype='<f4')
        packed[:, :3] = points.astype('<f4')
        packed[:, 3] = values
        out.data = packed.tobytes()
        return out

    def on_cloud(self, msg):
        # A cloud often arrives just before the bracketing odometry sample.
        # Let the same executor process TF callbacks, then interpolate at the
        # acquisition time. A moving gimbal makes "latest" unsafe here.
        if msg.header.frame_id != self.body_frame or msg.header.stamp.sec < 0:
            return
        stamp = Time.from_msg(msg.header.stamp)
        age_ns = self.get_clock().now().nanoseconds - stamp.nanoseconds
        if (stamp.nanoseconds <= self.last_stamp or
                not -100_000_000 <= age_ns <= 500_000_000):
            return
        self.last_stamp = stamp.nanoseconds
        self.pending.append((time.monotonic() + self.tf_timeout, stamp, msg))
        self.flush_pending()

    def flush_pending(self):
        while self.pending:
            deadline, stamp, msg = self.pending[0]
            if (time.monotonic() > deadline or
                    self.get_clock().now().nanoseconds - stamp.nanoseconds > 500_000_000):
                self.pending.popleft()
                self.get_logger().warn(
                    'drop expired cloud awaiting stamped TF', throttle_duration_sec=2.0)
                continue
            try:
                transform = self.tf_buffer.lookup_transform(
                    self.odom_frame, self.body_frame, stamp)
                base_body = self.tf_buffer.lookup_transform(
                    self.base_frame, self.body_frame, stamp)
            except TransformException:
                return
            self.pending.popleft()
            try:
                self.project_cloud(msg, transform, base_body)
            except (ValueError, TypeError) as exc:
                self.get_logger().warn('drop cloud: %s' % exc, throttle_duration_sec=2.0)

    def project_cloud(self, msg, transform, base_body):
        points = self._xyz(msg)
        if points.size == 0:
            return

        scan_points_body = points
        scan_intensity = self._intensity(msg)
        radius2 = points[:, 0] ** 2 + points[:, 1] ** 2
        keep = (np.isfinite(points).all(axis=1)
                & (radius2 >= self.min_radius ** 2)
                & (radius2 <= self.max_radius ** 2))
        points = points[keep]
        if points.size == 0:
            return

        translation = np.array([
            transform.transform.translation.x,
            transform.transform.translation.y,
            transform.transform.translation.z,
        ])
        rotation = quaternion_matrix([
            transform.transform.rotation.x,
            transform.transform.rotation.y,
            transform.transform.rotation.z,
            transform.transform.rotation.w,
        ])
        points_odom = points @ rotation.T + translation
        self.publisher.publish(
            self._make_xyz_cloud(points_odom, msg.header.stamp, self.odom_frame))

        # Project the original, untruncated scan to base_link and remove returns
        # from the robot body itself. A radial min_range cannot do this safely:
        # it also hides real obstacles near the front/rear corners.
        t_base_body = np.array([
            base_body.transform.translation.x,
            base_body.transform.translation.y,
            base_body.transform.translation.z,
        ])
        r_base_body = quaternion_matrix([
            base_body.transform.rotation.x,
            base_body.transform.rotation.y,
            base_body.transform.rotation.z,
            base_body.transform.rotation.w,
        ])
        scan_points_base = scan_points_body @ r_base_body.T + t_base_body
        external = outside_footprint(
            scan_points_base, self.footprint_half_x, self.footprint_half_y,
            self.footprint_margin)
        external_points = scan_points_base[external]
        self.scan_publisher.publish(
            self._make_xyz_cloud(external_points, msg.header.stamp,
                                 self.base_frame, scan_intensity[external]))
        if self.near_publisher is not None:
            near_finite = np.isfinite(scan_points_base).all(axis=1)
            near_radius2 = (scan_points_base[:, 0] ** 2 +
                            scan_points_base[:, 1] ** 2)
            near_mask = (near_finite & ~external &
                         (scan_points_base[:, 2] >= self.near_min_height) &
                         (scan_points_base[:, 2] <= self.near_max_height) &
                         (near_radius2 > 0.38 ** 2))
            near_points = scan_points_base[near_mask]
            self.near_publisher.publish(
                self._make_xyz_cloud(
                    near_points, msg.header.stamp, self.base_frame))


def main():
    rclpy.init()
    node = CloudToOdom()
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
