#!/usr/bin/env python3
"""Point-LIO -> 2D navigation bridge for the inverted Mid-360 corridor setup.

Input : /aft_mapped_to_init  (nav_msgs/Odometry, frame camera_init -> body)
Output: /odometry            (nav_msgs/Odometry, frame odom -> base_link)
        TF odom -> base_link (2D horizontal projection, +X gimbal front,
                              +Y gimbal left, +Z up)
        TF base_link -> body (full 3D residual, used by pointcloud_to_laserscan
                              to consume Point-LIO cloud_registered_body)

The sensor (body) frame is mounted upside-down on the gimbal.  The mounting
rotation/translation is the same static TF base_link -> front_mid360 that the
launch publishes (default roll=pi, x/y/z/yaw configurable).  The LIO pose
camera_init -> body is first re-expressed as camera_init -> base_link, then
projected onto the horizontal plane.  No ground truth, no per-point loops.

ROS args (all optional, launch overrides them):
  odom_topic:=aft_mapped_to_init
  odom_frame:=odom              base_frame:=base_link  body_frame:=body
  sensor_roll:=3.141592653589793 sensor_pitch:=0.0 sensor_yaw:=0.0
  sensor_x:=0.0 sensor_y:=0.0 sensor_z:=0.0
  publish_odom_tf:=true publish_body_tf:=true
"""

import math

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from tf2_ros import TransformBroadcaster


def _normalize_quat(q):
    x, y, z, w = q
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if n < 1e-12:
        return (0.0, 0.0, 0.0, 1.0)
    return (x / n, y / n, z / n, w / n)


def _quat_mul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


def _quat_inv(q):
    x, y, z, w = q
    return (-x, -y, -z, w)


def _quat_from_euler(roll, pitch, yaw):
    cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
    return _normalize_quat((
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    ))


def _quat_to_yaw(q):
    x, y, z, w = q
    return math.atan2(2.0 * (w * z + x * y),
                      1.0 - 2.0 * (y * y + z * z))


def _quat_rotate(q, v):
    """Rotate vector v from the child frame to the parent frame of q."""
    x, y, z, w = q
    vx, vy, vz = v
    tx = 2.0 * (y * vz - z * vy)
    ty = 2.0 * (z * vx - x * vz)
    tz = 2.0 * (x * vy - y * vx)
    return (
        vx + w * tx + (y * tz - z * ty),
        vy + w * ty + (z * tx - x * tz),
        vz + w * tz + (x * ty - y * tx),
    )


def _normalize_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class OdomBaseBridge(Node):
    def __init__(self):
        super().__init__('odom_base_bridge')

        self.odom_topic = self.declare_parameter(
            'odom_topic', 'aft_mapped_to_init').value
        self.odom_frame = self.declare_parameter('odom_frame', 'odom').value
        self.base_frame = self.declare_parameter('base_frame', 'base_link').value
        self.body_frame = self.declare_parameter('body_frame', 'body').value
        self.sensor_roll = float(self.declare_parameter(
            'sensor_roll', math.pi).value)
        self.sensor_pitch = float(self.declare_parameter(
            'sensor_pitch', 0.0).value)
        self.sensor_yaw = float(self.declare_parameter(
            'sensor_yaw', 0.0).value)
        self.sensor_x = float(self.declare_parameter('sensor_x', 0.0).value)
        self.sensor_y = float(self.declare_parameter('sensor_y', 0.0).value)
        self.sensor_z = float(self.declare_parameter('sensor_z', 0.0).value)
        self.publish_odom_tf = bool(self.declare_parameter(
            'publish_odom_tf', True).value)
        self.publish_body_tf = bool(self.declare_parameter(
            'publish_body_tf', True).value)
        self.max_output_rate = float(self.declare_parameter(
            'max_output_rate', 50.0).value)
        if not math.isfinite(self.max_output_rate) or self.max_output_rate <= 0.0:
            raise ValueError('max_output_rate must be positive')
        self.min_output_period = 1.0 / self.max_output_rate

        # base_link -> sensor mounting, same values as the static TF.
        self.q_base_sensor = _quat_from_euler(
            self.sensor_roll, self.sensor_pitch, self.sensor_yaw)
        self.t_base_sensor = (self.sensor_x, self.sensor_y, self.sensor_z)

        self.last = None  # (x, y, yaw, stamp_sec)

        self.pub = self.create_publisher(Odometry, '/odometry', 20)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.sub = self.create_subscription(
            Odometry, self.odom_topic, self.callback, 10)

        self.get_logger().info(
            'bridge: %s -> /odometry; odom=%s base=%s body=%s; '
            'mount roll=%.6f pitch=%.6f yaw=%.6f t=(%.4f, %.4f, %.4f)'
            % (self.odom_topic, self.odom_frame, self.base_frame,
               self.body_frame, self.sensor_roll, self.sensor_pitch,
               self.sensor_yaw, self.sensor_x, self.sensor_y, self.sensor_z))

    def _stamp_seconds(self, stamp):
        return float(stamp.sec) + float(stamp.nanosec) * 1e-9

    def callback(self, msg):
        stamp = msg.header.stamp
        if stamp.sec < 0 or not 0 <= stamp.nanosec < 1_000_000_000 or (
                stamp.sec == 0 and stamp.nanosec == 0):
            self.get_logger().warning('dropping invalid LIO stamp', throttle_duration_sec=2.0)
            return
        # Reject a clock jump before it can prevent subsequent valid updates.
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        if stamp_ns > self.get_clock().now().nanoseconds + 100_000_000:
            self.get_logger().warning('dropping future LIO stamp', throttle_duration_sec=2.0)
            return
        now_s = self._stamp_seconds(stamp)
        if self.last is not None and now_s - self.last[3] < self.min_output_period:
            return

        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        if (not all(math.isfinite(v) for v in (p.x, p.y, p.z, q.x, q.y, q.z, q.w))
                or abs(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w - 1.0) > 0.01):
            self.get_logger().warning('dropping invalid LIO pose', throttle_duration_sec=2.0)
            return
        q_w_body = _normalize_quat((q.x, q.y, q.z, q.w))
        p_w_body = (p.x, p.y, p.z)

        # camera_init -> base_link = camera_init -> body * (base_link -> body)^-1
        q_sensor_base = _quat_inv(self.q_base_sensor)
        q_w_base = _normalize_quat(_quat_mul(q_w_body, q_sensor_base))
        yaw = _quat_to_yaw(q_w_base)
        p_w_base = tuple(
            a - b for a, b in zip(
                p_w_body, _quat_rotate(q_w_base, self.t_base_sensor)))
        x, y = p_w_base[0], p_w_base[1]

        vx_body = vy_body = wz = 0.0
        if self.last is not None:
            dt = now_s - self.last[3]
            if 0.0 < dt <= 0.5:
                vx_world = (x - self.last[0]) / dt
                vy_world = (y - self.last[1]) / dt
                wz = _normalize_angle(yaw - self.last[2]) / dt
                cy, sy = math.cos(yaw), math.sin(yaw)
                vx_body = cy * vx_world + sy * vy_world
                vy_body = -sy * vx_world + cy * vy_world
        self.last = (x, y, yaw, now_s)

        q_yaw = _quat_from_euler(0.0, 0.0, yaw)

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x = x
        odom.pose.pose.position.y = y
        odom.pose.pose.position.z = 0.0
        odom.pose.pose.orientation.x = q_yaw[0]
        odom.pose.pose.orientation.y = q_yaw[1]
        odom.pose.pose.orientation.z = q_yaw[2]
        odom.pose.pose.orientation.w = q_yaw[3]
        odom.twist.twist.linear.x = vx_body
        odom.twist.twist.linear.y = vy_body
        odom.twist.twist.angular.z = wz
        odom.pose.covariance[0] = 0.01
        odom.pose.covariance[7] = 0.01
        odom.pose.covariance[35] = 0.02
        odom.twist.covariance[0] = 0.01
        odom.twist.covariance[7] = 0.01
        odom.twist.covariance[35] = 0.02
        self.pub.publish(odom)

        if self.publish_odom_tf:
            t = TransformStamped()
            t.header.stamp = stamp
            t.header.frame_id = self.odom_frame
            t.child_frame_id = self.base_frame
            t.transform.translation.x = x
            t.transform.translation.y = y
            t.transform.translation.z = 0.0
            t.transform.rotation.x = q_yaw[0]
            t.transform.rotation.y = q_yaw[1]
            t.transform.rotation.z = q_yaw[2]
            t.transform.rotation.w = q_yaw[3]
            self.tf_broadcaster.sendTransform(t)

        if self.publish_body_tf:
            # base_link -> body: full residual 3D transform.  It lets the
            # deskewed cloud_registered_body be transformed into base_link.
            q_base_world = _quat_inv(q_yaw)
            p_base_world = (x, y, p_w_base[2])
            q_base_body = _normalize_quat(
                _quat_mul(q_base_world, q_w_body))
            p_base_body = _quat_rotate(
                q_base_world,
                (p_w_body[0] - p_base_world[0],
                 p_w_body[1] - p_base_world[1],
                 p_w_body[2] - p_base_world[2]))
            tb = TransformStamped()
            tb.header.stamp = stamp
            tb.header.frame_id = self.base_frame
            tb.child_frame_id = self.body_frame
            tb.transform.translation.x = p_base_body[0]
            tb.transform.translation.y = p_base_body[1]
            tb.transform.translation.z = p_base_body[2]
            tb.transform.rotation.x = q_base_body[0]
            tb.transform.rotation.y = q_base_body[1]
            tb.transform.rotation.z = q_base_body[2]
            tb.transform.rotation.w = q_base_body[3]
            self.tf_broadcaster.sendTransform(tb)


def main():
    rclpy.init()
    node = OdomBaseBridge()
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
