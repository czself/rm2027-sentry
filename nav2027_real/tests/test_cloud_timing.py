"""Exercise acquisition-time transforms without any connection to hardware."""
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.time import Time

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'perception'))
from cloud_to_odom import CloudToOdom
from odom_base_bridge import OdomBaseBridge


class TimingTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.bridge = CloudToOdom()
        self.bridge.publisher = Mock()
        self.bridge.scan_publisher = Mock()
        self.t = self.bridge.get_clock().now().nanoseconds - 20_000_000
        self.cloud = self.bridge._make_xyz_cloud(
            np.array([[0., 0., 0.], [1., 0., 0.2]]), self.stamp(), 'body', [9, 42])

    def tearDown(self):
        self.bridge.destroy_node()

    def stamp(self, offset=0):
        return Time(nanoseconds=self.t + offset * 1_000_000).to_msg()

    def add_tf(self, offset, x):
        for frame, child, shift in [('odom', 'base_link', x), ('base_link', 'body', 0.0)]:
            msg = TransformStamped()
            msg.header.frame_id = frame
            msg.child_frame_id = child
            msg.header.stamp = self.stamp(offset)
            msg.transform.rotation.w = 1.0
            msg.transform.translation.x = shift
            self.bridge.tf_buffer.set_transform(msg, 'test')

    def test_waits_for_interpolation_and_preserves_stamp_and_intensity(self):
        self.add_tf(-10, 1.0)
        self.bridge.on_cloud(self.cloud)
        self.bridge.publisher.publish.assert_not_called()
        self.bridge.scan_publisher.publish.assert_not_called()
        self.add_tf(10, 3.0)
        self.bridge.flush_pending()
        world = self.bridge.publisher.publish.call_args.args[0]
        scan = self.bridge.scan_publisher.publish.call_args.args[0]
        self.assertEqual(world.header.stamp, self.stamp())
        self.assertEqual(scan.header.stamp, self.stamp())
        self.assertEqual(scan.header.frame_id, 'base_link')
        self.assertEqual(world.header.frame_id, 'odom')
        np.testing.assert_allclose(self.bridge._xyz(world), [[3., 0., 0.2]])
        np.testing.assert_allclose(self.bridge._intensity(scan), [42])
        self.bridge.on_cloud(self.cloud)
        self.bridge.publisher.publish.assert_called_once()

    def test_expiry_without_tf_cannot_relabel_a_later_transform(self):
        self.bridge.on_cloud(self.cloud)
        _, t, m = self.bridge.pending[0]
        self.bridge.pending[0] = (0.0, t, m)
        self.add_tf(0, 2.0)
        self.bridge.flush_pending()
        self.assertFalse(self.bridge.pending)
        self.bridge.publisher.publish.assert_not_called()

    def test_rejects_wrong_frame_and_stale_stamp(self):
        self.cloud.header.frame_id = 'map'
        self.bridge.on_cloud(self.cloud)
        self.cloud.header.frame_id = 'body'
        for stamp in [Time().to_msg(), self.stamp(-5000), self.stamp(5000)]:
            self.cloud.header.stamp = stamp
            self.bridge.on_cloud(self.cloud)
        self.assertFalse(self.bridge.pending)

    def test_missing_intensity_produces_valid_scan_field(self):
        self.add_tf(0, 0.0)
        self.cloud.fields.pop()
        self.bridge.on_cloud(self.cloud)
        scan = self.bridge.scan_publisher.publish.call_args.args[0]
        self.assertIn('intensity', [f.name for f in scan.fields])
        np.testing.assert_allclose(self.bridge._intensity(scan), [0])

    def test_bridge_does_not_invent_pose_acquisition_time(self):
        odom = OdomBaseBridge()
        self.addCleanup(odom.destroy_node)
        odom.pub = Mock()
        odom.tf_broadcaster = Mock()
        data = Odometry()
        data.header.frame_id = 'camera_init'
        data.child_frame_id = 'body'
        data.pose.pose.orientation.x = 1.
        data.pose.pose.orientation.w = 0.
        odom.callback(data)
        data.header.stamp = self.stamp(5000)
        odom.callback(data)
        odom.pub.publish.assert_not_called()
        data.header.stamp = self.stamp()
        odom.callback(data)
        data.header.stamp = self.stamp(-40)
        odom.callback(data)
        data.header.stamp = self.stamp(40)
        data.pose.pose.position.x = float('nan')
        odom.callback(data)
        odom.pub.publish.assert_called_once()
        self.assertEqual(odom.pub.publish.call_args.args[0].header.stamp, self.stamp())


if __name__ == '__main__':
    unittest.main()
