"""Readiness regressions using real ROS messages and a real tf2 buffer.

Run in an isolated ROS domain; these tests publish no motion commands.
They exercise startup decisions, not localization accuracy or hardware.
"""

import contextlib
import io
import json
from pathlib import Path
import sys
import unittest

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from wait_for_gicp import GicpReadiness


class ReadinessTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node = GicpReadiness(5, 1.5, 0.5, True)
        self.tf_epoch = self.node.get_clock().now().nanoseconds
        self.node.on_health(Bool(data=True))
        for offset in (-0.03, -0.02, -0.01):
            self.node.on_scan(self.scan(offset))
        self.node.on_odometry(self.odometry())
        grid = OccupancyGrid()
        grid.header.frame_id = 'map'
        grid.info.width = grid.info.height = 1
        grid.info.resolution = 0.05
        grid.info.origin.orientation.w = 1.0
        grid.data = [0]
        self.node.on_map(grid)
        self.set_tf('map', 'odom')
        self.set_tf('odom', 'base_link')
        for total in range(1, 6):
            self.quality(total)

    def tearDown(self):
        self.node.destroy_node()

    def stamp(self, offset=0.0):
        return Time(nanoseconds=self.node.get_clock().now().nanoseconds +
                    int(offset * 1e9)).to_msg()

    def scan(self, offset=0.0):
        msg = LaserScan()
        msg.header.frame_id = 'base_link'
        msg.header.stamp = self.stamp(offset)
        msg.angle_increment = 0.1
        msg.range_min = 0.1
        msg.range_max = 10.0
        msg.ranges = [1.0, 2.0, float('inf')]
        return msg

    def odometry(self, offset=0.0):
        msg = Odometry()
        msg.header.frame_id = 'odom'
        msg.child_frame_id = 'base_link'
        msg.header.stamp = self.stamp(offset)
        msg.pose.pose.orientation.w = 1.0
        return msg

    def set_tf(self, parent, child, offset=0.0):
        msg = TransformStamped()
        msg.header.frame_id = parent
        msg.child_frame_id = child
        msg.header.stamp = Time(nanoseconds=self.tf_epoch + int(offset * 1e9)).to_msg()
        msg.transform.rotation.w = 1.0
        self.node.tf_buffer.set_transform(msg, 'test_fixture')

    def quality(self, total, rejected=0, **extra):
        values = dict(accepted=True, converged=True,
                      accepted_total=total, rejected_total=rejected)
        values.update(extra)
        with contextlib.redirect_stdout(io.StringIO()):
            self.node.on_quality(String(data=json.dumps(values)))

    def test_valid_chain_is_ready(self):
        self.assertTrue(self.node.ready())

    def test_republished_old_scan_cannot_open_gate(self):
        msg = self.scan(-5.0)
        for _ in range(5):
            self.node.on_scan(msg)
        self.assertFalse(self.node.ready())

    def test_repeated_recent_scan_does_not_count_as_new_frames(self):
        self.node.scan_sequence = 0
        msg = self.scan()
        for _ in range(5):
            self.node.on_scan(msg)
        self.assertFalse(self.node.ready())

    def test_future_scan_is_rejected(self):
        self.node.on_scan(self.scan(5.0))
        self.assertFalse(self.node.ready())

    def test_zero_stamp_scan_is_rejected(self):
        msg = self.scan()
        msg.header.stamp = Time().to_msg()
        self.node.on_scan(msg)
        self.assertFalse(self.node.ready())

    def test_old_or_future_odometry_invalidates_previous_sample(self):
        for offset in (-5.0, 5.0):
            with self.subTest(offset=offset):
                self.node.on_odometry(self.odometry(offset))
                self.assertFalse(self.node.ready())

    def test_invalid_odometry_invalidates_previous_sample(self):
        msg = self.odometry()
        msg.child_frame_id = 'wrong_frame'
        self.node.on_odometry(msg)
        self.assertFalse(self.node.ready())

    def test_existing_but_old_tf_does_not_open_gate(self):
        for parent, child in [('map', 'odom'), ('odom', 'base_link')]:
            with self.subTest(edge=child):
                self.node.tf_buffer.clear()
                # The other edge has history at the same old time, making a
                # lookup possible even though one producer has stopped.
                self.set_tf('map', 'odom', -5.0)
                self.set_tf('odom', 'base_link', -5.0)
                self.set_tf('map', 'odom', -5.0 if child == 'odom' else 0.0)
                self.set_tf('odom', 'base_link', -5.0 if child == 'base_link' else 0.0)
                self.assertFalse(self.node.ready())

    def test_future_tf_is_rejected(self):
        self.node.tf_buffer.clear()
        self.set_tf('map', 'odom', 5.0)
        self.set_tf('odom', 'base_link', 5.0)
        self.assertFalse(self.node.ready())

    def test_missed_rejection_breaks_accepted_streak(self):
        self.quality(6, rejected=1)
        self.assertFalse(self.node.ready())
        for total in range(7, 11):
            self.quality(total, rejected=1)
        self.assertTrue(self.node.ready())

    def test_missed_acceptances_do_not_prove_consecutive_samples(self):
        self.quality(9)
        self.assertFalse(self.node.ready())

    def test_quality_publisher_restart_can_recover_after_new_streak(self):
        for total in range(1, 5):
            self.quality(total)
            self.assertFalse(self.node.ready())
        self.quality(5)
        self.assertTrue(self.node.ready())

    def test_quality_gap_breaks_streak_even_before_required_count(self):
        self.node.accepted_sequence = 2
        self.node.quality_wall -= 10.0
        for total in range(6, 9):
            self.quality(total)
        self.assertFalse(self.node.ready())

    def test_non_object_quality_does_not_crash(self):
        for payload in ('[]', 'null', '1', '"text"'):
            with self.subTest(payload=payload):
                self.node.on_quality(String(data=payload))
                self.assertFalse(self.node.ready())

    def test_incomplete_or_inconsistent_quality_is_rejected(self):
        for values in ({'accepted': True, 'accepted_total': 6},
                       {'accepted': True, 'converged': False,
                        'accepted_total': 6, 'rejected_total': 0}):
            self.node.on_quality(String(data=json.dumps(values)))
            self.assertFalse(self.node.ready())

    def test_health_failure_requires_new_acceptance_streak(self):
        self.node.on_health(Bool(data=False))
        self.node.on_health(Bool(data=True))
        self.assertFalse(self.node.ready())

    def test_bad_map_invalidates_previously_valid_map(self):
        self.node.on_map(OccupancyGrid())
        self.assertFalse(self.node.ready())


if __name__ == '__main__':
    unittest.main()
