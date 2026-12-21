"""Permit and targeted cancellation tests. No command or action reaches Nav2."""
from pathlib import Path
import sys
import time
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

import rclpy
from rclpy.task import Future
from std_msgs.msg import Bool

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from nav_move import NAV_TIMEOUT, NavMove, NavigateToPose


def completed(value):
    future = Future()
    future.set_result(value)
    return future


class NavMoveTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init(args=[])

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.n = NavMove(.1, 0.)
        self.addCleanup(self.n.destroy_node)
        # Replace clients unconditionally. No test sends goals or cancels on the ROS graph.
        self.n.client.destroy()
        self.n.client = Mock()
        self.n.cancel_client = Mock()
        self.n.get_publishers_info_by_topic = Mock(
            return_value=[SimpleNamespace(node_name='collision_monitor')])
        self.sources = {'/nav_active': 1, '/gicp_healthy': 1, '/gicp_quality': 1}
        self.n.count_publishers = lambda name: self.sources.get(name, 0)
        self.n._nav_cb(Bool(data=True))
        self.n.nav_since -= .4
        self.n.ready = Mock(return_value=True)
        self.n.navigation_inputs_ready = Mock(return_value=True)
        self.n.odom_stamp = self.n.scan_stamp = self.n.get_clock().now().nanoseconds

    def test_cannot_run_on_initial_frame_or_stale_nav(self):
        self.n.nav_since = time.monotonic()
        self.assertIn('continuous', self.n.permit_error())
        self.n.nav_wall -= NAV_TIMEOUT + .1
        self.assertIn('stale', self.n.permit_error())

    def test_heartbeat_loss_latches_even_after_recovery(self):
        self.n.in_flight = True
        self.n._nav_cb(Bool(data=False))
        self.n._nav_cb(Bool(data=True))
        self.n.nav_since -= .4
        self.assertIn('lost', self.n.permit_error())
        self.assertEqual(self.n.nav_active_false, 1)

    def test_late_true_after_gap_latches(self):
        self.n.in_flight = True
        self.n.nav_wall -= .25
        self.n._nav_cb(Bool(data=True))
        self.assertIn('stale', self.n.permit_error())

    def test_isolated_output_or_duplicate_controller(self):
        pub = self.n.get_publishers_info_by_topic
        for names in ([], ['test_only'], ['collision_monitor'] * 2):
            pub.return_value = [SimpleNamespace(node_name=n) for n in names]
            self.assertIn('collision_monitor', self.n.permit_error())

    def test_gicp_cannot_fall_back_to_amcl(self):
        self.assertEqual('', self.n.permit_error())
        self.n.ready.return_value = False
        self.assertTrue(self.n.permit_error())
        self.sources = {'/nav_active': 1, '/amcl_pose': 1}
        self.assertIn('changed', self.n._routing_error())

    def test_healthy_amcl_keeps_scan_and_odom_checks(self):
        self.sources = {'/nav_active': 1, '/amcl_pose': 1}
        self.assertEqual('', self.n.permit_error())
        self.n.navigation_inputs_ready.assert_called()
        self.n.ready.assert_not_called()
        self.n.odom_stamp -= 400_000_000
        self.assertIn('odometry', self.n.permit_error())

    def test_incomplete_or_multiple_localizers(self):
        self.sources['/amcl_pose'] = 1
        self.assertTrue(self.n._routing_error())
        del self.sources['/amcl_pose'], self.sources['/gicp_quality']
        self.assertTrue(self.n._routing_error())

    def test_scan_stale(self):
        self.n.scan_stamp -= 400_000_000
        self.assertIn('scan', self.n.permit_error())

    def test_invalid_distance_never_sends(self):
        self.n.dx_m = float('inf')
        self.assertEqual(3, self.n.run())
        self.n.client.send_goal_async.assert_not_called()

    def prepare_goal(self):
        self.handle = Mock(accepted=True)
        self.n.client.send_goal_async.return_value = completed(self.handle)
        self.result = Future()
        self.handle.get_result_async.return_value = self.result

        def cancel():
            self.result.set_result(SimpleNamespace(status=5))
            return completed(SimpleNamespace(return_code=0))
        self.handle.cancel_goal_async.side_effect = cancel

    def test_nav_loss_cancels_own_handle_once(self):
        self.prepare_goal()
        with patch('nav_move.rclpy.spin_once', side_effect=lambda *a, **kw:
                   self.n._nav_cb(Bool(data=False))):
            result = self.n._run_goal(NavigateToPose.Goal(), 1.0)
        self.assertEqual(5, result.status)
        self.handle.cancel_goal_async.assert_called_once()
        self.n.cancel_client.call_async.assert_not_called()
        self.assertFalse(self.n.in_flight)

    def test_missing_ack_uses_nonzero_goal_uuid(self):
        self.n.client.send_goal_async.return_value = Future()
        self.n.cancel_client.call_async.return_value = completed(SimpleNamespace(return_code=0))
        with patch('nav_move.rclpy.spin_once', side_effect=lambda *a, **kw:
                   self.n._nav_cb(Bool(data=False))):
            self.assertIsNone(self.n._run_goal(NavigateToPose.Goal(), 1.0))
        goal_id = self.n.client.send_goal_async.call_args.kwargs['goal_uuid']
        self.assertTrue(any(goal_id.uuid))
        request = self.n.cancel_client.call_async.call_args.args[0]
        self.assertEqual(request.goal_info.goal_id, goal_id)

    def test_timeout_cancels(self):
        self.prepare_goal()
        self.assertEqual(5, self.n._run_goal(NavigateToPose.Goal(), 0.).status)
        self.assertIn('timeout', self.n.abort_reason)
        self.handle.cancel_goal_async.assert_called_once()

    def test_interrupt_cancels_before_shutdown(self):
        self.prepare_goal()
        with patch('nav_move.rclpy.spin_once', side_effect=[None, KeyboardInterrupt]):
            with self.assertRaises(KeyboardInterrupt):
                self.n._run_goal(NavigateToPose.Goal(), 1.0)
        self.handle.cancel_goal_async.assert_called_once()

    def test_complete_action_does_not_cancel(self):
        self.prepare_goal()
        self.result.set_result(SimpleNamespace(status=4))
        self.assertEqual(4, self.n._run_goal(NavigateToPose.Goal(), 1.).status)
        self.handle.cancel_goal_async.assert_not_called()


if __name__ == '__main__':
    unittest.main()
