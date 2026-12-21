"""Exercise real callbacks without a ROS graph or actuator publishers."""
from pathlib import Path
import sys
import time
import unittest
from unittest.mock import Mock

from action_msgs.msg import GoalStatus, GoalStatusArray
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, Float32

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from sentry_decision.node import DecisionNode
from tools.spin_cmd_mixer import SpinCmdMixer, NAV_TIMEOUT_S, GICP_TIMEOUT_S


class CutoffTest(unittest.TestCase):
    def setUp(self):
        m = self.m = SpinCmdMixer.__new__(SpinCmdMixer)
        m.pub, m.guarded = Mock(), Mock()
        m.nav_active = m.gicp_healthy = m.enabled = m.interrupted = False
        m.nav_stamp = m.health_stamp = -float("inf")
        m.hold_active = m.spin_when_idle = False
        m.idle_armed = True
        m.last_moving_time = m.last_cmd_time = m.idle_spin_wz = 0.0
        m.spin_wz, m.phase_lead_s, m.moving_threshold = 3.4, 0.013, 0.015
        m.get_clock = Mock()
        m.get_clock.return_value.now.return_value.nanoseconds = 10**9
        m.get_logger = Mock()
        m.on_nav_active(Bool(data=True))
        m.on_gicp_healthy(Bool(data=True))
        self.cmd = Twist()
        self.cmd.linear.x, self.cmd.linear.y, self.cmd.angular.z = 0.7, -0.3, 3.4

    def test_nav_false_immediate_and_continuous(self):
        m = self.m
        m.on_cmd(self.cmd)
        m.on_smoothed(self.cmd)
        edges = []
        for output in (m.pub, m.guarded):
            self.assertNotEqual(output.publish.call_args.args[0], Twist())
            output.publish.side_effect = lambda msg: edges.append((time.monotonic(), msg))
        start = time.monotonic()
        m.on_nav_active(Bool(data=False))
        self.assertEqual(len(edges), 2)
        self.assertLessEqual(max(t for t, _ in edges) - start, 0.05)
        for _ in range(3):
            m.on_cmd(self.cmd)
            m.on_smoothed(self.cmd)
        self.assertEqual(len(edges), 8)
        self.assertTrue(all(msg == Twist() for _, msg in edges))

    def test_stale_heartbeat_without_new_twist(self):
        m = self.m
        for stamp, limit in (("nav_stamp", NAV_TIMEOUT_S), ("health_stamp", GICP_TIMEOUT_S)):
            with self.subTest(stamp=stamp):
                m.on_cmd(self.cmd)
                setattr(m, stamp, time.monotonic() - limit - 0.01)
                self.assertFalse(m.watchdog())
                for output in (m.pub, m.guarded):
                    output.publish.assert_called_with(Twist())
                m.on_nav_active(Bool(data=True))
                m.on_gicp_healthy(Bool(data=True))
                self.assertFalse(m.watchdog())
                self.new_goal(2)

    def new_goal(self, sec):
        status = GoalStatus(status=GoalStatus.STATUS_EXECUTING)
        status.goal_info.stamp.sec = sec
        self.m.on_goal_status(GoalStatusArray(status_list=[status]))

    def test_bounce_old_goal_and_idle_do_not_resume(self):
        m = self.m
        m.on_idle_spin_topic(Float32(data=5.5))
        m.on_cmd(Twist())
        self.assertTrue(m.hold_active)
        m.on_gicp_healthy(Bool(data=False))
        m.pub.publish.assert_called_with(Twist())
        m.on_gicp_healthy(Bool(data=True))
        self.new_goal(1)
        m.on_cmd(self.cmd)
        m.pub.publish.assert_called_with(Twist())
        self.new_goal(2)
        m.on_smoothed(self.cmd)
        m.guarded.publish.assert_called_with(Twist())
        m.on_cmd(Twist())
        m.pub.publish.assert_called_with(Twist())
        m.on_cmd(self.cmd)
        self.assertEqual(m.pub.publish.call_args.args[0].angular.z, 3.4)

    def test_decision_cancels_and_requires_explicit_rearm(self):
        node = DecisionNode.__new__(DecisionNode)
        node.nav = Mock(busy=True)
        node.active = node.healthy = True
        node.polygon_hit = node.interrupted = False
        node.health_stamp = node.nav_stamp = node.scan_stamp = time.monotonic()
        node.on_nav(Bool(data=False))
        node.nav.cancel.assert_called_once()
        node.on_nav(Bool(data=True))
        self.assertFalse(node.rearm(None, Mock()).success)
        node.nav.busy = False
        self.assertIn("rearm", node.block_reason(time.monotonic()))
        self.assertTrue(node.rearm(None, Mock()).success)
        self.assertFalse(node.block_reason(time.monotonic()))
