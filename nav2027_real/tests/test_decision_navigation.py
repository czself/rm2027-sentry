"""Offline Nav2 adapter tests. No ROS context, graph or hardware is created."""
from concurrent.futures import Future
import math
from pathlib import Path
import sys
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from sentry_decision.navigation import Navigator, NavResult


def goal_id(uid):
    return NS(uuid=list(uid))


def cancel_reply(uid):
    return NS(return_code=0, goals_canceling=[NS(goal_id=goal_id(uid))])


class Client:
    """Manual futures for the client and individual accepted goal handles."""

    def __init__(self):
        self.server_is_ready = Mock(return_value=True)
        self.requests = []
        self.cancel_by_id = Mock(return_value=Future())

    def send(self, uid, x, y, yaw, feedback):
        handle = NS(goal_id=goal_id(uid), accepted=True, status=1,
                    get_result_async=Mock(return_value=Future()),
                    cancel_goal_async=Mock(return_value=Future()))
        req = NS(uid=uid, ack=Future(), handle=handle, feedback=feedback,
                 result=handle.get_result_async.return_value,
                 cancel=handle.cancel_goal_async.return_value)
        self.requests.append(req)
        return req.ack


class NavigationTests(unittest.TestCase):
    def setUp(self):
        self.client = Client()
        self.nav = Navigator(None, client=self.client)
        self.tag = (1, 1, 1, 1)
        self.next_tag = (2, 1, 1, 1)

    def send(self, tag=None, now=0.):
        self.assertTrue(self.nav.send(tag or self.tag, 3., 2., 0., now))
        self.assertTrue(self.nav.busy)
        self.assertFalse(self.nav.accepted)
        req = self.client.requests[-1]
        self.assertEqual(req.uid, self.nav.goal_id)
        self.assertEqual(len(req.uid), 16)
        self.assertTrue(any(req.uid))
        return req

    def accept(self, tag=None, now=0.):
        req = self.send(tag, now)
        req.ack.set_result(req.handle)
        self.assertEqual(self.nav.poll(now + 0.05), [])
        self.assertTrue(self.nav.accepted)
        return req

    def assert_locked(self, now):
        self.assertTrue(self.nav.busy)
        self.assertFalse(self.nav.accepted)
        self.assertTrue(self.nav.cancelling)
        self.assertFalse(self.nav.send(self.next_tag, 4., 3., 0., now))

    def test_unavailable_and_invalid_input_never_dispatch(self):
        self.assertFalse(self.nav.send(self.tag, 1., math.nan, 0., 0.))
        self.client.server_is_ready.return_value = False
        self.assertFalse(self.nav.ready())
        self.assertFalse(self.nav.send(self.tag, 1., 2., 0., 0.))
        self.nav.cancel(1.)
        self.client.cancel_by_id.assert_not_called()
        self.assertEqual([], self.client.requests)
        self.assertIsNone(self.nav.goal_id)

    def test_only_current_finite_distance_and_single_success_event(self):
        req = self.accept()
        self.assertFalse(self.nav.send(self.next_tag, 4., 3., 0., 0.1))
        self.assertEqual(len(self.client.requests), 1)
        for d in (-1, math.inf, math.nan):
            req.feedback(NS(goal_id=req.handle.goal_id, feedback=NS(distance_remaining=d)))
            self.assertIsNone(self.nav.remaining)
        req.feedback(NS(goal_id=req.handle.goal_id, feedback=NS(distance_remaining=.25)))
        req.feedback(NS(goal_id=goal_id(bytes(16)), feedback=NS(distance_remaining=99.)))
        self.assertEqual(self.nav.remaining, .25)
        req.result.set_result(NS(status=4))
        self.assertFalse(self.nav.accepted)
        self.assertEqual(self.nav.poll(.2), [NavResult(self.tag, 'SUCCEEDED', .25)])
        self.assertFalse(self.nav.busy)
        self.assertIsNone(self.nav.remaining)
        self.assertEqual(self.nav.poll(.3), [])
        req.handle.cancel_goal_async.assert_not_called()

    def test_explicit_rejection_is_terminal(self):
        req = self.send()
        req.handle.accepted = False
        req.ack.set_result(req.handle)
        self.assertEqual(self.nav.poll(.2)[0].status, 'FAILED')
        self.assertFalse(self.nav.busy)
        req.handle.get_result_async.assert_not_called()
        self.accept(self.next_tag, now=.3)

    def test_cancel_before_ack_then_late_acceptance_uses_only_own_uuid(self):
        req = self.send()
        self.nav.cancel(.1)
        self.nav.cancel(.2)
        self.client.cancel_by_id.assert_called_once_with(req.uid)
        self.client.cancel_by_id.return_value.set_result(NS(return_code=2))
        self.assertEqual(self.nav.poll(.3), [])
        self.assert_locked(.4)
        req.ack.set_result(req.handle)
        self.nav.poll(.5)
        req.handle.cancel_goal_async.assert_called_once()
        req.cancel.set_result(cancel_reply(req.uid))
        self.assertEqual(self.nav.poll(.6), [])
        self.assert_locked(.7)
        req.result.set_result(NS(status=5))
        self.assertEqual(self.nav.poll(.8), [NavResult(self.tag, 'CANCELED')])
        self.assertFalse(self.nav.busy)

    def test_early_cancel_confirmed_does_not_trigger_duplicate_request(self):
        req = self.send()
        self.nav.cancel(.1)
        self.client.cancel_by_id.return_value.set_result(cancel_reply(req.uid))
        req.ack.set_result(req.handle)
        self.nav.poll(.3)
        self.assert_locked(.4)
        req.handle.cancel_goal_async.assert_not_called()
        req.result.set_result(NS(status=4))
        self.assertEqual(self.nav.poll(.5), [NavResult(self.tag, 'CANCELED')])

    def test_no_ack_never_permits_resend_even_after_round_change(self):
        req = self.send()
        for now in (3., 5., 10., 300.):
            self.assertEqual(self.nav.poll(now), [])
            self.assert_locked(now)
            self.assertIn('timeout', self.nav.fault)
            self.assertFalse(self.nav.ready())
        self.client.cancel_by_id.assert_called_once_with(req.uid)
        self.assertEqual(len(self.client.requests), 1)
        req.ack.set_result(req.handle)
        self.nav.poll(301.)
        req.handle.cancel_goal_async.assert_called_once()
        self.assert_locked(301.)
        req.result.set_result(NS(status=5))
        outcome, = self.nav.poll(302.)
        self.assertEqual((outcome.tag, outcome.status), (self.tag, 'FAILED'))
        self.assertTrue(self.nav.ready())
        self.assertFalse(self.nav.busy)

    def test_first_poll_after_ack_deadline_does_not_open_permit(self):
        req = self.send()
        req.ack.set_result(req.handle)
        self.assertEqual(self.nav.poll(3.1), [])
        self.assert_locked(3.2)
        self.assertIn('timeout', self.nav.fault)

    def test_terminal_before_late_cancel_reply_does_not_poison_new_goal(self):
        req = self.accept()
        self.nav.cancel(.1)
        self.nav.cancel(.2)
        self.assert_locked(.3)
        req.handle.cancel_goal_async.assert_called_once()
        self.client.cancel_by_id.assert_not_called()
        req.result.set_result(NS(status=5))
        self.assertEqual(self.nav.poll(.4), [NavResult(self.tag, 'CANCELED')])
        current = self.accept(self.next_tag, now=.5)
        self.assertNotEqual(current.uid, req.uid)
        req.feedback(NS(goal_id=req.handle.goal_id, feedback=NS(distance_remaining=1.)))
        req.cancel.set_result(NS(return_code=2))
        self.assertEqual(self.nav.poll(.7), [])
        self.assertIsNone(self.nav.remaining)
        self.assertTrue(self.nav.accepted)
        current.result.set_result(NS(status=6))
        self.assertEqual(self.nav.poll(.8), [NavResult(self.next_tag, 'FAILED')])

    def test_cancel_reply_is_not_terminal_and_wrong_uuid_never_unlocks(self):
        req = self.accept()
        self.nav.cancel(.1)
        req.cancel.set_result(cancel_reply(bytes(16)))
        self.nav.poll(.2)
        self.assertTrue(self.nav.fault)
        self.assert_locked(.3)
        self.assertEqual(self.nav.poll(3.), [])
        self.assert_locked(3.)

    def test_cancel_ack_without_terminal_times_out_closed(self):
        req = self.accept()
        self.nav.cancel(.1)
        req.cancel.set_result(cancel_reply(req.uid))
        self.nav.poll(.2)
        self.assertEqual(self.nav.fault, '')
        self.assert_locked(.3)
        self.nav.poll(2.2)
        self.assertIn('terminal', self.nav.fault)
        self.assert_locked(2.3)

    def test_execution_deadline_cancels_and_reports_failure_at_terminal(self):
        req = self.accept()
        self.assertEqual(self.nav.poll(45.), [])
        self.assert_locked(46.)
        self.assertIn('timeout', self.nav.fault)
        req.handle.cancel_goal_async.assert_called_once()
        req.result.set_result(NS(status=4))
        self.assertEqual(self.nav.poll(47.)[0].status, 'FAILED')

    def test_lost_server_closes_permit_even_after_reconnection(self):
        req = self.accept()
        self.client.server_is_ready.return_value = False
        self.assertFalse(self.nav.accepted)
        self.nav.poll(.2)
        self.client.server_is_ready.return_value = True
        self.nav.poll(.3)
        self.assert_locked(.4)
        self.assertFalse(self.nav.ready())
        req.handle.cancel_goal_async.assert_called_once()

    def test_unknown_status_does_not_release_goal(self):
        req = self.accept()
        req.handle.status = 3
        self.assertFalse(self.nav.accepted)
        req.result.set_result(NS(status=0))
        self.assertEqual(self.nav.poll(.2), [])
        self.assert_locked(.3)
        self.assertIn('status', self.nav.fault)

    def test_transport_exception_might_have_sent_the_goal(self):
        self.client.send = Mock(side_effect=OSError('write error'))
        self.assertFalse(self.nav.send(self.tag, 1., 2., 0., 0.))
        self.assert_locked(.2)
        self.assertTrue(self.nav.fault)
        self.client.cancel_by_id.assert_called_once_with(self.nav.goal_id)

    def test_cancelled_send_future_is_not_a_goal_rejection(self):
        req = self.send()
        req.ack.cancel()
        self.assertEqual(self.nav.poll(.2), [])
        self.assert_locked(.3)
        self.assertTrue(self.nav.fault)
        self.client.cancel_by_id.assert_called_once_with(req.uid)

    def test_lost_result_future_closes_permit_without_unlocking(self):
        req = self.accept()
        req.result.set_exception(OSError('lost result'))
        self.assertFalse(self.nav.accepted)
        self.assertEqual(self.nav.poll(.2), [])
        self.assert_locked(.3)
        self.assertIn('lost result', self.nav.fault)
        req.handle.cancel_goal_async.assert_called_once()

    def test_wrong_handle_never_cancels_someone_elses_goal(self):
        req = self.send()
        req.handle.goal_id = goal_id(bytes(16))
        req.ack.set_result(req.handle)
        self.nav.poll(.2)
        self.assert_locked(.3)
        req.handle.cancel_goal_async.assert_not_called()
        self.client.cancel_by_id.assert_called_once_with(req.uid)

    def test_transport_wires_the_same_uuid_and_a_map_pose_without_ros(self):
        action, node = Mock(), Mock()
        goal = NS(pose=NS(header=NS(), pose=NS(position=NS(), orientation=NS())))
        modules = {
            'action_msgs.srv': NS(CancelGoal=NS(Request=lambda: NS(goal_info=NS()))),
            'nav2_msgs.action': NS(NavigateToPose=NS(Goal=lambda: goal)),
            'rclpy.action': NS(ActionClient=Mock(return_value=action)),
            'unique_identifier_msgs.msg': NS(UUID=NS),
        }
        with patch.dict(sys.modules, modules):
            nav = Navigator(node, '/robot/navigate_to_pose')
        self.assertTrue(nav.send(self.tag, 2., 3., math.pi / 2, .1))
        kwargs = action.send_goal_async.call_args.kwargs
        self.assertEqual(bytes(kwargs['goal_uuid'].uuid), nav.goal_id)
        self.assertEqual(goal.pose.header.frame_id, 'map')
        self.assertEqual((goal.pose.pose.position.x, goal.pose.pose.position.y), (2., 3.))
        self.assertAlmostEqual(goal.pose.pose.orientation.z, math.sqrt(.5))
        self.assertAlmostEqual(goal.pose.pose.orientation.w, math.sqrt(.5))
        nav.cancel(.2)
        self.assertEqual(node.create_client.call_args.args[1],
                         '/robot/navigate_to_pose/_action/cancel_goal')
        request, = node.create_client.return_value.call_async.call_args.args
        self.assertEqual(bytes(request.goal_info.goal_id.uuid), nav.goal_id)


if __name__ == '__main__':
    unittest.main()
