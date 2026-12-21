"""Non-blocking, single-owner Nav2 action client for the execution node.

Only the execution path constructs Navigator. Importing this module never loads
ROS. Call send/cancel/poll serially on the decision timer, with monotonic seconds.
Keep polling during a stop or round transition until the old goal is resolved.
"""

import math
import uuid
from dataclasses import dataclass
from typing import Any

# action_msgs/GoalStatus. Unknown, accepted, executing or canceling are not final.
_TERMINAL = {4: "SUCCEEDED", 5: "CANCELED", 6: "FAILED"}


@dataclass(frozen=True, slots=True)
class NavResult:
    tag: tuple
    status: str
    remaining: float | None = None
    detail: str = ""


@dataclass(slots=True)
class _Goal:
    tag: tuple
    uid: bytes
    sent_at: float
    ack: Any = None
    handle: Any = None
    result: Any = None
    cancel_at: float | None = None
    cancel_reply: Any = None
    cancel_confirmed: bool = False
    fault: str = ""
    remaining: float | None = None

    def feedback(self, msg):
        # Each callback belongs to its original goal, even across a round reset.
        try:
            if self.cancel_at is not None or bytes(msg.goal_id.uuid) != self.uid:
                return
            distance = float(msg.feedback.distance_remaining)
            self.remaining = distance if math.isfinite(distance) and distance >= 0 else None
        except (AttributeError, TypeError, ValueError, OverflowError):
            self.remaining = None


class _Nav2Client:
    """ROS-only transport. The UUID is known even if the send reply is lost."""

    def __init__(self, node, action_name):
        from action_msgs.srv import CancelGoal
        from nav2_msgs.action import NavigateToPose
        from rclpy.action import ActionClient
        from unique_identifier_msgs.msg import UUID

        self._node = node
        self._uuid = UUID
        self._request = CancelGoal.Request
        self._goal = NavigateToPose.Goal
        self._action = ActionClient(node, NavigateToPose, action_name)
        self._cancel = node.create_client(CancelGoal, action_name + "/_action/cancel_goal")

    def server_is_ready(self):
        return self._action.server_is_ready()

    def send(self, uid, x, y, yaw, feedback):
        goal = self._goal()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self._node.get_clock().now().to_msg()
        pose = goal.pose.pose
        pose.position.x, pose.position.y = float(x), float(y)
        pose.orientation.z = math.sin(yaw / 2)
        pose.orientation.w = math.cos(yaw / 2)
        return self._action.send_goal_async(
            goal, goal_uuid=self._uuid(uuid=list(uid)), feedback_callback=feedback
        )

    def cancel_by_id(self, uid):
        # Non-zero goal UUID, zero stamp. Never use a cancel-all request.
        request = self._request()
        request.goal_info.goal_id = self._uuid(uuid=list(uid))
        return self._cancel.call_async(request)


def _done(future):
    return future is not None and (future.done() or future.cancelled())


class Navigator:
    """One outstanding goal, including unresolved sends and cancellations.

    Client injection is for isolated, graph-free tests. A timeout closes the
    motion gate immediately. Only explicit rejection or a terminal result can
    release ownership, even if the server has accepted the cancel request.
    """

    def __init__(
        self,
        node,
        action_name="/navigate_to_pose",
        *,
        client=None,
        ack_timeout=3.0,
        cancel_timeout=2.0,
        execution_timeout=45.0,
    ):
        if not all(math.isfinite(v) and v > 0 for v in (ack_timeout, cancel_timeout, execution_timeout)):
            raise ValueError("Navigation timeouts must be finite and positive")
        self._client = client if client is not None else _Nav2Client(node, action_name)
        self._ack_timeout = ack_timeout
        self._cancel_timeout = cancel_timeout
        self._execution_timeout = execution_timeout
        self._active: _Goal | None = None

    @property
    def busy(self) -> bool:
        return self._active is not None

    @property
    def cancelling(self) -> bool:
        return self.busy and self._active.cancel_at is not None

    @property
    def fault(self) -> str:
        return self._active.fault if self.busy else ""

    @property
    def remaining(self) -> float | None:
        return self._active.remaining if self.busy else None

    @property
    def goal_id(self) -> bytes | None:
        return self._active.uid if self.busy else None

    @property
    def accepted(self) -> bool:
        g = self._active
        return (
            g is not None
            and g.handle is not None
            and g.cancel_at is None
            and g.result is not None
            and not _done(g.result)
            # Status can still be 0 before the first status array arrives.
            and g.handle.status in (0, 1, 2)
            and self.ready()
        )

    def ready(self) -> bool:
        try:
            return not self.fault and bool(self._client.server_is_ready())
        except Exception:
            return False

    def send(self, tag: tuple, x: float, y: float, yaw: float, now: float) -> bool:
        if self.busy or not all(map(math.isfinite, (x, y, yaw, now))) or not self.ready():
            return False
        g = _Goal(tuple(tag), uuid.uuid4().bytes, now)
        self._active = g
        try:
            g.ack = self._client.send(g.uid, x, y, yaw, g.feedback)
            if g.ack is None:
                raise RuntimeError("missing send future")
        except Exception as exc:
            # The request may have crossed the transport before it raised.
            self._fail(now, f"send failed: {exc}")
            return False
        return True

    def cancel(self, now: float):
        g = self._active
        if g is None or g.cancel_at is not None:
            return
        g.cancel_at = now
        self._request_cancel(g)

    def _fail(self, now, reason):
        g = self._active
        g.fault = g.fault or reason
        self.cancel(now)

    def _request_cancel(self, g):
        try:
            g.cancel_reply = (
                g.handle.cancel_goal_async() if g.handle is not None else self._client.cancel_by_id(g.uid)
            )
        except Exception as exc:
            g.fault = g.fault or f"cancel failed: {exc}"

    def _finish(self, status, detail=""):
        g = self._active
        self._active = None
        if g.fault:
            status, detail = "FAILED", g.fault
        elif g.cancel_at is not None and status == "SUCCEEDED":
            # Arrival racing with a withdrawal must not advance the new plan.
            status = "CANCELED"
        return [NavResult(g.tag, status, g.remaining, detail)]

    def poll(self, now: float) -> list[NavResult]:
        g = self._active
        if g is None:
            return []
        if not math.isfinite(now) or now < g.sent_at:
            self._fail(now, "invalid monotonic time")
        elif not self.ready() and not g.fault:
            self._fail(now, "navigation server unavailable")
        elif g.handle is None and now - g.sent_at >= self._ack_timeout:
            self._fail(now, "goal acknowledgement timeout")
        elif g.cancel_at is None and now - g.sent_at >= self._execution_timeout:
            self._fail(now, "goal execution timeout")

        if _done(g.cancel_reply):
            reply, g.cancel_reply = g.cancel_reply, None
            try:
                response = reply.result()
                g.cancel_confirmed = response.return_code == 0 and any(
                    bytes(info.goal_id.uuid) == g.uid for info in response.goals_canceling
                )
                # A UUID cancel can reach the server before the goal itself.
                if not g.cancel_confirmed and g.handle is not None:
                    g.fault = g.fault or "cancel not acknowledged"
            except Exception as exc:
                g.fault = g.fault or f"cancel reply failed: {exc}"

        if _done(g.ack):
            ack, g.ack = g.ack, None
            try:
                handle = ack.result()
                if bytes(handle.goal_id.uuid) != g.uid:
                    raise ValueError("unexpected goal UUID")
                if not handle.accepted:
                    return self._finish("FAILED", "goal rejected")
                g.handle = handle
                if g.cancel_at is not None and not g.cancel_confirmed:
                    self._request_cancel(g)
                g.result = handle.get_result_async()
                if g.result is None:
                    raise RuntimeError("missing result future")
            except Exception as exc:
                self._fail(now, f"goal acknowledgement failed: {exc}")

        if _done(g.result):
            result, g.result = g.result, None
            try:
                status = result.result().status
                if status in _TERMINAL:
                    return self._finish(_TERMINAL[status])
                self._fail(now, f"unconfirmed goal status: {status}")
            except Exception as exc:
                self._fail(now, f"goal result failed: {exc}")
        if g.cancel_at is not None and now - g.cancel_at >= self._cancel_timeout:
            self._fail(now, "missing terminal result after cancellation")
        return []
