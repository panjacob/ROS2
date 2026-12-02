"""Action forwarding and arbitration with controllable ROS client futures."""

import asyncio
from types import SimpleNamespace

import pytest
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from rclpy.action import GoalResponse
from rclpy.task import Future
from sensor_msgs.msg import JointState

from arm_gazebo.jog import JointJog
from arm_gazebo.motion_bridge import MotionBridge
from test_jog import URDF


def ready(value):
    future = Future()
    future.set_result(value)
    return future


class Handle:
    def __init__(self):
        self.request = FollowJointTrajectory.Goal()
        self.is_cancel_requested = False
        self.is_active = True
        self.outcome = None
        self.feedback = []

    def finish(self, state):
        self.outcome = state
        self.is_active = False

    def canceled(self):
        assert self.is_cancel_requested
        self.finish('canceled')

    def abort(self):
        self.finish('aborted')

    def succeed(self):
        self.finish('succeeded')

    def publish_feedback(self, message):
        self.feedback.append(message)


@pytest.fixture
def bridge(monkeypatch):
    import arm_gazebo.motion_bridge as module
    monkeypatch.setattr(module.time, 'monotonic', lambda: 0.)
    bridge = object.__new__(MotionBridge)
    bridge.jog = JointJog(URDF)
    bridge.jog.update(bridge.jog.names, [0., 0.], 0.)
    bridge.node = SimpleNamespace(get_clock=lambda: SimpleNamespace(
        now=lambda: SimpleNamespace(nanoseconds=50_000_000)))
    bridge.reserved = False
    bridge.generation = bridge.reserved_generation = 0
    bridge.cancel_pending = False
    bridge.internal_goal = None
    bridge._tcp_mode = False
    bridge._tcp_validation = None
    bridge._joint_feedback = {}
    bridge.published, bridge.reports = [], []
    bridge.publisher = SimpleNamespace(publish=bridge.published.append)
    bridge.status = SimpleNamespace(publish=bridge.reports.append)
    bridge.client = SimpleNamespace(server_is_ready=lambda: True)
    return bridge


def test_public_action_and_jog_cannot_own_controller_together(bridge):
    bridge.jog.command(['joint1'], [.1], 0.)
    assert bridge._goal(None) == GoalResponse.REJECT
    bridge.jog.stop(-1.)
    assert bridge._goal(None) == GoalResponse.ACCEPT
    assert bridge._goal(None) == GoalResponse.REJECT
    bridge._jog(JointState(name=['joint1'], velocity=[.1]))
    bridge._tick()
    assert not bridge.published
    assert bridge.jog.blocked
    bridge._jog(JointState(name=['joint1'], velocity=[0.]))
    assert not bridge.jog.blocked


def test_stop_flushes_jog_even_without_an_action_goal(bridge):
    bridge.jog.command(['joint1'], [.1], 0.)
    bridge.stop()
    assert not bridge.jog.active
    assert bridge.jog.blocked
    assert list(bridge.published[-1].points[0].positions) == [0., 0.]
    assert list(bridge.published[-1].points[0].velocities) == [0., 0.]
    assert bridge.published[-1].points[0].time_from_start.nanosec == 0


def test_replacement_jog_starts_at_measured_state(bridge):
    bridge.jog.update(bridge.jog.names, [.1, -.2], 0.)
    bridge._publish([.12, -.2])
    start, end = bridge.published[-1].points
    assert list(start.positions) == [.1, -.2]
    assert start.time_from_start.nanosec == 0
    assert list(end.positions) == [.12, -.2]
    assert end.time_from_start.nanosec == 120_000_000


@pytest.mark.parametrize('verdict', ['clear', 'collision', 'released'])
def test_tcp_jog_validates_segment_before_sending_and_discards_late_checks(bridge, verdict):
    checks = []

    def check(request):
        pending = Future()
        checks.append((request, pending))
        return pending

    bridge._validity = SimpleNamespace(service_is_ready=lambda: True, call_async=check)
    bridge._joint_feedback['gripper_left_joint'] = .02
    bridge.jog.last_sim_time = 0.
    bridge._tcp_jog(JointState(name=['joint1'], velocity=[.1]))
    bridge._tick()
    assert not bridge.published
    assert len(checks) == 3
    assert [list(request.robot_state.joint_state.position) for request, _ in checks] == [
        [.02, 0., 0.], [.02, .006, 0.], [.02, .012, 0.]]
    if verdict == 'released':
        bridge._tcp_jog(JointState(name=['joint1'], velocity=[0.]))
    for i, (_, pending) in enumerate(checks):
        pending.set_result(SimpleNamespace(valid=verdict != 'collision' or i != 1))
    trajectory, = bridge.published
    assert len(trajectory.points) == (2 if verdict == 'clear' else 1)
    if verdict == 'clear':
        assert list(trajectory.points[-1].positions) == [.012, 0.]
    else:
        assert not bridge.jog.active


def test_fast_tcp_jog_samples_the_path_and_resumes_at_checked_progress(bridge):
    checks = []

    def check(request):
        pending = Future()
        checks.append((request, pending))
        return pending

    bridge._validity = SimpleNamespace(service_is_ready=lambda: True, call_async=check)
    bridge.jog.last_sim_time = 0.
    bridge._tcp_jog(JointState(name=['joint2'], velocity=[.8]))
    bridge._tick()
    samples = [request.robot_state.joint_state.position[1] for request, _ in checks]
    assert len(samples) > 3
    assert max(b - a for a, b in zip(samples, samples[1:])) <= .021
    bridge.jog.update(bridge.jog.names, [0., .024], 0.)
    for _, pending in checks:
        pending.set_result(SimpleNamespace(valid=True))
    start, end = bridge.published[-1].points
    assert list(start.positions) == pytest.approx([0., .024])
    assert end.time_from_start.nanosec == pytest.approx(90_000_000, abs=1)


@pytest.mark.parametrize('code,status,outcome', [
    (0, GoalStatus.STATUS_SUCCEEDED, 'succeeded'),
    (-4, GoalStatus.STATUS_ABORTED, 'aborted'),
    (0, GoalStatus.STATUS_CANCELED, 'aborted'),
])
def test_plan_forwards_feedback_result_and_releases_reservation(bridge, code, status, outcome):
    handle = Handle()
    assert bridge._goal(handle.request) == GoalResponse.ACCEPT
    sent, cancelled = [], []
    result = FollowJointTrajectory.Result(error_code=code, error_string='test result')
    internal = SimpleNamespace(accepted=True,
        get_result_async=lambda: ready(SimpleNamespace(result=result, status=status)),
        cancel_goal_async=lambda: cancelled.append(True))

    def send(request, feedback_callback):
        sent.append(request)
        feedback_callback(SimpleNamespace(feedback=FollowJointTrajectory.Feedback()))
        return ready(internal)

    bridge.client.send_goal_async = send
    returned = asyncio.run(bridge._execute(handle))
    assert sent == [handle.request]
    assert len(handle.feedback) == 1
    assert returned.error_code == (code if status == GoalStatus.STATUS_SUCCEEDED or code else result.INVALID_GOAL)
    assert handle.outcome == outcome
    assert not bridge.reserved and bridge.internal_goal is None


def test_stop_between_acceptance_and_dispatch_never_sends_trajectory(bridge):
    handle = Handle()
    assert bridge._goal(handle.request) == GoalResponse.ACCEPT
    bridge.stop()
    asyncio.run(bridge._execute(handle))
    assert handle.outcome == 'aborted'
    assert not bridge.reserved


def test_cancel_while_internal_acceptance_is_pending(bridge):
    async def run():
        handle = Handle()
        assert bridge._goal(handle.request) == GoalResponse.ACCEPT
        accepted = asyncio.get_running_loop().create_future()
        bridge.client.send_goal_async = lambda *_, **__: accepted
        pending = asyncio.create_task(bridge._execute(handle))
        await asyncio.sleep(0)
        handle.is_cancel_requested = True
        bridge._cancel(handle)
        cancelled = []
        result = FollowJointTrajectory.Result()
        accepted.set_result(SimpleNamespace(accepted=True,
            cancel_goal_async=lambda: cancelled.append(True),
            get_result_async=lambda: ready(SimpleNamespace(result=result, status=GoalStatus.STATUS_CANCELED))))
        await pending
        assert cancelled == [True]
        assert handle.outcome == 'canceled'
        assert not bridge.reserved

    asyncio.run(run())
