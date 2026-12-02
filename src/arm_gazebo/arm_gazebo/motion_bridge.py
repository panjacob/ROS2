"""Arbitrate web jogging and MoveIt plans before the Gazebo trajectory controller."""

import math
import time

from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from moveit_msgs.srv import GetStateValidity
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from arm_gazebo.jog import JointJog


class MotionBridge:
    def __init__(self, node):
        self.node = node
        self.jog = None
        self.reserved = False
        self.generation = 0
        self.reserved_generation = 0
        self.internal_goal = None
        self.cancel_pending = False
        self._tcp_mode = False
        self._tcp_validation = None
        self._joint_feedback = {}
        group = ReentrantCallbackGroup()
        self.client = ActionClient(node, FollowJointTrajectory,
                                   '/gazebo_arm_controller/follow_joint_trajectory',
                                   callback_group=group)
        self.server = ActionServer(
            node, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory',
            execute_callback=self._execute, goal_callback=self._goal,
            cancel_callback=self._cancel, callback_group=group)
        self.publisher = node.create_publisher(
            JointTrajectory, '/gazebo_arm_controller/joint_trajectory', 10)
        self._validity = node.create_client(GetStateValidity, 'check_state_validity')
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status = node.create_publisher(String, '~/trajectory_status', latched)
        node.create_subscription(String, 'robot_description', self._description, latched)
        node.create_subscription(JointState, 'joint_states', self._state, 10)
        node.create_subscription(JointState, 'jog', self._jog, 10)
        node.create_subscription(JointState, 'tcp_jog', self._tcp_jog, 10)
        node.create_timer(0.05, self._tick, clock=node._wall_clock)
        self._report('Gazebo motion ready; waiting for joint state')

    def _report(self, text):
        self.status.publish(String(data=text))

    def _description(self, message):
        if self.jog is None:
            self.jog = JointJog(message.data, exclude=('gripper_left_joint', 'gripper_right_joint'))

    def _state(self, message):
        if self.jog is not None:
            self._joint_feedback.update(zip(message.name, message.position))
            self.jog.update(message.name, message.position, time.monotonic())

    def _jog(self, message):
        if not self._tcp_mode:
            self._set_jog(message)

    def _tcp_jog(self, message):
        if not any(message.velocity):
            if self._tcp_mode:
                self._stop_tcp()
            return
        if self.jog is None or self.reserved or (self.jog.active and not self._tcp_mode):
            return
        if self._tcp_mode and self.jog.blocked:
            self.jog.command_stamp = time.monotonic()
            return
        self._tcp_mode = True
        self._set_jog(message)

    def _set_jog(self, message):
        if self.jog is None:
            return
        if self.reserved:
            # Held jog inputs must be released before they can resume after a plan.
            self.jog.blocked = any(message.velocity)
            return
        try:
            if not self.jog.command(list(message.name), list(message.velocity), time.monotonic()):
                self._report('Jog refused: release the control and wait for fresh joint state')
        except ValueError as exc:
            self._hold(self.jog.stop(time.monotonic()))
            self._report(str(exc))

    def _hold(self, positions):
        if positions is not None:
            self._publish(positions, hold=True)

    def _publish(self, positions, hold=False, start=None, duration=None):
        trajectory = JointTrajectory(joint_names=self.jog.names)
        if hold:
            trajectory.points = [JointTrajectoryPoint(
                positions=positions, velocities=[0.0] * len(positions))]
        else:
            # Anchor each replacement segment to measured state. Interpolating
            # from the previous desired point can add a step to a jog command.
            target = JointTrajectoryPoint(positions=positions)
            target.time_from_start.nanosec = int((self.jog.horizon if duration is None else duration) * 1e9)
            trajectory.points = [
                JointTrajectoryPoint(positions=self.jog.positions if start is None else start), target]
        # A zero header timestamp starts the bounded segment on receipt in sim time.
        self.publisher.publish(trajectory)

    def _tick(self):
        if self.jog is None or self.reserved:
            return
        command = self.jog.tick(time.monotonic(), self.node.get_clock().now().nanoseconds/1e9)
        if command is not None:
            positions, hold = command
            if self._tcp_mode:
                if hold:
                    self._stop_tcp(hold=positions)
                else:
                    self._check_tcp_segment(positions)
            else:
                self._publish(positions, hold)
                self._report('Jog stopped' if hold else 'Jogging (without collision checking)')
        elif (self._tcp_mode and not self.jog.active and
              (not self.jog.blocked or time.monotonic() - self.jog.command_stamp >= self.jog.timeout)):
            self._stop_tcp()

    def _stop_tcp(self, *, hold=None, blocked=False, message='TCP jog stopped'):
        self._tcp_validation = None
        self._tcp_mode = blocked
        positions = self.jog.stop(time.monotonic(), disarm=blocked)
        self._hold(positions if hold is None else hold)
        self._report(message)

    def _check_tcp_segment(self, target):
        now = time.monotonic()
        if self._tcp_validation is not None:
            if now - self._tcp_validation[0] >= self.jog.horizon:
                self._stop_tcp(blocked=True, message='TCP jog stopped: collision check timed out')
            return
        if not self._validity.service_is_ready():
            self._stop_tcp(blocked=True, message='TCP jog stopped: collision checking unavailable')
            return
        start = self.jog.positions
        requests = []
        # Preserve the collision sampling spacing used at the previous jog speed.
        travel = max(abs(a - b) for a, b in zip(start, target))
        segments = max(2, math.ceil(travel / .021))
        for index in range(segments + 1):
            ratio = index / segments
            positions = [a + (b - a) * ratio for a, b in zip(start, target)]
            request = GetStateValidity.Request(group_name='arm')
            joints = {**self._joint_feedback, **dict(zip(self.jog.names, positions))}
            if not all(map(math.isfinite, joints.values())):
                self._stop_tcp(blocked=True, message='TCP jog stopped: invalid joint feedback')
                return
            request.robot_state.is_diff = True
            request.robot_state.joint_state = JointState(
                name=list(joints), position=list(joints.values()))
            requests.append(self._validity.call_async(request))
        pending = self._tcp_validation = (now, requests)

        def checked(_):
            if self._tcp_validation is not pending or not all(r.done() for r in requests):
                return
            self._tcp_validation = None
            if not self.jog.active or time.monotonic() - self.jog.command_stamp >= self.jog.timeout:
                self._stop_tcp()
                return
            try:
                valid = all(r.result().valid for r in requests)
            except Exception:
                self._stop_tcp(blocked=True, message='TCP jog stopped: collision check failed')
                return
            if not valid:
                self._stop_tcp(blocked=True, message='TCP jog stopped: collision or joint limit')
            elif time.monotonic() - now < self.jog.horizon and self.jog.fresh(time.monotonic()):
                self._publish_checked_tcp_segment(start, target)

        for request in requests:
            request.add_done_callback(checked)

    def _publish_checked_tcp_segment(self, start, target):
        # While checks run, the previous command can move the arm forward.
        # Resume on the checked segment and shorten its duration by the same fraction.
        delta = [b - a for a, b in zip(start, target)]
        distance_sq = sum(step * step for step in delta)
        if distance_sq < 1e-12:
            return
        current = self.jog.positions
        progress = max(0., sum((q - a) * step for q, a, step in zip(current, start, delta))
                       / distance_sq)
        if progress >= .75:
            return
        anchor = [a + progress * step for a, step in zip(start, delta)]
        if max(abs(q - a) for q, a in zip(current, anchor)) < .01:
            self._publish(target, start=anchor, duration=self.jog.horizon * (1. - progress))
            self._report('TCP jogging')

    def stop(self):
        self.generation += 1
        self._tcp_validation = None
        self._tcp_mode = False
        if self.jog is not None:
            self._hold(self.jog.stop(time.monotonic(), disarm=True))
        if self.internal_goal is not None:
            self.internal_goal.cancel_goal_async()
        self._report('STOP requested')

    def _goal(self, _request):
        now = time.monotonic()
        if (self.reserved or self.jog is None or not self.jog.fresh(now) or
                self.jog.busy(now) or not self.client.server_is_ready()):
            self._report('Plan refused: release Jog and wait for the controller to stop')
            return GoalResponse.REJECT
        self.reserved = True
        self.reserved_generation = self.generation
        self.cancel_pending = False
        return GoalResponse.ACCEPT

    def _cancel(self, _handle):
        self.cancel_pending = True
        if self.internal_goal is not None:
            self.internal_goal.cancel_goal_async()
        return CancelResponse.ACCEPT

    async def _execute(self, handle):
        generation = self.reserved_generation
        result = FollowJointTrajectory.Result()
        result.error_code = result.INVALID_GOAL
        try:
            if generation != self.generation or handle.is_cancel_requested or self.cancel_pending:
                if handle.is_cancel_requested:
                    handle.canceled()
                else:
                    handle.abort()
                return result

            def feedback(message):
                if handle.is_active:
                    handle.publish_feedback(message.feedback)

            self.internal_goal = await self.client.send_goal_async(
                handle.request, feedback_callback=feedback)
            if not self.internal_goal.accepted:
                result.error_string = 'Gazebo controller rejected the trajectory'
                handle.abort()
                return result
            if generation != self.generation or handle.is_cancel_requested or self.cancel_pending:
                self.internal_goal.cancel_goal_async()
            self._report('Executing planned trajectory')
            response = await self.internal_goal.get_result_async()
            result = response.result
            if generation != self.generation or handle.is_cancel_requested or self.cancel_pending:
                result.error_code = result.INVALID_GOAL
                result.error_string = 'Trajectory stopped'
                if handle.is_cancel_requested:
                    handle.canceled()
                else:
                    handle.abort()
            elif response.status == GoalStatus.STATUS_SUCCEEDED and result.error_code == result.SUCCESSFUL:
                handle.succeed()
            else:
                if result.error_code == result.SUCCESSFUL:
                    result.error_code = result.INVALID_GOAL
                    result.error_string = 'Controller ended without a successful action result'
                handle.abort()
            self._report('Planned trajectory finished: ' + result.error_string)
            return result
        except Exception as exc:
            if self.internal_goal is not None and self.internal_goal.accepted:
                self.internal_goal.cancel_goal_async()
            result.error_string = str(exc)
            if handle.is_active:
                handle.abort()
            return result
        finally:
            self.internal_goal = None
            self.reserved = False
