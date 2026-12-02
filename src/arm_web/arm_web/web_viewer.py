"""Web page for the arm: live state + control.

GET  /              page (web/index.html)
GET  /state         JSON snapshot (joints, TCP transform, bridge status, cameras, config)
GET  /camera.mjpg   live MJPEG stream of camera/image_raw/compressed
GET  /camera.jpg    latest camera frame
GET  /camera2.mjpg  live MJPEG stream of camera2/image_raw/compressed (phone)
GET  /camera2.jpg   latest phone camera frame
POST /api/recording/start {"task": "..."}       start a timestamped observation episode
POST /api/recording/stop {}                    finalize the episode (does not stop motion)
POST /api/jog       {"joint1": deg_per_s, ...}   velocity jog (send repeatedly, ~10 Hz)
POST /api/goto      {"positions": {"joint1": deg, ...}, "speed_percent": 1..100}
                                                  absolute move -> joint_command
GET  /camera_N.jpg   latest JPEG frame from camera N (numbered from 1)
GET  /camera_N.mjpg  live MJPEG stream from camera N
POST /api/gripper   {"opening_mm": 40}           set the Gazebo jaw opening
POST /api/grip_force {"force_n": 4}              close and maintain the requested force
POST /api/home      {"joint": "joint1"}          endstop homing of one joint
POST /api/set_zero  {"joint": "joint1"}          manual homing: current position of the joint
                                                 becomes 0 (NanoBee bridge only)
POST /api/stop      {}                           abort everything; on the NanoBee bridge all motion
                                                 (jog, gamepad, goto, home, execute) is then refused
                                                 until /api/unlock
POST /api/unlock    {}                           START: enable the motors and re-arm all motion;
                                                 fails unless the bridge confirms it
POST /api/motors    {"enable": true|false}       enable / disable the motor drivers (bridge ~/motors)
GET  /api/board_config                           {"yaml": "...", "path": "..."} from board_config_path
POST /api/gamepad_settings                       save host gamepad mapping YAML
POST /api/board_config {"yaml": "..."}           save board_config_path and upload it to the board
                                                 (bridge ~/push_config); the file is restored if
                                                 the board rejects it
POST /api/joy       {"axes": [...], "buttons": [...], "mapped": true} -> /joy_mapped
                    omitted/false mapped flag preserves the original /joy forwarding
POST /api/tcp/save  {"name": "gripper", "x_mm": 0, ..., "yaw_deg": 0}
POST /api/tcp/select {"name": "gripper"}
POST /api/tcp/delete {"name": "gripper"}
POST /api/plan      {"joint1": deg, ..., "joint5": deg}  plan only, preview in RViz
POST /api/plan_tcp  {"tcp_name": "gripper", "x_mm": 100, "y_mm": 0, "z_mm": 300}
POST /api/tcp/step  {"tcp_name": "gripper", "kind": "translate", "axis": "z", "step": 5}
POST /api/execute   {"plan_id": "..."}      execute previewed plan (simulator or NanoBee bridge)
"""

import json
import math
import os
import secrets
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlsplit

import rclpy
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from control_msgs.action import FollowJointTrajectory, GripperCommand
from geometry_msgs.msg import TransformStamped
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.srv import GetPositionFK
from moveit_msgs.msg import (Constraints, DisplayTrajectory, JointConstraint,
                             MoveItErrorCodes)
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CompressedImage, JointState, Joy
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, Trigger
from trajectory_msgs.msg import JointTrajectory
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener
from trajectory_msgs.msg import JointTrajectoryPoint

from arm_web.tcp_registry import (
    TcpRegistry, quaternion_from_rpy_degrees, rpy_degrees_from_quaternion)
from arm_web.tcp_planning import (POSITION_TOLERANCE_M, TCP_JOG_SPEEDS, TCP_STEP_JOINT_RANGE_RAD,
                                  PointKinematics, orientation_error,
                                  quaternion_matrix, selected_tcp, validate_tcp_goal,
                                  validate_tcp_step)
from arm_web.joint_planning import (check_plan_start, joint_limits_from_urdf,
                                    validate_joint_goal)
from arm_web.gamepad_settings import GamepadSettings
from arm_web.recording import EpisodeRecorder, joint_data, trajectory_data

STATUS_TOPICS = {
    'machine_state': String,
    'limit_switches': String,
    'homing_status': String,
    'trajectory_status': String,
    'motors_enabled': Bool,
    'motors_powered': String,
    'homed': String,
    'armed': Bool,
}
LATCHED_STATUS = ('homing_status', 'trajectory_status', 'armed')
STOPPED_MESSAGE = 'The arm is stopped; press START first.'

PLAN_ERRORS = {
    MoveItErrorCodes.FAILURE: 'Planning failed; inspect MoveIt logs for details.',
    MoveItErrorCodes.PLANNING_FAILED: 'No collision-free path found within the planning time.',
    MoveItErrorCodes.INVALID_MOTION_PLAN: 'MoveIt rejected the planned path.',
    MoveItErrorCodes.TIMED_OUT: 'Planning timed out; try another target.',
    MoveItErrorCodes.START_STATE_IN_COLLISION: 'Current robot state is in collision.',
    MoveItErrorCodes.GOAL_IN_COLLISION: 'Target pose is in collision.',
    MoveItErrorCodes.START_STATE_INVALID: 'Current robot state is invalid.',
    MoveItErrorCodes.GOAL_STATE_INVALID: 'Target robot state is invalid.',
    MoveItErrorCodes.INVALID_GOAL_CONSTRAINTS: 'Target constraints are invalid.',
    MoveItErrorCodes.NO_IK_SOLUTION: 'No reachable TCP solution found within joint limits.',
    MoveItErrorCodes.GOAL_CONSTRAINTS_VIOLATED: 'Planned path does not reach the target.',
    MoveItErrorCodes.ROBOT_STATE_STALE: 'Robot joint state is stale.',
    MoveItErrorCodes.INVALID_GROUP_NAME: 'MoveIt arm group is missing.',
    MoveItErrorCodes.CONTROL_FAILED: 'Controller could not complete the trajectory.',
}

PLAN_TTL = 120.0
CAMERA_STALE_S = 2.0
MAX_BOARD_CONFIG_CHARS = 32768
GRIPPER_JOINTS = ('gripper_left_joint', 'gripper_right_joint')


class CameraFrames:
    """Latest JPEG frame; stream handlers wait for the next one."""

    def __init__(self):
        self._cond = threading.Condition()
        self._jpeg = None
        self._seq = 0
        self._stamp = 0.0

    def update(self, msg):
        with self._cond:
            self._jpeg = bytes(msg.data)
            self._seq += 1
            self._stamp = time.monotonic()
            self._cond.notify_all()

    def latest(self):
        with self._cond:
            return self._seq, self._jpeg

    def wait_next(self, seq, timeout):
        with self._cond:
            self._cond.wait_for(lambda: self._seq != seq, timeout)
            return self._seq, self._jpeg

    def status(self):
        with self._cond:
            age = time.monotonic() - self._stamp if self._jpeg is not None else None
        return {'available': age is not None and age < CAMERA_STALE_S,
                'age_s': None if age is None else round(age, 2)}


class StateStore:
    """Thread-safe latest values, shared between ROS callbacks and HTTP threads."""

    def __init__(self):
        self._lock = threading.Lock()
        self._joints = {}
        self._joints_stamp = None
        self._status = {}
        self._tcp = None
        self._tcp_stamp = None
        self._tcp_received = None
        self._tcp_error = 'Waiting for TF'

    def update_joints(self, msg):
        with self._lock:
            for i, name in enumerate(msg.name):
                pos = msg.position[i] if i < len(msg.position) else None
                vel = msg.velocity[i] if i < len(msg.velocity) else None
                self._joints[name] = {
                    'position_rad': pos,
                    'position_deg': math.degrees(pos) if pos is not None else None,
                    'velocity': vel,
                }
            self._joints_stamp = time.monotonic()

    def update_status(self, key, value):
        with self._lock:
            self._status[key] = {'value': value, 'stamp': time.monotonic()}

    def update_tcp(self, transform):
        stamp = (transform.header.stamp.sec, transform.header.stamp.nanosec)
        with self._lock:
            if stamp != self._tcp_stamp:
                translation = transform.transform.translation
                self._tcp = {
                    'reference_frame': transform.header.frame_id,
                    'frame': transform.child_frame_id,
                    'position_m': {
                        'x': translation.x,
                        'y': translation.y,
                        'z': translation.z,
                    },
                    'rpy_deg': rpy_degrees_from_quaternion(transform.transform.rotation),
                }
                self._tcp_stamp = stamp
                self._tcp_received = time.monotonic()
            self._tcp_error = None

    def mark_tcp_unavailable(self, error):
        with self._lock:
            self._tcp_error = str(error)

    def reset_tcp(self):
        with self._lock:
            self._tcp = None
            self._tcp_stamp = None
            self._tcp_received = None
            self._tcp_error = 'Waiting for TF'

    def snapshot(self):
        now = time.monotonic()
        with self._lock:
            joints_age = None if self._joints_stamp is None else now - self._joints_stamp
            return {
                'joints': {k: dict(v) for k, v in self._joints.items()},
                'joints_age': joints_age,
                'tcp': None if self._tcp is None else {
                    **self._tcp,
                    'position_m': dict(self._tcp['position_m']),
                    'rpy_deg': list(self._tcp['rpy_deg']),
                    'age': now - self._tcp_received,
                },
                'tcp_error': self._tcp_error,
                'status': {
                    k: {'value': v['value'], 'age': now - v['stamp']}
                    for k, v in self._status.items()
                },
            }


class WebViewer(Node):

    def __init__(self):
        super().__init__('web_viewer')
        self.host = self.declare_parameter('host', '0.0.0.0').value
        self.port = int(self.declare_parameter('port', 8080).value)
        bridge_ns = self.declare_parameter('bridge_ns', '/nanobee_bridge').value.rstrip('/')
        self.simulation = bool(self.declare_parameter('simulation', False).value)
        self.direct_motion_available = bool(
            self.declare_parameter('direct_motion_available', True).value)
        self.jog_available = bool(
            self.declare_parameter('jog_available', self.direct_motion_available).value)
        self._jog_until = 0.0
        self._tcp_jog_until = 0.0
        self.require_scene_ready = bool(self.declare_parameter('require_scene_ready', False).value)
        self.scene_ready = not self.require_scene_ready
        self.demo_target_mm = list(self.declare_parameter('demo_target_mm', [0.0, 0.0, 0.0]).value)
        configured_home_joints = self.declare_parameter('home_joints', ['joint1', 'joint2']).value
        self.home_joints = [] if self.simulation else list(configured_home_joints)
        self.max_jog_speed = float(self.declare_parameter('max_jog_speed', 360.0).value)
        self.reference_frame = self.declare_parameter('reference_frame', 'world').value
        self.velocity_scaling = float(self.declare_parameter('max_velocity_scaling', 0.3).value)
        self.acceleration_scaling = float(
            self.declare_parameter('max_acceleration_scaling', 0.3).value)
        for name, value in (('max_velocity_scaling', self.velocity_scaling),
                            ('max_acceleration_scaling', self.acceleration_scaling)):
            if not math.isfinite(value) or not 0.0 < value <= 1.0:
                raise ValueError(f'{name} must be in (0, 1], got {value}')
        tcp_storage_path = self.declare_parameter(
            'tcp_storage_path', '~/.config/ros2_arm/tcps.json').value
        self.tcps = TcpRegistry(tcp_storage_path)
        self.gamepad_settings = GamepadSettings(self.declare_parameter(
            'gamepad_storage_path', '~/.config/ros2_arm/gamepad/config.yaml').value)
        self.store = StateStore()
        urdf = self.declare_parameter('robot_description', '').value
        self.robot_name, self.joint_limits = joint_limits_from_urdf(urdf)
        self._gripper_pending = False
        self._gripper_client = None
        self._force_client = None
        if self.require_scene_ready and all(name in self.joint_limits for name in GRIPPER_JOINTS):
            bounds = [self.joint_limits.pop(name) for name in GRIPPER_JOINTS]
            self._gripper_range = (2000 * max(lo for lo, _ in bounds),
                                   2000 * min(hi for _, hi in bounds))
            self._gripper_client = ActionClient(
                self, FollowJointTrajectory, '/gazebo_gripper_controller/follow_joint_trajectory')
            self._force_client = ActionClient(self, GripperCommand, f'{bridge_ns}/grip_force')
            self.create_subscription(String, f'{bridge_ns}/banana_state',
                                     lambda msg: self.store.update_status('banana_state', msg.data),
                                     10)
        self._point_kinematics = PointKinematics(urdf, self.joint_limits)
        self._plan_generation = 0
        self._plan_lock = threading.Lock()
        self._plan_state_lock = threading.Lock()
        self._plan_record = None
        self._plan_status = {'state': 'none', 'message': 'No plan yet.'}
        self._execution_goal_handle = None
        self._execution_pending = False
        self._plan_client = ActionClient(self, MoveGroup, 'move_action')
        self._fk_client = self.create_client(GetPositionFK, 'compute_fk')
        self._execute_client = ActionClient(
            self, ExecuteTrajectory, 'execute_trajectory')
        preview_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._preview_pub = self.create_publisher(
            DisplayTrajectory, 'display_planned_path', preview_qos)

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._tf_broadcaster = TransformBroadcaster(self)
        self.create_timer(0.1, self._update_tcp)

        # -1 keeps the two original camera topics and HTTP names for existing clients.
        camera_count = self.declare_parameter('camera_count', -1).value
        if camera_count < -1:
            raise ValueError('camera_count must be -1 or nonnegative')
        self.numbered_cameras = camera_count >= 0
        if self.numbered_cameras:
            topics = {f'camera_{n}': f'/camera_{n}/image_raw/compressed'
                      for n in range(1, camera_count + 1)}
        else:
            topics = {name: self.declare_parameter(
                f'{name}_topic', f'{name}/image_raw/compressed').value
                      for name in ('camera', 'camera2')}
        self.cameras = {name: CameraFrames() for name in topics}
        self.recorder = EpisodeRecorder(
            self.declare_parameter('recordings_dir', os.path.abspath('Recordings')).value,
            self.joint_limits, {**topics, 'joints': 'joint_states',
                                'actions': ['jog', 'joint_command', 'joint_trajectory']},
            self.get_logger().error)
        self.create_subscription(JointState, 'joint_states', self._record_joints, 10)
        for name, topic in topics.items():
            self.create_subscription(
                CompressedImage, topic,
                lambda msg, name=name: self._record_camera(name, self.cameras[name], msg),
                qos_profile_sensor_data)
        for topic in ('jog', 'joint_command'):
            self.create_subscription(
                JointState, topic,
                lambda msg, topic=topic: self.recorder.action(
                    'topic_command', {'topic': topic, **joint_data(msg)}), 10)
        self.create_subscription(
            JointTrajectory, 'joint_trajectory',
            lambda msg: self.recorder.action(
                'topic_trajectory', {'topic': 'joint_trajectory', **trajectory_data(msg)}), 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        if self.require_scene_ready:
            self.create_subscription(Bool, f'{bridge_ns}/scene_ready', self._scene_readiness, latched)
        for key, msg_type in STATUS_TOPICS.items():
            qos = latched if key in LATCHED_STATUS else 10
            self.create_subscription(
                msg_type, f'{bridge_ns}/{key}',
                lambda m, k=key: self._record_status(k, m.data), qos)
        self.joint_settings = {}
        self.create_subscription(
            String, f'{bridge_ns}/joint_settings', self._on_joint_settings, latched)

        self._jog_pub = self.create_publisher(JointState, 'jog', 10)
        self._tcp_jog_pub = self.create_publisher(JointState, 'tcp_jog', 10)
        self._cmd_pub = self.create_publisher(JointState, 'joint_command', 10)
        self._joy_pub = self.create_publisher(Joy, 'joy', 10)
        self._joy_mapped_pub = self.create_publisher(Joy, 'joy_mapped', 10)
        self._trigger_clients = {
            'stop': self.create_client(Trigger, f'{bridge_ns}/stop'),
            'unlock': self.create_client(Trigger, f'{bridge_ns}/unlock'),
        }
        self._motors_client = self.create_client(SetBool, f'{bridge_ns}/motors')
        self.board_config_path = os.path.expanduser(
            str(self.declare_parameter('board_config_path', '').value or ''))
        self._board_config_lock = threading.Lock()
        self._push_config_client = self.create_client(Trigger, f'{bridge_ns}/push_config')
        # Which joints can home comes from the board settings at runtime, so every joint gets
        # a client; the bridge refuses joints whose homing is none.
        for joint in ([] if self.simulation else set(self.home_joints) | set(self.joint_limits)):
            self._trigger_clients[f'home_{joint}'] = self.create_client(
                Trigger, f'{bridge_ns}/home_{joint}')
        self.set_zero_available = not self.simulation
        if self.set_zero_available:
            for joint in self.joint_limits:
                self._trigger_clients[f'set_zero_{joint}'] = self.create_client(
                    Trigger, f'{bridge_ns}/set_zero_{joint}')

    def _record_joints(self, msg):
        self.store.update_joints(msg)
        self.recorder.update_joints(msg)

    def destroy_node(self):
        self.recorder.close()
        return super().destroy_node()

    def _record_camera(self, name, frames, msg):
        frames.update(msg)
        self.recorder.update_camera(name, msg)

    def _record_status(self, key, value):
        self.store.update_status(key, value)
        self.recorder.action('controller_status', {'name': key, 'value': value})

    def _on_joint_settings(self, msg):
        try:
            data = json.loads(msg.data)
            self.joint_settings = {
                str(name): {'homing': str(values.get('homing', 'none')),
                            'max_speed_deg_s': float(values['max_speed_deg_s'])}
                for name, values in data.items()
                if math.isfinite(float(values['max_speed_deg_s']))
                and float(values['max_speed_deg_s']) > 0}
        except (ValueError, TypeError, KeyError, AttributeError) as exc:
            self.get_logger().warning(f'Ignoring invalid joint_settings: {exc}')

    def active_home_joints(self):
        """Joints with endstop homing: from the board settings when known, else home_joints."""
        if getattr(self, 'simulation', False):
            return []
        settings = getattr(self, 'joint_settings', {})
        if settings:
            return [n for n in self.joint_limits if settings.get(n, {}).get('homing', 'none') != 'none']
        return list(getattr(self, 'home_joints', []))

    def jog_limit(self, joint):
        """deg/s for 100 % jog: the board's joints.max_speed when known, else max_jog_speed."""
        settings = getattr(self, 'joint_settings', {}).get(joint)
        return settings['max_speed_deg_s'] if settings else self.max_jog_speed

    def config(self):
        tcp_config = self.tcps.snapshot()
        home_joints = self.active_home_joints()
        banana = self._banana_state()
        return {
            'home_joints': home_joints,
            'set_zero_available': self.set_zero_available,
            'endstops': home_joints,
            'joint_settings': getattr(self, 'joint_settings', {}),
            'max_jog_speed': self.max_jog_speed,
            'simulation': self.simulation,
            'execution_available': True,
            'direct_motion_available': self.direct_motion_available,
            'motors_control_available': not self.simulation,
            'board_config_available': not self.simulation and bool(self.board_config_path),
            'jog_available': self.jog_available,
            'tcp_jog_available': self.require_scene_ready and self.jog_available,
            'tcp_jog_speeds': TCP_JOG_SPEEDS,
            'jog_active': time.monotonic() < self._jog_until,
            'scene_ready': self.scene_ready,
            'gripper': self._gripper_state(),
            'banana': banana,
            'demo_target_mm': (banana['target_mm'] if banana is not None else
                               self.demo_target_mm if self.require_scene_ready else None),
            'velocity_scaling': self.velocity_scaling,
            'reference_frame': self.reference_frame,
            'tcp_position_tolerance_mm': POSITION_TOLERANCE_M * 1000,
            'joint_limits_deg': {
                name: [math.degrees(lo), math.degrees(hi)]
                for name, (lo, hi) in self.joint_limits.items()},
            'tcp_frame': next(tcp['frame'] for tcp in tcp_config['tcps']
                              if tcp['name'] == tcp_config['selected_tcp']),
            **tcp_config,
        }

    def _banana_state(self):
        if not getattr(self, '_force_client', None) or not self._force_client.server_is_ready():
            return None
        entry = self.store.snapshot()['status'].get('banana_state')
        if entry is None or entry['age'] > .6:
            return {'ready': False, 'target_mm': None}
        state = json.loads(entry['value'])
        return {**state, 'ready': state['pose_valid'] and self._gripper_state()['ready']}

    def _gripper_state(self):
        if not getattr(self, '_gripper_client', None):
            return None
        state = self.store.snapshot()
        positions = [state['joints'].get(name, {}).get('position_rad') for name in GRIPPER_JOINTS]
        fresh = (state['joints_age'] is not None and state['joints_age'] < 0.5
                 and all(position is not None and math.isfinite(position) for position in positions))
        return {
            'min_mm': self._gripper_range[0],
            'max_mm': self._gripper_range[1],
            'opening_mm': sum(positions) * 1000 if fresh else None,
            'ready': fresh and self.scene_ready and self._gripper_client.server_is_ready(),
        }

    def plan_snapshot(self):
        with self._plan_state_lock:
            status = dict(self._plan_status)
            record = self._plan_record
            if record is not None:
                status['plan_id'] = record['id']
                status['age'] = time.monotonic() - record['created']
                if status['age'] > PLAN_TTL:
                    status['state'] = 'expired'
                    status['message'] = 'Plan expired; plan again.'
            return status

    def _scene_readiness(self, msg):
        self.scene_ready = bool(msg.data)
        if not self.scene_ready:
            self._invalidate_plan('Waiting for the tabletop collision scene.')

    def _invalidate_plan(self, message='Plan invalidated by another command.'):
        with self._plan_state_lock:
            self._invalidate_plan_locked(message)

    def _invalidate_plan_locked(self, message='Plan invalidated by another command.'):
        had_plan = self._plan_record is not None
        self._plan_generation += 1
        self._plan_record = None
        if self._plan_status['state'] != 'executing':
            self._plan_status = {'state': 'none', 'message': message}
        if had_plan:
            self._preview_pub.publish(DisplayTrajectory())

    def _update_tcp(self):
        tcp_config = self.tcps.snapshot()
        stamp = self.get_clock().now().to_msg()
        transforms = []
        for tcp in tcp_config['tcps']:
            if tcp['name'] == 'tool0':
                continue
            transform = TransformStamped()
            transform.header.stamp = stamp
            transform.header.frame_id = 'tool0'
            transform.child_frame_id = tcp['frame']
            transform.transform.translation.x, transform.transform.translation.y, \
                transform.transform.translation.z = tcp['xyz_m']
            rotation = quaternion_from_rpy_degrees(tcp['rpy_deg'])
            transform.transform.rotation.x, transform.transform.rotation.y, \
                transform.transform.rotation.z, transform.transform.rotation.w = rotation
            transforms.append(transform)
        if transforms:
            self._tf_broadcaster.sendTransform(transforms)
        selected = tcp_config['selected_tcp']
        frame = next(tcp['frame'] for tcp in tcp_config['tcps'] if tcp['name'] == selected)
        try:
            transform = self._tf_buffer.lookup_transform(
                self.reference_frame, frame, Time())
        except TransformException as exc:
            self.store.mark_tcp_unavailable(exc)
            return
        self.store.update_tcp(transform)

    def select_tcp(self, body):
        name = body.get('name')
        self._change_tcp(lambda: self.tcps.select(name))
        return True, f'TCP {name} selected'

    def save_tcp(self, body):
        name = body.get('name')
        xyz_m = [float(body[f'{axis}_mm']) / 1000 for axis in 'xyz']
        rpy_deg = [float(body[f'{axis}_deg']) for axis in ('roll', 'pitch', 'yaw')]
        self._change_tcp(lambda: self.tcps.save(name, xyz_m, rpy_deg))
        return True, f'TCP {name} saved and selected'

    def delete_tcp(self, body):
        name = body.get('name')
        self._change_tcp(lambda: self.tcps.delete(name))
        return True, f'TCP {name} deleted'

    def _change_tcp(self, change):
        # Same lock order as planning/execute: plan state, then TCP registry.
        with self._plan_state_lock:
            if self._execution_pending or self._plan_status['state'] == 'executing':
                raise ValueError('Wait for execution to finish before changing TCP.')
            change()
            self._plan_generation += 1
            self._plan_record = None
            self._plan_status = {'state': 'none', 'message': 'TCP changed; plan again.'}
            self.store.reset_tcp()
            self._preview_pub.publish(DisplayTrajectory())

    # --- actions (called from HTTP threads; the main thread spins) ---

    def _joint_state(self, values, field):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(values.keys())
        setattr(msg, field, [math.radians(float(v)) for v in values.values()])
        return msg

    def jog(self, values):
        if not getattr(self, 'jog_available', getattr(self, 'direct_motion_available', True)):
            return False, 'Jog is unavailable.'
        if not isinstance(values, dict) or any(
                name not in self.joint_limits or not math.isfinite(float(value))
                for name, value in values.items()):
            return False, 'Jog requires known joints and finite velocities.'
        values = {k: max(-self.jog_limit(k), min(self.jog_limit(k), float(v)))
                  for k, v in values.items()}
        if any(values.values()) and self.stopped():
            return False, STOPPED_MESSAGE
        if getattr(self, 'require_scene_ready', False):
            with self._plan_state_lock:
                if any(values.values()) and time.monotonic() < getattr(self, '_tcp_jog_until', 0.):
                    return False, 'Release TCP jog before jogging joints.'
                if any(values.values()) and getattr(self, '_gripper_pending', False):
                    return False, 'Wait for the gripper to stop before jogging.'
                if self._execution_pending or self._plan_status['state'] == 'executing':
                    return False, 'Jog is unavailable during planned execution; use STOP first.'
                if any(values.values()):
                    state = self.store.snapshot()
                    if not self.scene_ready or state['joints_age'] is None or state['joints_age'] > 0.5:
                        return False, 'Wait for the Gazebo scene and fresh joint state.'
                    self._invalidate_plan_locked()
                self._jog_until = time.monotonic() + (0.3 if any(values.values()) else 0.2)
                self._jog_pub.publish(self._joint_state(values, 'velocity'))
            return True, 'Jog sent (without collision checking)'
        if any(values.values()):
            self._invalidate_plan()
        self._jog_pub.publish(self._joint_state(values, 'velocity'))
        return True, 'ok'

    def tcp_jog(self, values):
        if not self.require_scene_ready or not self.jog_available:
            return False, 'Continuous TCP jog is available in Gazebo.'
        with self._plan_state_lock:
            now = time.monotonic()
            if values.get('stop') is True:
                if self._tcp_jog_until:
                    self._tcp_jog_pub.publish(self._joint_state(dict.fromkeys(self.joint_limits, 0.), 'velocity'))
                    self._tcp_jog_until = 0.
                    self._jog_until = max(self._jog_until, now + .15)
                return True, 'TCP jog stopped.'
            if (not self.scene_ready or self._gripper_pending or getattr(self, '_stop_pending', False)
                    or self._execution_pending or self._plan_status['state'] in ('planning', 'executing')
                    or (now < self._jog_until and now >= self._tcp_jog_until)):
                return False, 'Wait for the scene and the current motion before using TCP jog.'
            tcp, axis, kind, speed = validate_tcp_step(values, self.tcps.snapshot(), rate=True)
            state = self.store.snapshot()
            current = {name: state['joints'].get(name, {}).get('position_rad') for name in self.joint_limits}
            if (state['joints_age'] is None or state['joints_age'] > .25
                    or not all(q is not None and math.isfinite(q) for q in current.values())):
                return False, 'TCP jog requires fresh joint feedback.'
            rates = self._point_kinematics.jog_velocity(
                current, tcp, axis, kind, speed,
                joint_speed_limit=math.radians(min(self.max_jog_speed, 120.)))
            if now >= self._tcp_jog_until:
                self._invalidate_plan_locked()
            self._tcp_jog_until = now + .3
            self._jog_until = now + .45
            self._tcp_jog_pub.publish(self._joint_state(
                {name: math.degrees(rate) for name, rate in rates.items()}, 'velocity'))
        return True, 'TCP jog requested.'

    def goto(self, values):
        if not getattr(self, 'direct_motion_available', True):
            return False, 'Gazebo demo uses previewed plans; direct movement is unavailable.'
        speed_percent = None
        if isinstance(values, dict) and 'positions' in values:
            speed_percent = values.get('speed_percent')
            values = values['positions']
            if (isinstance(speed_percent, bool) or not isinstance(speed_percent, (int, float))
                    or not math.isfinite(speed_percent) or not 1 <= speed_percent <= 100):
                return False, 'Direct move speed must be between 1 and 100 percent.'
        if not values:
            return False, 'no joints given'
        if not isinstance(values, dict) or any(
                name not in self.joint_limits or isinstance(value, bool)
                or not isinstance(value, (int, float)) or not math.isfinite(value)
                for name, value in values.items()):
            return False, 'Direct move requires known joints and finite positions.'
        if self.stopped():
            return False, STOPPED_MESSAGE
        if speed_percent is not None and any(
                name not in getattr(self, 'joint_settings', {}) for name in values):
            return False, 'Wait for the board joint speed settings before moving.'
        self._invalidate_plan()
        msg = self._joint_state(values, 'position')
        if speed_percent is not None:
            msg.velocity = [math.radians(self.jog_limit(name) * speed_percent / 100)
                            for name in values]
        self._cmd_pub.publish(msg)
        return True, 'sent'

    def move_gripper(self, opening_mm):
        if not getattr(self, '_gripper_client', None):
            return False, 'Gripper is available in Gazebo.'
        lower, upper = self._gripper_range
        if (isinstance(opening_mm, bool) or not isinstance(opening_mm, (int, float))
                or not lower <= opening_mm <= upper):
            return False, f'Opening must be between {lower:g} and {upper:g} mm.'
        with self._plan_state_lock:
            if (self._gripper_pending or getattr(self, '_stop_pending', False)
                    or self._execution_pending or self._plan_status['state'] in ('planning', 'executing')
                    or time.monotonic() < self._jog_until):
                return False, 'Wait for the current command to finish.'
            if not self._gripper_state()['ready']:
                return False, 'Wait for the gripper controller and fresh jaw positions.'
            self._gripper_pending = True
            self._invalidate_plan_locked()
            generation = self._plan_generation
        try:
            goal = FollowJointTrajectory.Goal()
            goal.trajectory.joint_names = list(GRIPPER_JOINTS)
            point = JointTrajectoryPoint(positions=[opening_mm / 2000] * 2)
            point.time_from_start.sec = 1
            point.time_from_start.nanosec = 200_000_000
            goal.trajectory.points = [point]
            with self._plan_state_lock:
                if generation != self._plan_generation:
                    return False, 'Gripper command stopped.'
                request = self._gripper_client.send_goal_async(goal)
            handle = self._wait_future(request, 1.0)
            if handle is None:
                request.add_done_callback(self._cancel_late_goal)
                return False, 'Gripper controller did not respond in time.'
            if not handle.accepted:
                return False, 'Gripper controller rejected the move.'
            with self._plan_state_lock:
                if generation != self._plan_generation:
                    handle.cancel_goal_async()
            result = self._wait_future(handle.get_result_async(), 5.0)
            if result is None:
                handle.cancel_goal_async()
                return False, 'Gripper move timed out. Cancellation requested.'
            if result.status == GoalStatus.STATUS_CANCELED:
                return False, 'Gripper stopped.'
            if (result.status != GoalStatus.STATUS_SUCCEEDED
                    or result.result.error_code != FollowJointTrajectory.Result.SUCCESSFUL):
                return False, result.result.error_string or 'Gripper could not reach the requested opening.'
            if result.result.error_string:
                return True, result.result.error_string
            actual = self._gripper_state()['opening_mm']
            return True, 'Jaw motion complete.' if actual is None else f'Jaw opening: {actual:.1f} mm.'
        except Exception as exc:
            self.get_logger().error(f'Gripper command failed: {exc}')
            return False, 'Gripper communication failed; see ROS logs.'
        finally:
            with self._plan_state_lock:
                self._gripper_pending = False

    def grip_force(self, force_n):
        if (isinstance(force_n, bool) or not isinstance(force_n, (int, float))
                or not 0 < force_n <= 15):
            return False, 'Enter a force greater than 0 and at most 15 N.'
        with self._plan_state_lock:
            banana = self._banana_state()
            if not banana or not banana['ready']:
                return False, 'Wait for the object pose and jaw feedback.'
            if (self._gripper_pending or getattr(self, '_stop_pending', False)
                    or self._execution_pending or self._plan_status['state'] in ('planning', 'executing')
                    or time.monotonic() < self._jog_until):
                return False, 'Wait for the current command to finish.'
            self._gripper_pending = True
            self._invalidate_plan_locked()
            generation = self._plan_generation
        try:
            goal = GripperCommand.Goal()
            goal.command.max_effort = float(force_n)
            with self._plan_state_lock:
                if generation != self._plan_generation:
                    return False, 'Gripper command stopped.'
                request = self._force_client.send_goal_async(goal)
            handle = self._wait_future(request, 1.0)
            if handle is None:
                request.add_done_callback(self._cancel_late_goal)
                return False, 'Gripper did not accept the grip command in time.'
            if not handle.accepted:
                return False, 'Gripper rejected the grip command.'
            response = self._wait_future(handle.get_result_async(), 25.0)
            if response is None:
                handle.cancel_goal_async()
                return False, 'Timed out waiting for grip feedback.'
            with self._plan_state_lock:
                if generation != self._plan_generation:
                    return False, 'Gripper command stopped.'
            if response.status == GoalStatus.STATUS_SUCCEEDED and response.result.reached_goal:
                return True, f'Both pads loaded. Holding with a {force_n:g} N limit per jaw.'
            feedback = self._banana_state() or {}
            pads = feedback.get('pad_contact') or []
            if not any(pads):
                if feedback.get('contact_feed') is False:
                    return False, 'Gazebo did not report fresh object contacts. Check the contact sensor and bridge.'
                return False, 'No pad contact. Check jaw height and align the object between the jaws.'
            if not all(pads):
                return False, 'Only one pad made contact. Align the object between the jaws.'
            return False, 'Both pads touched the object, but the grip load did not stabilise.'
        except Exception as exc:
            self.get_logger().error(f'Gripper force command failed: {exc}')
            return False, 'Gripper communication failed; see ROS logs.'
        finally:
            with self._plan_state_lock:
                self._gripper_pending = False

    @staticmethod
    def _cancel_late_goal(request):
        if request.exception() is None and request.result().accepted:
            request.result().cancel_goal_async()

    def plan(self, values):
        return self._plan(values, tcp_goal=False)

    def plan_tcp(self, values):
        return self._plan(values, tcp_goal=True)

    def step_tcp(self, values):
        result = self._plan(values, tcp_goal=True, relative=True)
        return self.execute(result[2]) if result[0] else result

    def _plan(self, values, tcp_goal, *, relative=False):
        if time.monotonic() < getattr(self, '_jog_until', 0.0):
            return False, 'Release Jog and wait for the arm to stop before planning.'
        if not getattr(self, 'scene_ready', True):
            return False, 'Waiting for the Gazebo tabletop collision scene.'
        if not self._plan_lock.acquire(blocking=False):
            return False, 'Planning is already in progress.'
        try:
            with self._plan_state_lock:
                if getattr(self, '_stop_pending', False):
                    return False, 'Wait for STOP to finish.'
                if time.monotonic() < getattr(self, '_jog_until', 0.0):
                    return False, 'Release Jog and wait for the arm to stop before planning.'
                if getattr(self, '_gripper_pending', False):
                    return False, 'Wait for the gripper to stop before planning.'
                if self._execution_pending or self._plan_status['state'] == 'executing':
                    return False, 'Wait for the current execution to finish.'
                self._plan_generation += 1
                generation = self._plan_generation
                self._plan_record = None
                self._plan_status = {'state': 'planning', 'message': 'Planning…'}
                self._preview_pub.publish(DisplayTrajectory())
            try:
                ok, message, record = self._plan_locked(values, tcp_goal, generation, relative)
            except (ValueError, KeyError) as exc:
                ok, message, record = False, str(exc), None
            with self._plan_state_lock:
                if generation != self._plan_generation:
                    return False, 'Planning invalidated by another command; plan again.'
                if not ok:
                    self._plan_status = {'state': 'failed', 'message': message}
                    return False, message
                self._plan_record = record
                self._plan_status = {'state': 'ready', 'message': message,
                                     'kind': 'tcp' if tcp_goal else 'joints'}
                self._preview_pub.publish(record.pop('preview'))
                return True, message, {'plan_id': record['id']}
        finally:
            self._plan_lock.release()

    def _planning_cancelled(self, generation):
        with self._plan_state_lock:
            return generation != self._plan_generation

    def _reference_in_root(self):
        root = self._point_kinematics.root_frame
        if root == self.reference_frame:
            return quaternion_matrix(0., 0., 0., 1.), [0., 0., 0.]
        try:
            tf = self._tf_buffer.lookup_transform(root, self.reference_frame, Time()).transform
        except TransformException as exc:
            raise ValueError(f'Cannot transform target from {self.reference_frame} to {root}.') from exc
        t, r = tf.translation, tf.rotation
        return quaternion_matrix(r.x, r.y, r.z, r.w), [t.x, t.y, t.z]

    def _tcp_goal(self, values, current, relative, generation):
        reference_rotation, translation = self._reference_in_root()
        tool_rotation = target_rotation = rotation_tolerance = None
        tolerance = POSITION_TOLERANCE_M
        if relative:
            tcp, axis, kind, step = validate_tcp_step(values, self.tcps.snapshot())
            tool_rotation = quaternion_matrix(*quaternion_from_rpy_degrees(tcp['rpy_deg']))
            root_target, target_rotation = self._point_kinematics.relative_target(
                current, tcp['xyz_m'], tool_rotation, axis, kind, step)
            xyz = reference_rotation.T @ (root_target - translation)
            tolerance = 0.0005 if kind == 'rotate' else min(tolerance, abs(step) * 0.0002)
            if target_rotation is not None:
                rotation_tolerance = math.radians(abs(step) / 2)
        else:
            tcp, xyz = validate_tcp_goal(values, self.tcps.snapshot())
            root_target = reference_rotation @ xyz + translation
        context = {'tcp': tcp, 'target_m': xyz, 'reference_frame': self.reference_frame,
                   'target_root_m': root_target, 'position_tolerance': tolerance}
        if target_rotation is not None:
            context.update(rotation=reference_rotation.T @ target_rotation,
                           tool_to_tcp_rotation=tool_rotation, rotation_tolerance=rotation_tolerance)
        targets = self._point_kinematics.solve(
            root_target, tcp['xyz_m'], current, local=relative,
            target_rotation=target_rotation,
            tool_to_tcp_rotation=tool_rotation if target_rotation is not None else None,
            rotation_tolerance=rotation_tolerance,
            cancelled=lambda: self._planning_cancelled(generation))
        return context, targets

    def _plan_locked(self, values, tcp_goal, generation, relative):
        context = None
        if not tcp_goal:
            targets = [validate_joint_goal(values, self.joint_limits)]
        state = self.store.snapshot()
        banana = self._banana_state()
        gripper = GRIPPER_JOINTS if getattr(self, '_gripper_client', None) else ()
        start_names = [*self.joint_limits, *gripper]
        max_age = 0.5 if relative else 2.0
        if state['joints_age'] is None or state['joints_age'] > max_age or any(
                name not in state['joints'] or
                state['joints'][name]['position_rad'] is None or
                not math.isfinite(state['joints'][name]['position_rad'])
                for name in start_names):
            return False, 'No fresh joint state. Wait for /joint_states and try again.', None
        if not self._plan_client.wait_for_server(timeout_sec=1.0):
            return False, 'MoveIt planner is unavailable (/move_action).', None
        if tcp_goal:
            current = {name: state['joints'][name]['position_rad'] for name in self.joint_limits}
            context, targets = self._tcp_goal(values, current, relative, generation)
            if not targets:
                if relative:
                    return False, 'This TCP step is out of reach here. Try a smaller step or another axis.', None
                return False, 'No reachable TCP solution found within joint limits and IK search time.', None
        if self._planning_cancelled(generation):
            return False, 'Planning invalidated by another command.', None

        goal = MoveGroup.Goal()
        goal.request.group_name = 'arm'
        goal.request.pipeline_id = 'ompl'
        goal.request.allowed_planning_time = 5.0
        goal.request.num_planning_attempts = 1
        goal.request.max_velocity_scaling_factor = self.velocity_scaling
        goal.request.max_acceleration_scaling_factor = self.acceleration_scaling
        goal.request.start_state.is_diff = True
        goal.request.start_state.joint_state.name = start_names
        goal.request.start_state.joint_state.position = [
            state['joints'][name]['position_rad'] for name in start_names]
        if relative:
            goal.request.allowed_planning_time = 1.0
            goal.request.path_constraints.joint_constraints = [
                JointConstraint(joint_name=name, position=position, weight=1.0,
                                tolerance_above=TCP_STEP_JOINT_RANGE_RAD,
                                tolerance_below=TCP_STEP_JOINT_RANGE_RAD)
                for name, position in current.items()]
        # Each Constraints entry is an alternative goal. MoveIt checks joint
        # bounds, robot/world collisions and the entire path to these candidates.
        for target in targets:
            constraints = Constraints()
            for name, position in target.items():
                constraint = JointConstraint()
                constraint.joint_name = name
                constraint.position = position
                constraint.tolerance_above = 0.0001 if tcp_goal else 0.001
                constraint.tolerance_below = constraint.tolerance_above
                constraint.weight = 1.0
                constraints.joint_constraints.append(constraint)
            goal.request.goal_constraints.append(constraints)
        goal.planning_options.plan_only = True

        try:
            accepted = self._wait_future(self._plan_client.send_goal_async(goal), 3.0)
            if accepted is None:
                return False, 'MoveIt did not accept the request in time.', None
            if not accepted.accepted:
                return False, 'MoveIt rejected the planning request.', None
            if self._planning_cancelled(generation):
                accepted.cancel_goal_async()
                return False, 'Planning invalidated by another command.', None
            response = self._wait_future(accepted.get_result_async(), 12.0)
            if response is None:
                accepted.cancel_goal_async()
                return False, 'Planning timed out.', None
        except Exception as exc:
            self.get_logger().error(f'MoveIt planning request failed: {exc}')
            return False, 'Planner communication failed; see ROS logs.', None

        result = response.result
        if result.error_code.val != MoveItErrorCodes.SUCCESS:
            reason = result.error_code.message or PLAN_ERRORS.get(result.error_code.val,
                                     f'MoveIt error code {result.error_code.val}.')
            return False, reason, None
        points = result.planned_trajectory.joint_trajectory.points
        if not points:
            return False, 'MoveIt returned an empty trajectory.', None
        if relative:
            joint_names = result.planned_trajectory.joint_trajectory.joint_names
            try:
                for point in points:
                    check_plan_start(dict(zip(joint_names, point.positions)), current,
                                     tolerance_rad=TCP_STEP_JOINT_RANGE_RAD + 0.0001)
            except ValueError:
                return False, 'MoveIt returned a path outside the TCP step range.', None
        start_state = result.trajectory_start.joint_state
        start_positions = dict(zip(start_state.name, start_state.position))
        if any(name not in start_positions or not math.isfinite(start_positions[name])
               for name in self.joint_limits):
            return False, 'MoveIt returned a plan without a complete start state.', None
        if tcp_goal:
            ok, message = self._verify_tcp_endpoint(result, context)
            if not ok:
                return False, message, None
        seconds = (points[-1].time_from_start.sec +
                   points[-1].time_from_start.nanosec * 1e-9)
        preview = DisplayTrajectory()
        preview.model_id = self.robot_name
        preview.trajectory_start = result.trajectory_start
        preview.trajectory = [result.planned_trajectory]
        record = {
            'id': secrets.token_urlsafe(12),
            'created': time.monotonic(),
            'trajectory': result.planned_trajectory,
            'start': {name: start_positions[name] for name in self.joint_limits},
            'gripper_start': {name: state['joints'][name]['position_rad'] for name in gripper},
            'banana_start': (banana['state'], banana['target_mm'])
            if banana and banana.get('pose_valid') else None,
            'duration': seconds,
            'preview': preview,
            'tcp_context': context,
            'relative': relative,
        }
        return True, (f'Plan ready: {len(points)} points, {seconds:.1f} s. '
                      'Preview in RViz; ready to execute.'), record

    def _verify_tcp_endpoint(self, result, context):
        trajectory = result.planned_trajectory.joint_trajectory
        end = trajectory.points[-1]
        positions = dict(zip(trajectory.joint_names, end.positions))
        if len(end.positions) != len(trajectory.joint_names) or any(
                name not in positions or not math.isfinite(positions[name])
                for name in self.joint_limits):
            return False, 'MoveIt returned an incomplete TCP endpoint.'
        actual = self._point_kinematics.point(positions, context['tcp']['xyz_m'])
        if math.dist(actual, context['target_root_m']) > context['position_tolerance']:
            return False, 'Planned TCP endpoint misses the target; plan rejected.'
        # Independently verify against MoveIt's own robot model and reference
        # frame. A model/frame mismatch must never become an executable preview.
        if not self._fk_client.wait_for_service(timeout_sec=1.0):
            return False, 'MoveIt FK verification is unavailable (/compute_fk).'
        request = GetPositionFK.Request()
        request.header.frame_id = context['reference_frame']
        request.fk_link_names = ['tool0']
        request.robot_state.joint_state.name = list(positions)
        request.robot_state.joint_state.position = list(positions.values())
        try:
            response = self._wait_future(self._fk_client.call_async(request), 3.0)
        except Exception as exc:
            self.get_logger().error(f'TCP endpoint FK failed: {exc}')
            return False, 'MoveIt FK verification failed; plan rejected.'
        if (response is None or response.error_code.val != MoveItErrorCodes.SUCCESS or
                response.fk_link_names != ['tool0'] or len(response.pose_stamped) != 1):
            return False, 'MoveIt could not verify the TCP endpoint; plan rejected.'
        pose = response.pose_stamped[0]
        if pose.header.frame_id != context['reference_frame']:
            return False, 'MoveIt FK returned an unexpected reference frame; plan rejected.'
        t, r = pose.pose.position, pose.pose.orientation
        tool_rotation = quaternion_matrix(r.x, r.y, r.z, r.w)
        actual = tool_rotation @ context['tcp']['xyz_m'] + [t.x, t.y, t.z]
        error = math.dist(actual, context['target_m'])
        if not math.isfinite(error) or error > context['position_tolerance']:
            return False, 'MoveIt TCP endpoint misses the target; plan rejected.'
        if 'rotation' in context:
            actual_rotation = tool_rotation @ context['tool_to_tcp_rotation']
            if orientation_error(actual_rotation, context['rotation']) > context['rotation_tolerance']:
                return False, 'MoveIt TCP endpoint misses the target orientation; plan rejected.'
        context['endpoint_error_mm'] = error * 1000
        return True, 'TCP endpoint verified.'

    def execute(self, body):
        if time.monotonic() < getattr(self, '_jog_until', 0.0):
            return False, 'Release Jog and preview again before executing.'
        if not getattr(self, 'scene_ready', True):
            return False, 'Waiting for the Gazebo tabletop collision scene; preview again.'
        if self.stopped():
            return False, STOPPED_MESSAGE
        plan_id = body.get('plan_id')
        with self._plan_state_lock:
            if getattr(self, '_stop_pending', False):
                return False, 'Wait for STOP to finish.'
            record = self._plan_record
            if record is None or record['id'] != plan_id or self._plan_status['state'] != 'ready':
                return False, 'No matching ready plan. Plan again before executing.'
            context = record.get('tcp_context')
            try:
                tcp_changed = bool(context) and selected_tcp(
                    self.tcps.snapshot(), context['tcp']['name']) != context['tcp']
            except ValueError:
                tcp_changed = True
            if tcp_changed:
                self._plan_record = None
                self._plan_status = {'state': 'none', 'message': 'TCP changed; plan again.'}
                return False, 'TCP changed; plan again.'
            if time.monotonic() - record['created'] > PLAN_TTL:
                self._plan_record = None
                self._plan_status = {'state': 'expired', 'message': 'Plan expired; plan again.'}
                return False, 'Plan expired; plan again.'
            state = self.store.snapshot()
            max_age = 0.5 if record.get('relative') else 2.0
            if state['joints_age'] is None or state['joints_age'] > max_age:
                return False, 'No fresh joint state; plan again.'
            try:
                positions = {name: entry['position_rad'] for name, entry in state['joints'].items()}
                check_plan_start(positions, record['start'],
                                 tolerance_rad=0.001 if record.get('relative') else 0.02)
                check_plan_start(positions, record.get('gripper_start', {}), tolerance_rad=0.001)
            except ValueError as exc:
                return False, str(exc)
            banana_start = record.get('banana_start')
            if banana_start is not None:
                banana = self._banana_state()
                target = banana['target_mm'] if banana else None
                if (not banana or not banana.get('pose_valid') or banana['state'] != banana_start[0]
                        or (target is None) != (banana_start[1] is None)
                        or (target is not None and math.dist(target, banana_start[1]) > 5.0)):
                    return False, 'The object moved or changed shape. Preview again.'
            self._plan_record = None  # single use
            self._execution_pending = True
            self._plan_status = {'state': 'executing', 'message': 'Executing plan…'}
        self._preview_pub.publish(DisplayTrajectory())

        ok, message = self._execute_trajectory(record)
        with self._plan_state_lock:
            stopped = self._plan_status['state'] != 'executing'
            self._execution_pending = False
            if not stopped:
                self._plan_status = {
                    'state': 'completed' if ok else 'failed', 'message': message}
            self._execution_goal_handle = None
        return (False, 'Execution stopped.') if stopped else (ok, message)

    def _execute_trajectory(self, record):
        if not self._execute_client.wait_for_server(timeout_sec=2.0):
            return False, 'MoveIt execution action is unavailable.'
        goal = ExecuteTrajectory.Goal()
        goal.trajectory = record['trajectory']
        recorder = getattr(self, 'recorder', None)
        if recorder is not None:
            recorder.action('web_trajectory', {
                'plan_id': record['id'], **trajectory_data(goal.trajectory.joint_trajectory)})
        try:
            with self._plan_state_lock:
                if self._plan_status['state'] != 'executing':
                    return False, 'Execution stopped.'
                request = self._execute_client.send_goal_async(goal)
            accepted = self._wait_future(request, 3.0)
            if accepted is None:
                request.add_done_callback(self._cancel_late_goal)
                return False, 'MoveIt did not confirm execution in time.'
            if not accepted.accepted:
                return False, 'MoveIt rejected trajectory execution.'
            if recorder is not None:
                recorder.action('web_trajectory_accepted', {'plan_id': record['id']})
            with self._plan_state_lock:
                self._execution_goal_handle = accepted
                stopped = self._plan_status['state'] != 'executing'
            if stopped:
                accepted.cancel_goal_async()
            response = self._wait_future(
                accepted.get_result_async(), max(10.0, record['duration'] * 1.5 + 5.0))
            if response is None:
                accepted.cancel_goal_async()
                self.call('stop')
                return False, 'Execution timed out; controller stopped.'
        except Exception as exc:
            self.get_logger().error(f'MoveIt execution failed: {exc}')
            self.call('stop')
            return False, 'Execution communication failed; controller stopped.'
        code = response.result.error_code.val
        if code != MoveItErrorCodes.SUCCESS:
            message = PLAN_ERRORS.get(code, f'MoveIt execution failed (code {code}).')
            # The bridge explains hardware faults/disarming on its latched trajectory_status.
            detail = self.store.snapshot()['status'].get('trajectory_status')
            if detail and detail['age'] < 30.0:
                message = f"{message} Controller: {detail['value']}"
            return False, message
        return True, 'Planned trajectory executed successfully.'

    def stop(self):
        with self._plan_state_lock:
            self._stop_pending = True
            self._tcp_jog_until = 0.
            self._plan_generation += 1
            self._plan_record = None
            self._plan_status = {'state': 'stopped', 'message': 'Stopped.'}
            handle = self._execution_goal_handle
            self._preview_pub.publish(DisplayTrajectory())
        try:
            if handle is not None:
                handle.cancel_goal_async()
            result = self.call('stop')
        finally:
            with self._plan_state_lock:
                self._stop_pending = False
        if getattr(self, 'require_scene_ready', False) and hasattr(self, '_jog_pub'):
            # Release the jog latch after STOP, so the next deliberate press works.
            self._jog_pub.publish(self._joint_state(dict.fromkeys(self.joint_limits, 0.0), 'velocity'))
            self._jog_until = time.monotonic() + 0.2
        return result

    @staticmethod
    def _wait_future(future, timeout):
        done = threading.Event()
        future.add_done_callback(lambda _: done.set())
        if not done.wait(timeout):
            return None
        return future.result()

    def joy(self, axes, buttons, mapped=False):
        if not getattr(self, 'direct_motion_available', True):
            return False, 'Gazebo demo uses previewed plans; gamepad motion is unavailable.'
        if (not isinstance(mapped, bool) or not isinstance(axes, list) or
                not isinstance(buttons, list) or len(axes) > 32 or len(buttons) > 128 or
                (mapped and len(axes) != len(self.joint_limits)) or
                any(not isinstance(a, (int, float)) or not math.isfinite(a) or abs(a) > 1 for a in axes) or
                any(not isinstance(b, int) or b not in (0, 1) for b in buttons)):
            return False, 'Invalid gamepad input.'
        moving = any(a != 0 for a in axes) or any(buttons)
        if moving and self.stopped():
            return False, STOPPED_MESSAGE
        msg = Joy()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.axes = [float(a) for a in axes]
        msg.buttons = [int(b) for b in buttons]
        if moving:
            self._invalidate_plan()
        (self._joy_mapped_pub if mapped else self._joy_pub).publish(msg)
        return True, 'ok'

    def stopped(self):
        """True while the NanoBee bridge reports it is disarmed (after STOP or a fault)."""
        if getattr(self, 'simulation', False) or not hasattr(self, 'store'):
            return False
        armed = self.store.snapshot()['status'].get('armed')
        return armed is not None and armed['value'] is False

    def home(self, joint):
        if self.stopped():
            return False, STOPPED_MESSAGE
        self._invalidate_plan()
        return self.call(f'home_{joint}', timeout=5.0)

    def call(self, name, timeout=5.0):
        client = self._trigger_clients.get(name)
        if client is None:
            return False, f'unknown action {name}'
        if not client.service_is_ready():
            return False, f'service {client.srv_name} not available (bridge running?)'
        done = threading.Event()
        future = client.call_async(Trigger.Request())
        future.add_done_callback(lambda _f: done.set())
        if not done.wait(timeout):
            return False, 'timeout waiting for bridge'
        res = future.result()
        return bool(res.success), res.message

    def motors(self, body, timeout=5.0):
        if getattr(self, 'simulation', False):
            return False, 'Motor enable/disable is only available with the NanoBee bridge.'
        enable = body.get('enable') if isinstance(body, dict) else None
        if not isinstance(enable, bool):
            return False, 'motors requires {"enable": true|false}'
        with self._plan_state_lock:
            if self._execution_pending or self._plan_status['state'] == 'executing':
                return False, 'A plan is executing; use STOP first.'
            self._invalidate_plan_locked('Motors changed; preview again.')
        client = self._motors_client
        if not client.service_is_ready():
            return False, f'service {client.srv_name} not available (bridge running?)'
        res = self._wait_future(client.call_async(SetBool.Request(data=enable)), timeout)
        if res is None:
            return False, 'timeout waiting for bridge'
        return bool(res.success), res.message

    def board_config(self):
        path = self.board_config_path
        if not path:
            return False, 'board_config_path is not set', {}
        try:
            with open(path, encoding='utf-8', newline='') as f:
                text = f.read()
        except (OSError, UnicodeDecodeError) as exc:
            return False, f'cannot read {path}: {exc}', {}
        return True, f'Loaded {path}', {'yaml': text, 'path': path}

    def push_board_config(self, body, timeout=10.0):
        if self.simulation:
            return False, 'Board config upload is only available with the NanoBee bridge.'
        path = self.board_config_path
        if not path:
            return False, 'board_config_path is not set'
        text = body.get('yaml')
        if not isinstance(text, str) or not text.strip():
            return False, 'board_config requires {"yaml": "<config.yaml text>"}'
        if len(text) > MAX_BOARD_CONFIG_CHARS:
            return False, f'config is longer than {MAX_BOARD_CONFIG_CHARS} characters'
        client = self._push_config_client
        if not client.service_is_ready():
            return False, f'service {client.srv_name} not available (bridge running?)'
        if not self._board_config_lock.acquire(blocking=False):
            return False, 'Another config upload is in progress.'
        try:
            with self._plan_state_lock:
                if self._execution_pending or self._plan_status['state'] == 'executing':
                    return False, 'A plan is executing; use STOP first.'
                self._invalidate_plan_locked('Board settings changed; preview again.')
            try:
                with open(path, encoding='utf-8', newline='') as f:
                    previous = f.read()
            except FileNotFoundError:
                previous = None
            except (OSError, UnicodeDecodeError) as exc:
                return False, f'cannot read {path}: {exc}'
            try:
                _write_text(path, text)
            except OSError as exc:
                return False, f'cannot write {path}: {exc}'
            res = self._wait_future(client.call_async(Trigger.Request()), timeout)
            if res is None:
                return False, (f'Saved {path}, but the bridge did not answer in time; '
                               'check the board before sending again.')
            if not res.success:
                try:
                    if previous is None:
                        os.remove(path)
                    else:
                        _write_text(path, previous)
                except OSError as exc:
                    return False, f'{res.message} (and restoring {path} failed: {exc})'
                return False, f'{res.message} ({os.path.basename(path)} left unchanged)'
            return True, (f'Saved {path}. {res.message} Changed joint limits (min_deg/max_deg) '
                          'reach the planner and this page after relaunching arm.launch.py.')
        finally:
            self._board_config_lock.release()


def _write_text(path, text):
    with open(path, 'w', encoding='utf-8', newline='') as f:
        f.write(text)


def make_handler(node, page_path):

    class Handler(BaseHTTPRequestHandler):
        protocol_version = 'HTTP/1.1'

        def log_message(self, fmt, *args):
            pass

        def _send(self, code, body, ctype='application/json'):
            data = body.encode() if isinstance(body, str) else body
            self.send_response(code)
            self.send_header('Content-Type', ctype)
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Content-Length', str(len(data)))
            if self.close_connection:
                self.send_header('Connection', 'close')
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            path = urlsplit(self.path).path
            if path in ('/', '/index.html'):
                with open(page_path, 'rb') as f:
                    self._send(200, f.read(), 'text/html; charset=utf-8')
            elif path == '/state':
                snap = node.store.snapshot()
                snap['config'] = node.config()
                snap['plan'] = node.plan_snapshot()
                if node.numbered_cameras:
                    snap['cameras'] = [frames.status() for frames in node.cameras.values()]
                else:
                    snap.update({name: frames.status() for name, frames in node.cameras.items()})
                snap['gamepad_settings'] = node.gamepad_settings.snapshot()
                snap['recording'] = node.recorder.snapshot()
                self._send(200, json.dumps(snap))
            elif path == '/api/board_config':
                ok, message, extra = node.board_config()
                self._send(200 if ok else 400, json.dumps({'ok': ok, 'message': message, **extra}))
            else:
                name, _, extension = path.removeprefix('/').rpartition('.')
                frames = node.cameras.get(name)
                if frames is None or extension not in ('mjpg', 'jpg'):
                    self._send(404, '{"error": "not found"}')
                elif extension == 'mjpg':
                    self._stream_camera(frames)
                else:
                    _, jpeg = frames.latest()
                    if jpeg is None or not frames.status()['available']:
                        self._send(503, '{"error": "no recent camera frame"}')
                    else:
                        self._send(200, jpeg, 'image/jpeg')

        def _stream_camera(self, frames):
            self.close_connection = True
            self.send_response(200)
            self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Connection', 'close')
            self.end_headers()
            seq = -1
            try:
                while True:
                    next_seq, jpeg = frames.wait_next(seq, timeout=CAMERA_STALE_S)
                    if next_seq == seq or jpeg is None or not frames.status()['available']:
                        break
                    seq = next_seq
                    self.wfile.write(
                        b'--frame\r\nContent-Type: image/jpeg\r\n'
                        b'Content-Length: ' + str(len(jpeg)).encode() + b'\r\n\r\n'
                        + jpeg + b'\r\n')
                    self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
                pass

        def do_POST(self):
            # Browsers can't send a cross-site application/json POST without a CORS preflight
            # (which we never answer), so other web pages cannot move the arm.
            if not (self.headers.get('Content-Type') or '').startswith('application/json'):
                self.close_connection = True
                self._send(415, '{"ok": false, "message": "Content-Type must be application/json"}')
                return
            request_id = secrets.token_hex(8)
            motion = self.path in (
                '/api/jog', '/api/goto', '/api/execute', '/api/joy', '/api/home',
                '/api/set_zero', '/api/stop', '/api/unlock', '/api/motors',
                '/api/tcp/step', '/api/tcp/jog', '/api/gripper', '/api/grip_force')
            try:
                length = int(self.headers.get('Content-Length') or 0)
                body = json.loads(self.rfile.read(length) or b'{}')
                if not isinstance(body, dict):
                    raise ValueError('body must be a JSON object')
                if motion:
                    node.recorder.action('web_request', {
                        'request_id': request_id, 'endpoint': self.path, 'body': body,
                        'units': 'HTTP joint angles deg, jog deg/s; gamepad normalized axes'})
                outcome = self._dispatch(body)
                ok, message = outcome[:2]
                extra = outcome[2] if len(outcome) > 2 else {}
            except (ValueError, TypeError, KeyError, OSError) as exc:
                ok, message = False, f'bad request: {exc}'
                extra = {}
            if motion:
                node.recorder.action('web_response', {
                    'request_id': request_id, 'endpoint': self.path,
                    'ok': ok, 'message': message,
                    'semantics': 'Endpoint result; sent commands may still be refused by controller.'})
            self._send(200 if ok else 400,
                       json.dumps({'ok': ok, 'message': message, **extra}))

        def _dispatch(self, body):
            path = self.path
            if path == '/api/recording/start':
                status = node.recorder.start(body.get('task'), {
                    **node.config(), 'robot_name': node.robot_name,
                    'initial_status': node.store.snapshot()['status']})
                return True, 'Recording started.', {'recording': status}
            if path == '/api/recording/stop':
                status = node.recorder.stop()
                ok = status['state'] == 'completed'
                return ok, (status['error'] or (
                    'Recording saved.' if ok else 'No recording to stop.')), {'recording': status}
            if path == '/api/jog':
                return node.jog(body)
            if path == '/api/goto':
                return node.goto(body)
            if path == '/api/gripper':
                return node.move_gripper(body.get('opening_mm'))
            if path == '/api/grip_force':
                return node.grip_force(body.get('force_n'))
            if path == '/api/plan':
                return node.plan(body)
            if path == '/api/plan_tcp':
                return node.plan_tcp(body)
            if path == '/api/tcp/step':
                return node.step_tcp(body)
            if path == '/api/tcp/jog':
                return node.tcp_jog(body)
            if path == '/api/execute':
                return node.execute(body)
            if path == '/api/joy':
                return node.joy(body.get('axes', []), body.get('buttons', []), body.get('mapped', False))
            if path == '/api/gamepad_settings':
                saved = node.gamepad_settings.save(body.get('settings'), body.get('revision'))
                return True, 'Gamepad settings saved.', saved
            if path == '/api/tcp/save':
                return node.save_tcp(body)
            if path == '/api/tcp/select':
                return node.select_tcp(body)
            if path == '/api/tcp/delete':
                return node.delete_tcp(body)
            if path == '/api/home':
                return node.home(body.get('joint', ''))
            if path == '/api/set_zero':
                node._invalidate_plan()
                return node.call(f"set_zero_{body.get('joint', '')}", timeout=5.0)
            if path == '/api/stop':
                return node.stop()
            if path == '/api/unlock':
                return node.call('unlock')
            if path == '/api/motors':
                return node.motors(body)
            if path == '/api/board_config':
                return node.push_board_config(body)
            return False, 'unknown endpoint'

    return Handler


def main(args=None):
    rclpy.init(args=args)
    node = WebViewer()
    page = os.path.join(get_package_share_directory('arm_web'), 'web', 'index.html')
    try:
        server = ThreadingHTTPServer((node.host, node.port), make_handler(node, page))
    except OSError as exc:
        node.get_logger().fatal(
            f'Cannot open port {node.port}: {exc}. Another web_viewer still running? '
            f'Use web_port:=<other> or stop it.')
        node.destroy_node()
        rclpy.try_shutdown()
        raise SystemExit(1)
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, daemon=True).start()
    node.get_logger().info(f'Web viewer at http://localhost:{node.port}')
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        server.shutdown()
        server.server_close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
