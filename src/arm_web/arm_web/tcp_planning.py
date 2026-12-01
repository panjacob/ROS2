"""Position and optional orientation IK for a TCP on tool0, independent of ROS.

MoveIt's KDL position-only solver controls the tool0 origin. Its pose sampler
subtracts an offset using a sampled orientation which KDL is free to change.
Instead solve in TCP coordinates, then give the joint goals to MoveIt for
collision checking and trajectory planning.
"""

import math
import time
import xml.etree.ElementTree as ET

import numpy as np

from arm_web.tcp_registry import quaternion_from_rpy_degrees

POSITION_TOLERANCE_M = 0.001
IK_TOLERANCE_M = 0.00005
IK_ORIENTATION_TOLERANCE_RAD = math.radians(0.1)
ORIENTATION_WEIGHT_M = 0.02
TCP_STEP_JOINT_RANGE_RAD = math.radians(15)
TCP_JOG_SPEEDS = {'translate': 100, 'rotate': 40}


def selected_tcp(snapshot, name):
    if not isinstance(name, str) or name != snapshot['selected_tcp']:
        raise ValueError('TCP selection changed; select the tool and plan again.')
    for tcp in snapshot['tcps']:
        if tcp['name'] == name:
            return {**tcp, 'xyz_m': list(tcp['xyz_m']), 'rpy_deg': list(tcp['rpy_deg'])}
    raise ValueError('Selected TCP is unavailable.')


def validate_tcp_goal(body, snapshot):
    tcp = selected_tcp(snapshot, body.get('tcp_name'))
    xyz = []
    for axis in 'xyz':
        value = body.get(f'{axis}_mm')
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ValueError(f'{axis.upper()} must be a finite number in mm.')
        try:
            value = float(value) / 1000.0
        except (ValueError, OverflowError) as exc:
            raise ValueError(f'{axis.upper()} must be a finite number in mm.') from exc
        if not math.isfinite(value):
            raise ValueError(f'{axis.upper()} must be a finite number in mm.')
        xyz.append(value)
    return tcp, xyz


def quaternion_matrix(x, y, z, w):
    q = np.asarray([x, y, z, w], dtype=float)
    norm = np.linalg.norm(q)
    if not np.all(np.isfinite(q)) or norm < 1e-12:
        raise ValueError('Invalid frame rotation.')
    x, y, z, w = q / norm
    return np.array([
        [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
        [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
        [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)],
    ])


def validate_tcp_step(body, snapshot, *, rate=False):
    tcp = selected_tcp(snapshot, body.get('tcp_name'))
    axis, kind, value = (body.get(key) for key in ('axis', 'kind', 'speed' if rate else 'step'))
    if axis not in ('x', 'y', 'z') or kind not in ('translate', 'rotate'):
        raise ValueError('Choose a TCP axis and a translation or rotation.')
    limit = TCP_JOG_SPEEDS[kind] if rate else (20 if kind == 'translate' else 10)
    units = ('mm' if kind == 'translate' else '°') + ('/s' if rate else '')
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not 1 <= abs(value) <= limit:
        raise ValueError(f'TCP input must be between 1 and {limit} {units}.')
    direction = np.eye(3)['xyz'.index(axis)]
    return tcp, direction, kind, value


def orientation_error(actual, target):
    # The Frobenius distance between rotation matrices is 2√2 sin(angle/2).
    return 2 * math.asin(min(1., np.linalg.norm(actual - target) / math.sqrt(8)))


def transformed_point(translation, rotation, point):
    return np.asarray(translation) + quaternion_matrix(*rotation) @ np.asarray(point)


def _rotation(axis, angle):
    x, y, z = axis
    skew = np.array([[0., -z, y], [z, 0., -x], [-y, x, 0.]])
    return np.eye(3) + math.sin(angle)*skew + (1-math.cos(angle))*(skew @ skew)


def _origin(joint):
    result = np.eye(4)
    origin = joint.find('origin')
    if origin is not None:
        result[:3, 3] = [float(v) for v in origin.get('xyz', '0 0 0').split()]
        roll, pitch, yaw = [float(v) for v in origin.get('rpy', '0 0 0').split()]
        result[:3, :3] = (_rotation([0, 0, 1], yaw) @
                          _rotation([0, 1, 0], pitch) @ _rotation([1, 0, 0], roll))
    return result


class PointKinematics:
    """URDF serial-chain FK and bounded damped least-squares point IK.

    Only fixed, bounded revolute and prismatic joints are supported. Unsupported
    models fail closed; no silent assumptions about mimic or floating joints.
    Limits, axes, fixed rotations and translations come from the loaded URDF.
    """

    def __init__(self, urdf, limits, tip='tool0'):
        robot = ET.fromstring(urdf)
        by_child = {j.find('child').get('link'): j for j in robot.findall('joint')}
        chain = []
        link = tip
        visited = set()
        while link in by_child:
            if link in visited:
                raise ValueError('URDF joint chain contains a cycle.')
            visited.add(link)
            joint = by_child[link]
            chain.append(joint)
            link = joint.find('parent').get('link')
        self.root_frame = link
        self.names = []
        self.chain = []
        joint_speeds = []
        for joint in reversed(chain):
            kind, name = joint.get('type'), joint.get('name')
            if kind not in ('fixed', 'revolute', 'prismatic') or joint.find('mimic') is not None:
                raise ValueError(f'Unsupported point IK joint: {name} ({kind}).')
            axis_el = joint.find('axis')
            axis = np.asarray([float(v) for v in (
                axis_el.get('xyz', '1 0 0') if axis_el is not None else '1 0 0').split()])
            if np.linalg.norm(axis) < 1e-12:
                raise ValueError(f'Invalid joint axis: {name}.')
            axis = axis / np.linalg.norm(axis)
            index = None
            if kind != 'fixed':
                if name not in limits:
                    raise ValueError(f'Point IK joint has no limits: {name}.')
                index = len(self.names)
                self.names.append(name)
                joint_speeds.append(float(joint.find('limit').get('velocity', 'inf')))
            self.chain.append((_origin(joint), kind, axis, index))
        if not self.names or set(self.names) != set(limits):
            raise ValueError('Point IK requires the complete arm chain ending at tool0.')
        self.lower = np.array([limits[name][0] for name in self.names])
        self.upper = np.array([limits[name][1] for name in self.names])
        self.joint_speeds = np.array(joint_speeds)
        if not np.all(np.isfinite([self.lower, self.upper])) or np.any(self.lower >= self.upper):
            raise ValueError('Point IK requires finite joint limits.')
        self.reach_bound = sum(np.linalg.norm(origin[:3, 3]) for origin, _, _, _ in self.chain)
        self.reach_bound += sum(max(abs(self.lower[i]), abs(self.upper[i]))
                                for _, kind, _, i in self.chain if kind == 'prismatic')

    def point_and_jacobian(self, positions, offset):
        return self._task(positions, offset, None)

    def _frames(self, positions):
        transform = np.eye(4)
        axes, origins, kinds = [], [], []
        for origin, kind, axis, index in self.chain:
            transform = transform @ origin
            if index is None:
                continue
            axes.append(transform[:3, :3] @ axis)
            origins.append(transform[:3, 3].copy())
            kinds.append(kind)
            motion = np.eye(4)
            if kind == 'revolute':
                motion[:3, :3] = _rotation(axis, positions[index])
            else:
                motion[:3, 3] = axis * positions[index]
            transform = transform @ motion
        return transform, axes, origins, kinds

    def pose(self, joints, offset, tool_to_tcp_rotation):
        transform, _, _, _ = self._frames([joints[name] for name in self.names])
        rotation = transform[:3, :3]
        return transform[:3, 3] + rotation @ offset, rotation @ tool_to_tcp_rotation

    def relative_target(self, joints, offset, tool_to_tcp_rotation, axis, kind, step):
        position, rotation = self.pose(joints, offset, tool_to_tcp_rotation)
        if kind == 'translate':
            return position + rotation @ axis * (step / 1000), None
        return position, rotation @ _rotation(axis, math.radians(step))

    def jog_velocity(self, joints, tcp, axis, kind, speed, *, joint_speed_limit=math.radians(120)):
        positions = np.array([joints[name] for name in self.names])
        transform, axes, origins, kinds = self._frames(positions)
        point = transform[:3, 3] + transform[:3, :3] @ tcp['xyz_m']
        linear = self._linear_jacobian(point, axes, origins, kinds)
        local = quaternion_matrix(*quaternion_from_rpy_degrees(tcp['rpy_deg']))
        direction = transform[:3, :3] @ local @ axis
        if kind == 'translate':
            matrix, target = linear, direction * (speed / 1000)
            basis = np.eye(len(self.names))
            damping = .005
        else:
            # Restrict rotation to joint motions which leave the TCP point in place.
            _, singular, vt = np.linalg.svd(linear, full_matrices=True)
            basis = vt[np.count_nonzero(singular > 1e-5):].T
            angular = np.column_stack([
                vector if joint == 'revolute' else np.zeros(3)
                for vector, joint in zip(axes, kinds)])
            matrix, target = angular @ basis, direction * math.radians(speed)
            damping = .02
        rates = matrix.T @ np.linalg.solve(matrix @ matrix.T + damping**2 * np.eye(3), target)
        if np.linalg.norm(matrix @ rates - target) > .5 * np.linalg.norm(target):
            raise ValueError('This TCP direction is unavailable in the current pose.')
        rates = basis @ rates
        # Scale all joints together to keep the Cartesian direction.
        limits = np.minimum(self.joint_speeds, joint_speed_limit)
        scale = 1. / max(1., np.max(np.abs(rates) / limits))
        return {name: float(rate * scale) for name, rate in zip(self.names, rates)}

    @staticmethod
    def _linear_jacobian(point, axes, origins, kinds):
        return np.column_stack([
            np.cross(axis, point-origin) if kind == 'revolute' else axis
            for axis, origin, kind in zip(axes, origins, kinds)])

    def _task(self, positions, offset, tool_to_tcp_rotation):
        transform, axes, origins, kinds = self._frames(positions)
        point = transform[:3, 3] + transform[:3, :3] @ np.asarray(offset)
        jacobian = self._linear_jacobian(point, axes, origins, kinds)
        if tool_to_tcp_rotation is not None:
            rotation = transform[:3, :3] @ tool_to_tcp_rotation
            angular = np.column_stack([
                np.cross(axis, rotation.T).T.ravel() if kind == 'revolute' else np.zeros(9)
                for axis, kind in zip(axes, kinds)])
            return (np.concatenate((point, ORIENTATION_WEIGHT_M * rotation.ravel())),
                    np.vstack((jacobian, ORIENTATION_WEIGHT_M * angular)))
        return point, jacobian

    def point(self, joints, offset):
        positions = np.array([joints[name] for name in self.names], dtype=float)
        if not np.all(np.isfinite(positions)):
            raise ValueError('Joint positions must be finite.')
        return self.point_and_jacobian(positions, offset)[0]

    def solve(self, target, offset, current, *, target_rotation=None, tool_to_tcp_rotation=None,
              local=False, rotation_tolerance=None, timeout=2.5, max_solutions=24, cancelled=None):
        target, offset = np.asarray(target, dtype=float), np.asarray(offset, dtype=float)
        if not np.all(np.isfinite([target, offset])):
            raise ValueError('TCP target and offset must be finite.')
        if np.linalg.norm(target) > self.reach_bound + np.linalg.norm(offset) + IK_TOLERANCE_M:
            return []
        if target_rotation is not None:
            target = np.concatenate((target, ORIENTATION_WEIGHT_M * target_rotation.ravel()))
        angle_to_distance = math.sqrt(8) * ORIENTATION_WEIGHT_M
        exact_rotation = angle_to_distance * math.sin(IK_ORIENTATION_TOLERANCE_RAD / 2)
        damping = 1e-6 * np.eye(len(self.names))
        current_q = np.array([current[name] for name in self.names], dtype=float)
        if not np.all(np.isfinite(current_q)):
            raise ValueError('Current joint positions must be finite.')
        lower, upper = self.lower, self.upper
        if local:
            # Keep a step near the current joint configuration, including near singularities.
            lower = np.maximum(lower, current_q - TCP_STEP_JOINT_RANGE_RAD)
            upper = np.minimum(upper, current_q + TCP_STEP_JOINT_RANGE_RAD)
            if np.any(lower > upper):
                return []
        seeds = [np.clip(current_q, lower, upper)]
        if not local:
            rng = np.random.default_rng(0)
            seeds += [(lower+upper)/2, *(rng.uniform(lower, upper) for _ in range(62))]
        solutions = []
        deadline = time.monotonic() + timeout
        for seed in seeds:
            q = seed.copy()
            for _ in range(100):
                if time.monotonic() > deadline or (cancelled and cancelled()):
                    return self._goals(solutions, current_q)
                point, jacobian = self._task(q, offset, tool_to_tcp_rotation)
                error = target-point
                distance = np.linalg.norm(error)
                if (np.linalg.norm(error[:3]) <= IK_TOLERANCE_M and
                        np.linalg.norm(error[3:]) <= exact_rotation):
                    if all(np.linalg.norm(q-old) > 0.08 for old in solutions):
                        solutions.append(q.copy())
                    break
                step = np.linalg.solve(jacobian.T @ jacobian + damping, jacobian.T @ error)
                step *= min(1., 0.35/max(np.linalg.norm(step), 1e-12))
                improved = False
                for scale in (1., 0.5, 0.25, 0.125):
                    candidate = np.clip(q + scale*step, lower, upper)
                    candidate_task, _ = self._task(candidate, offset, tool_to_tcp_rotation)
                    if np.linalg.norm(candidate_task - target) < distance - 1e-10:
                        q, improved = candidate, True
                        break
                if not improved:
                    break
            else:
                # Re-evaluate the last accepted iterate when the iteration cap is reached.
                error = target - self._task(q, offset, tool_to_tcp_rotation)[0]
            if rotation_tolerance is not None and not solutions:
                if (np.linalg.norm(error[:3]) <= 0.0005 and
                        np.linalg.norm(error[3:]) <= angle_to_distance * math.sin(rotation_tolerance / 2)):
                    solutions.append(q.copy())
            if len(solutions) >= max_solutions:
                break
        return self._goals(solutions, current_q)

    def _goals(self, solutions, current):
        solutions.sort(key=lambda q: np.linalg.norm(q-current))
        return [dict(zip(self.names, map(float, q))) for q in solutions]
