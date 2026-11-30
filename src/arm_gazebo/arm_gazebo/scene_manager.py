"""Synchronize the MoveIt world and host Gazebo motion and STOP."""

from collections import defaultdict
from copy import deepcopy

import rclpy
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import Pose
from moveit_msgs.msg import (AllowedCollisionEntry, CollisionObject, ObjectColor,
                             PlanningScene, PlanningSceneComponents)
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.task import Future
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

from arm_gazebo.banana import GraspObject, PAD_LINKS, grasp_collision_object
from arm_gazebo.gripper import Gripper
from arm_gazebo.scene import approach_target, collision_shapes, load_scene, scene_object, textured_banana
from arm_gazebo.motion_bridge import MotionBridge


def planning_scene(scene):
    result = PlanningScene(is_diff=True)
    objects = defaultdict(list)
    for name, kind, dimensions, position in collision_shapes(scene):
        if name == 'banana' and scene['banana'].get('dynamic'):
            continue
        objects[name].append((kind, dimensions, position))
    for name, shapes in objects.items():
        obj = CollisionObject(id=name, operation=CollisionObject.ADD)
        obj.header.frame_id = 'world'
        obj.pose.orientation.w = 1.0
        for kind, dimensions, position in shapes:
            obj.primitives.append(SolidPrimitive(
                type=SolidPrimitive.BOX if kind == 'box' else SolidPrimitive.SPHERE,
                dimensions=[float(v) for v in dimensions]))
            pose = Pose()
            pose.position.x, pose.position.y, pose.position.z = map(float, position)
            pose.orientation.w = 1.0
            obj.primitive_poses.append(pose)
        result.world.collision_objects.append(obj)
        color = ObjectColor(id=name)
        color.color.r, color.color.g, color.color.b, color.color.a = {
            'table': (0.46, 0.29, 0.14, 1.0), 'floor': (0.55, 0.58, 0.62, 1.0),
            'stand': (0.20, 0.31, 0.36, 1.0),
            'banana': (0.98, 0.78, 0.05, 1.0), 'platform': (0.17, 0.63, 0.66, 1.0)}[name]
        result.object_colors.append(color)
    if textured_banana(scene) and not scene['banana'].get('dynamic'):
        pose = Pose()
        pose.orientation.w = 1.
        pose.position.x, pose.position.y, pose.position.z = scene['banana']['position']
        result.world.collision_objects.append(grasp_collision_object(scene, pose))
    return result


def _matrix_entries(matrix, names):
    for name in names:
        if name not in matrix.entry_names:
            matrix.entry_names.append(name)
            for row in matrix.entry_values:
                row.enabled.append(False)
            matrix.entry_values.append(AllowedCollisionEntry(
                enabled=[False] * len(matrix.entry_names)))
def allow_mount_contact(matrix, support, dynamic=False, object_id='banana'):
    """Preserve SRDF rules and add support and target contact pairs."""
    matrix = deepcopy(matrix)
    pairs = [('base_link', 'table', support == 'table')]
    if support == 'stand':
        pairs.append(('base_link', 'stand', True))
    if dynamic:
        pairs.extend((object_id, link, True) for link in PAD_LINKS)
    _matrix_entries(matrix, dict.fromkeys(name for a, b, _ in pairs for name in (a, b)))
    for first, second, allowed in pairs:
        a, b = (matrix.entry_names.index(name) for name in (first, second))
        matrix.entry_values[a].enabled[b] = allowed
        matrix.entry_values[b].enabled[a] = allowed
    return matrix


class SceneManager(Node):
    def __init__(self):
        super().__init__('arm_gazebo')
        scene = load_scene(self.declare_parameter('scene_config', '').value)
        self._scene = planning_scene(scene)
        self._support = 'stand' if 'stand' in scene else 'table'
        group = ReentrantCallbackGroup()
        self._apply = self.create_client(ApplyPlanningScene, 'apply_planning_scene')
        self._get = self.create_client(GetPlanningScene, 'get_planning_scene')
        self._cancel = self.create_client(
            CancelGoal, '/arm_controller/follow_joint_trajectory/_action/cancel_goal',
            callback_group=group)
        self._gripper_cancel = self.create_client(
            CancelGoal, '/gazebo_gripper_controller/follow_joint_trajectory/_action/cancel_goal',
            callback_group=group)
        self.create_service(Trigger, '~/stop', self._stop, callback_group=group)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._ready = self.create_publisher(Bool, '~/scene_ready', latched)
        self._status = self.create_publisher(String, '~/machine_state', latched)
        self._homing = self.create_publisher(String, '~/homing_status', latched)
        self._homing.publish(String(data='Gazebo: no homing required'))
        self._ready.publish(Bool(data=False))
        self._pending = None
        # Wall clock also works while simulation is paused or before /clock starts.
        self._wall_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self._motion = MotionBridge(self)
        self._object_id = scene_object(scene)
        settings = scene[self._object_id]
        dynamic = settings.get('dynamic', False)
        self._gripper = Gripper(self, settings.get('hold_force_n') if dynamic else None,
                                object_name=self._object_id)
        self._banana = GraspObject(self, scene, self._gripper) if dynamic else None
        self._banana_synced = None
        self._installed = False
        self.create_timer(2.0, self._sync, clock=self._wall_clock)
        if dynamic:
            self.create_timer(.1, self._refresh_banana)
        self.get_logger().info(
            f'{self._object_id.capitalize()} approach target in world [mm]: ' +
            ', '.join(f'{v*1000:.1f}' for v in approach_target(scene)))

    def _sync(self):
        if self._pending is not None and not self._pending.done():
            return
        if not self._apply.service_is_ready() or not self._get.service_is_ready():
            self._installed = False
            self._banana_synced = None
            self._ready.publish(Bool(data=False))
            self._status.publish(String(data='Waiting for MoveIt planning scene'))
            return
        request = GetPlanningScene.Request()
        request.components.components = PlanningSceneComponents.ALLOWED_COLLISION_MATRIX
        self._pending = self._get.call_async(request)
        self._pending.add_done_callback(self._got_matrix)

    def _got_matrix(self, future):
        try:
            diff = deepcopy(self._scene)
            diff.allowed_collision_matrix = allow_mount_contact(
                future.result().scene.allowed_collision_matrix, self._support,
                dynamic=self._banana is not None, object_id=self._object_id)
            self._apply_scene(diff)
        except Exception as exc:
            self.get_logger().error(f'Cannot retrieve collision rules: {exc}')
            self._ready.publish(Bool(data=False))

    def _refresh_banana(self):
        if self._installed and self._apply.service_is_ready() and (
                self._pending is None or self._pending.done()):
            if not self._banana.pose_ready:
                self._ready.publish(Bool(data=False))
                return
            self._apply_scene(PlanningScene(is_diff=True), incremental=True)

    def _apply_scene(self, diff, incremental=False):
        key = self._banana_synced
        if self._banana is not None:
            key = self._banana.collision_update(diff, key)
        if incremental and key == self._banana_synced:
            self._ready.publish(Bool(data=True))
            return
        self._pending = self._apply.call_async(ApplyPlanningScene.Request(scene=diff))
        self._pending.add_done_callback(lambda future: self._applied(future, key))

    def _applied(self, future, key):
        try:
            success = future.result().success
        except Exception as exc:
            self.get_logger().error(f'Cannot apply tabletop scene: {exc}')
            success = False
        self._installed = success
        if success:
            self._banana_synced = key
        ready = success and (self._banana is None or (key is not None and self._banana.pose_ready))
        self._ready.publish(Bool(data=ready))
        self._status.publish(String(data='Gazebo tabletop ready' if ready else 'Waiting for scene pose'))

    async def _stop(self, _request, response):
        if hasattr(self, '_motion'):
            self._motion.stop()
        if hasattr(self, '_gripper'):
            self._gripper.stop()
        clients = {'Arm': self._cancel}
        if hasattr(self, '_gripper_cancel'):
            clients['Gripper'] = self._gripper_cancel
        # A zero goal id and timestamp cancel all goals. The controller then holds position.
        requests = {}
        errors = []
        for name, client in clients.items():
            if client.service_is_ready():
                requests[name] = client.call_async(CancelGoal.Request())
            else:
                errors.append(f'{name} cancellation service unavailable')
        if not requests:
            response.message = '. '.join(errors)
            return response
        completed = Future()

        def finish():
            if not completed.done():
                completed.set_result(None)

        def request_finished(_future):
            if all(request.done() for request in requests.values()):
                finish()

        timer = self.create_timer(2.0, finish, clock=self._wall_clock,
                                  callback_group=ReentrantCallbackGroup())
        for request in requests.values():
            request.add_done_callback(request_finished)
        try:
            await completed
            for name, request in requests.items():
                if not request.done():
                    errors.append(f'Timed out waiting for {name.lower()} cancellation')
                    continue
                try:
                    if request.result().return_code not in (
                            CancelGoal.Response.ERROR_NONE,
                            CancelGoal.Response.ERROR_UNKNOWN_GOAL_ID,
                            CancelGoal.Response.ERROR_GOAL_TERMINATED):
                        errors.append(f'{name} controller rejected cancellation')
                except Exception as exc:
                    errors.append(f'{name} cancellation failed: {exc}')
        finally:
            self.destroy_timer(timer)
        response.success = not errors
        response.message = '. '.join(errors) if errors else 'Gazebo trajectory cancellation accepted'
        return response


def main(args=None):
    rclpy.init(args=args)
    node = SceneManager()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
