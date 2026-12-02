"""Track tabletop objects and pad loads, and handle banana damage."""

from copy import deepcopy
import json
import math
from itertools import product
import xml.etree.ElementTree as ET

from geometry_msgs.msg import Point, Pose, Quaternion, TransformStamped
from moveit_msgs.msg import AttachedCollisionObject, CollisionObject
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from ros_gz_interfaces.msg import Contacts, Entity
from ros_gz_interfaces.srv import DeleteEntity, SpawnEntity
from shape_msgs.msg import Mesh, MeshTriangle, SolidPrimitive
from std_msgs.msg import String
from tf2_geometry_msgs import do_transform_pose
from tf2_ros import Buffer, TransformException, TransformListener

from arm_gazebo.scene import (BANANA_MODELS, CRUSHED_SCALE, banana_contact_topic,
                              banana_model, collision_mesh_data, object_local_shapes,
                              platform_top, scene_object)

PAD_LINKS = ('gripper_left_jaw', 'gripper_right_jaw')
CARRY_LINK = 'gripper_tcp'


def pad_loads(messages):
    """Aggregate normal force for each pad; None means the engine omitted wrenches."""
    loads = [None, None]
    touching = [False, False]
    seen = set()
    for contacts in messages:
        for contact in contacts.contacts:
            names = (contact.collision1.name, contact.collision2.name)
            pair = tuple(sorted(names))
            if pair in seen:
                continue
            seen.add(pair)
            for index, link in enumerate(PAD_LINKS):
                jaw = next((i for i, name in enumerate(names)
                            if link in name and 'pad_' in name), None)
                if jaw is None:
                    continue
                touching[index] = True
                for normal, wrench in zip(contact.normals, contact.wrenches):
                    force = (wrench.body_1_wrench if jaw == 0 else wrench.body_2_wrench).force
                    value = abs(force.x * normal.x + force.y * normal.y + force.z * normal.z)
                    if math.isfinite(value):
                        loads[index] = (loads[index] or 0.) + value
    return list(zip(touching, loads))


def vertical_bounds(pose, sections):
    q = pose.orientation
    world_z = (2 * (q.x*q.z - q.w*q.y), 2 * (q.y*q.z + q.w*q.x),
               1 - 2 * (q.x*q.x + q.y*q.y))
    bottom, top = math.inf, -math.inf
    for kind, dimensions, offset in sections:
        height = pose.position.z + sum(axis * value for axis, value in zip(world_z, offset))
        if kind == 'mesh':
            heights = [height + sum(a*b for a, b in zip(world_z, vertex))
                       for vertex in collision_mesh_data(*dimensions)[0]]
            bottom, top = min(bottom, min(heights)), max(top, max(heights))
            continue
        extent = dimensions[0] if kind == 'sphere' else sum(
            abs(axis) * dimension / 2 for axis, dimension in zip(world_z, dimensions))
        bottom, top = min(bottom, height - extent), max(top, height + extent)
    return bottom, top


def grasp_collision_object(scene, pose, frame='world', *, crushed=False):
    obj = CollisionObject(id=scene_object(scene), operation=CollisionObject.ADD, pose=pose)
    obj.header.frame_id = frame
    for kind, dimensions, offset in object_local_shapes(scene, crushed):
        local = Pose()
        local.orientation.w = 1.
        local.position.x, local.position.y, local.position.z = offset
        if kind == 'mesh':
            vertices, triangles = collision_mesh_data(*dimensions)
            obj.meshes.append(Mesh(
                vertices=[Point(x=x, y=y, z=z) for x, y, z in vertices],
                triangles=[MeshTriangle(vertex_indices=indices) for indices in triangles]))
            obj.mesh_poses.append(local)
        else:
            obj.primitives.append(SolidPrimitive(
                type=SolidPrimitive.BOX if kind == 'box' else SolidPrimitive.SPHERE,
                dimensions=dimensions))
            obj.primitive_poses.append(local)
    return obj


def cube_on_platform(scene, pose):
    half = scene['cube']['edge'] / 2
    transform = _pose_transform(pose)
    corners = [do_transform_pose(Pose(position=Point(x=x, y=y, z=z),
                                      orientation=Quaternion(w=1.)), transform).position
               for x, y, z in product((-half, half), repeat=3)]
    cx, cy, _ = scene['platform']['center']
    width, depth, _ = scene['platform']['size']
    bottom = min(point.z for point in corners)
    return (abs(bottom - platform_top(scene)) <= .0015
            and all(abs(point.x-cx) <= width/2 and abs(point.y-cy) <= depth/2 for point in corners))


def _pose_transform(pose):
    transform = TransformStamped()
    transform.transform.translation.x = pose.position.x
    transform.transform.translation.y = pose.position.y
    transform.transform.translation.z = pose.position.z
    transform.transform.rotation = pose.orientation
    return transform


class GraspObject:
    def __init__(self, node, scene, gripper):
        self.node, self.scene, self.gripper = node, scene, gripper
        object_id = scene_object(scene)
        self.settings = scene[object_id]
        self.name = object_id
        self.pose = None
        self.pose_time = -math.inf
        self.contacts = {}
        self._overload_start = None
        self._last_bilateral = -math.inf
        self._grip_since = None
        self._was_holding = False
        self._outcome = None
        self._published_at = -math.inf
        self._gripped_relative_pose = None
        self._transition = None
        self._spawn_pose = None
        self._retry_at = 0.
        self._error = ''
        self._on_platform_since = None
        self._table_top = scene['table']['center'][2] + scene['table']['size'][2] / 2
        self.tf = Buffer()
        self._listener = TransformListener(self.tf, node)
        self._status = node.create_publisher(String, '~/banana_state', 10)
        self._delete = node.create_client(DeleteEntity, '/world/tabletop/remove')
        self._spawn = node.create_client(SpawnEntity, '/world/tabletop/create')
        for name in BANANA_MODELS if object_id == 'banana' else ('cube',):
            node.create_subscription(Pose, f'/model/{name}/pose',
                                     lambda msg, n=name: self._pose(n, msg),
                                     qos_profile_sensor_data)
            for index, _ in enumerate(object_local_shapes(scene)):
                node.create_subscription(
                    Contacts, banana_contact_topic(name, index),
                    lambda msg, n=name, i=index: self._contact(n, i, msg),
                    qos_profile_sensor_data)
        node.create_timer(.025, self._tick)

    def _now(self):
        return self.node.get_clock().now().nanoseconds / 1e9

    def _pose(self, name, msg):
        expected = BANANA_MODELS[1] if self._spawn_pose is not None else self.name
        if name == expected:
            self.name = name
            self.pose, self.pose_time = msg, self._now()
            if name == BANANA_MODELS[1]:
                self._spawn_pose = None
                self._error = ''

    def _contact(self, name, index, msg):
        if name == self.name:
            self.contacts[index] = (self._now(), msg)

    def _tick(self):
        now = self._now()
        samples = [msg for stamp, msg in self.contacts.values() if 0 <= now - stamp < .075]
        loads = pad_loads(samples)
        self.gripper.contact = loads
        both = all(touching for touching, _ in loads)
        values = [value for _, value in loads]
        measured = both and all(value is not None and value > 0 for value in values)
        estimated = both and all(abs(v) < .005 for v in self.gripper.velocities)
        force = min(values) if measured else (
            min(max(0., -effort) for effort in self.gripper.efforts) if estimated else None)
        if both:
            self._last_bilateral = now
        fresh = self.pose is not None and 0 <= now - self.pose_time < .3
        target_force = self.gripper.force
        loaded = (fresh and both and target_force is not None and force is not None
                  and force >= .6 * target_force)
        if not loaded:
            self._grip_since = None
        elif self._grip_since is None or now < self._grip_since:
            self._grip_since = now
        grip_ready = self._grip_since is not None and now - self._grip_since >= .12
        if grip_ready:
            self.gripper.confirm_grip(force)
        if (self.name == BANANA_MODELS[0] and self._spawn_pose is None and fresh
                and force is not None and force >= self.settings['damage_force_n']):
            if self._overload_start is None or now < self._overload_start:
                self._overload_start = now
            elif now - self._overload_start >= self.settings['damage_time_s']:
                self._begin_damage()
        else:
            self._overload_start = None
        if self._spawn_pose is not None and self._transition is None:
            self._spawn_crushed()

        state = 'crushed' if self.name == BANANA_MODELS[1] else 'whole'
        if self._spawn_pose is not None:
            state = 'crushing'
        holding = fresh and self.attached
        placement = {}
        if self.name == 'cube':
            x, y, _ = self.scene['platform']['center']
            z = platform_top(self.scene) + self.settings['edge'] / 2 + .002
            target = [1000 * value for value in (x, y, z)]
            on_platform = (fresh and not any(touching for touching, _ in loads)
                           and cube_on_platform(self.scene, self.pose))
            if not on_platform:
                self._on_platform_since = None
            elif self._on_platform_since is None or now < self._on_platform_since:
                self._on_platform_since = now
            placed = self._on_platform_since is not None and now - self._on_platform_since >= .3
            placement = {'label': 'Rubik’s cube', 'placement_target_mm': target, 'placed': placed}
        if state in ('crushing', 'crushed'):
            self._outcome = 'crushed' if state == 'crushed' else self._outcome
        elif holding:
            self._outcome = 'held'
        elif self._was_holding:
            self._outcome = 'released' if self.gripper.force is None else 'slipped'
        if placement.get('placed'):
            self._outcome = 'placed'
        elif self._outcome == 'placed':
            self._outcome = None
        self._was_holding = holding
        if 0 <= now - self._published_at < .1:
            return
        self._published_at = now
        self._status.publish(String(data=json.dumps({
            'sim_time_s': now,
            'state': state,
            'outcome': self._outcome,
            'pose_valid': fresh,
            'contact': both,
            'contact_feed': bool(samples),
            'pad_contact': [touching for touching, _ in loads],
            'grip_ready': grip_ready,
            'holding': holding,
            'force_n': force,
            'force_source': 'contact' if measured else 'motor_estimate' if estimated else None,
            'target_force_n': self.gripper.force,
            'hold_force_n': self.settings['hold_force_n'],
            'damage_force_n': self.settings.get('damage_force_n'),
            'target_mm': self.approach_target() if fresh and not self.attached else None,
            'error': self._error,
            **placement,
        })))

    def approach_target(self):
        pose = self.pose
        centre = Pose()
        centre.orientation.w = 1.
        crushed = self.name == BANANA_MODELS[1]
        sections = list(object_local_shapes(self.scene, crushed))
        if self.name != 'cube':
            centre.position.y = self.scene['banana']['bend'] * (CRUSHED_SCALE[1] if crushed else 1.)
        target = do_transform_pose(centre, _pose_transform(pose)).position
        _, highest = vertical_bounds(pose, sections)
        return [target.x * 1000, target.y * 1000,
                (highest + self.scene['approach']['clearance']) * 1000]

    @property
    def attached(self):
        since = self._now() - self._last_bilateral
        if self.pose is None or not 0 <= since < .13:
            return False
        sections = object_local_shapes(self.scene, self.name == BANANA_MODELS[1])
        bottom, _ = vertical_bounds(self.pose, sections)
        return bottom > self._table_top + .001

    @property
    def pose_ready(self):
        return self.pose is not None and 0 <= self._now() - self.pose_time < .5

    def _begin_damage(self):
        if self._transition is not None or self._now() < self._retry_at:
            return
        if not self._delete.service_is_ready() or not self._spawn.service_is_ready():
            self._error = 'Waiting for Gazebo model services.'
            return
        remove = DeleteEntity.Request(entity=Entity(name=BANANA_MODELS[0], type=Entity.MODEL))
        pose = deepcopy(self.pose)
        self._transition = self._delete.call_async(remove)

        def deleted(future):
            self._transition = None
            try:
                if not future.result().success:
                    raise RuntimeError('Gazebo declined banana removal.')
                self._spawn_pose = pose
                self.pose = None
                self.contacts.clear()
                self._last_bilateral = -math.inf
                self._gripped_relative_pose = None
            except Exception as exc:
                self._retry_at = self._now() + .3
                self._error = str(exc)

        self._transition.add_done_callback(deleted)

    def _spawn_crushed(self):
        if not self._spawn.service_is_ready() or self._now() < self._retry_at:
            return
        root = ET.Element('sdf', version='1.9')
        root.append(banana_model(self.scene, crushed=True))
        request = SpawnEntity.Request()
        request.entity_factory.name = BANANA_MODELS[1]
        request.entity_factory.sdf = ET.tostring(root, encoding='unicode')
        request.entity_factory.pose = self._spawn_pose
        self._transition = self._spawn.call_async(request)

        def spawned(future):
            self._transition = None
            self._retry_at = self._now() + 1.
            try:
                if not future.result().success and self.name != BANANA_MODELS[1]:
                    self._error = 'Waiting for the crushed banana model.'
            except Exception as exc:
                self._error = str(exc)

        self._transition.add_done_callback(spawned)

    def collision_update(self, diff, previous):
        if not self.pose_ready:
            return previous
        frame = 'world'
        pose = self.pose
        if self.attached:
            try:
                transform = self.tf.lookup_transform(CARRY_LINK, 'world', Time())
                if self._gripped_relative_pose is None:
                    self._gripped_relative_pose = do_transform_pose(pose, transform)
                pose, frame = self._gripped_relative_pose, CARRY_LINK
            except TransformException:
                pass
        else:
            self._gripped_relative_pose = None
        position = (pose.position.x, pose.position.y, pose.position.z)
        rotation = (pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w)
        key = (self.name, frame, position, rotation)
        if (previous and key[:2] == previous[:2] and math.dist(position, previous[2]) < .001
                and abs(sum(a*b for a, b in zip(rotation, previous[3]))) > .99995):
            return previous

        if previous and previous[1] == CARRY_LINK:
            removed = CollisionObject(id=scene_object(self.scene), operation=CollisionObject.REMOVE)
            diff.robot_state.attached_collision_objects.append(AttachedCollisionObject(
                link_name=CARRY_LINK, object=removed))
        obj = grasp_collision_object(self.scene, pose, frame, crushed=self.name == BANANA_MODELS[1])
        diff.robot_state.is_diff = True
        if frame == CARRY_LINK:
            diff.robot_state.attached_collision_objects.append(AttachedCollisionObject(
                link_name=CARRY_LINK, object=obj, touch_links=list(PAD_LINKS)))
        else:
            diff.world.collision_objects.append(obj)
        return key
