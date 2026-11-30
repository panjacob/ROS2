"""Exercise shared geometry, measured load and the grasp/damage transitions."""

import json
import math
from pathlib import Path
from types import SimpleNamespace
import xml.etree.ElementTree as ET

import pytest
from geometry_msgs.msg import Pose, Vector3
from moveit_msgs.msg import CollisionObject, PlanningScene
from rclpy.task import Future
from rclpy.validate_full_topic_name import validate_full_topic_name
from ros_gz_interfaces.msg import Contact, Contacts, Entity, JointWrench
from sensor_msgs.msg import JointState

from arm_gazebo.banana import GraspObject, pad_loads, vertical_bounds
from arm_gazebo.gripper import Gripper, JOINTS, jaw_effort, position_target
from arm_gazebo.scene import banana_local_shapes, banana_model, collision_mesh_data, load_scene, write_world

CONFIG = Path(__file__).resolve().parents[1] / 'config/scene.yaml'


def pad_contact(side, load):
    wrench = JointWrench()
    wrench.body_2_wrench.force = Vector3(x=load, y=100.)
    return Contact(
        collision1=Entity(name='banana::body::fruit_0'),
        collision2=Entity(name=f'arm::gripper_{side}_jaw::pad_upper_lip'),
        normals=[Vector3(x=1.)], wrenches=[wrench])


def test_normal_load_ignores_tangential_force_and_duplicate_pairs():
    sample = Contacts(contacts=[pad_contact('left', 9.), pad_contact('right', 8.)])
    assert pad_loads([sample, sample]) == [(True, 9.), (True, 8.)]
    sample.contacts[0].wrenches = []
    assert pad_loads([sample]) == [(True, None), (True, 8.)]


def test_recessed_pad_face_counts_as_contact():
    contact = pad_contact('left', 2.)
    contact.collision2.name = 'arm::gripper_left_jaw::pad_face_collision'
    assert pad_loads([Contacts(contacts=[contact])]) == [(True, 2.), (False, None)]


def test_fruit_clearance_depends_on_its_lowest_collision():
    pose = Pose()
    pose.position.z = .027
    pose.orientation.w = 1.
    sections = [('sphere', [.018], [0., .035, 0.])]
    assert vertical_bounds(pose, sections) == pytest.approx((.009, .045))
    pose.orientation.x = -math.sqrt(.5)
    pose.orientation.w = math.sqrt(.5)
    assert vertical_bounds(pose, sections) == pytest.approx((-.026, .010))

    banana = object.__new__(GraspObject)
    banana.scene = load_scene(CONFIG)
    banana.pose = pose
    banana._last_bilateral = .95
    banana._table_top = 0.
    banana._now = lambda: 1.
    banana.name = 'banana'
    assert not banana.attached
    pose.orientation.x = 0.
    pose.orientation.w = 1.
    assert banana.attached


def test_jaws_seek_gently_and_hold_force_on_contact():
    assert -.65 <= jaw_effort(.02, 0, .02, 12, False, None) < 0
    assert jaw_effort(.02, -.015, .02, 4, False, None) > 0
    assert 0 < jaw_effort(.02, -.025, .02, 4, False, None) <= .65
    assert jaw_effort(.008, 0, .02, 12, False, None) == 0
    assert jaw_effort(.02, 0, .02, 12, True, 12) == -12
    assert jaw_effort(.02, 0, .02, 4, True, 1) == -4
    assert jaw_effort(.02, 0, .02, 15, True, 1) == -15
    assert jaw_effort(.02, 0, .026, None, False, None) > 0


@pytest.mark.parametrize('position, velocity, target, direction', [
    (.008253, -.025, .008, -1.),
    (.008433, -.025, .008, -1.),
    (.026144, -.025, .008, -1.),
    (.025672, .025, .032, 1.),
    (.031700, .008, .032, 1.),
])
def test_jaw_does_not_drive_into_travel_or_velocity_limit(position, velocity, target, direction):
    assert direction * jaw_effort(position, velocity, target, None, False, None) <= 0
    if direction < 0:
        assert jaw_effort(position, velocity, target, 12, True, 12) == 0


def test_soft_stops_preserve_recovery_and_midstroke_grip():
    assert jaw_effort(.0083, 0, .008, None, False, None) >= 0
    assert jaw_effort(.0317, 0, .032, None, False, None) <= 0
    for position in (.008, .032):
        assert jaw_effort(position, 0, position, None, False, None) * (.02 - position) > 0
        target = position_target(position)
        assert abs(target - position) < .001
        assert jaw_effort(target, 0, position, None, False, None) == 0
    assert jaw_effort(.02, 0, .02, 8, True, 8) == -8
    assert abs(jaw_effort(.009, -.001, .008, 8, True, 8)) < 8


def test_effort_is_zero_at_startup_and_after_invalid_feedback():
    gripper = object.__new__(Gripper)
    gripper.positions = None
    gripper.force = gripper._goal = gripper._wait = None
    gripper._force_goal = None
    gripper._closing = False
    gripper.targets = (.026, .026)
    gripper.contact = [(False, None)] * 2
    gripper._now = lambda: 2.
    messages = []
    gripper._publisher = SimpleNamespace(publish=messages.append)
    gripper._tick()
    assert list(messages[-1].data) == [0., 0.]
    gripper._state(JointState(name=list(JOINTS), position=[.02, .02], velocity=[0., 0.]))
    gripper._tick()
    assert all(effort > 0 for effort in messages[-1].data)
    gripper._state(JointState(name=list(JOINTS), position=[.02, .02], velocity=[float('nan'), 0.]))
    gripper._tick()
    assert list(messages[-1].data) == [0., 0.]
    assert jaw_effort(.02, float('nan'), .026, None, False, None) == 0.


def test_effort_filter_cannot_carry_a_closing_command_into_the_stop():
    gripper = object.__new__(Gripper)
    gripper._now = lambda: 2.
    gripper._stamp = 2.
    gripper.force = gripper._wait = None
    gripper._force_goal = None
    gripper._closing = False
    gripper.positions = (.0084, .02)
    gripper.velocities = (-.025, 0.)
    gripper.targets = (.008, .02)
    gripper.contact = [(False, None)] * 2
    gripper.efforts = (-.4, 0.)
    gripper._publisher = SimpleNamespace(publish=lambda _: None)
    gripper._tick()
    assert gripper.efforts == (0., 0.)


def test_closing_completes_on_two_pad_contact_and_respects_requested_minimum():
    gripper = object.__new__(Gripper)
    gripper._now = lambda: 2.
    gripper._stamp = 2.
    gripper.force = None
    gripper._force_goal = None
    gripper._last_two_pad_contact = -math.inf
    gripper.hold_force = 4.
    gripper._closing = True
    gripper._goal = SimpleNamespace(is_cancel_requested=False)
    gripper._wait = Future()
    gripper._start, gripper._duration = 1., 2.
    gripper._from, gripper._to = (.026, .026), (.0125, .0125)
    gripper.positions = (.018, .018)
    gripper.velocities = (0., 0.)
    gripper._contact_since = gripper._settled_since = None
    gripper.efforts = (-2., -2.)
    gripper._publisher = SimpleNamespace(publish=lambda _: None)
    gripper.contact = [(True, 1.), (False, None)]
    gripper._tick()
    assert not gripper._wait.done()
    assert gripper.efforts[0] >= -.25
    assert gripper.efforts[1] >= -.65
    gripper.contact = [(True, 1.), (True, 1.)]
    gripper._tick()
    assert not gripper._wait.done()
    gripper._now = lambda: 2.06
    gripper._tick()
    assert gripper._wait.result() == 'gripped'
    assert gripper.force == 4.
    assert gripper._force_minimums == (.0125, .0125)
    gripper.positions = gripper._force_minimums
    gripper._tick()
    assert gripper.efforts == (0., 0.)


@pytest.mark.parametrize('outcome', ['contact', 'timeout', 'cancel'])
def test_grip_force_waits_for_load_and_releases_on_failure(outcome):
    gripper = object.__new__(Gripper)
    gripper.positions = (.02, .02)
    gripper.velocities = (0., 0.)
    gripper.targets = gripper.positions
    gripper._stamp = 1.
    gripper._now = lambda: 1.
    gripper._generation = gripper._reserved_generation = 0
    gripper._reserved = True
    gripper._wait = None
    gripper.efforts = (0., 0.)
    gripper.contact = [(False, None), (False, None)]
    gripper._publisher = SimpleNamespace(publish=lambda _: None)
    calls = []
    goal = SimpleNamespace(
        request=SimpleNamespace(command=SimpleNamespace(max_effort=4.)),
        succeed=lambda: calls.append('succeeded'), abort=lambda: calls.append('aborted'),
        canceled=lambda: calls.append('canceled'), is_cancel_requested=False)
    command = gripper._set_force(goal)
    assert command.send(None) is gripper._force_wait
    assert not calls

    if outcome == 'contact':
        gripper.contact = [(True, 4.), (True, 4.)]
        for _ in range(12):
            gripper._tick()
        assert gripper.efforts == (-4., -4.)
        gripper.confirm_grip(3.7)
        gripper.contact[0] = (False, None)
        gripper._now = lambda: 1.05
        gripper._tick()
        assert gripper.efforts == (-4., -4.)
        gripper._now = lambda: 1.09
        gripper._tick()
        assert -.65 <= gripper.efforts[0] < 0
        assert -.65 <= gripper.efforts[1] <= 0
    elif outcome == 'timeout':
        gripper._stamp = gripper._force_deadline
        gripper._now = lambda: gripper._force_deadline
        gripper._tick()
    else:
        goal.is_cancel_requested = True
        gripper._tick()

    with pytest.raises(StopIteration) as end:
        command.send(None)
    assert not gripper._reserved
    result = end.value.value
    if outcome == 'contact':
        assert calls == ['succeeded']
        assert result.reached_goal and result.effort == 3.7
        assert gripper.force == 4.
    else:
        assert calls == ['aborted' if outcome == 'timeout' else 'canceled']
        assert not result.reached_goal
        assert gripper.force is None and gripper.efforts == (0., 0.)


def test_both_sdf_variants_share_mass_but_replace_collision_shape(tmp_path):
    scene = load_scene(CONFIG)
    world = ET.parse(write_world(scene, tmp_path / 'world.sdf'))
    intact = world.find(".//model[@name='banana']")
    crushed = banana_model(scene, crushed=True)
    for model in (intact, crushed):
        assert model.findtext('static') == 'false'
        assert float(model.findtext('link/inertial/mass')) == scene['banana']['mass_kg']
        assert len(model.findall('link/sensor')) == len(list(banana_local_shapes(scene)))
        for index, sensor in enumerate(model.findall('link/sensor')):
            topic = sensor.findtext('topic')
            assert topic == f"/model/{model.get('name')}/contact/section_{index}"
            assert sensor.findtext('contact/topic') == topic
            validate_full_topic_name(topic)
    assert intact.findtext('link/collision/geometry/mesh/scale') == '1.0 1.0 1.0'
    assert crushed.findtext('link/collision/geometry/mesh/scale') == '1.0 0.64 0.76'
    assert crushed.findtext('link/visual/geometry/mesh/scale') == '1.0 0.64 0.76'


def test_packaged_collision_hulls_reference_a_normal_at_every_face_corner():
    for kind, (path, scale), _ in banana_local_shapes(load_scene(CONFIG)):
        assert kind == 'mesh'
        vertices, triangles = collision_mesh_data(path, scale)
        lines = [line.split() for line in path.read_text().splitlines()]
        normals = [tuple(map(float, line[1:])) for line in lines if line and line[0] == 'vn']
        assert len(normals) == len(vertices)
        assert all(math.hypot(*normal) == pytest.approx(1.) for normal in normals)
        faces = [line[1:] for line in lines if line and line[0] == 'f']
        for face, triangle in zip(faces, triangles, strict=True):
            assert len(face) == 3
            assert all(corner.split('/')[2] == str(index + 1)
                       for corner, index in zip(face, triangle))


def test_planning_object_uses_simulator_pose_and_crushed_geometry():
    banana = object.__new__(GraspObject)
    banana.scene = load_scene(CONFIG)
    banana.pose = Pose()
    banana.pose.position.y = .2
    banana.pose.orientation.w = 1.
    banana.pose_time = .9
    banana._now = lambda: 1.
    banana._last_bilateral = -1.
    banana.name = 'banana'
    initial = PlanningScene(is_diff=True)
    key = banana.collision_update(initial, None)
    obj, = initial.world.collision_objects
    assert obj.pose.position.y == .2
    assert obj.operation == CollisionObject.ADD
    sections = list(banana_local_shapes(banana.scene))
    assert len(obj.meshes) == len(sections)
    vertices, triangles = collision_mesh_data(*sections[0][1])
    assert [(v.x, v.y, v.z) for v in obj.meshes[0].vertices] == vertices
    assert [tuple(t.vertex_indices) for t in obj.meshes[0].triangles] == triangles
    diff = PlanningScene(is_diff=True)
    assert banana.collision_update(diff, key) == key
    assert not diff.world.collision_objects
    banana.name = 'banana_crushed'
    assert banana.collision_update(diff, key) != key
    obj, = diff.world.collision_objects
    crushed_vertices, _ = collision_mesh_data(*next(banana_local_shapes(banana.scene, True))[1])
    assert [(v.x, v.y, v.z) for v in obj.meshes[0].vertices] == crushed_vertices


def test_damage_requires_sustained_bilateral_pressure():
    banana = object.__new__(GraspObject)
    banana.scene = load_scene(CONFIG)
    banana.settings = banana.scene['banana']
    banana.name = 'banana'
    banana.pose = None
    banana.pose_time = 0.
    banana._last_bilateral = -1.
    banana._overload_start = banana._spawn_pose = None
    banana._grip_since = None
    banana._error = ''
    banana._outcome = None
    banana._was_holding = False
    banana._published_at = float('-inf')
    statuses = []
    banana._status = SimpleNamespace(publish=lambda msg: statuses.append(json.loads(msg.data)))
    banana.gripper = SimpleNamespace(force=12., velocities=(0., 0.), efforts=(-12., -12.),
                                     confirm_grip=lambda _: None)
    triggered = []
    banana._begin_damage = lambda: triggered.append(True)
    banana.approach_target = lambda: [0., 0., 0.]
    banana._table_top = 0.
    banana._transition = None
    banana.pose = Pose()
    banana.pose.orientation.w = 1.
    for time, right, count, ready in [
            (0., 10., 0, False), (.1, 6., 0, False), (.2, 10., 0, False), (.39, 10., 1, True)]:
        banana._now = lambda: time
        banana.pose_time = time
        banana.contacts = {0: (time, Contacts(contacts=[
            pad_contact('left', 10.), pad_contact('right', right)]))}
        banana._tick()
        assert len(triggered) == count
        assert statuses[-1]['grip_ready'] is ready
