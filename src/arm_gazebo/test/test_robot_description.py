"""Both supported models opt into Gazebo without changing the default backend."""

from pathlib import Path
import math
import subprocess
import xml.etree.ElementTree as ET

import pytest

from arm_gazebo.scene import add_robot_cameras, load_scene, write_gripper_sdf


@pytest.mark.parametrize('name', ['arm_concept.urdf.xacro', 'arm.urdf.xacro'])
def test_gazebo_description_is_opt_in(name, tmp_path):
    root = Path(__file__).resolve().parents[2]
    model = root / 'arm_description/urdf' / name
    basic = ET.fromstring(subprocess.check_output(['xacro', str(model)], text=True))
    assert basic.find('ros2_control') is None
    assert basic.find(".//link[@name='gripper_base']") is None
    assert basic.find('.//sensor') is None
    assert [float(joint.find('limit').get('velocity')) for joint in basic.findall('joint')
            if joint.get('type') == 'revolute'] == [1., .5, .7, 1., 1.]
    gazebo = ET.fromstring(subprocess.check_output([
        'xacro', str(model), 'gazebo:=true',
        'gazebo_controllers:=/tmp/arm-gazebo-controller-test.yaml',
        'gazebo_robot_description_topic:=/arm_gazebo/robot_description_test'], text=True))
    control = gazebo.find('ros2_control')
    assert control.findtext('hardware/plugin') == 'gz_ros2_control/GazeboSimSystem'
    assert [joint.get('name') for joint in control.findall('joint')] == [
        *(f'joint{i}' for i in range(1, 6)), 'gripper_left_joint', 'gripper_right_joint']
    assert [joint.find('command_interface').get('name') for joint in control.findall('joint')] == [
        *(['position'] * 5), 'effort', 'effort']
    for side in ('left', 'right'):
        control_joint = control.find(f"joint[@name='gripper_{side}_joint']")
        for interface in ('command_interface', 'state_interface'):
            assert control_joint.findtext(
                f"{interface}[@name='effort']/param[@name='initial_value']") == '0.0'
    assert gazebo.findtext('gazebo/plugin/parameters') == '/tmp/arm-gazebo-controller-test.yaml'
    assert gazebo.find('joint[@name="world_to_base"]').get('type') == 'fixed'
    # Gazebo folds the fixed tool0 link into link5. Verify the sensor follows
    # the last moving joint and looks out along the flange after conversion.
    config = root / 'arm_gazebo/config/scene.yaml'
    urdf = tmp_path / 'arm.urdf'
    description = ET.tostring(gazebo, encoding='unicode')
    urdf.write_text(add_robot_cameras(description, load_scene(config)['cameras']))
    model_sdf = write_gripper_sdf(urdf, tmp_path / 'arm.sdf')
    sdf = ET.parse(model_sdf)
    assert sdf.findtext('.//plugin/ros/remapping') == (
        '/robot_description:=/arm_gazebo/robot_description_test')
    sensor = sdf.find(".//link[@name='link5']/sensor[@name='camera_1']")
    assert sensor.findtext('topic') == '/camera_1/image_raw'
    x, y, z, _, pitch, _ = map(float, sensor.findtext('pose').split())
    assert [x, y, z] == pytest.approx([0, 0, .035])
    assert -math.sin(pitch) == pytest.approx(1)
    for side, yaw in [('left', math.pi), ('right', 0.0)]:
        joint = sdf.find(f".//joint[@name='gripper_{side}_joint']")
        assert joint.get('type') == 'prismatic'
        assert list(map(float, joint.findtext('pose').split()))[-1] == pytest.approx(yaw)
        assert float(joint.findtext('axis/limit/lower')) == pytest.approx(.008)
        assert float(joint.findtext('axis/limit/upper')) == pytest.approx(.032)
        jaw = sdf.find(f".//link[@name='gripper_{side}_jaw']")
        assert len(jaw.findall('visual')) == 3
        face, = [collision for collision in jaw.findall('collision')
                 if 'pad_face' in collision.get('name')]
        assert list(map(float, face.findtext('geometry/box/size').split())) == pytest.approx(
            [.004, .034, .018])
        assert face.findtext('surface/friction/ode/mu') == '1.2'
        tip, = [collision for collision in jaw.findall('collision')
                if 'pad_upper_lip' in collision.get('name')]
        assert list(map(float, tip.findtext('geometry/box/size').split())) == pytest.approx(
            [.010, .034, .003])
        assert float(tip.findtext('pose').split()[0]) == pytest.approx(.001)
        assert all((root / 'arm_description' / mesh.text.split('arm_description/')[1]).is_file()
                   for mesh in jaw.findall('visual/geometry/mesh/uri'))
    tcp = gazebo.find(".//joint[@name='gripper_tcp_joint']/origin")
    assert list(map(float, tcp.get('xyz').split())) == pytest.approx([0, 0, .072])
    disabled = ET.fromstring(add_robot_cameras(description, []))
    assert disabled.find('.//sensor') is None
    assert [float(joint.find('limit').get('velocity')) for joint in gazebo.findall('joint')
            if joint.get('type') == 'revolute'] == pytest.approx([math.radians(120)]*5)


@pytest.mark.parametrize('name', ['arm_concept.urdf.xacro', 'arm.urdf.xacro'])
def test_joint_limits_are_xacro_args(name):
    model = Path(__file__).resolve().parents[2] / 'arm_description/urdf' / name

    def limits(*args):
        root = ET.fromstring(subprocess.check_output(['xacro', str(model), *args], text=True))
        return [(float(j.find('limit').get('lower')), float(j.find('limit').get('upper')))
                for j in root.findall('joint') if j.get('type') == 'revolute']

    expected = [(-170, 170), (-90, 90), (-135, 135), (-100, 100), (-180, 180)]
    assert limits() == pytest.approx([tuple(map(math.radians, p)) for p in expected])
    changed = limits('joint1_min_deg:=-180', 'joint1_max_deg:=180.5', 'joint4_max_deg:=95')
    expected[0], expected[3] = (-180, 180.5), (-100, 95)
    assert changed == pytest.approx([tuple(map(math.radians, p)) for p in expected])


def test_rubik_gripper_uses_flat_guides_and_pads(tmp_path):
    root = Path(__file__).resolve().parents[2]
    description = root / 'arm_description'
    model = description / 'urdf/arm_concept.urdf.xacro'
    command = ['xacro', str(model), 'gazebo:=true']
    scene = load_scene(root / 'arm_gazebo/config/scene_rubik.yaml')
    original = ET.fromstring(subprocess.check_output(command, text=True))
    urdf = tmp_path / 'rubik.urdf'
    urdf.write_text(subprocess.check_output(
        [*command, *(f"gazebo_{option}:={str(scene[f'gripper_{option}']).lower()}"
                     for option in ('flat_guides', 'flat_pads'))], text=True))
    variant = ET.parse(urdf)
    assert [ET.tostring(joint) for joint in variant.findall('joint')] == [
        ET.tostring(joint) for joint in original.findall('joint')]

    visuals = {'gripper_base': {'base_shell', 'flat_guides', 'base_covers'}}
    visuals.update({f'gripper_{side}_jaw': {'flat_carriage', 'finger', 'flat_pad'}
                    for side in ('left', 'right')})
    for link, parts in visuals.items():
        path = f"./link[@name='{link}']"
        assert {visual.get('name') for visual in variant.findall(f'{path}/visual')} == parts
        assert [ET.tostring(shape) for shape in variant.findall(f'{path}/collision')
                if not shape.get('name').startswith('pad_')] == [
            ET.tostring(shape) for shape in original.findall(f'{path}/collision')
            if not shape.get('name').startswith('pad_')]

    sdf = ET.parse(write_gripper_sdf(urdf, tmp_path / 'rubik.sdf'))
    for side in ('left', 'right'):
        jaw = sdf.find(f".//link[@name='gripper_{side}_jaw']")
        pad, = [shape for shape in jaw.findall('collision') if 'pad_' in shape.get('name')]
        visual, = [shape for shape in jaw.findall('visual') if 'flat_pad' in shape.get('name')]
        size = list(map(float, pad.findtext('geometry/box/size').split()))
        pose = list(map(float, pad.findtext('pose').split()))
        assert size == pytest.approx([.0055, .034, .024])
        assert pose == pytest.approx([size[0] / 2, 0, .072, 0, 0, 0])
        assert visual.findtext('geometry/box/size') == pad.findtext('geometry/box/size')
        assert visual.findtext('pose') == pad.findtext('pose')
        assert pad.findtext('surface/friction/ode/mu') == '1.2'
    flat_meshes = [Path(uri.text.split('arm_description/')[1])
                   for uri in sdf.findall('.//visual/geometry/mesh/uri') if '/flat_' in uri.text]
    assert sorted(mesh.name for mesh in flat_meshes) == [
        'flat_carriage.stl', 'flat_carriage.stl', 'flat_guides.stl']
    assert all((description / mesh).is_file() for mesh in flat_meshes)
