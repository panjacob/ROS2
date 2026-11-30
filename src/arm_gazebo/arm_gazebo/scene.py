"""One geometry source for Gazebo and MoveIt; no online model downloads."""

from functools import cache
import math
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

import yaml


BANANA_ASSETS = Path(__file__).resolve().parent / 'models' / 'banana'
BANANA_HULLS = tuple(sorted((BANANA_ASSETS / 'collision').glob('section_*.obj')))
# The Blender mesh was fitted to this collision profile, in metres.
TEXTURED_BANANA_PROFILE = {'half_length': 0.075, 'bend': 0.035, 'radius': 0.018}
BANANA_MODELS = ('banana', 'banana_crushed')
CRUSHED_SCALE = (1.0, 0.64, 0.76)


def textured_banana(scene):
    return all(scene.get('banana', {}).get(key) == value
               for key, value in TEXTURED_BANANA_PROFILE.items())


def scene_object(scene):
    return 'cube' if 'cube' in scene else 'banana'


def platform_top(scene):
    platform = scene['platform']
    return platform['center'][2] + platform['size'][2] / 2


@cache
def collision_mesh_data(path, scale):
    """Read the packaged, triangulated OBJ used by Gazebo."""
    vertices, triangles = [], []
    with path.open(encoding='ascii') as stream:
        for line in stream:
            parts = line.split()
            if parts and parts[0] == 'v':
                vertices.append(tuple(float(value) * factor
                                      for value, factor in zip(parts[1:], scale)))
            elif parts and parts[0] == 'f':
                triangles.append(tuple(int(index.split('/', 1)[0]) - 1 for index in parts[1:]))
    return vertices, triangles


def banana_contact_topic(model_name, index):
    return f'/model/{model_name}/contact/section_{index}'


def load_scene(path):
    with open(path, encoding='utf-8') as stream:
        scene = yaml.safe_load(stream)
    for option in ('gripper_flat_guides', 'gripper_flat_pads'):
        if not isinstance(scene.get(option, False), bool):
            raise ValueError(f'{option} must be true or false')
    object_id = scene_object(scene)
    vectors = [('table', 'center'), ('table', 'size'), (object_id, 'position')]
    if object_id == 'cube':
        if 'banana' in scene:
            raise ValueError('Choose one scene object')
        vectors += [('platform', 'center'), ('platform', 'size')]
    for section, key in vectors:
        values = scene[section][key]
        if len(values) != 3 or not all(math.isfinite(float(v)) for v in values):
            raise ValueError(f'{section}.{key} must contain three finite values')
    dimensions = [('table', 'height'), ('approach', 'clearance')]
    dimensions += ([(object_id, 'edge'), (object_id, 'mass_kg'), (object_id, 'friction')]
                   if object_id == 'cube' else [('banana', 'half_length'), ('banana', 'radius')])
    for section, key in dimensions:
        if not math.isfinite(scene[section][key]) or scene[section][key] <= 0:
            raise ValueError(f'{section}.{key} must be positive and finite')
    if any(v <= 0 for v in scene['table']['size']):
        raise ValueError('table.size must be positive')
    if scene['table']['height'] <= scene['table']['size'][2]:
        raise ValueError('table.height must exceed the tabletop thickness')
    if 'stand' in scene:
        stand = scene['stand']
        size = stand.get('size') if isinstance(stand, dict) else None
        if (not isinstance(size, list) or len(size) != 3
                or not all(isinstance(v, (int, float)) and math.isfinite(v) and v > 0
                           for v in size)):
            raise ValueError('stand.size must contain three positive finite dimensions')
        if size[2] >= -_floor_z(scene['table']):
            raise ValueError('stand plate must leave room for legs above the floor')
    if object_id == 'banana':
        _validate_banana(scene['banana'])
    else:
        cube = scene['cube']
        cube['dynamic'] = True
        hold = cube.setdefault('hold_force_n', 4.)
        if not isinstance(hold, (float, int)) or isinstance(hold, bool) or not 0 < hold <= 15:
            raise ValueError('cube.hold_force_n must be in (0, 15]')
        width, depth, height = scene['platform']['size']
        if min(width, depth) <= cube['edge'] or height <= 0:
            raise ValueError('platform must be wider and deeper than the cube, with positive height')
    cameras = scene.setdefault('cameras', [])
    if not isinstance(cameras, list):
        raise ValueError('cameras must be a list')
    for number, camera in enumerate(cameras, 1):
        if not isinstance(camera, dict) or not isinstance(camera.get('parent'), str) or not camera['parent']:
            raise ValueError(f'camera {number} needs a parent (world or a robot link)')
        pose = camera.get('pose')
        if (not isinstance(pose, list) or len(pose) != 6
                or not all(isinstance(v, (float, int)) and math.isfinite(v) for v in pose)):
            raise ValueError(f'camera {number} pose must contain six finite numbers')
        near = camera.get('near', 0.05)
        if not isinstance(near, (float, int)) or not 0 < near < 10:
            raise ValueError(f'camera {number} near must be between 0 and 10 m')
    return scene


def _validate_banana(banana):
    if not math.isfinite(banana['bend']):
        raise ValueError('banana.bend must be finite')
    segments = banana['segments']
    if not isinstance(segments, int) or not 5 <= segments <= 100:
        raise ValueError('banana.segments must be an integer from 5 to 100')
    if not isinstance(banana.get('dynamic', False), bool):
        raise ValueError('banana.dynamic must be true or false')
    if not banana.get('dynamic'):
        return
    for key, default in [('mass_kg', .14), ('friction', .85),
                         ('damage_force_n', 8.), ('damage_time_s', .18)]:
        value = banana.setdefault(key, default)
        if (not isinstance(value, (float, int)) or isinstance(value, bool)
                or not math.isfinite(value) or value <= 0):
            raise ValueError(f'banana.{key} must be positive and finite')
    hold = banana.setdefault('hold_force_n', min(4., banana['damage_force_n'] / 2))
    if (not isinstance(hold, (int, float)) or isinstance(hold, bool)
            or not 0 < hold <= 15 or hold >= banana['damage_force_n']):
        raise ValueError('banana.hold_force_n must be in (0, 15] and below damage_force_n')


def banana_sections(scene):
    banana = scene['banana']
    for i in range(banana['segments']):
        u = i / (banana['segments'] - 1)
        t = 2 * u - 1
        radius = banana['radius'] * (0.25 + 0.75 * math.sqrt(max(0, math.sin(math.pi*u))))
        yield (banana['half_length'] * t, banana['bend'] * (1 - t*t), 0.0), radius


def _floor_z(table):
    return table['center'][2] + table['size'][2] / 2 - table['height']


def _legs(name, center, size, floor, width, inset):
    underside = center[2] - size[2] / 2
    for x in (-1, 1):
        for y in (-1, 1):
            yield name, 'box', [width, width, underside - floor], [
                center[0] + x * (size[0]/2 - inset),
                center[1] + y * (size[1]/2 - inset),
                (floor + underside) / 2,
            ]


def collision_shapes(scene):
    """(object id, primitive kind, dimensions, world position) tuples."""
    table = scene['table']
    yield 'table', 'box', table['size'], table['center']
    floor = _floor_z(table)
    yield 'floor', 'box', [10.0, 10.0, 0.1], [0.0, 0.0, floor - 0.05]
    yield from _legs('table', table['center'], table['size'], floor, 0.045, 0.05)
    if 'stand' in scene:
        size = scene['stand']['size']
        center = [0.0, 0.0, -size[2] / 2]
        yield 'stand', 'box', size, center
        width = min(0.035, min(size[:2]) / 4)
        yield from _legs('stand', center, size, floor, width, width)
    if 'platform' in scene:
        yield 'platform', 'box', scene['platform']['size'], scene['platform']['center']
    if 'banana' in scene and not textured_banana(scene):
        for center, radius in banana_sections(scene):
            yield 'banana', 'sphere', [radius], [
                a + b for a, b in zip(scene['banana']['position'], center)]


def approach_target(scene):
    if 'cube' in scene:
        x, y, z = scene['cube']['position']
        return [x, y, z + scene['cube']['edge'] / 2 + scene['approach']['clearance']]
    banana = scene['banana']['position']
    if textured_banana(scene):
        highest = max(vertex[2] for _, mesh, _ in banana_local_shapes(scene)
                      for vertex in collision_mesh_data(*mesh)[0])
    else:
        highest = max(center[2] + radius for center, radius in banana_sections(scene))
    return [banana[0], banana[1] + scene['banana']['bend'],
            banana[2] + highest + scene['approach']['clearance']]


def banana_local_shapes(scene, crushed=False):
    if textured_banana(scene):
        scale = CRUSHED_SCALE if crushed else (1., 1., 1.)
        if not BANANA_HULLS:
            raise FileNotFoundError('Missing packaged banana collision meshes')
        for path in BANANA_HULLS:
            yield 'mesh', (path, scale), [0., 0., 0.]
        return
    for center, radius in banana_sections(scene):
        if crushed:
            yield 'box', [2 * radius * scale for scale in CRUSHED_SCALE], [
                value * scale for value, scale in zip(center, CRUSHED_SCALE)]
        else:
            yield 'sphere', [radius], list(center)


def object_local_shapes(scene, crushed=False):
    if scene_object(scene) == 'cube':
        yield 'box', [scene['cube']['edge']] * 3, [0., 0., 0.]
    else:
        yield from banana_local_shapes(scene, crushed)


def _friction(collision, coefficient):
    parent = collision
    for tag in ('surface', 'friction', 'ode'):
        child = parent.find(tag)
        parent = child if child is not None else _element(parent, tag)
    for tag in ('mu', 'mu2'):
        child = parent.find(tag)
        if child is None:
            child = _element(parent, tag)
        child.text = str(coefficient)


def write_gripper_sdf(urdf, destination):
    """Convert the spawn model and apply friction to the pad collisions."""
    converted = subprocess.run(['gz', 'sdf', '-p', str(urdf)], check=True,
                               capture_output=True, text=True)
    sdf = ET.fromstring(converted.stdout)
    for side in ('left', 'right'):
        jaw = sdf.find(f".//link[@name='gripper_{side}_jaw']")
        pads = [collision for collision in jaw.findall('collision')
                if 'pad_' in collision.get('name', '')] if jaw is not None else []
        if not pads:
            raise ValueError(f'Gazebo conversion omitted {side} gripper pad collisions')
        for collision in pads:
            _friction(collision, 1.2)
    ET.ElementTree(sdf).write(destination, encoding='unicode', xml_declaration=True)
    return destination


def banana_model(scene, *, crushed=False):
    """Fruit with model-local collision geometry and visuals."""
    banana = scene['banana']
    name = BANANA_MODELS[int(crushed)]
    model = ET.Element('model', name=name)
    dynamic = banana.get('dynamic', False)
    _element(model, 'static', 'false' if dynamic else 'true')
    link = _element(model, 'link', name='body')
    _element(link, 'enable_wind', 'false')
    inertial = _element(link, 'inertial')
    _element(inertial, 'pose', f"0 {banana['bend'] * (0.4 if crushed else 0.65)} 0 0 0 0")
    mass = banana.get('mass_kg', .14)
    _element(inertial, 'mass', mass)
    inertia = _element(inertial, 'inertia')
    width = abs(banana['bend']) + 2 * banana['radius']
    dimensions = [2 * banana['half_length'], width, 2 * banana['radius']]
    if crushed:
        dimensions = [value * scale for value, scale in zip(dimensions, CRUSHED_SCALE)]
    x, y, z = dimensions
    for axis, a, b in [('ixx', y, z), ('iyy', x, z), ('izz', x, y)]:
        _element(inertia, axis, mass * (a*a + b*b) / 12)
    textured = textured_banana(scene)
    for index, (kind, dimensions, position) in enumerate(banana_local_shapes(scene, crushed)):
        shape_name = f'fruit_{index}'
        collision = _element(link, 'collision', name=shape_name)
        if textured:
            roles = [collision]
        else:
            visual = _element(link, 'visual', name=shape_name)
            _element(_element(visual, 'material'), 'diffuse', '0.98 0.78 0.05 1')
            roles = [collision, visual]
        for shape in roles:
            _element(shape, 'pose', ' '.join(map(str, [*position, 0, 0, 0])))
            geometry = _element(_element(shape, 'geometry'), kind)
            if kind == 'mesh':
                path, scale = dimensions
                _element(geometry, 'uri', path.as_uri())
                _element(geometry, 'scale', ' '.join(map(str, scale)))
            else:
                _element(geometry, 'radius' if kind == 'sphere' else 'size',
                         dimensions[0] if kind == 'sphere' else ' '.join(map(str, dimensions)))
        if dynamic:
            _friction(collision, banana['friction'])
            _add_contact_sensor(link, name, index, shape_name)
    if textured:
        _add_textured_banana(link, [0, 0, 0], crushed=crushed)
    if not dynamic:
        return model
    _add_pose_publisher(model, name)
    return model


def _add_contact_sensor(link, name, index, shape_name):
    sensor = _element(link, 'sensor', name=f'contact_{index}', type='contact')
    topic = banana_contact_topic(name, index)
    _element(sensor, 'topic', topic)
    _element(sensor, 'always_on', 'true')
    contact = _element(sensor, 'contact')
    _element(contact, 'collision', shape_name)
    # Gazebo Sim's Contact system reads the contact-specific topic.
    _element(contact, 'topic', topic)


def _add_pose_publisher(model, name):
    publisher = _element(model, 'plugin', filename='gz-sim-pose-publisher-system',
                         name='gz::sim::systems::PosePublisher')
    for component in ('link', 'visual', 'collision', 'sensor', 'nested_model'):
        _element(publisher, f'publish_{component}_pose', 'false')
    _element(publisher, 'publish_model_pose', 'true')
    _element(publisher, 'topic', f'/model/{name}/pose')
    _element(publisher, 'update_frequency', 30)


def cube_model(scene):
    cube = scene['cube']
    edge = cube['edge']
    model = ET.Element('model', name='cube')
    _element(model, 'static', 'false')
    link = _element(model, 'link', name='body')
    inertia = _element(link, 'inertial')
    _element(inertia, 'mass', cube['mass_kg'])
    tensor = _element(inertia, 'inertia')
    for axis in ('ixx', 'iyy', 'izz'):
        _element(tensor, axis, cube['mass_kg'] * edge**2 / 6)

    def box(role, name, position, size, color=None):
        shape = _element(link, role, name=name)
        _element(shape, 'pose', ' '.join(map(str, [*position, 0, 0, 0])))
        _element(_element(_element(shape, 'geometry'), 'box'), 'size', ' '.join(map(str, size)))
        if color:
            material = _element(shape, 'material')
            _element(material, 'ambient', color)
            _element(material, 'diffuse', color)
        return shape

    _friction(box('collision', 'body', [0.] * 3, [edge] * 3), cube['friction'])
    box('visual', 'black_body', [0.] * 3, [edge] * 3, '0.025 0.025 0.025 1')
    colors = (('0.78 0.025 0.035 1', '1 0.29 0.025 1'),
              ('0.02 0.24 0.85 1', '0.02 0.62 0.18 1'),
              ('0.95 0.96 0.94 1', '0.97 0.8 0.02 1'))
    for axis, opposite_faces in enumerate(colors):
        across = [i for i in range(3) if i != axis]
        for side, color in zip((-1, 1), opposite_faces):
            for row in (-1, 0, 1):
                for column in (-1, 0, 1):
                    pos = [0.] * 3
                    size = [edge * .295] * 3
                    pos[axis], size[axis] = side * edge * .501, edge * .004
                    pos[across[0]], pos[across[1]] = row * edge / 3, column * edge / 3
                    box('visual', f'tile_{axis}_{side}_{row}_{column}', pos, size, color)
    _add_contact_sensor(link, 'cube', 0, 'body')
    _add_pose_publisher(model, 'cube')
    return model


def _element(parent, tag, text=None, **attributes):
    child = ET.SubElement(parent, tag, attributes)
    if text is not None:
        child.text = str(text)
    return child


def write_world(scene, destination, *, camera=True):
    """Build the SDF world with local assets from arm_gazebo."""
    destination = Path(destination)
    sdf = ET.Element('sdf', version='1.9')
    world = _element(sdf, 'world', name='tabletop')
    _add_gui(world)
    physics = _element(world, 'physics', name='physics', type='ignored')
    _element(physics, 'max_step_size', 0.001)
    _element(physics, 'real_time_factor', 1.0)
    _element(world, 'gravity', '0 0 -9.81')
    for filename, name in [
        ('gz-sim-physics-system', 'Physics'),
        ('gz-sim-user-commands-system', 'UserCommands'),
        ('gz-sim-scene-broadcaster-system', 'SceneBroadcaster'),
    ]:
        _element(world, 'plugin', filename=filename, name=f'gz::sim::systems::{name}')
    object_id = scene_object(scene)
    dynamic_object = scene[object_id].get('dynamic', False)
    if dynamic_object:
        _element(world, 'plugin', filename='gz-sim-contact-system', name='gz::sim::systems::Contact')
    light = _element(world, 'light', name='sun', type='directional')
    _element(light, 'pose', '0 0 4 0 0 0')
    _element(light, 'diffuse', '0.9 0.9 0.9 1')
    _element(light, 'direction', '-0.5 0.2 -1')
    _element(light, 'cast_shadows', 'true')
    links = {}
    colors = {'table': '0.46 0.29 0.14 1', 'floor': '0.55 0.58 0.62 1',
              'stand': '0.20 0.31 0.36 1',
              'banana': '0.98 0.78 0.05 1', 'platform': '0.17 0.63 0.66 1'}
    for i, (name, kind, dimensions, position) in enumerate(collision_shapes(scene)):
        if name == object_id and dynamic_object:
            continue
        if name not in links:
            model = _element(world, 'model', name=name)
            _element(model, 'static', 'true')
            links[name] = _element(model, 'link', name='body')
        link = links[name]
        for role in ['collision', 'visual']:
            shape = _element(link, role, name=f'{role}_{i}')
            _element(shape, 'pose', ' '.join(map(str, [*position, 0, 0, 0])))
            geometry = _element(shape, 'geometry')
            primitive = _element(geometry, kind)
            _element(primitive, 'radius' if kind == 'sphere' else 'size',
                     dimensions[0] if kind == 'sphere' else ' '.join(map(str, dimensions)))
            if role == 'collision' and dynamic_object and (i == 0 or name == 'platform'):
                _friction(shape, 0.45)
            if role == 'visual':
                material = _element(shape, 'material')
                _element(material, 'ambient', colors[name])
                _element(material, 'diffuse', colors[name])
    if camera and scene.get('cameras'):
        plugin = _element(world, 'plugin', filename='gz-sim-sensors-system',
                          name='gz::sim::systems::Sensors')
        _element(plugin, 'render_engine', 'ogre2')
        # The table body is static at the world origin.
        for number, spec in enumerate(scene['cameras'], 1):
            if spec['parent'] == 'world':
                _add_camera(links['table'], number, spec)
    if dynamic_object or textured_banana(scene):
        model = cube_model(scene) if object_id == 'cube' else banana_model(scene)
        _element(model, 'pose', ' '.join(map(str, [*scene[object_id]['position'], 0, 0, 0])))
        world.append(model)
    else:
        _add_banana_segments(links['banana'], scene, colors['banana'])
    ET.indent(sdf)
    ET.ElementTree(sdf).write(destination, encoding='unicode', xml_declaration=True)
    return destination


def _add_textured_banana(link, position, *, crushed=False):
    visual = _element(link, 'visual', name='banana_skin')
    _element(visual, 'pose', ' '.join(map(str, [*position, 0, 0, 0])))
    mesh = _element(_element(visual, 'geometry'), 'mesh')
    _element(mesh, 'uri', (BANANA_ASSETS / 'banana.obj').as_uri())
    if crushed:
        _element(mesh, 'scale', ' '.join(map(str, CRUSHED_SCALE)))
    material = _element(visual, 'material')
    _element(material, 'diffuse', '1 1 1 1')
    metal = _element(_element(material, 'pbr'), 'metal')
    _element(metal, 'albedo_map', BANANA_ASSETS / 'banana_skin.png')
    _element(metal, 'metalness', 0)
    _element(metal, 'roughness', 0.61)


def _add_banana_segments(link, scene, color):
    # Keep visuals aligned to the collisions for custom banana dimensions.
    sections = list(banana_sections(scene))
    for i, ((start, r1), (end, r2)) in enumerate(zip(sections, sections[1:])):
        visual = _element(link, 'visual', name=f'banana_segment_{i}')
        center = [origin + (a+b)/2 for origin, a, b in zip(
            scene['banana']['position'], start, end)]
        yaw = math.atan2(end[1]-start[1], end[0]-start[0])
        _element(visual, 'pose', ' '.join(map(str, [*center, 0, math.pi/2, yaw])))
        cylinder = _element(_element(visual, 'geometry'), 'cylinder')
        _element(cylinder, 'radius', min(r1, r2))
        _element(cylinder, 'length', math.dist(start, end))
        material = _element(visual, 'material')
        _element(material, 'ambient', color)
        _element(material, 'diffuse', color)


def add_robot_cameras(description, cameras):
    robot = ET.fromstring(description)
    links = {link.get('name') for link in robot.findall('link')}
    for number, spec in enumerate(cameras, 1):
        parent = spec['parent']
        if parent != 'world':
            if parent not in links:
                raise ValueError(f'camera {number} references unknown robot link {parent!r}')
            _add_camera(_element(robot, 'gazebo', reference=parent), number, spec)
    return ET.tostring(robot, encoding='unicode')


def _add_camera(parent, number, spec):
    sensor = _element(parent, 'sensor', name=f'camera_{number}', type='camera')
    _element(sensor, 'pose', ' '.join(map(str, spec['pose'])))
    _element(sensor, 'topic', f'/camera_{number}/image_raw')
    _element(sensor, 'always_on', 'true')
    _element(sensor, 'update_rate', 15)
    camera = _element(sensor, 'camera')
    _element(camera, 'horizontal_fov', 1.05)
    image = _element(camera, 'image')
    _element(image, 'width', 640)
    _element(image, 'height', 480)
    _element(image, 'format', 'R8G8B8')
    clip = _element(camera, 'clip')
    _element(clip, 'near', spec.get('near', 0.05))
    _element(clip, 'far', 10)


def _add_gui(world):
    gui = _element(world, 'gui', fullscreen='false')
    view = _element(gui, 'plugin', filename='MinimalScene', name='3D View')
    settings = _element(view, 'gz-gui')
    _element(settings, 'property', 'docked', type='string', key='state')
    _element(view, 'engine', 'ogre2')
    _element(view, 'scene', 'scene')
    _element(view, 'ambient_light', '0.5 0.5 0.5')
    _element(view, 'background_color', '0.8 0.8 0.8')
    _element(view, 'camera_pose', '1.1 -1.3 0.85 0 0.4 2.18')
    for filename in ['GzSceneManager', 'InteractiveViewControl', 'CameraTracking']:
        plugin = _element(gui, 'plugin', filename=filename, name=filename)
        settings = _element(plugin, 'gz-gui')
        for key, value, kind in [('state', 'floating', 'string'),
                                  ('showTitleBar', 'false', 'bool'),
                                  ('width', '5', 'double'), ('height', '5', 'double')]:
            _element(settings, 'property', value, type=kind, key=key)
    control = _element(gui, 'plugin', filename='WorldControl', name='World control')
    settings = _element(control, 'gz-gui')
    _element(settings, 'property', 'floating', type='string', key='state')
    _element(settings, 'property', 'false', type='bool', key='showTitleBar')
    _element(settings, 'property', '72', type='double', key='height')
    anchors = _element(settings, 'anchors', target='3D View')
    _element(anchors, 'line', own='left', target='left')
    _element(anchors, 'line', own='bottom', target='bottom')
    for key in ['play_pause', 'step', 'use_event']:
        _element(control, key, 'true')
    _element(control, 'start_paused', 'false')
