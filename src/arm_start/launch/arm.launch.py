"""Bring up the arm.

  ros2 launch arm_start arm.launch.py                       # joint simulator + web panel + RViz
  ros2 launch arm_start arm.launch.py use_hardware:=true    # real arm through NanoBee
  ros2 launch arm_start arm.launch.py simulator:=gazebo     # Gazebo table + banana
  ros2 launch arm_start arm.launch.py camera:=false         # without any camera
  ros2 launch arm_start arm.launch.py camera2:=false        # without the phone camera (Telescope)
  ros2 launch arm_start arm.launch.py camera_width:=640 camera_height:=480  # native Linux host

Web page (state, cameras, jog, go-to, homing, gamepad) at http://localhost:8080 (web_port:=...).
With use_hardware:=true it also edits NanoBee/NanoBeeDriver/config.yaml (board_config:=...) and
sends it to the board. The joint limits (joints.jointN.min_deg/max_deg) of that file are the URDF
joint limits in every mode (web page, MoveIt, simulators); changes take effect on relaunch.
A gamepad controls the simple simulator and hardware (browser -> /joy -> joy_teleop -> /jog).
Gazebo supports previewed plans, joint jogging and STOP.
MoveIt executes plans through /arm_controller/follow_joint_trajectory, served by the simulator
or, with use_hardware:=true, by the NanoBee bridge (planned at 0.1 speed scaling, 0.3 in sim).
"""

import os
import shlex
import uuid
from pathlib import Path

import xacro
import yaml

import launch.logging
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, GroupAction,
                            IncludeLaunchDescription, LogInfo, OpaqueFunction,
                            RegisterEventHandler, SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (LaunchConfiguration, PathJoinSubstitution,
                                  PythonExpression, TextSubstitution)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackagePrefix, FindPackageShare
from moveit_configs_utils import MoveItConfigsBuilder


def _board_config_path(configured):
    """NanoBee config.yaml edited on the web page; default: the workspace's NanoBee/ copy."""
    if configured:
        return os.path.abspath(os.path.expanduser(configured))
    # <workspace>/install/arm_start/share/arm_start -> <workspace>
    workspace = Path(get_package_share_directory('arm_start')).resolve().parents[3]
    path = workspace / 'NanoBee' / 'NanoBeeDriver' / 'config.yaml'
    return str(path) if path.is_file() else ''


def _joint_limit_mappings(board_config):
    """xacro args jointN_min_deg/max_deg from config.yaml, so the URDF (web page, MoveIt,
    simulators, bridge) uses the board's soft limits. Empty if there is no usable file."""
    from arm_nanobee_bridge.nanobee_protocol import ProtocolError, config_joint_limits
    log = launch.logging.get_logger('arm.launch')
    if not board_config:
        log.warning('No NanoBee config.yaml found; joint limits from the URDF defaults.')
        return {}
    try:
        limits = config_joint_limits(Path(board_config).read_text(encoding='utf-8'))
    except (OSError, UnicodeDecodeError, ProtocolError) as exc:
        log.warning(f'{board_config}: {exc}; joint limits from the URDF defaults.')
        return {}
    log.info('Joint limits from ' + board_config + ': ' + ', '.join(
        f'joint{j + 1} [{lo:g}, {hi:g}]' for j, (lo, hi) in enumerate(limits)) + ' deg')
    return {f'joint{j + 1}_{key}_deg': str(value)
            for j, pair in enumerate(limits) for key, value in zip(('min', 'max'), pair)}


def _on_gazebo_panel_exit(event, context):
    if event.returncode == 0 or context.is_shutdown:
        return []
    port = LaunchConfiguration('web_port').perform(context)
    return [EmitEvent(event=Shutdown(
        reason=f'Gazebo web panel failed on port {port}. If the port is in use, '
               'stop the previous launch or set web_port to a free port.'))]


def _launch(context):
    use_hardware = LaunchConfiguration('use_hardware')
    gazebo = LaunchConfiguration('simulator').perform(context) == 'gazebo'
    cameras_enabled = IfCondition(LaunchConfiguration('camera')).evaluate(context)
    if gazebo and use_hardware.perform(context) == 'true':
        raise ValueError('simulator:=gazebo cannot be combined with use_hardware:=true')
    use_rviz = LaunchConfiguration('rviz')
    web_port = LaunchConfiguration('web_port')
    tcp_storage_path = LaunchConfiguration('tcp_storage_path')
    gamepad_storage_path = LaunchConfiguration('gamepad_storage_path')
    board_config = _board_config_path(LaunchConfiguration('board_config').perform(context))
    recordings_dir = LaunchConfiguration('recordings_dir').perform(context)
    if not recordings_dir:
        recordings_dir = str(
            Path(get_package_share_directory('arm_start')).resolve().parents[3] / 'Recordings')
    recordings_dir = os.path.abspath(os.path.expanduser(recordings_dir))
    model = LaunchConfiguration('model')
    controller_ns = '/arm_gazebo' if gazebo else PythonExpression([
        "'/nanobee_bridge' if '", use_hardware, "' == 'true' else '/arm_sim'"])
    simulation = PythonExpression([
        "'false' if '", use_hardware, "' == 'true' else 'true'"])
    # Planned motion runs slower on the real arm until it has been validated there.
    plan_scaling = PythonExpression([
        "'0.1' if '", use_hardware, "' == 'true' else '0.3'"])

    xacro_file = PathJoinSubstitution(
        [FindPackageShare('arm_description'), 'urdf', model])
    bridge_config = PathJoinSubstitution(
        [FindPackageShare('arm_start'), 'config', 'nanobee_bridge.yaml'])
    rviz_config = PathJoinSubstitution(
        [FindPackageShare('arm_description'), 'rviz', 'arm.rviz'])
    camera_count = 0
    camera_actions = []
    config = LaunchConfiguration('usb_cameras_config').perform(context)
    default_cameras = cameras_enabled and not gazebo and not config
    mappings = _joint_limit_mappings(board_config)
    gazebo_actions = []
    web_scene = {}
    description_remappings = []
    if gazebo:
        from arm_gazebo.scene import add_robot_cameras, approach_target, load_scene
        gazebo_share = get_package_share_directory('arm_gazebo')
        preset = LaunchConfiguration('scene', default='banana').perform(context)
        presets = {'banana': 'scene.yaml', 'rubik': 'scene_rubik.yaml'}
        scene_path = (LaunchConfiguration('scene_config').perform(context) or
                      os.path.join(gazebo_share, 'config', presets[preset]))
        scene = load_scene(scene_path)
        target = approach_target(scene)
        cameras = scene['cameras'] if cameras_enabled else []
        camera_count = len(cameras)
        # The embedded controller manager reads the URDF independently from Gazebo's spawn file.
        # Give it this run's publisher so retained messages from other launches cannot reach it.
        description_topic = f'/arm_gazebo/robot_description_{uuid.uuid4().hex}'
        description_remappings = [('robot_description', description_topic)]
        mappings.update({
            'gazebo': 'true',
            'gazebo_flat_guides': str(scene.get('gripper_flat_guides', False)).lower(),
            'gazebo_flat_pads': str(scene.get('gripper_flat_pads', False)).lower(),
            'gazebo_controllers': os.path.join(gazebo_share, 'config', 'controllers.yaml'),
            'gazebo_robot_description_topic': description_topic,
        })
        description = xacro.process_file(xacro_file.perform(context), mappings=mappings).toxml()
        description = add_robot_cameras(description, cameras)
        robot_description = ParameterValue(description, value_type=str)
        domain = LaunchConfiguration('gazebo_ros_domain_id')
        gazebo_actions.extend([
            SetEnvironmentVariable('ROS_DOMAIN_ID', domain),
            LogInfo(msg=['Gazebo ROS domain: ', domain]),
        ])
        gazebo_actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                gazebo_share, 'launch', 'simulation.launch.py')),
            launch_arguments={'scene_config': scene_path,
                              'robot_description': description,
                              'robot_description_topic': description_topic,
                              'camera': LaunchConfiguration('camera'),
                              'gazebo_gui': LaunchConfiguration('gazebo_gui')}.items()))
        web_scene = {
            'direct_motion_available': False,
            'jog_available': True,
            'max_jog_speed': 120.0,
            'require_scene_ready': True,
            'demo_target_mm': [float(v * 1000) for v in target],
        }
    else:
        description = xacro.process_file(xacro_file.perform(context), mappings=mappings).toxml()
        robot_description = ParameterValue(description, value_type=str)
    if cameras_enabled and not gazebo and config:
        with open(config, encoding='utf-8') as stream:
            devices = yaml.safe_load(stream)
        if not isinstance(devices, list):
            raise ValueError('USB camera configuration must be a list')
        for number, spec in enumerate(devices, 1):
            camera_actions.extend(_usb_camera(number, spec))
        camera_count = len(devices)
    moveit_config = (
        MoveItConfigsBuilder('printed_arm_concept', package_name='arm_moveit_config')
        .robot_description(file_path=os.path.join(
            get_package_share_directory('arm_description'), 'urdf',
            'arm_concept.urdf.xacro'))
        .robot_description_semantic(
            file_path='config/arm.srdf.xacro',
            mappings={'gazebo': TextSubstitution(text=str(gazebo).lower()),
                      'robot_name': PythonExpression([
                "'printed_arm_concept' if '", model,
                "'.startswith('arm_concept') else 'printed_arm'"])})
        .planning_pipelines(pipelines=['ompl'])
        .trajectory_execution(file_path='config/moveit_controllers.yaml')
        .to_moveit_configs()
    )
    # Keep one URDF source for TF, MoveIt, and the web panel.
    moveit_config.robot_description = {'robot_description': robot_description}

    # Hardware: first make sure /dev/ttyUSB0 exists (WSL: auto "usbipd attach"), then start the bridge.
    attach_board = ExecuteProcess(
        cmd=[PathJoinSubstitution(
            [FindPackagePrefix('arm_start'), 'lib', 'arm_start', 'attach_board.sh'])],
        name='attach_board',
        output='screen',
    )
    bridge = Node(
        package='arm_nanobee_bridge',
        executable='nanobee_bridge',
        name='nanobee_bridge',
        parameters=[bridge_config, {'robot_description': robot_description,
                                    'config_path': board_config}],
        output='screen',
    )
    hardware = GroupAction(
        condition=IfCondition(use_hardware),
        actions=[
            attach_board,
            RegisterEventHandler(OnProcessExit(target_action=attach_board, on_exit=[bridge])),
        ],
    )

    # Camera: the node runs attach_camera.sh whenever the device is missing (start, replug, WSL
    # restart): it loads the driver and attaches the USB camera to WSL, then the node opens it.
    camera_node = Node(
        package='arm_camera',
        executable='camera_node',
        name='camera',
        parameters=[{'device': LaunchConfiguration('camera_device'),
                     'setup_command': ParameterValue([
                         PathJoinSubstitution([FindPackagePrefix('arm_start'), 'lib', 'arm_start',
                                               'attach_camera.sh']),
                         ' ', LaunchConfiguration('camera_device'),
                         ' ', LaunchConfiguration('camera_usb_id')], value_type=str),
                     'width': ParameterValue(LaunchConfiguration('camera_width'), value_type=int),
                     'height': ParameterValue(LaunchConfiguration('camera_height'), value_type=int),
                     'exposure': ParameterValue(
                         LaunchConfiguration('camera_exposure'), value_type=int)}],
        output='screen',
    )
    camera = GroupAction(
        condition=IfCondition(LaunchConfiguration('camera')),
        actions=[camera_node],
    )

    # Second camera: phone through Telescope. WSL can't open Windows webcams, so the bridge runs on
    # Windows (WSL interop) and serves the camera as MJPEG; camera2 reads it and retries until it's up.
    use_camera2 = PythonExpression([
        "'", LaunchConfiguration('camera'), "' == 'true' and '",
        LaunchConfiguration('camera2'), "' == 'true'"])
    camera2_bridge = ExecuteProcess(
        cmd=['bash', '-c',
             'command -v py.exe >/dev/null || { echo "py.exe not found: needs WSL with Windows '
             'Python (or camera2_bridge:=false and start the bridge yourself)"; exit 1; }; '
             'exec py.exe "$(wslpath -w "$(realpath "$0")")" --camera "$1"',
             PathJoinSubstitution(
                 [FindPackageShare('arm_camera'), 'windows', 'windows_camera_bridge.py']),
             LaunchConfiguration('camera2_name')],
        name='camera2_bridge',
        output='screen',
        condition=IfCondition(PythonExpression([
            use_camera2, " and '", LaunchConfiguration('camera2_bridge'), "' == 'true'"])),
    )
    camera2_node = Node(
        package='arm_camera',
        executable='camera_node',
        name='camera2',
        parameters=[{'device': LaunchConfiguration('camera2_device'),
                     'frame_id': 'camera2_link'}],
        remappings=[('camera/image_raw', 'camera2/image_raw'),
                    ('camera/image_raw/compressed', 'camera2/image_raw/compressed')],
        condition=IfCondition(use_camera2),
        output='screen',
    )

    if default_cameras:
        camera_actions.extend([camera, camera2_bridge, camera2_node])

    return [
        *gazebo_actions,
        Node(
            package='moveit_ros_move_group',
            executable='move_group',
            name='move_group',
            parameters=[moveit_config.to_dict(), {
                # All backends serve /arm_controller/follow_joint_trajectory.
                'allow_trajectory_execution': True,
                'use_sim_time': gazebo,
            }],
            output='screen',
        ),

        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            remappings=description_remappings,
            parameters=[{'robot_description': robot_description, 'use_sim_time': gazebo}],
        ),
        Node(
            package='arm_sim',
            executable='joint_simulator',
            name='arm_sim',
            parameters=[{'robot_description': robot_description}],
            condition=IfCondition(PythonExpression([
                "'", use_hardware, "' != 'true' and ", str(not gazebo)])),
        ),
        Node(
            package='arm_web',
            executable='web_viewer',
            name='web_viewer',
            on_exit=_on_gazebo_panel_exit if gazebo else None,
            parameters=[{
                'port': ParameterValue(web_port, value_type=int),
                'bridge_ns': controller_ns,
                'simulation': ParameterValue(simulation, value_type=bool),
                'camera_count': -1 if default_cameras else camera_count,
                'tcp_storage_path': tcp_storage_path,
                'gamepad_storage_path': gamepad_storage_path,
                'board_config_path': board_config,
                'recordings_dir': recordings_dir,
                'robot_description': robot_description,
                'max_velocity_scaling': ParameterValue(plan_scaling, value_type=float),
                'max_acceleration_scaling': ParameterValue(plan_scaling, value_type=float),
                'use_sim_time': gazebo,
                **web_scene,
            }],
            output='screen',
        ),
        Node(
            package='arm_teleop',
            executable='joy_teleop',
            name='joy_teleop',
            parameters=[{'stop_service': [controller_ns, '/stop']}],
            condition=IfCondition(str(not gazebo).lower()),
            output='screen',
        ),
        hardware,
        *camera_actions,
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', rviz_config],
            parameters=[moveit_config.robot_description,
                        moveit_config.robot_description_semantic,
                        {'use_sim_time': gazebo}],
            condition=IfCondition(use_rviz),
        ),
    ]


def _usb_camera(number, spec):
    device = spec.get('device') if isinstance(spec, dict) else None
    if not isinstance(device, str) or not device.startswith('/dev/'):
        raise ValueError(f'camera {number} needs a device path under /dev/')
    parameters = {'device': device}
    for key in ('width', 'height', 'fps', 'fourcc', 'exposure'):
        if key in spec:
            parameters[key] = spec[key]
    if 'fps' in parameters:
        parameters['fps'] = float(parameters['fps'])
    parameters['frame_id'] = f'camera_{number}_optical_frame'
    if spec.get('usb_id'):
        script = PathJoinSubstitution(
            [FindPackagePrefix('arm_start'), 'lib', 'arm_start', 'attach_camera.sh'])
        parameters['setup_command'] = ParameterValue(
            [script, ' ', shlex.join([device, spec['usb_id']])], value_type=str)
    return [Node(package='arm_camera', executable='camera_node', name=f'camera_{number}',
                 parameters=[parameters],
                 remappings=[('camera/image_raw', f'/camera_{number}/image_raw'),
                             ('camera/image_raw/compressed', f'/camera_{number}/image_raw/compressed')],
                 output='screen')]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_hardware', default_value='false', choices=['true', 'false'],
                              description='Connect to the NanoBee board instead of simulation'),
        DeclareLaunchArgument('simulator', default_value='simple', choices=['simple', 'gazebo']),
        DeclareLaunchArgument('gazebo_gui', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('gazebo_ros_domain_id', default_value='42',
                              description='ROS domain used by the Gazebo session'),
        DeclareLaunchArgument('scene_config', default_value='',
                              description='Gazebo scene YAML overriding the named preset'),
        DeclareLaunchArgument('scene', default_value='banana', choices=['banana', 'rubik'],
                              description='Gazebo tabletop scene preset'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('model', default_value='arm_concept.urdf.xacro',
                              description='Xacro model from arm_description/urdf'),
        DeclareLaunchArgument('web_port', default_value='8080'),
        DeclareLaunchArgument('tcp_storage_path', default_value='~/.config/ros2_arm/tcps.json'),
        DeclareLaunchArgument('gamepad_storage_path',
                              default_value='~/.config/ros2_arm/gamepad/config.yaml',
                              description='Host YAML file for the web gamepad mapping'),
        DeclareLaunchArgument('board_config', default_value='',
                              description='NanoBee config.yaml edited on the web page and sent to '
                                          'the board, also the source of the URDF joint limits; '
                                          'empty = <workspace>/NanoBee/NanoBeeDriver/'
                                          'config.yaml'),
        DeclareLaunchArgument('recordings_dir', default_value='',
                              description='Episode storage; empty = workspace Recordings folder'),
        DeclareLaunchArgument('camera', default_value='true', choices=['true', 'false'],
                              description='Start the cameras; false disables both the USB camera '
                                          '(camera/image_raw[/compressed]) and camera2'),
        DeclareLaunchArgument('camera_device',
                              default_value='/dev/v4l/by-id/usb-045e_USB20_Camera-video-index0',
                              description='V4L2 device of the camera'),
        DeclareLaunchArgument('camera_usb_id', default_value='045e:00f4',
                              description='USB vid:pid attached to WSL with usbipd'),
        DeclareLaunchArgument('camera_width', default_value='320',
                              description='Camera width: 160, 320 or 640 '
                                          '(640x480 is unreliable over usbipd/WSL)'),
        DeclareLaunchArgument('camera_height', default_value='240',
                              description='Camera height: 120, 240 or 480'),
        DeclareLaunchArgument('camera_exposure', default_value='1000',
                              description='Camera exposure 0..6016 (lower = more fps, darker); '
                                          '-1 = auto (slow in dim light)'),
        DeclareLaunchArgument('camera2', default_value='true',
                              description='Start the phone camera (camera2/image_raw[/compressed])'),
        DeclareLaunchArgument('camera2_bridge', default_value='true',
                              description='Start windows_camera_bridge.py on Windows (WSL interop)'),
        DeclareLaunchArgument('camera2_name', default_value='Telescope',
                              description='Windows camera the bridge reads (name or its start)'),
        DeclareLaunchArgument('camera2_device',
                              default_value='http://{windows_host}:8081/stream.mjpg',
                              description='Stream URL of the phone camera (windows_camera_bridge.py); '
                                          '{windows_host} = Windows as seen from WSL'),
        DeclareLaunchArgument('usb_cameras_config', default_value='',
            description='YAML list of camera devices for the physical arm'),
        OpaqueFunction(function=_launch),
    ])
