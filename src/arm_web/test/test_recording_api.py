"""Real HTTP endpoints with a recorder and no robot connections."""

from http.client import HTTPConnection
from http.server import ThreadingHTTPServer
import json
from pathlib import Path
import threading
import time
from types import SimpleNamespace

import cv2
import numpy as np
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage, JointState

from arm_web.recording import EpisodeRecorder
from arm_web.web_viewer import CameraFrames, StateStore, WebViewer, make_handler


@pytest.fixture
def api(tmp_path):
    recorder = EpisodeRecorder(
        tmp_path / 'Recordings', ['joint1'],
        {'camera': 'camera/image_raw/compressed', 'camera2': 'camera2/image_raw/compressed'},
        lambda message: None)
    _, data = cv2.imencode('.jpg', np.zeros((64, 96, 3), dtype=np.uint8))
    recorder.update_camera('camera', CompressedImage(data=data.tobytes()))
    recorder.update_joints(JointState(name=['joint1'], position=[0.0]))
    requests = []
    node = SimpleNamespace(
        recorder=recorder, config=lambda: {'simulation': True}, robot_name='test_arm',
        store=StateStore(), numbered_cameras=False,
        cameras={'camera': CameraFrames(), 'camera2': CameraFrames()},
        gamepad_settings=SimpleNamespace(snapshot=lambda: {}),
        plan_snapshot=lambda: {'state': 'none'},
        jog=lambda body: (requests.append(body) or False, 'Controller is stopped'))
    server = ThreadingHTTPServer(('127.0.0.1', 0), make_handler(node, 'unused'))
    thread = threading.Thread(target=server.serve_forever)
    thread.start()

    def request(path, body=None):
        connection = HTTPConnection('127.0.0.1', server.server_port, timeout=5)
        try:
            connection.request(
                'GET' if body is None else 'POST', path,
                body=None if body is None else json.dumps(body),
                headers={} if body is None else {'Content-Type': 'application/json'})
            response = connection.getresponse()
            return response.status, json.loads(response.read())
        finally:
            connection.close()

    yield request, recorder, requests
    recorder.close()
    server.shutdown()
    server.server_close()
    thread.join()


def test_recording_api_persists_without_motion_commands(api):
    request, recorder, commands = api
    assert request('/state')[1]['recording']['ready']
    code, body = request('/api/recording/start', {'task': 'Reach the target'})
    assert code == 200 and body['ok']
    assert body['recording']['cameras'] == ['camera']
    assert request('/api/recording/start', {'task': 'Duplicate'})[0] == 400
    # A page refresh gets the authoritative running episode rather than starting another.
    assert request('/state')[1]['recording']['path'] == body['recording']['path']
    code, result = request('/api/recording/stop', {})
    assert code == 200 and result['ok']
    assert recorder.snapshot()['state'] == 'completed'
    assert Path(result['recording']['path'], 'metadata.json').is_file()
    metadata = json.loads(Path(result['recording']['path'], 'metadata.json').read_text())
    assert metadata['configuration']['robot_name'] == 'test_arm'
    assert commands == []


def test_refused_motion_command_is_not_labelled_successful(api):
    request, recorder, commands = api
    assert request('/api/recording/start', {'task': 'Test refused motion'})[0] == 200
    code, response = request('/api/jog', {'joint1': 10})
    assert code == 400 and response['ok'] is False
    assert request('/api/recording/stop', {})[0] == 200
    path = Path(recorder.snapshot()['path'])
    events = [json.loads(line) for line in (path / 'actions.jsonl').read_text().splitlines()]
    assert events[0]['kind'] == 'web_request'
    assert events[0]['body'] == {'joint1': 10}
    assert events[1]['kind'] == 'web_response'
    assert events[0]['request_id'] == events[1]['request_id']
    assert events[1]['ok'] is False
    assert commands == [{'joint1': 10}]


def test_bad_recording_request_and_no_episode(api):
    request, _, _ = api
    assert request('/api/recording/start', {})[0] == 400
    assert request('/api/recording/start', {'task': 42})[0] == 400
    assert request('/api/recording/stop', {})[0] == 400


def test_camera_and_joint_fanout_preserves_live_state(tmp_path):
    recorder = EpisodeRecorder(tmp_path, ['joint1'], {}, lambda _: None)
    node = SimpleNamespace(recorder=recorder, store=StateStore())
    frames = CameraFrames()
    msg = CompressedImage(data=b'jpeg bytes')
    WebViewer._record_camera(node, 'camera', frames, msg)
    assert frames.latest()[1] == b'jpeg bytes'
    WebViewer._record_joints(node, JointState(name=['joint1'], position=[0.25]))
    assert node.store.snapshot()['joints']['joint1']['position_rad'] == 0.25
    assert recorder.snapshot()['ready'] is True
    recorder.close()


@pytest.mark.parametrize(('count', 'camera'), [(-1, 'camera'), (3, 'camera_3')])
def test_real_ros_subscriptions_capture_observations_and_jog(tmp_path, count, camera):
    urdf = (Path(__file__).parents[2] / 'arm_description' / 'urdf' / 'arm_concept.urdf').read_text()
    parameters = {
        'robot_description': urdf, 'simulation': True, 'camera_count': count,
        'recordings_dir': str(tmp_path / 'Recordings'),
        'tcp_storage_path': str(tmp_path / 'tcps.json'),
        'gamepad_storage_path': str(tmp_path / 'gamepad.yaml')}
    args = ['--ros-args']
    for name, value in parameters.items():
        args.extend(['-p', f'{name}:={json.dumps(value)}'])
    # A separate DDS domain keeps this synthetic test away from any running robot.
    rclpy.init(args=args, domain_id=197)
    node, publisher, executor = None, None, None
    try:
        node = WebViewer()
        publisher = Node('recording_test_source', use_global_arguments=False)
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        executor.add_node(publisher)
        cam_pub = publisher.create_publisher(CompressedImage, f'{camera}/image_raw/compressed', 10)
        joints_pub = publisher.create_publisher(JointState, 'joint_states', 10)
        jog_pub = publisher.create_publisher(JointState, 'jog', 10)
        _, data = cv2.imencode('.jpg', np.zeros((64, 96, 3), dtype=np.uint8))
        image = CompressedImage(data=data.tobytes(), format='jpeg')
        joint_msg = JointState(name=list(node.joint_limits), position=[0.25] * len(node.joint_limits))
        end = time.monotonic() + 5
        while not node.recorder.snapshot()['ready'] and time.monotonic() < end:
            cam_pub.publish(image)
            joints_pub.publish(joint_msg)
            executor.spin_once(timeout_sec=0.02)
        assert node.recorder.snapshot()['ready']
        node.recorder.start('Synthetic ROS motion', node.config())
        end = time.monotonic() + 3
        while node.recorder.snapshot()['frames'] < 3 and time.monotonic() < end:
            cam_pub.publish(image)
            joints_pub.publish(joint_msg)
            jog_pub.publish(JointState(name=['joint1'], velocity=[0.1]))
            executor.spin_once(timeout_sec=0.02)
        status = node.recorder.stop()
        assert status['state'] == 'completed'
        path = Path(status['path'])
        actions = [json.loads(line) for line in (path / 'actions.jsonl').read_text().splitlines()]
        assert any(action.get('topic') == 'jog' and action['velocities_rad_s'] == [0.1]
                   for action in actions)
        assert node.store.snapshot()['joints']['joint1']['position_rad'] == 0.25
        assert status['cameras'] == [camera]
        assert node.cameras[camera].latest()[1] == image.data.tobytes()
    finally:
        if executor is not None:
            executor.shutdown()
        if publisher is not None:
            publisher.destroy_node()
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
