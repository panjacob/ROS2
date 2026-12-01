"""Exercise real JPEG/MJPEG codecs and recorder failures without hardware."""

import json
from pathlib import Path
import threading
import time

import cv2
import numpy as np
import pytest
from sensor_msgs.msg import CompressedImage, JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from arm_web import recording
from arm_web.recording import EpisodeRecorder, FPS, joint_data, trajectory_data


def camera(width=96, height=64):
    image = np.full((height, width, 3), (20, 70, 170), dtype=np.uint8)
    ok, encoded = cv2.imencode('.jpg', image)
    assert ok
    msg = CompressedImage(data=encoded.tobytes(), format='jpeg')
    msg.header.stamp.sec = 42
    msg.header.stamp.nanosec = 123
    return msg


def joints(position=0.25):
    msg = JointState(name=['joint2', 'joint1'], position=[position, -position],
                     velocity=[0.1, -0.1])
    msg.header.stamp.sec = 43
    return msg


def wait_for(recorder, predicate, timeout=3):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        status = recorder.snapshot()
        if predicate(status):
            return status
        time.sleep(0.01)
    pytest.fail(f'Recorder did not reach expected state: {recorder.snapshot()}')


def rows(path, stream):
    return [json.loads(line) for line in (path / f'{stream}.jsonl').read_text().splitlines()]


@pytest.fixture
def recorder(tmp_path):
    errors = []
    instance = EpisodeRecorder(
        tmp_path / 'Recordings', ['joint1', 'joint2'],
        {'camera': 'camera/image_raw/compressed', 'camera2': 'camera2/image_raw/compressed',
         'joints': 'joint_states', 'actions': ['jog', 'joint_command', 'joint_trajectory']},
        errors.append)
    instance.errors = errors
    instance.update_camera('camera', camera())
    instance.update_joints(joints())
    yield instance
    instance.close()


def test_native_video_round_trip_and_synchronized_data(recorder):
    recorder.update_camera('camera2', camera(32, 80))
    start = recorder.start('Move the tool to the target', {'simulation': True})
    assert start['cameras'] == ['camera', 'camera2']
    wait_for(recorder, lambda s: s['frames'] >= 2)
    recorder.update_joints(joints(0.5))
    recorder.action('topic_command', {'topic': 'jog', **joint_data(joints())})
    wait_for(recorder, lambda s: s['frames'] >= 4)
    status = recorder.stop()
    assert status['state'] == 'completed'
    path = Path(status['path'])
    assert path.parent == recorder.directory
    metadata = json.loads((path / 'metadata.json').read_text())
    samples = rows(path, 'samples')
    assert metadata['status'] == 'complete'
    assert metadata['task'] == 'Move the tool to the target'
    assert metadata['configuration']['simulation'] is True
    assert metadata['units']['positions_rad'] == 'rad'
    assert metadata['units']['velocities_rad_s'] == 'rad/s'
    assert metadata['counts']['samples'] == len(samples) == status['frames']
    assert [s['frame_index'] for s in samples] == list(range(len(samples)))
    assert all(a['time_s'] < b['time_s'] for a, b in zip(samples, samples[1:]))
    assert all(abs((b['time_s'] - a['time_s']) - 1 / FPS) < 0.04
               for a, b in zip(samples, samples[1:]))
    assert samples[-1]['joints']['names'] == ['joint2', 'joint1']
    assert samples[-1]['joints']['positions_rad'] == [0.5, -0.5]
    assert samples[-1]['joints']['source_stamp']['sec'] == 43
    assert samples[-1]['joint_age_s'] < recording.STALE_S
    assert len(rows(path, 'joints')) == 2
    action = rows(path, 'actions')[0]
    assert action['topic'] == 'jog'
    assert action['velocities_rad_s'] == [0.1, -0.1]
    assert action['time_s'] >= 0
    for name, size in [('camera', (96, 64)), ('camera2', (32, 80))]:
        video = cv2.VideoCapture(str(path / f'{name}.avi'))
        try:
            assert video.isOpened()
            assert video.get(cv2.CAP_PROP_FPS) == FPS
            decoded = []
            while True:
                ok, frame = video.read()
                if not ok:
                    break
                decoded.append(frame)
            assert len(decoded) == len(samples)
            assert all((f.shape[1], f.shape[0]) == size for f in decoded)
        finally:
            video.release()
        source = samples[0]['cameras'][name]
        assert source['source_stamp'] == {'sec': 42, 'nanosec': 123}
        assert source['repeated'] is False
        assert samples[1]['cameras'][name]['repeated'] is True
        assert samples[1]['cameras'][name]['sequence'] == source['sequence']
    assert not recorder.errors


def test_single_camera_episode_and_unique_restart(recorder):
    first = recorder.start('First task', {})
    wait_for(recorder, lambda s: s['frames'] >= 1)
    recorder.update_camera('camera2', camera(32, 80))
    assert recorder.snapshot()['cameras'] == ['camera']
    recorder.stop()
    assert not (Path(first['path']) / 'camera2.avi').exists()
    second = recorder.start('Second task', {})
    wait_for(recorder, lambda s: s['frames'] >= 1)
    assert first['path'] != second['path']
    assert recorder.stop()['state'] == 'completed'


def test_start_requires_description_camera_and_complete_fresh_joints(recorder, monkeypatch):
    for task in (None, '', ' ', 'x' * 2049):
        with pytest.raises(ValueError, match='task description'):
            recorder.start(task, {})
    recorder.update_joints(JointState(name=['joint1'], position=[0.0]))
    assert recorder.snapshot()['ready'] is False
    with pytest.raises(ValueError, match='joint positions'):
        recorder.start('Test', {})
    recorder.update_joints(joints())
    recorder._frames.clear()
    with pytest.raises(ValueError, match='live camera'):
        recorder.start('Test', {})
    recorder.update_camera('camera', camera())
    monkeypatch.setattr(recording, 'STALE_S', 0.01)
    time.sleep(0.02)
    with pytest.raises(ValueError, match='fresh'):
        recorder.start('Test', {})


def test_concurrent_start_and_stop(recorder):
    recorder.start('Test', {})
    with pytest.raises(ValueError, match='already active'):
        recorder.start('Duplicate', {})
    wait_for(recorder, lambda s: s['frames'] >= 1)
    results = []
    threads = [threading.Thread(target=lambda: results.append(recorder.stop())) for _ in range(2)]
    for thread in threads:
        thread.start()
    for thread in threads:
        thread.join(timeout=3)
        assert not thread.is_alive()
    assert all(result['state'] == 'completed' for result in results)


@pytest.mark.parametrize('stream', ['camera', 'joints'])
def test_stale_stream_finalizes_incomplete(recorder, monkeypatch, stream):
    monkeypatch.setattr(recording, 'STALE_S', 0.12)
    recorder.start('Test stale streams', {})
    end = time.monotonic() + 3
    while recorder.snapshot()['state'] == 'recording' and time.monotonic() < end:
        if stream == 'camera':
            recorder.update_joints(joints())
        else:
            recorder.update_camera('camera', camera())
        time.sleep(0.02)
    status = wait_for(recorder, lambda s: s['state'] == 'error')
    assert ('camera' if stream == 'camera' else 'joint') in status['error'].lower()
    metadata = json.loads((Path(status['path']) / 'metadata.json').read_text())
    assert metadata['status'] == 'incomplete'
    assert 'stale' in metadata['error']
    assert recorder.errors


@pytest.mark.parametrize('bad', [
    JointState(name=['joint2', 'joint1'], position=[float('nan'), 0.0]),
    JointState(name=['joint1'], position=[0.0]),
    JointState(name=['joint1', 'joint1'], position=[0.0, 0.0]),
])
def test_invalid_joint_state_stops_recording(recorder, bad):
    recorder.start('Test', {})
    wait_for(recorder, lambda s: s['frames'] >= 1)
    recorder.update_joints(bad)
    assert wait_for(recorder, lambda s: s['state'] == 'error')['error'] == 'Invalid or incomplete joint state.'


@pytest.mark.parametrize('bad', [CompressedImage(data=b'invalid JPEG'), camera(48, 64)])
def test_invalid_jpeg_or_resolution_change(recorder, bad):
    recorder.start('Test', {})
    wait_for(recorder, lambda s: s['frames'] >= 1)
    recorder.update_camera('camera', bad)
    status = wait_for(recorder, lambda s: s['state'] == 'error')
    assert 'decode' in status['error'] or 'resolution changed' in status['error']


def test_unavailable_codec_reports_failed_start(recorder, monkeypatch):
    class ClosedWriter:
        def isOpened(self):
            return False

        def release(self):
            pass

    monkeypatch.setattr(cv2, 'VideoWriter', lambda *_: ClosedWriter())
    with pytest.raises(ValueError, match='Cannot open'):
        recorder.start('Test', {})
    status = wait_for(recorder, lambda s: s['state'] == 'error')
    assert json.loads((Path(status['path']) / 'metadata.json').read_text())['status'] == 'incomplete'


def test_queue_overflow_never_blocks_callbacks(recorder, monkeypatch):
    recorder.start('Test', {})
    wait_for(recorder, lambda s: s['frames'] >= 1)
    entered, release = threading.Event(), threading.Event()
    write = recorder._write_event

    def blocked(output, data):
        if data.get('kind') == 'block':
            entered.set()
            assert release.wait(3)
        write(output, data)

    monkeypatch.setattr(recorder, '_write_event', blocked)
    recorder.action('block', {})
    assert entered.wait(3)
    recorder.queue_limit = 2
    try:
        for _ in range(3):
            recorder.action('command', {})
        assert recorder.snapshot()['state'] == 'stopping'
    finally:
        release.set()
    status = wait_for(recorder, lambda s: s['state'] == 'error')
    assert 'queue overflow' in status['error']


def test_disk_failure_is_explicit(recorder, monkeypatch):
    recorder.start('Test', {})
    wait_for(recorder, lambda s: s['frames'] >= 1)

    def broken(*_):
        raise OSError('Disk full')

    monkeypatch.setattr(recorder, '_write_event', broken)
    recorder.action('command', {})
    status = wait_for(recorder, lambda s: s['state'] == 'error')
    assert status['error'] == 'Disk full'
    assert json.loads((Path(status['path']) / 'metadata.json').read_text())['status'] == 'incomplete'


def test_metadata_finalization_failure_is_not_success(recorder, monkeypatch):
    recorder.start('Test', {})
    wait_for(recorder, lambda s: s['frames'] >= 1)

    def broken(*_):
        raise OSError('Cannot finalize metadata')

    monkeypatch.setattr(recorder, '_metadata', broken)
    status = recorder.stop()
    assert status['state'] == 'error'
    assert 'Metadata finalization failed' in status['error']
    assert recorder.errors


def test_silent_video_write_failure_is_detected(recorder, monkeypatch):
    create_writer = cv2.VideoWriter

    class DroppingWriter:
        def __init__(self, *args):
            self.writer = create_writer(*args)

        def isOpened(self):
            return self.writer.isOpened()

        def write(self, frame):
            pass

        def release(self):
            self.writer.release()

    monkeypatch.setattr(cv2, 'VideoWriter', DroppingWriter)
    recorder.start('Test', {})
    wait_for(recorder, lambda s: s['frames'] >= 2)
    status = recorder.stop()
    assert status['state'] == 'error'
    assert 'frame count' in status['error']


def test_slow_encoding_marks_missed_deadline(recorder, monkeypatch):
    recorder.start('Test', {})
    wait_for(recorder, lambda s: s['frames'] >= 1)
    decode = recorder._decode

    def slow(jpeg):
        time.sleep(0.15)
        return decode(jpeg)

    monkeypatch.setattr(recorder, '_decode', slow)
    status = wait_for(recorder, lambda s: s['state'] == 'error')
    assert 'deadline' in status['error']


def test_shutdown_marks_active_episode_incomplete(recorder):
    recorder.start('Test', {})
    wait_for(recorder, lambda s: s['frames'] >= 1)
    status = recorder.close()
    assert status['state'] == 'error'
    assert 'shut down' in status['error']
    with pytest.raises(ValueError, match='shutting down'):
        recorder.start('Another task', {})


def test_trajectory_actions_preserve_units_and_timing():
    msg = JointTrajectory(joint_names=['joint2', 'joint1'])
    point = JointTrajectoryPoint(positions=[0.5, 0.25], velocities=[0.1, 0.2])
    point.time_from_start.sec = 2
    point.time_from_start.nanosec = 500
    msg.points = [point]
    data = trajectory_data(msg)
    assert data['names'] == ['joint2', 'joint1']
    assert data['points'][0]['positions_rad'] == [0.5, 0.25]
    assert data['points'][0]['velocities_rad_s'] == [0.1, 0.2]
    assert data['points'][0]['time_from_start'] == {'sec': 2, 'nanosec': 500}
