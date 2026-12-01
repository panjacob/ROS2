"""Timestamped observation episodes; disk I/O stays off ROS motion callbacks."""

from collections import deque
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import threading
import time
import uuid

import cv2
import numpy as np


FPS = 15.0
STALE_S = 2.0


def message_stamp(msg):
    return {'sec': msg.header.stamp.sec, 'nanosec': msg.header.stamp.nanosec}


def joint_data(msg):
    return {'source_stamp': message_stamp(msg), 'names': list(msg.name),
            'positions_rad': list(msg.position), 'velocities_rad_s': list(msg.velocity),
            'effort': list(msg.effort)}


def trajectory_data(msg):
    return {'source_stamp': message_stamp(msg), 'names': list(msg.joint_names),
            'points': [
                {'positions_rad': list(p.positions), 'velocities_rad_s': list(p.velocities),
                 'accelerations_rad_s2': list(p.accelerations), 'effort': list(p.effort),
                 'time_from_start': {'sec': p.time_from_start.sec,
                                     'nanosec': p.time_from_start.nanosec}}
                for p in msg.points]}


class EpisodeRecorder:
    def __init__(self, directory, joint_names, topics, log_error, queue_limit=4096):
        self.directory = Path(directory).expanduser().absolute()
        self.joint_names = set(joint_names)
        self.topics = dict(topics)
        self.log_error = log_error
        self.queue_limit = queue_limit
        self._cond = threading.Condition()
        self._lifecycle = threading.Lock()
        self._frames = {}
        self._joints = None
        self._sequence = 0
        self._events = deque()
        self._thread = None
        self._state = 'idle'
        self._error = None
        self._path = None
        self._start = None
        self._end = None
        self._selected = []
        self._count = 0
        self._task = ''
        self._closed = False

    def update_camera(self, name, msg):
        with self._cond:
            self._sequence += 1
            self._frames[name] = {
                'jpeg': bytes(msg.data), 'source_stamp': message_stamp(msg),
                'received_monotonic_ns': time.monotonic_ns(), 'sequence': self._sequence}
            self._cond.notify_all()

    def update_joints(self, msg):
        data = joint_data(msg)
        names, positions = data['names'], data['positions_rad']
        valid = (len(names) == len(positions) and len(set(names)) == len(names)
                 and self.joint_names.issubset(names) and bool(positions)
                 and all(math.isfinite(v) for v in positions)
                 and all(math.isfinite(v) for v in data['velocities_rad_s'] + data['effort'])
                 and len(data['velocities_rad_s']) in (0, len(names))
                 and len(data['effort']) in (0, len(names)))
        with self._cond:
            self._joints = {**data, 'received_monotonic_ns': time.monotonic_ns()} if valid else None
            if not valid and self._state == 'recording':
                self._fail_locked('Invalid or incomplete joint state.')
            elif valid:
                self._enqueue_locked('joints', self._joints)

    def action(self, kind, data):
        with self._cond:
            self._enqueue_locked('actions', {
                'kind': kind, 'received_monotonic_ns': time.monotonic_ns(), **data})

    def _enqueue_locked(self, stream, data):
        if self._state != 'recording':
            return
        if len(self._events) >= self.queue_limit:
            self._fail_locked('Recording event queue overflow; disk writer cannot keep up.')
            return
        self._events.append((stream, data))
        self._cond.notify_all()

    def _fail_locked(self, message):
        self._error = self._error or message
        self._state = 'stopping'
        self._cond.notify_all()

    def snapshot(self):
        with self._cond:
            now = time.monotonic_ns()
            ready = self._joints is not None and (
                now - self._joints['received_monotonic_ns']) / 1e9 < STALE_S
            available = [name for name, frame in self._frames.items()
                         if (now - frame['received_monotonic_ns']) / 1e9 < STALE_S]
            return {'state': self._state, 'task': self._task,
                    'path': str(self._path) if self._path else None,
                    'error': self._error, 'cameras': list(self._selected),
                    'available_cameras': available, 'ready': ready and bool(available),
                    'frames': self._count, 'fps': FPS,
                    'elapsed_s': 0.0 if self._start is None else (
                        (self._end or now) - self._start) / 1e9}

    def start(self, task, configuration):
        with self._lifecycle:
            return self._start_episode(task, configuration)

    def _start_episode(self, task, configuration):
        if not isinstance(task, str) or not task.strip() or len(task) > 2048:
            raise ValueError('Enter a task description (1-2048 characters).')
        with self._cond:
            if self._closed:
                raise ValueError('Recorder is shutting down.')
            if self._state in ('starting', 'recording', 'stopping'):
                raise ValueError('An episode is already active.')
            now = time.monotonic_ns()
            if self._joints is None or (now - self._joints['received_monotonic_ns']) / 1e9 >= STALE_S:
                raise ValueError('Recording requires fresh, complete joint positions.')
            selected = {name: dict(frame) for name, frame in self._frames.items()
                        if (now - frame['received_monotonic_ns']) / 1e9 < STALE_S}
            if not selected:
                raise ValueError('Recording requires at least one live camera.')
            self._state = 'starting'
            self._task = task.strip()
            self._error = None
            self._start, self._end = now, None
            self._selected = sorted(selected)
            self._count = 0
            self._events.clear()
            self._path = self.directory / (
                datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ_') + uuid.uuid4().hex[:8])
            started = threading.Event()
            self._thread = threading.Thread(
                target=self._run, args=(task.strip(), configuration, selected, started),
                name='episode-writer', daemon=False)
            self._thread.start()
        started.wait()
        status = self.snapshot()
        if status['state'] != 'recording':
            raise ValueError(status['error'] or 'Recording stopped during startup.')
        return status

    def stop(self, reason=None):
        with self._lifecycle:
            return self._stop_episode(reason)

    def _stop_episode(self, reason=None):
        with self._cond:
            if self._state in ('starting', 'recording'):
                self._state = 'stopping'
                self._error = reason
                self._cond.notify_all()
            thread = self._thread
        if thread is not None:
            thread.join()
        return self.snapshot()

    def close(self):
        with self._cond:
            self._closed = True
        return self.stop('Recorder shut down before Stop recording.')

    def _metadata(self, metadata):
        temporary = self._path / 'metadata.json.tmp'
        with temporary.open('w', encoding='utf-8') as output:
            json.dump(metadata, output, indent=2, allow_nan=False)
            output.flush()
            os.fsync(output.fileno())
        os.replace(temporary, self._path / 'metadata.json')

    def _decode(self, jpeg):
        frame = cv2.imdecode(np.frombuffer(jpeg, dtype=np.uint8), cv2.IMREAD_COLOR)
        if frame is None:
            raise ValueError('Cannot decode camera JPEG.')
        return frame

    def _write_event(self, output, data):
        row = {**data, 'time_s': (data['received_monotonic_ns'] - self._start) / 1e9}
        output.write(json.dumps(row, allow_nan=False) + '\n')

    def _run(self, task, configuration, initial, started):
        videos, outputs, sizes, counts = {}, {}, {}, {}
        metadata = {
            'schema_version': 1, 'task': task, 'started_utc': datetime.now(timezone.utc).isoformat(),
            'start_monotonic_ns': self._start, 'fps': FPS, 'configuration': configuration,
            'topics': self.topics, 'cameras': {}, 'status': 'incomplete',
            'units': {'positions_rad': 'rad', 'velocities_rad_s': 'rad/s',
                      'accelerations_rad_s2': 'rad/s^2', 'time_s': 's',
                      'effort': 'JointState effort: Nm for revolute joints'},
            'clock': 'Host monotonic receipt time; source ROS stamps retained, not hardware sync.',
            'action_semantics': 'Observed commands are not proof of acceptance or executed motion.',
            'action_coverage': 'jog, joint_command, joint_trajectory topics and web motion requests; '
                               'external controller action-client goals are not captured.',
            'position_semantics': 'Reported joint_states; NanoBee positions are step-derived estimates.',
        }
        failure = None
        try:
            self._path.mkdir(parents=True, exist_ok=False)
            self._metadata(metadata)
            for name, source in initial.items():
                frame = self._decode(source['jpeg'])
                height, width = frame.shape[:2]
                if width % 2 or height % 2:
                    raise ValueError(f'{name}: MJPEG AVI requires even native dimensions.')
                sizes[name] = (width, height)
                writer = cv2.VideoWriter(
                    str(self._path / f'{name}.avi'), cv2.VideoWriter_fourcc(*'MJPG'),
                    FPS, sizes[name])
                videos[name] = writer
                if not writer.isOpened():
                    raise ValueError(f'Cannot open MJPEG AVI writer for {name}.')
                metadata['cameras'][name] = {
                    'video': f'{name}.avi', 'width': width, 'height': height,
                    'topic': self.topics[name]}
            for stream in ('samples', 'joints', 'actions'):
                outputs[stream] = (self._path / f'{stream}.jsonl').open('w', encoding='utf-8')
                counts[stream] = 0
            self._metadata(metadata)
            with self._cond:
                if self._state == 'starting':
                    if self._joints is None:
                        raise ValueError('Invalid joint state during recording startup.')
                    self._state = 'recording'
                    self._enqueue_locked('joints', self._joints)
            started.set()
            next_sample = time.monotonic()
            previous = {}
            while True:
                with self._cond:
                    events = list(self._events)
                    self._events.clear()
                    running = self._state == 'recording'
                    sources = {name: dict(self._frames[name]) for name in self._selected}
                    joints = self._joints
                for stream, data in events:
                    self._write_event(outputs[stream], data)
                    counts[stream] += 1
                if not running:
                    break
                now = time.monotonic()
                if now < next_sample:
                    with self._cond:
                        if not self._events and self._state == 'recording':
                            self._cond.wait(next_sample - now)
                    continue
                if now - next_sample > 1 / FPS:
                    raise ValueError('Missed recording sampling deadline; writer cannot keep up.')
                received = time.monotonic_ns()
                if joints is None or (received - joints['received_monotonic_ns']) / 1e9 >= STALE_S:
                    raise ValueError('Joint stream became stale.')
                sample = {'received_monotonic_ns': received, 'frame_index': counts['samples'],
                          'joints': joints,
                          'joint_age_s': (received - joints['received_monotonic_ns']) / 1e9,
                          'cameras': {}}
                for name, source in sources.items():
                    age = (received - source['received_monotonic_ns']) / 1e9
                    if age >= STALE_S:
                        raise ValueError(f'{name} stream became stale.')
                    frame = self._decode(source['jpeg'])
                    if (frame.shape[1], frame.shape[0]) != sizes[name]:
                        raise ValueError(f'{name} native resolution changed during recording.')
                    videos[name].write(frame)
                    sample['cameras'][name] = {
                        key: value for key, value in source.items() if key != 'jpeg'}
                    sample['cameras'][name].update(
                        age_s=age, repeated=previous.get(name) == source['sequence'])
                    previous[name] = source['sequence']
                self._write_event(outputs['samples'], sample)
                counts['samples'] += 1
                with self._cond:
                    self._count = counts['samples']
                next_sample += 1 / FPS
        except (OSError, ValueError, TypeError, cv2.error) as exc:
            failure = str(exc)
        finally:
            with self._cond:
                self._state = 'stopping'
                self._error = self._error or failure
                self._end = time.monotonic_ns()
            for writer in videos.values():
                try:
                    writer.release()
                except (OSError, cv2.error) as exc:
                    with self._cond:
                        self._error = self._error or f'Video finalization failed: {exc}'
            try:
                for output in outputs.values():
                    output.flush()
                    os.fsync(output.fileno())
                    output.close()
                if counts.get('samples', 0) == 0:
                    raise ValueError('No synchronized frames were recorded.')
                for name in videos:
                    video = cv2.VideoCapture(str(self._path / f'{name}.avi'))
                    try:
                        if not video.isOpened() or int(video.get(cv2.CAP_PROP_FRAME_COUNT)) != counts['samples']:
                            raise ValueError(f'{name}: saved video frame count does not match samples.')
                    finally:
                        video.release()
            except (OSError, ValueError, cv2.error) as exc:
                with self._cond:
                    self._error = self._error or str(exc)
            finally:
                for output in outputs.values():
                    if not output.closed:
                        try:
                            output.close()
                        except OSError as exc:
                            with self._cond:
                                self._error = self._error or f'Data finalization failed: {exc}'
            with self._cond:
                error = self._error
            metadata.update(
                status='incomplete' if error else 'complete', error=error, counts=counts,
                ended_utc=datetime.now(timezone.utc).isoformat(),
                elapsed_s=(self._end - self._start) / 1e9)
            try:
                self._metadata(metadata)
            except (OSError, ValueError, TypeError) as exc:
                with self._cond:
                    self._error = f'{self._error or ""} Metadata finalization failed: {exc}'.strip()
            with self._cond:
                error = self._error
            if error:
                self.log_error(f'Recording {self._path}: {error}')
            with self._cond:
                self._state = 'error' if self._error else 'completed'
                self._cond.notify_all()
            started.set()
