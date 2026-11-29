"""Persistent, validated browser gamepad mapping."""

import hashlib
import json
import math
import os
import tempfile
import threading
from pathlib import Path

import yaml


CONTROLS = ('none', 'left_x', 'left_y', 'right_x', 'right_y', 'lb_rb', 'lt_rt')
DEFAULT = {
    'joints': [
        {'control': 'left_x', 'invert': False, 'deadzone': 0.1},
        {'control': 'left_y', 'invert': True, 'deadzone': 0.1},
        {'control': 'right_y', 'invert': True, 'deadzone': 0.1},
        {'control': 'right_x', 'invert': False, 'deadzone': 0.1},
        {'control': 'lb_rb', 'invert': False, 'deadzone': 0.1},
    ],
}


def validate(value):
    if not isinstance(value, dict) or set(value) not in ({'joints'}, {'deadzone', 'joints'}):
        raise ValueError('Gamepad settings require joints.')
    legacy = 'deadzone' in value
    joints = value['joints']
    if not isinstance(joints, list) or len(joints) != 5:
        raise ValueError('Gamepad mapping requires five joints.')
    normalized = []
    for joint in joints:
        keys = {'control', 'invert'} if legacy else {'control', 'invert', 'deadzone'}
        if (not isinstance(joint, dict) or set(joint) != keys
                or joint['control'] not in CONTROLS or not isinstance(joint['invert'], bool)):
            raise ValueError('Each joint needs a valid control and invert setting.')
        deadzone = value['deadzone'] if legacy else joint['deadzone']
        if (isinstance(deadzone, bool) or not isinstance(deadzone, (int, float))
                or not math.isfinite(deadzone) or not 0 <= deadzone <= 0.95):
            raise ValueError('Dead zone must be between 0 and 0.95.')
        normalized.append({**joint, 'deadzone': float(deadzone)})
    return {'joints': normalized}


def revision(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True).encode()).hexdigest()


class GamepadSettings:
    def __init__(self, path):
        self.path = Path(path).expanduser()
        self._lock = threading.Lock()
        if self.path.exists():
            try:
                self._value = validate(yaml.safe_load(self.path.read_text(encoding='utf-8')))
            except (yaml.YAMLError, ValueError) as exc:
                raise ValueError(f'Invalid gamepad settings in {self.path}: {exc}') from exc
        else:
            self._value = validate(DEFAULT)

    def snapshot(self):
        with self._lock:
            value = validate(self._value)
            return {'settings': value, 'revision': revision(value)}

    def save(self, value, expected_revision):
        value = validate(value)
        with self._lock:
            if expected_revision != revision(self._value):
                raise ValueError('Gamepad settings changed elsewhere; reload before saving.')
            self.path.parent.mkdir(parents=True, exist_ok=True)
            temporary = None
            try:
                with tempfile.NamedTemporaryFile('w', encoding='utf-8', dir=self.path.parent,
                                                 prefix='.gamepad-', suffix='.yaml', delete=False) as file:
                    temporary = Path(file.name)
                    yaml.safe_dump(value, file, sort_keys=False)
                os.replace(temporary, self.path)
            finally:
                if temporary is not None and temporary.exists():
                    temporary.unlink()
            self._value = value
            return {'settings': validate(value), 'revision': revision(value)}
