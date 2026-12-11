"""Cooperative stop signal shared by the existing skill owner and its runner."""

import json
import os
from pathlib import Path
import time

from rby1_mobile_manipulation.runtime import atomic_json


def require_running():
    path = os.environ.get('RBY1_SKILL_STOP_PATH')
    if path and Path(path).exists():
        raise RuntimeError('Skill stop requested')


def record_shutdown_phase(out, phase, *, motion_active=False):
    path = out/'shutdown_phase.json'
    history = json.loads(path.read_text())['history'] if path.is_file() else []
    entry = dict(phase=phase, motion_active=motion_active,
                 wall_time_unix=time.time(), monotonic_s=time.monotonic())
    atomic_json(path, dict(entry, history=[*history, entry]))
