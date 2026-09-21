"""Debounce manual recovery prompts without changing pose validity."""
from contextlib import contextmanager
from dataclasses import dataclass
import fcntl
import json
import math
import os
from pathlib import Path
import time


@dataclass
class LossPromptState:
    armed: bool = False
    lost_since: float | None = None
    lost_frames: int = 0
    stable_since: float | None = None
    last_prompt: float | None = None

    def observe(self, status, now, stable_seconds=5.):
        if status == 'TRACKING':
            if self.stable_since is None:
                self.stable_since = now
            if self.last_prompt is None or now-self.stable_since >= stable_seconds:
                self.armed = True
        else:
            self.stable_since = None
        if status == 'LOST':
            if self.lost_since is None:
                self.lost_since = now
            self.lost_frames += 1
        else:
            # Only this camera's measured recovery interrupts its loss timer.
            self.lost_since, self.lost_frames = None, 0

    def due(self, now, lost_seconds=2., cooldown_seconds=30.):
        return (self.armed and self.lost_since is not None and self.lost_frames >= 5
                and now-self.lost_since >= lost_seconds
                and (self.last_prompt is None or now-self.last_prompt >= cooldown_seconds))

    def prompted(self, now):
        self.armed = False
        self.last_prompt = now
        self.stable_since = self.lost_since = None
        self.lost_frames = 0


class RecoverySignals:
    """Fresh peer status and one dialog at a time for this launcher session."""
    def __init__(self, state_file=None, peer_file=None, lock_file=None, clock=time.monotonic):
        self.state_file = Path(state_file) if state_file else None
        self.peer_file = Path(peer_file) if peer_file else None
        self.lock_file = Path(lock_file) if lock_file else None
        self.clock = clock

    def publish(self, cameras):
        if self.state_file is None:
            return
        objects = {}
        for camera in cameras:
            for tracker in camera['trackers']:
                name = tracker['spec'].object_id
                objects[name] = objects.get(name, False) or tracker['status'] == 'TRACKING'
        payload = dict(timestamp=self.clock(), objects=objects)
        temp = self.state_file.with_name(self.state_file.name+f'.{os.getpid()}.tmp')
        temp.write_text(json.dumps(payload))
        temp.replace(self.state_file)

    def peer_tracking(self, object_id, max_age=.75):
        if self.peer_file is None:
            return False
        try:
            payload = json.loads(self.peer_file.read_text())
            age = self.clock()-float(payload['timestamp'])
            return 0 <= age <= max_age and payload['objects'].get(object_id) is True
        except (OSError, ValueError, KeyError, TypeError, AttributeError):
            return False

    @contextmanager
    def prompt_slot(self, cooldown_seconds):
        if self.lock_file is None:
            yield True
            return
        with self.lock_file.open('a+') as stream:
            try:
                fcntl.flock(stream, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                yield False
                return
            acquired = False
            try:
                stream.seek(0)
                value = stream.read().strip()
                last = float(value) if value else None
                if last is not None and math.isfinite(last) and self.clock()-last < cooldown_seconds:
                    yield False
                    return
                acquired = True
                stream.seek(0); stream.truncate(); stream.write(str(self.clock())); stream.flush()
                yield True
            finally:
                if acquired:
                    # Also leave a cooldown after a long-running dialog closes.
                    stream.seek(0); stream.truncate(); stream.write(str(self.clock())); stream.flush()
                fcntl.flock(stream, fcntl.LOCK_UN)
