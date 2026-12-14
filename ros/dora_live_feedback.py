"""Read-only bridge from Dora motor observations to the workbench model."""
import json
import math
import os
from pathlib import Path
import tempfile
import time

from coordinator_core import joint_names
from dora_can_v1 import GRIPPER_CLOSED

SIDES = ('left', 'right')
MAX_AGE = .5
PERIOD = .05


def feedback_path():
    runtime = os.environ.get('XDG_RUNTIME_DIR')
    root = Path(runtime) if runtime else Path.home() / '.cache'
    return root / 'openarm' / 'dora-feedback.json'


def capture_feedback_path():
    return feedback_path().with_name('dora-capture.json')


def write_snapshot(path, value):
    path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(mode='w', dir=path.parent, delete=False, encoding='utf8') as temporary:
        name = temporary.name
        try:
            json.dump(value, temporary, allow_nan=False)
        except (OSError, ValueError):
            temporary.close()
            os.unlink(name)
            raise
    try:
        os.replace(name, path)
    finally:
        if os.path.exists(name):
            os.unlink(name)


def vector(value):
    return (isinstance(value, list) and len(value) == 8 and
            all(type(item) in (int, float) and math.isfinite(item) for item in value))


def read_capture_feedback(path=None):
    try:
        value = json.loads((path if path is not None else capture_feedback_path()).read_text(encoding='utf8'))
        state, action = (value[name] for name in ('state', 'action'))
        if (isinstance(value['epoch'], str) and type(state[0]) is int and type(action[0]) is int and
                min(action[0], state[0]) > 0 and vector(state[1]) and vector(action[1])):
            return {'epoch': value['epoch'], 'state': tuple(state), 'action': tuple(action)}
    except (OSError, ValueError, TypeError, KeyError, IndexError):
        pass
    return {}


class CaptureFeedback:
    def __init__(self, path):
        self.path = path
        self.last_stamp = 0
        self.aligned_epoch = None
        self.aligned_at = 0

    def status(self, value, metadata, now):
        self.clear()
        epoch = metadata.get('start_epoch')
        self.aligned_epoch = epoch if value == 'aligned' and type(epoch) is int else None
        self.aligned_at = round(now * 1e9)

    def clear(self):
        self.last_stamp = 0
        try:
            self.path.unlink()
        except OSError:
            pass

    def receive(self, state, metadata, now):
        if not isinstance(state, dict):
            self.clear()
            return
        stamp = metadata.get('observation_timestamp')
        epoch = metadata.get('start_epoch')
        dispatch = state.get('capture_dispatch_ns')
        observed = state.get('capture_state_ns')
        driver = state.get('capture_driver')
        if (type(stamp) is not int or type(dispatch) is not int or type(observed) is not int or
                self.aligned_epoch is None or epoch != self.aligned_epoch or dispatch <= self.aligned_at or
                not isinstance(driver, str) or not 0 <= now-stamp/1e9 < MAX_AGE or
                not 0 < min(dispatch, observed) <= max(dispatch, observed) <= stamp or not vector(state.get('qpos')) or
                not vector(state.get('capture_target')) or
                (state.get('bus') or {}).get('carrier') is False or
                state.get('motor_status') != ['ENABLED']*8):
            self.clear()
            return
        if stamp <= self.last_stamp:
            return
        try:
            write_snapshot(self.path, {'epoch': '{}:{}'.format(driver, epoch),
                                      'state': [observed, state['qpos']],
                                      'action': [dispatch, state['capture_target']]})
        except OSError:
            self.clear()
            return
        self.last_stamp = stamp


def read_feedback(path=None, now=None):
    try:
        sample = json.loads((path if path is not None else feedback_path()).read_text(encoding='utf8'))
        positions = sample['positions']
        age = (time.time() if now is None else now) - sample['stamp']
        required = {name for side in SIDES for name in joint_names(side)[:7]}
        if (0 <= age < MAX_AGE and required <= positions.keys() and
                all(type(v) in (int, float) and math.isfinite(v) for v in positions.values())):
            return {'source': 'dora-real-v1', 'positions': positions, 'age_ms': age * 1000}
    except (OSError, ValueError, KeyError, TypeError, AttributeError):
        pass
    return None


class FeedbackWriter:
    def __init__(self, path):
        self.path = path
        self.samples = {}
        self.last_write = float('-inf')

    def clear(self):
        self.samples.clear()
        self.last_write = float('-inf')
        try:
            self.path.unlink()
        except FileNotFoundError:
            pass

    def receive(self, side, state, metadata, now):
        stamp = metadata.get('observation_timestamp', metadata.get('timestamp'))
        qpos = state.get('qpos') if isinstance(state, dict) else None
        if (type(stamp) is not int or not 0 <= now-stamp/1e9 < MAX_AGE or
                not isinstance(qpos, list) or len(qpos) != 8 or
                any(type(v) not in (int, float) or not math.isfinite(v) for v in qpos) or
                (state.get('bus') or {}).get('carrier') is False or
                ('motor_status' in state and state['motor_status'] != ['ENABLED']*8)):
            self.clear()
            return
        stamp /= 1e9
        if side in self.samples and stamp < self.samples[side][0]:
            return
        names = joint_names(side)
        positions = dict(zip(names[:7], qpos[:7]))
        # The workbench 1.0 gripper uses metres, following the existing CAN view.
        if GRIPPER_CLOSED-.02 <= qpos[7] <= .02:
            positions[names[7]] = min(.044, max(0., .044*qpos[7]/GRIPPER_CLOSED))
        self.samples[side] = (stamp, positions)
        if len(self.samples) != len(SIDES) or now-self.last_write < PERIOD:
            return
        oldest = min(sample[0] for sample in self.samples.values())
        if now-oldest >= MAX_AGE:
            return
        positions = {name:value for _, angles in self.samples.values() for name,value in angles.items()}
        write_snapshot(self.path, {'stamp':oldest, 'positions':positions})
        self.last_write = now


def run(events, writer, clock=time.time, capture=None):
    writer.clear()
    if capture:
        capture.clear()
    try:
        for event in events:
            kind = event['type']
            if kind in ('STOP', 'INPUT_CLOSED'):
                break
            if kind != 'INPUT':
                continue
            source = event['id']
            value = event['value'][0].as_py()
            if source == 'command' and value == 'quit':
                break
            if source == 'arm_command':
                writer.clear()
                if capture:
                    capture.status(None, {}, clock())
            elif capture and source == 'capture_status':
                capture.status(value, event['metadata'], clock())
            elif source.startswith('state_'):
                now = clock()
                writer.receive(source[6:], value, event['metadata'], now)
                if capture and source == 'state_right':
                    capture.receive(value, event['metadata'], now)
    finally:
        writer.clear()
        if capture:
            capture.clear()


if __name__ == '__main__':
    import dora
    run(dora.Node(), FeedbackWriter(feedback_path()), capture=CaptureFeedback(capture_feedback_path()))
