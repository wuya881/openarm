"""Parked-pose store and stillness/tolerance helpers for real-hardware power off.

Pure decision module: no rclpy, no ROS graph, no motor I/O. It only imports
``real_core`` (itself rclpy-free) for ``ARM_JOINTS``, so it stays testable
offline on the host.
"""
import json
import math
import os
from pathlib import Path

from real_core import ARM_JOINTS

ZERO_TOLERANCE = .05
ZERO_WAIT_S = 8.
SLOW_SCALING = .05
STATIONARY_VELOCITY = .025
PARKED_FILE_DEFAULT = '/tmp/openarm-web-parked.json'
# ``arm=None`` cannot tell which arm is about to move, so the refusal stays as wide as the rule.
MOTION_BLOCKED_REASON = '有机械臂处于断电状态，请先上电再规划'
# With a known arm the operator has selected that very arm, so name it instead of blaming "an arm".
MOTION_BLOCKED_ARM_REASON = '该臂处于断电状态，请先上电再规划'
OTHER_ARM_WARNING = '另一臂处于断电状态，姿态不可信，本次运动的碰撞检查不可靠'
# Zero-position arrival confirmation for the power-on wait (``settled_arm``): the seven arm joints only, over a
# window wide enough that "already arrived" cannot be mistaken for "never settled". The gripper is
# deliberately excluded -- see ``settled_arm`` for why ``JointWindow.stationary`` is unusable here.
SETTLE_FRESH_S = .5
SETTLE_WINDOW_S = 1.
SETTLE_POSITION_RANGE = .003
SETTLE_VELOCITY = .05


def _number(value):
    """Return value as a finite float, or None when it is not a real number."""
    # bool is an int subclass in Python and is not a joint position.
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    number = float(value)
    return number if math.isfinite(number) else None


def _pose_reading(arm, pose):
    """Coerce a stored pose to {str: float}; None when it is not a full reading."""
    names = ARM_JOINTS.get(arm)
    if not names or not isinstance(pose, dict) or set(str(name) for name in pose) != set(names):
        return None
    values = {}
    for name, value in pose.items():
        number = _number(value)
        if number is None:
            return None
        values[str(name)] = number
    return values


class ParkStore:
    """The arm we powered off last time and where it stood, per arm.

    The file is read once and cached; ``write`` and ``clear`` update both the
    cache and the file. ``read`` never raises: a missing, unreadable,
    unparseable, or mistyped file simply means "no record", and the caller
    falls back to parking at zero.
    """

    def __init__(self, path=PARKED_FILE_DEFAULT):
        self.path = Path(path)
        self._data = None

    def _load(self):
        if self._data is None:
            self._data = self._read_file()
        return self._data

    def _read_file(self):
        try:
            text = self.path.read_text(encoding='utf8')
        except OSError:
            return {}
        try:
            data = json.loads(text)
        except ValueError:
            return {}
        return data if isinstance(data, dict) else {}

    def read(self, arm):
        entry = self._load().get(arm)
        if not isinstance(entry, dict) or 'pose' not in entry or 'at' not in entry:
            return None
        at = _number(entry['at'])
        pose = _pose_reading(arm, entry['pose'])
        if at is None or pose is None:
            return None
        return {'pose': pose, 'at': at}

    def write(self, arm, pose, now):
        data = dict(self._load())
        # str()/float() keep numpy scalars out of the JSON payload.
        data[arm] = {'pose': {str(name): float(value) for name, value in pose.items()},
                     'at': float(now)}
        self._save(data)

    def _save(self, data):
        self._data = data
        parent = self.path.parent
        if str(parent):
            parent.mkdir(parents=True, exist_ok=True)
        temporary = self.path.with_name(self.path.name + '.tmp')
        temporary.write_text(json.dumps(data, sort_keys=True), encoding='utf8')
        os.replace(str(temporary), str(self.path))


def _arm_joints(arm):
    """The seven joint names of ``arm`` as a tuple; empty when it is no arm."""
    try:
        names = ARM_JOINTS.get(arm)
    except TypeError:                        # an unhashable arm is not an arm
        return ()
    return tuple(names) if names else ()


def zero_target(arm):
    """``{joint: 0.}`` for exactly the seven arm joints of ``arm``.

    The gripper is deliberately absent: it takes no part in the zero criterion,
    so parking never commands it. An unknown arm yields an empty target rather
    than an exception -- this sits on the power path, where raising would abort
    a service callback instead of refusing one motion.
    """
    return {name: 0. for name in _arm_joints(arm)}


def _arm_is_on(states, arm):
    """True only when ``arm`` itself reads ``'on'`` in the published snapshot."""
    if not isinstance(arm, str):
        return False
    entry = states.get(arm)
    return isinstance(entry, dict) and entry.get('state') == 'on'


def motion_blocked(arms, arm=None):
    """Empty string when the motion may proceed, otherwise the Chinese reason.

    With ``arm`` the judgement is per arm (D13/D21): only that arm's own state
    matters and the other arm is ignored, so one dead arm no longer grounds the
    live one. Without ``arm`` the old both-arms rule is kept -- which is also
    the fail-closed answer for a caller that could not work out which arm is
    about to move.

    A powered-off arm freezes its ``/joint_states`` at the last value while
    staying hand-movable (a disabled arm even sags under gravity), so a
    collision check would judge a pose that is simply wrong. D25 turns that
    into the ``other_arm_warning`` for the live arm instead of a refusal.

    This is a safety gate, so it fails closed and must never raise: ``None``, a
    non-dict, a missing arm, an arm entry that is not a dict, an unusable
    ``state``, and an unknown or unhashable ``arm`` all return the reason. It is
    called from ``accept_goal`` and ``plan``, where an exception would turn a
    readable refusal into a crashed callback.
    """
    states = arms if isinstance(arms, dict) else {}
    if arm is not None:
        return '' if _arm_is_on(states, arm) else MOTION_BLOCKED_ARM_REASON
    for name in ARM_JOINTS:
        if not _arm_is_on(states, name):
            return MOTION_BLOCKED_REASON
    return ''


def other_arm_warning(arms, arm):
    """D25 ②: the warning for the live arm when the OTHER arm is not ``'on'``.

    The dead arm's feedback is frozen, so the collision check MoveIt runs for
    this motion is judging a pose that may be wrong. That is a reason to tell
    the operator loudly, not a reason to refuse the motion (D13), so the callers
    write this text into the operation log and carry on.

    Total function with the same fail direction as ``motion_blocked``: anything
    that cannot be judged -- no payload, a malformed entry, an unknown ``arm`` --
    counts as "the other arm is not trustworthy" and returns the warning.
    """
    states = arms if isinstance(arms, dict) else {}
    for name in ARM_JOINTS:
        if name == arm:
            continue
        if not _arm_is_on(states, name):
            return OTHER_ARM_WARNING
    return ''


def pose_at_zero(arm, pose):
    """True only when every arm joint of ``arm`` is within ``ZERO_TOLERANCE``.

    The gripper does not participate. The bound is ``<=``, so a joint exactly
    at the tolerance still counts as being at zero. Anything that cannot be
    judged -- an unknown arm, a pose that is not a dict, a missing joint, a
    non-numeric or non-finite value -- is reported as NOT at zero, which is the
    fail direction D17 requires.
    """
    names = _arm_joints(arm)
    if not names:
        return False
    # Not a dict means not a pose at all. It must be rejected here, before any
    # subscript: an array-style object reads a joint name out of its shape and
    # raises IndexError, which is not a KeyError.
    if not isinstance(pose, dict):
        return False
    try:
        values = [_number(pose[name]) for name in names]
    except (KeyError, TypeError, ValueError):
        return False
    if any(value is None for value in values):
        return False
    return max(abs(value) for value in values) <= ZERO_TOLERANCE


def settled_arm(arm, samples, now, window=SETTLE_WINDOW_S, position_range=SETTLE_POSITION_RANGE,
                velocity=SETTLE_VELOCITY):
    """True when ``arm``'s SEVEN joints have been still and fresh for a whole window.

    Why not ``JointWindow.stationary``: that criterion judges the gripper too, and
    for the gripper it demands a 0.0001 rad position window and 0.001 rad/s --
    twenty-five times tighter than the arm's own tolerance -- while the official
    driver keeps moving the gripper slightly after parking. An arm that has in
    fact arrived therefore reads "not settled" forever, and on the real machine a
    *successful* zero wait timed out after 8 s and latched. This is the same
    judgement (fresh samples, a full window, no drift, no speed) with the gripper
    left out; the pre-power-off stillness check keeps using ``stationary``, where
    a strict gripper test is welcome.

    ``samples`` has ``JointWindow.samples``'s shape: ``{joint: [(t, pos, vel), ...]}``.
    Only ``ARM_JOINTS[arm]`` is examined, so a noisy, missing, or slow gripper
    entry cannot block the arrival.

    Total function, failing towards "not settled": an unknown arm, samples that
    are not a mapping, a missing joint, fewer than three samples, samples older
    than ``SETTLE_FRESH_S``, a gap longer than ``SETTLE_FRESH_S`` inside the
    window, a drift wider than ``position_range``, a speed above ``velocity``, or
    any unreadable reading all return False. ``None`` velocities are skipped --
    not every driver publishes them.
    """
    names = _arm_joints(arm)
    if not names or not isinstance(samples, dict):
        return False
    stamp_now = _number(now)
    window_value = _number(window)
    range_value = _number(position_range)
    speed_limit = _number(velocity)
    if None in (stamp_now, window_value, range_value, speed_limit):
        return False
    for name in names:
        try:
            history = list(samples.get(name) or ())
        except TypeError:                    # an unreadable history is not a settled joint
            return False
        readings = []
        for item in history:
            try:
                stamp = _number(item[0]); position = _number(item[1]); raw_speed = item[2]
            except (TypeError, IndexError, KeyError):
                return False
            if stamp is None or position is None:
                return False
            speed = None if raw_speed is None else _number(raw_speed)
            if raw_speed is not None and speed is None:
                return False
            readings.append((stamp, position, speed))
        if not readings:
            return False
        readings.sort(key=lambda reading: reading[0])
        if stamp_now - readings[-1][0] > SETTLE_FRESH_S:
            return False
        # Anchor the interval to feedback, not the independently scheduled poll.
        # Include the sample at/before its boundary so irregular sampling still
        # covers a full window; freshness is checked against stamp_now above.
        boundary = readings[-1][0] - window_value
        start = 0
        for index, reading in enumerate(readings):
            if reading[0] > boundary:
                break
            start = index
        recent = readings[start:]
        if len(recent) < 3 or recent[-1][0] - recent[0][0] < window_value - .001:
            return False
        if any(later[0] - earlier[0] > SETTLE_FRESH_S
               for earlier, later in zip(recent, recent[1:])):
            return False
        positions = [reading[1] for reading in recent]
        if max(positions) - min(positions) > range_value:
            return False
        if any(reading[2] is not None and abs(reading[2]) > speed_limit for reading in recent):
            return False
    return True
