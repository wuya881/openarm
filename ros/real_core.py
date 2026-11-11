"""Admission for the official-driver Web trajectory adapter; no motor I/O."""
import hashlib
import json
import math
import threading
import xml.etree.ElementTree as ET

ARM_JOINTS = {arm: ['openarm_%s_joint%d' % (arm, i) for i in range(1, 8)]
              for arm in ('left', 'right')}
SERVO_JOINT_SPEED = .3
TRAJECTORY_CONTROLLER = '%s_joint_trajectory_controller'
GRIPPER_CONTROLLER = '%s_gripper_controller'
PLANNING_START_BOUNDARY_TOLERANCE = .001


def gripper_controller_ready(arm, record):
    controllers = record.get('controllers', []) if isinstance(record, dict) else []
    matches = [c for c in controllers if c.get('name') == GRIPPER_CONTROLLER % arm]
    return (len(matches) == 1 and matches[0].get('state') == 'active' and
            matches[0].get('type') in ('joint_trajectory_controller/JointTrajectoryController',
                                     'position_controllers/GripperActionController') and
            set(matches[0].get('claimed_interfaces', [])) == {'openarm_%s_finger_joint1/position' % arm})


def validate_hardware(hardware):
    expected = {'openarm_%s_hardware_interface' % a for a in ('left', 'right')}
    if len(hardware) != 2 or {h['name'] for h in hardware} != expected:
        raise ValueError('Expected exactly two OpenArm hardware components')
    if any(h['class_type'] != 'openarm_hardware/OpenArmHW' for h in hardware):
        raise ValueError('Both hardware components must be the original OpenArmHW driver')


def controller_names_real(arm, controllers):
    names = [TRAJECTORY_CONTROLLER % arm]
    if GRIPPER_CONTROLLER % arm in [c['name'] for c in controllers]:
        names.append(GRIPPER_CONTROLLER % arm)
    return names


def arm_state_real(arm, hardware, controllers):
    hw = next((h for h in hardware if h['name'] == 'openarm_%s_hardware_interface' % arm), {})
    # A missing component or required controller contributes no state, which is a fault.
    states = [hw.get('state')]
    states += [next((c['state'] for c in controllers if c['name'] == name), None)
               for name in controller_names_real(arm, controllers)]
    if all(state == 'active' for state in states): return 'on'
    if all(state == 'inactive' for state in states): return 'off'
    return 'fault'


class RealModel:
    def __init__(self, xml):
        root = ET.fromstring(xml)
        controls = root.findall('ros2_control')
        if len(controls) != 2:
            raise ValueError('Expected the official bimanual model')
        for arm, can in [('left', 'can0'), ('right', 'can1')]:
            control = root.find("ros2_control[@name='openarm_%s_hardware_interface']" % arm)
            hw = None if control is None else control.find('hardware')
            if hw is None or hw.findtext('plugin') != 'openarm_hardware/OpenArmHW':
                raise ValueError('The model must use OpenArmHW, not fake hardware')
            params = {p.get('name'): (p.text or '').strip() for p in hw.findall('param')}
            if params.get('can_interface') != can or params.get('arm_prefix') != arm + '_':
                raise ValueError('Expected left can0 / right can1 mapping')
            if params.get('can_fd', 'true').lower() != 'true':
                raise ValueError('CAN-FD is required')
        self.limits = {}
        for joint in root.findall('joint'):
            limit = joint.find('limit')
            if limit is not None and 'lower' in limit.attrib:
                values = tuple(float(limit.get(k)) for k in ('lower', 'upper', 'velocity'))
                if not all(math.isfinite(v) for v in values) or values[0] > values[1] or values[2] <= 0:
                    raise ValueError('Invalid joint limits')
                self.limits[joint.get('name')] = values
        if any(not set(names).issubset(self.limits) for names in ARM_JOINTS.values()):
            raise ValueError('Missing arm limits')


def planning_start(pose, limits, arm):
    """Bound only the selected arm's planning-state copy, never its feedback.

    Humble FixStartStateBounds adds the original out-of-bounds reading back as
    a trajectory prefix. Correct tiny encoder boundary errors before planning
    so every returned command can still pass strict trajectory limits.
    """
    names = ARM_JOINTS.get(arm)
    if not names: raise ValueError('Invalid planning arm')
    start = dict(pose)
    for name in names:
        value = pose.get(name); limit = limits.get(name)
        if not isinstance(value, (int, float)) or isinstance(value, bool) or not math.isfinite(value) or limit is None:
            raise ValueError('Missing or invalid measured joint: ' + name)
        lo, hi, _ = limit
        bounded = min(hi, max(lo, value))
        if abs(bounded - value) > PLANNING_START_BOUNDARY_TOLERANCE:
            raise ValueError('Measured joint exceeds planning start boundary tolerance: '
                             '%s position=%.9f limits=[%.9f, %.9f] rad' % (name, value, lo, hi))
        start[name] = bounded
    return start


def validate_trajectory(data, limits, pose, arm=None):
    candidates = ARM_JOINTS.values() if arm is None else [ARM_JOINTS.get(arm, [])]
    names = data['joint_trajectory']['joint_names']
    if len(names) != 7 or not any(set(names) == set(expected) for expected in candidates):
        raise ValueError('Expected a complete seven-joint trajectory for one requested arm')
    return _validate_joint_path(data, limits, pose, .01)


def validate_gripper_trajectory(data, limits, pose, arm):
    if arm not in ARM_JOINTS or data['joint_trajectory']['joint_names'] != ['openarm_%s_finger_joint1' % arm]:
        raise ValueError('Expected the requested arm single-finger trajectory')
    return _validate_joint_path(data, limits, pose, .0001)


def validate_command_trajectory(data, limits, pose, arm=None):
    names = data['joint_trajectory']['joint_names']
    gripper_arm = next((a for a in ARM_JOINTS if names == ['openarm_%s_finger_joint1' % a]), None)
    if gripper_arm:
        if arm is not None and arm != gripper_arm: raise ValueError('Wrong gripper arm')
        return validate_gripper_trajectory(data, limits, pose, gripper_arm)
    return validate_trajectory(data, limits, pose, arm)


def _validate_joint_path(data, limits, pose, start_tolerance):
    jt = data['joint_trajectory']; names = jt['joint_names']; points = jt['points']
    if not points or len(points) > 3000: raise ValueError('Invalid trajectory length')
    if data.get('multi_dof_joint_trajectory', {}).get('points'):
        raise ValueError('Multi-DOF trajectories are not supported')
    previous_time = -1.; previous_positions = None
    for point_index, point in enumerate(points):
        duration = point['time_from_start']
        sec, nsec = duration['sec'], duration['nanosec']
        if not isinstance(sec, int) or not isinstance(nsec, int) or sec < 0 or not 0 <= nsec < 1000000000:
            raise ValueError('Invalid trajectory time')
        seconds = sec + nsec / 1e9
        positions = point['positions']
        if seconds <= previous_time or seconds > 120 or len(positions) != len(names):
            raise ValueError('Invalid trajectory time or dimensions')
        if point.get('effort'):
            raise ValueError('Effort commands are not supported')
        for key in ('velocities', 'accelerations'):
            values = point.get(key, [])
            if values and (len(values) != len(names) or any(not math.isfinite(v) for v in values)):
                raise ValueError('Invalid trajectory derivatives')
        for i, (name, value) in enumerate(zip(names, positions)):
            lo, hi, vmax = limits[name]
            if not math.isfinite(value) or not lo <= value <= hi:
                raise ValueError('Trajectory exceeds joint limits: %s '
                                 '(point=%d, position=%.9f, limits=[%.9f, %.9f] rad)'
                                 % (name, point_index, value, lo, hi))
            if point.get('velocities') and abs(point['velocities'][i]) > vmax + 1e-6:
                raise ValueError('Trajectory exceeds joint velocity: ' + name)
            if previous_positions is not None and abs(value - previous_positions[i]) / (seconds - previous_time) > vmax + 1e-6:
                raise ValueError('Trajectory segment exceeds joint velocity: ' + name)
        previous_time = seconds; previous_positions = positions
    if any(n not in pose or not math.isfinite(pose[n]) or abs(pose[n] - p) > start_tolerance
           for n, p in zip(names, points[0]['positions'])):
        raise ValueError('Trajectory start no longer matches measured joints')
    return previous_time


def validate_context(checked, current, commanded):
    for name, value in checked.items():
        if name in commanded: continue
        tolerance = .0001 if 'finger' in name else .001
        if name not in current or not math.isfinite(current[name]) or abs(value - current[name]) > tolerance:
            raise ValueError('Other joints changed during collision checks; replan: ' + name)


def validate_servo_output(data, limits, pose):
    names, points = data['joint_names'], data['points']
    if len(names) != 7 or not any(set(names) == set(expected) for expected in ARM_JOINTS.values()) or not 1 <= len(points) <= 10:
        raise ValueError('Invalid single-arm Servo output')
    previous = 0.
    for point in points:
        duration = point['time_from_start']
        seconds = duration['sec'] + duration['nanosec'] / 1e9
        if not previous < seconds <= .5 or len(point['positions']) != 7 or point.get('effort'):
            raise ValueError('Invalid Servo output dimensions or time')
        for key in ('velocities', 'accelerations'):
            values = point.get(key, [])
            if values and (len(values) != 7 or any(not math.isfinite(v) for v in values)):
                raise ValueError('Invalid Servo derivatives')
        for i, name in enumerate(names):
            value = point['positions'][i]; lo, hi, vmax = limits[name]; vmax = min(vmax, SERVO_JOINT_SPEED)
            if not math.isfinite(value) or not lo <= value <= hi:
                raise ValueError('Servo target outside joint limits: ' + name)
            if name not in pose or not math.isfinite(pose[name]) or abs(value - pose[name]) > vmax * seconds + .02:
                raise ValueError('Servo target too far from measured pose: ' + name)
            if point.get('velocities') and abs(point['velocities'][i]) > vmax + 1e-6:
                raise ValueError('Servo velocity exceeds joint limit: ' + name)
        previous = seconds


def canonical_numbers(value):
    if isinstance(value, dict): return {key: canonical_numbers(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)): return [canonical_numbers(item) for item in value]
    # JavaScript JSON.stringify normalizes negative zero during the round trip.
    if isinstance(value, float) and value == 0.: return 0.
    return value


class PlanStore:
    def __init__(self):
        self.lock = threading.Lock(); self.saved = None

    @staticmethod
    def digest(data):
        return hashlib.sha256(json.dumps(canonical_numbers(data), sort_keys=True, allow_nan=False).encode()).hexdigest()

    def clear(self):
        with self.lock: self.saved = None

    def save(self, data, now):
        with self.lock: self.saved = (self.digest(data), now)

    def consume(self, data, now):
        with self.lock:
            if self.saved is None or self.saved[0] != self.digest(data) or not 0 <= now - self.saved[1] <= 30:
                raise ValueError('Plan expired, was modified, or did not come from this MoveIt adapter')
            self.saved = None
