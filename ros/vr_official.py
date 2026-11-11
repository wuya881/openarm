"""Official nominal position IK -> existing ROS JTCs; hardware driver unchanged."""
import math
import time
from collision_speed import collision_speed
from position_process import OfficialPositionProcess
from vr_core import ARMS, LINEAR_LIMIT, ANGULAR_LIMIT
from vr_kinematics import norm, inverse, multiply, rotation_vector
from vr_reference import names
from vr_servo import DualVRServo


class OfficialVRServo(DualVRServo):
    def __init__(self, node, jog):
        self.nominal_worker = None
        self.actual_anchors = {}
        super().__init__(node, jog)

    def status(self):
        data = super().status()
        data['backend'] = 'official-position-ik-v1'
        data['official_ik'] = self.nominal_worker.info if self.nominal_worker else None
        return data

    def nominal_values(self, measured):
        result = dict(measured)
        for arm in ARMS:result.update(zip(names(arm), self.references.targets[arm]))
        return result

    def prepare_backend(self, xml, measured):
        if self.nominal_worker:self.nominal_worker.close()
        self.nominal_worker = OfficialPositionProcess(xml, self.nominal_values(measured), measured)
        self.actual_anchors.clear()
        self.node.get_logger().info('VR_BACKEND=official-position-ik-v1 openarm_control='+self.nominal_worker.info['version'])

    def map_hand(self, arm, hand, values):
        actual = self.model.tcp(arm, values)
        if not hand.get('held') or not self.lease.released[arm]:
            self.actual_anchors.pop(arm, None)
        else:
            if arm not in self.actual_anchors:self.actual_anchors[arm] = list(actual[0])
            if norm([a-b for a,b in zip(actual[0], self.actual_anchors[arm])]) > .06:
                raise ValueError('Measured TCP left the practice workspace')
        return self.mapper.command(arm, hand, self.model.tcp(arm, self.nominal_values(values)), self.lease.released[arm])

    def on_command(self, message):
        super().on_command(message)
        with self.node.guard:
            # No private Servo output is ever a candidate in this backend.
            # Retain a short neutral clutch interval without waiting for caches.
            self.prime_until = None

    def send_twist(self, arm, linear, angular):
        # Keep the existing private collision monitor alive, with zero motion.
        super().send_twist(arm, [0.]*3, [0.]*3)

    def relay(self, arm, message):
        # Cached Servo trajectories cannot enter the nominal position path.
        return

    def current_candidate(self, held, epoch, token, at):
        now = time.monotonic()
        self.lease.velocities(now)
        return (self.lease.phase == 'active' and self.lease.token == token and self.epoch == epoch and
                tuple(a for a in ARMS if self.lease.hands.get(a,{}).get('held')) == held and
                0 <= now-at < .1)

    def validate_positions(self, targets, reference, dt):
        candidate = dict(reference)
        for arm, values in targets.items():
            if len(values)!=7 or any(type(v) not in (int,float) or not math.isfinite(v) for v in values):
                raise ValueError('Invalid official IK joint output')
            for name,value in zip(names(arm),values):
                low,high,speed = self.node.model.limits[name]
                if not low <= value <= high or abs(value-reference[name]) > min(speed,.3)*dt+1e-8:
                    raise ValueError('Official IK joint output exceeded step/limit: '+name)
                candidate[name] = value
        for arm in targets:
            before,after = self.model.tcp(arm,reference), self.model.tcp(arm,candidate)
            if (norm([a-b for a,b in zip(after[0],before[0])]) > LINEAR_LIMIT*dt+1e-8 or
                    norm(rotation_vector(multiply(after[1],inverse(before[1])))) > ANGULAR_LIMIT*dt+1e-8):
                raise ValueError('Official IK Cartesian output exceeded practice speed')

    def forward_pair(self):
        with self.node.guard:
            now = time.monotonic()
            held = tuple(a for a in ARMS if self.lease.hands.get(a,{}).get('held'))
            if self.starting or self.lease.phase != 'active' or not held or now-self.last_forward < .02:return
            for arm in held:
                clutch = self.clutch.get(arm)
                if not clutch or now-clutch['at'] < .08:return
                clutch['ready'] = True
            at, epoch, token = now, self.epoch, self.lease.token
            values = self.feedback()
            reference = self.nominal_values(values)
            dt = min(.02, min(now-self.references.sent[a] for a in held))
            # Collision proximity slows nominal progress, never increases it.
            dt *= min(collision_speed(self.jog.collision_scales[a])['effective_scale'] for a in held)
            if dt <= 0:return
            goals = {a:([*self.mapper.targets[a][0]], [*self.mapper.targets[a][1]]) for a in held}
            self.forward_stage = '官方 IK 位置求解'
        targets = self.nominal_worker.solve(reference, values, goals, dt)
        with self.node.guard:
            if not self.current_candidate(held,epoch,token,at):return
            if set(targets) != set(held):raise ValueError('Official IK arm output mismatch')
            self.validate_positions(targets, reference, dt)
            values = self.feedback()
            proposal = self.references.prepare_positions(targets, values, self.node.model.limits, time.monotonic())
            commands = {a:self.command_message(a,p) for a,p in proposal.items()}
            collision_messages = dict(commands)
            for arm in ARMS:
                if arm not in held:
                    collision_messages[arm] = self.command_message(arm,dict(
                        start=self.references.predicted(arm,time.monotonic()), end=self.references.targets[arm]))
            checked_values = dict(values)
            self.forward_stage = '官方 IK 双臂组合碰撞校验'
        self.check_combined(collision_messages, checked_values)
        with self.node.guard:
            if not self.current_candidate(held,epoch,token,at):return
            values = self.feedback()
            if set(values)!=set(checked_values) or any(
                    abs(values[n]-checked_values[n]) > (.0001 if 'finger' in n else .001) for n in values):
                self.forward_stage = '碰撞查询期间关节反馈变化'
                return
            if not self.references.confirm(proposal, values, time.monotonic()):return
            for arm in held:
                self.jog.outputs[arm].publish(commands[arm])
                self.references.commit(arm, proposal[arm], time.monotonic())
            self.last_forward = time.monotonic()
            self.forward_stage = '等待下一组官方 IK 位置目标'

    def finish_backend(self):
        with self.node.guard:
            previous, self.nominal_worker = self.nominal_worker, None
        if previous:previous.close()
