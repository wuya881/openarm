"""Transport-independent admission and expiry for a coordinated VR session."""
import math
import uuid

ARMS = ('left', 'right')
LINEAR_LIMIT = .005
ANGULAR_LIMIT = .05
HEARTBEAT_TIMEOUT = .25


def bounded_vector(value, limit):
    if not isinstance(value, list) or len(value) != 3:
        raise ValueError('Expected a three-dimensional velocity')
    if any(type(v) not in (int, float) or not math.isfinite(v) for v in value):
        raise ValueError('Nonfinite velocity')
    if math.sqrt(sum(v * v for v in value)) > limit + 1e-10:
        raise ValueError('Velocity exceeds practice limit')
    return list(value)


class VRLease:
    def __init__(self):
        self.phase = 'stopped'
        self.reason = ''
        self.token = self.session = self.generation = self.model_hash = None
        self.received = 0.
        self.seq = 0
        self.released = {arm: False for arm in ARMS}
        self.hands = {}

    def start(self, session, generation, model_hash, now):
        if self.phase != 'stopped':
            raise ValueError('VR session is already owned or its stop is unconfirmed')
        self.token = str(uuid.uuid4())
        self.session, self.generation, self.model_hash = session, generation, model_hash
        self.received, self.seq = now, 0
        self.released = {arm: False for arm in ARMS}
        self.hands = {}
        self.reason, self.phase = '', 'armed'
        return self.token

    def command(self, message, now):
        self.velocities(now)
        if self.phase not in ('armed', 'active') or not isinstance(message, dict):
            return False
        if any(message.get(key) != getattr(self, key) for key in ('token', 'session', 'generation', 'model_hash')):
            return False
        seq = message.get('seq')
        if type(seq) is not int or seq <= self.seq:
            return False
        hands = message.get('hands')
        if not isinstance(hands, dict) or set(hands) != set(ARMS):
            return False
        admitted = {}
        try:
            for arm in ARMS:
                hand = hands[arm]
                if not isinstance(hand, dict) or type(hand.get('held')) is not bool or type(hand.get('tracked')) is not bool:
                    return False
                linear = bounded_vector(hand.get('linear'), LINEAR_LIMIT)
                angular = bounded_vector(hand.get('angular'), ANGULAR_LIMIT)
                if hand['held'] and not hand['tracked']:
                    self.stop('手柄追踪丢失')
                    return False
                admitted[arm] = dict(held=hand['held'], linear=linear, angular=angular)
        except ValueError:
            return False
        for arm in ARMS:
            if not admitted[arm]['held']:
                self.released[arm] = True
            admitted[arm]['held'] = admitted[arm]['held'] and self.released[arm]
        self.hands = admitted
        self.received, self.seq = now, seq
        self.phase = 'active' if any(hand['held'] for hand in admitted.values()) else 'armed'
        return True

    def velocities(self, now):
        if self.phase in ('armed', 'active') and now - self.received >= HEARTBEAT_TIMEOUT:
            self.stop('VR输入心跳过期')
        result = {}
        for arm in ARMS:
            hand = self.hands.get(arm, {})
            moving = self.phase == 'active' and hand.get('held')
            result[arm] = (list(hand['linear']), list(hand['angular'])) if moving else ([0., 0., 0.], [0., 0., 0.])
        return result

    def stop(self, reason):
        if self.phase in ('armed', 'active', 'stopping'):
            self.phase, self.reason = 'stopping', reason
            self.hands = {}

    def fault(self, reason):
        self.phase, self.reason, self.hands = 'fault', reason, {}

    def confirm_stopped(self):
        if self.phase != 'stopping':
            raise ValueError('No VR stop is awaiting confirmation')
        self.phase, self.hands = 'stopped', {}

    def status(self):
        return dict(phase=self.phase, reason=self.reason, token=self.token,
                    session=self.session, generation=self.generation, model_hash=self.model_hash,
                    seq=self.seq, linear_limit=LINEAR_LIMIT, angular_limit=ANGULAR_LIMIT,
                    hands={arm: bool(self.hands.get(arm, {}).get('held')) for arm in ARMS})
