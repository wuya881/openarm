"""Admission of official WebXR raw frames into the existing v1 ROS contract."""
import collections
import math

ARMS = ('left', 'right')
INPUT_MAX_AGE = .08


def finite(value):
    return type(value) in (int, float) and math.isfinite(value)


def hand(payload, arm):
    pose = payload.get('pose_'+arm)
    grip = payload.get('grip_'+arm)
    if not isinstance(pose, dict) or not finite(grip) or not 0 <= grip <= 1:
        raise ValueError('等待两只手柄的姿态和握持键')
    position = [pose.get(key) for key in ('x', 'y', 'z')]
    quaternion = [pose.get(key) for key in ('qx', 'qy', 'qz', 'qw')]
    if not all(finite(v) for v in position+quaternion) or any(abs(v)>20 for v in position):
        raise ValueError('手柄姿态无效')
    norm = math.sqrt(sum(v*v for v in quaternion))
    if not .9 <= norm <= 1.1:
        raise ValueError('手柄旋转无效')
    return dict(held=grip>.7, tracked=True, position=position, quaternion=[v/norm for v in quaternion])


class FrameStream:
    def __init__(self):
        self.reset()

    def reset(self):
        self.latest = None
        self.received = float('-inf')
        self.last_sequence = self.sent_sequence = -1
        self.source_time = -1.
        self.space = None
        self.released_since = None
        self.challenges = collections.deque(maxlen=8)

    def accept(self, payload, now):
        try:
            if not isinstance(payload, dict) or payload.get('type') != 'frame':
                raise ValueError('WebXR帧格式无效')
            sequence = payload.get('sequence')
            if type(sequence) is not int or sequence < 1:
                raise ValueError('WebXR帧序号无效')
            if sequence <= self.last_sequence:
                return False
            source_time = payload.get('time')
            if not finite(source_time) or source_time < self.source_time:
                raise ValueError('WebXR时间戳无效')
            if payload.get('visibility') != 'visible':
                raise ValueError('头显视图未就绪或系统菜单已打开')
            space = payload.get('space_id')
            if not isinstance(space,str) or not 1 <= len(space) <= 100 or (self.space and self.space != space):
                raise ValueError('头显参考空间变化，请重新打开页面')
            hands = {arm:hand(payload,arm) for arm in ARMS}
            continuous = self.fresh(now)
            if any(h['held'] for h in hands.values()):
                self.released_since = None
            elif self.released_since is None or not continuous:
                self.released_since = now
            self.space, self.last_sequence, self.source_time = space, sequence, source_time
            self.latest = dict(sequence=sequence,hands=hands,challenge=payload.get('ros_challenge'))
            self.received = now
            return True
        except ValueError:
            self.latest = None
            self.released_since = None
            raise

    def fresh(self, now):
        return self.latest is not None and 0 <= now-self.received < INPUT_MAX_AGE

    def ready(self, now):
        return self.fresh(now) and self.released_since is not None and now-self.released_since >= .3

    def challenge(self, value, now):
        if isinstance(value,str) and value and not any(value==item[0] for item in self.challenges):
            self.challenges.append((value,now))

    def command(self, control, now, first=False):
        if not self.fresh(now) or self.latest['sequence'] <= self.sent_sequence:
            return None
        if not all(control.get(key) is not None for key in ('token','session','generation','model_hash')):
            return None
        if first:
            if any(h['held'] for h in self.latest['hands'].values()): return None
            challenge = control.get('challenge')
        else:
            challenge = self.latest['challenge']
            if not any(value==challenge and 0<=now-created<.25 for value,created in self.challenges): return None
        if not isinstance(challenge,str) or not challenge: return None
        self.sent_sequence = self.latest['sequence']
        return dict(token=control['token'],session=control['session'],generation=control['generation'],
                    model_hash=control['model_hash'],challenge=challenge,seq=self.sent_sequence,
                    space=self.space,hands=self.latest['hands'])
