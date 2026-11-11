"""URDF forward kinematics and clutch-relative targets for the v1 VR adapter."""
import math
import xml.etree.ElementTree as ET
from vr_core import LINEAR_LIMIT, ANGULAR_LIMIT


def vector(value, length):
    if not isinstance(value, (list, tuple)) or len(value) != length:
        raise ValueError('Invalid tracking dimensions')
    if any(type(v) not in (int, float) or not math.isfinite(v) for v in value):
        raise ValueError('Nonfinite tracking')
    return list(value)


def norm(value):
    return math.sqrt(sum(v*v for v in value))


def multiply(a, b):
    x, y, z, w = a
    X, Y, Z, W = b
    return [w*X+x*W+y*Z-z*Y, w*Y-x*Z+y*W+z*X,
            w*Z+x*Y-y*X+z*W, w*W-x*X-y*Y-z*Z]


def inverse(q):
    return [-q[0], -q[1], -q[2], q[3]]


def quaternion(value):
    q = vector(value, 4)
    length = norm(q)
    if not .99 <= length <= 1.01:
        raise ValueError('Tracking quaternion is not normalized')
    return [v / length for v in q]


def rotate(q, p):
    return multiply(multiply(q, list(p)+[0.]), inverse(q))[:3]


def axis_angle(axis, angle):
    length = norm(axis)
    if length < 1e-12:
        raise ValueError('URDF joint axis is zero')
    return [v / length * math.sin(angle/2) for v in axis]+[math.cos(angle/2)]


def rotation_vector(q):
    q = quaternion(q)
    if q[3] < 0: q = [-v for v in q]
    length = norm(q[:3])
    if length < 1e-10: return [0., 0., 0.]
    angle = 2 * math.atan2(length, max(0., q[3]))
    return [v * angle / length for v in q[:3]]


def limited(v, maximum):
    length = norm(v)
    factor = min(1., maximum / length) if length else 1.
    return [x * factor for x in v]


def compose(a, b):
    position = rotate(a[1], b[0])
    return ([a[0][i]+position[i] for i in range(3)], multiply(a[1], b[1]))


class FKModel:
    def __init__(self, xml):
        root = ET.fromstring(xml)
        parents = {}
        for joint in root.findall('joint'):
            origin = joint.find('origin')
            xyz = [float(v) for v in (origin.get('xyz', '0 0 0') if origin is not None else '0 0 0').split()]
            rpy = [float(v) for v in (origin.get('rpy', '0 0 0') if origin is not None else '0 0 0').split()]
            q = multiply(multiply(axis_angle([0, 0, 1], rpy[2]), axis_angle([0, 1, 0], rpy[1])), axis_angle([1, 0, 0], rpy[0]))
            axis = joint.find('axis')
            parents[joint.find('child').get('link')] = dict(
                name=joint.get('name'), type=joint.get('type'), parent=joint.find('parent').get('link'),
                origin=(xyz, q), axis=[float(v) for v in (axis.get('xyz') if axis is not None else '1 0 0').split()])
        self.chains = {}
        for arm in ('left', 'right'):
            link = 'openarm_'+arm+'_hand_tcp'
            chain, visited = [], set()
            while link != 'world':
                if link in visited or link not in parents:
                    raise ValueError('TCP chain does not reach world: '+arm)
                visited.add(link)
                joint = parents[link]
                chain.append(joint)
                link = joint['parent']
            self.chains[arm] = list(reversed(chain))

    def tcp(self, arm, values):
        pose = ([0., 0., 0.], [0., 0., 0., 1.])
        for joint in self.chains[arm]:
            pose = compose(pose, joint['origin'])
            if joint['type'] == 'fixed': continue
            value = values.get(joint['name'])
            if type(value) not in (int, float) or not math.isfinite(value):
                raise ValueError('Joint feedback missing: '+joint['name'])
            if joint['type'] in ('revolute', 'continuous'):
                pose = compose(pose, ([0., 0., 0.], axis_angle(joint['axis'], value)))
            elif joint['type'] == 'prismatic':
                pose = compose(pose, ([value*v for v in joint['axis']], [0., 0., 0., 1.]))
            else: raise ValueError('Unsupported joint type')
        return pose


class HandMapper:
    def __init__(self):
        self.anchors = {}
        self.targets = {}

    def command(self, arm, hand, tcp, released):
        position = vector(hand.get('position'), 3)
        rotation = quaternion(hand.get('quaternion'))
        if not hand.get('held') or not released:
            self.anchors.pop(arm, None)
            self.targets.pop(arm, None)
            return ([0., 0., 0.], [0., 0., 0.])
        if not hand.get('tracked'):
            raise ValueError('Held controller lost tracking')
        if arm not in self.anchors:
            self.anchors[arm] = (position, rotation, tcp)
        start, start_rotation, origin = self.anchors[arm]
        if norm([tcp[0][i]-origin[0][i] for i in range(3)]) > .06:
            raise ValueError('Measured TCP left the practice workspace')
        delta = [-(position[2]-start[2])*.2, -(position[0]-start[0])*.2, (position[1]-start[1])*.2]
        delta = limited(delta, .05)
        target = [origin[0][i]+delta[i] for i in range(3)]
        mapping = [.5, -.5, -.5, .5]
        turn = multiply(multiply(mapping, multiply(rotation, inverse(start_rotation))), inverse(mapping))
        rotvec = limited(rotation_vector(turn), math.pi/6)
        angle = norm(rotvec)
        turn = axis_angle(rotvec, angle) if angle > 1e-10 else [0., 0., 0., 1.]
        target_rotation = multiply(turn, origin[1])
        self.targets[arm] = (target, target_rotation)
        error = [target[i]-tcp[0][i] for i in range(3)]
        linear = limited([2*v for v in error], LINEAR_LIMIT) if norm(error) > .001 else [0., 0., 0.]
        angular_error = rotation_vector(multiply(target_rotation, inverse(tcp[1])))
        angular = limited([2*v for v in angular_error], ANGULAR_LIMIT) if norm(angular_error) > .01 else [0., 0., 0.]
        return linear, angular
