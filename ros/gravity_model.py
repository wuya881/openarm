"""Read-only URDF gravity model, SI units, with no ROS or actuator dependency.

Returns dU/dq: generalized effort needed to oppose gravity at rest. This is
URDF-coordinate effort, NOT calibrated motor torque. Fixed bodies and mimic
derivatives are included. No OpenArmX motor signs or hardware constants used.
"""
import math
import xml.etree.ElementTree as ET

from vr_kinematics import axis_angle, compose, multiply, rotate


def finite(value):
    number = float(value)
    if not math.isfinite(number):
        raise ValueError('Nonfinite URDF/feedback value')
    return number


def triple(value):
    result = [finite(v) for v in value.split()]
    if len(result) != 3:
        raise ValueError('URDF vector must have three components')
    return result


def origin(element):
    if element is None:
        return ([0., 0., 0.], [0., 0., 0., 1.])
    xyz, rpy = triple(element.get('xyz', '0 0 0')), triple(element.get('rpy', '0 0 0'))
    q = multiply(multiply(axis_angle([0, 0, 1], rpy[2]),
                          axis_angle([0, 1, 0], rpy[1])), axis_angle([1, 0, 0], rpy[0]))
    return xyz, q


class GravityModel:
    def __init__(self, xml):
        try:
            robot = ET.fromstring(xml)
            self._parse(robot)
        except (ET.ParseError, TypeError, AttributeError, KeyError) as exc:
            raise ValueError('Malformed URDF: '+str(exc)) from exc

    def _parse(self, robot):
        if robot.tag != 'robot':
            raise ValueError('Expected expanded URDF robot')
        self.links, self.joints = {}, {}
        self.missing_inertial_links, self.zero_mass_links = [], []
        for link in robot.findall('link'):
            name = link.attrib['name']
            if name in self.links:
                raise ValueError('Duplicate link: '+name)
            inertial = link.find('inertial')
            mass, com = 0., [0., 0., 0.]
            if inertial is None:
                self.missing_inertial_links.append(name)
            else:
                mass = finite(inertial.find('mass').attrib['value'])
                com = origin(inertial.find('origin'))[0]
                if mass < 0:
                    raise ValueError('Negative mass: '+name)
                if mass == 0:
                    self.zero_mass_links.append(name)
            self.links[name] = (mass, com)
        children = {}
        for element in robot.findall('joint'):
            name, kind = element.attrib['name'], element.attrib['type']
            parent, child = element.find('parent').attrib['link'], element.find('child').attrib['link']
            if name in self.joints or child in children:
                raise ValueError('Duplicate joint or multiple parents: '+name)
            if parent not in self.links or child not in self.links:
                raise ValueError('Unknown joint link: '+name)
            if kind not in ('fixed', 'revolute', 'continuous', 'prismatic'):
                raise ValueError('Unsupported joint type: '+kind)
            axis_node = element.find('axis')
            axis = triple(axis_node.get('xyz', '1 0 0') if axis_node is not None else '1 0 0')
            length = math.sqrt(sum(v*v for v in axis))
            if not math.isfinite(length) or length < 1e-12:
                raise ValueError('Invalid joint axis: '+name)
            mimic_node = element.find('mimic')
            mimic = None
            if mimic_node is not None:
                if kind == 'fixed':
                    raise ValueError('Fixed joint cannot mimic')
                mimic = (mimic_node.attrib['joint'], finite(mimic_node.get('multiplier', '1')),
                         finite(mimic_node.get('offset', '0')))
            self.joints[name] = dict(name=name, kind=kind, parent=parent, child=child,
                origin=origin(element.find('origin')), axis=[v/length for v in axis], mimic=mimic)
            children[child] = name
        roots = set(self.links)-set(children)
        if len(roots) != 1:
            raise ValueError('URDF must have one connected root')
        self.root = roots.pop()
        self.order, seen = [], {self.root}
        pending = list(self.joints.values())
        while pending:
            ready = [j for j in pending if j['parent'] in seen]
            if not ready:
                raise ValueError('Disconnected or cyclic URDF')
            for joint in ready:
                if joint['child'] in seen:
                    raise ValueError('Cyclic URDF')
                self.order.append(joint)
                seen.add(joint['child'])
                pending.remove(joint)
        self.independent_joints = [j['name'] for j in self.order
                                   if j['kind'] != 'fixed' and j['mimic'] is None]
        # Resolve the mimic graph independently of kinematic traversal order.
        self.dependencies = {}
        def resolve(name, visiting):
            if name in self.dependencies:
                return self.dependencies[name]
            if name in visiting or name not in self.joints or self.joints[name]['kind'] == 'fixed':
                raise ValueError('Invalid/cyclic mimic source: '+name)
            mimic = self.joints[name]['mimic']
            if mimic is None:
                dependency = (name, 1., 0.)
            else:
                source, scale, offset = resolve(mimic[0], visiting | {name})
                dependency = (source, scale*mimic[1], offset*mimic[1]+mimic[2])
                if not all(math.isfinite(v) for v in dependency[1:]):
                    raise ValueError('Mimic transform overflow')
            self.dependencies[name] = dependency
            return dependency
        for joint in self.order:
            if joint['kind'] != 'fixed':
                resolve(joint['name'], set())

    def _poses(self, positions):
        values = {}
        for name in self.independent_joints:
            if name not in positions:
                raise ValueError('Joint feedback missing: '+name)
            values[name] = finite(positions[name])
        poses = {self.root: ([0., 0., 0.], [0., 0., 0., 1.])}
        ancestors = {self.root: []}
        for joint in self.order:
            pose = compose(poses[joint['parent']], joint['origin'])
            chain = list(ancestors[joint['parent']])
            if joint['kind'] != 'fixed':
                source, scale, offset = self.dependencies[joint['name']]
                value = values[source]*scale+offset
                axis = rotate(pose[1], joint['axis'])
                chain.append((joint['kind'], source, scale, pose[0], axis))
                motion = (([value*v for v in joint['axis']], [0., 0., 0., 1.])
                          if joint['kind'] == 'prismatic' else
                          ([0., 0., 0.], axis_angle(joint['axis'], value)))
                pose = compose(pose, motion)
            poses[joint['child']] = pose
            ancestors[joint['child']] = chain
        return poses, ancestors

    def potential(self, positions, gravity=(0., 0., -9.81)):
        gravity = triple(' '.join(str(v) for v in gravity))
        poses, _ = self._poses(positions)
        total = 0.
        for name, (mass, com) in self.links.items():
            world_com = compose(poses[name], (com, [0., 0., 0., 1.]))[0]
            total -= mass*sum(gravity[i]*world_com[i] for i in range(3))
        if not math.isfinite(total):
            raise ValueError('Potential overflow')
        return total

    def torques(self, positions, gravity=(0., 0., -9.81)):
        gravity = triple(' '.join(str(v) for v in gravity))
        poses, ancestors = self._poses(positions)
        efforts = dict.fromkeys(self.independent_joints, 0.)
        for name, (mass, com) in self.links.items():
            world_com = compose(poses[name], (com, [0., 0., 0., 1.]))[0]
            for kind, source, scale, pivot, axis in ancestors[name]:
                delta = [world_com[i]-pivot[i] for i in range(3)]
                jacobian = axis if kind == 'prismatic' else [
                    axis[1]*delta[2]-axis[2]*delta[1], axis[2]*delta[0]-axis[0]*delta[2],
                    axis[0]*delta[1]-axis[1]*delta[0]]
                efforts[source] -= scale*mass*sum(gravity[i]*jacobian[i] for i in range(3))
        if not all(math.isfinite(v) for v in efforts.values()):
            raise ValueError('Gravity computation overflow')
        return efforts


def joint_snapshot(names, positions, efforts, stamp_ns, now_ns, max_age):
    """Validate a single coherent JointState sample using its ROS-clock stamp."""
    if not names or len(set(names)) != len(names) or len(names) != len(positions):
        raise ValueError('Empty, duplicate or incomplete JointState')
    if stamp_ns <= 0:
        raise ValueError('JointState has no valid timestamp')
    age = (now_ns-stamp_ns)/1e9
    if age < -.05 or age > max_age:
        raise ValueError('JointState stale or future timestamp: %.3fs' % age)
    values = dict(zip(names, (finite(v) for v in positions)))
    # Optional effort feedback may be absent, but never silently map a short array.
    if efforts and len(efforts) != len(names):
        raise ValueError('Incomplete effort feedback')
    measured = dict(zip(names, (finite(v) for v in efforts)))
    return values, measured, age
