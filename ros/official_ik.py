"""Official openarm_control IK on the running v1 URDF, calculation only.

No meshes or collision geometry are loaded here. MoveIt Servo owns collision
checking on the complete ROS robot. Imports stay lazy so a missing optional
dependency disables jogging without taking down power/trajectory services.
"""
import math
from pathlib import Path
import tempfile
import xml.etree.ElementTree as ET
from coordinator_core import joint_names


def numbers(text, default):
    return [float(v) for v in text.split()] if text else default


def vector(values):
    return ' '.join(str(float(v)) for v in values)


def origin(element):
    item = element.find('origin')
    return (numbers(item.get('xyz'), [0, 0, 0]), numbers(item.get('rpy'), [0, 0, 0])) if item is not None else ([0, 0, 0], [0, 0, 0])


def model_signature(xml):
    robot = ET.fromstring(xml)
    def structure(element):
        return (element.tag, tuple(sorted(element.attrib.items())),
                (element.text or '').strip(), tuple(structure(child) for child in element))
    return tuple(sorted(structure(joint) for joint in robot.findall('joint')))


def build_calculation_model(xml, destination, dora_v1_tool_frame=False):
    import numpy as np
    from scipy.spatial.transform import Rotation
    robot = ET.fromstring(xml)
    links = {item.get('name'): item for item in robot.findall('link')}
    if 'world' not in links:raise ValueError('URDF lacks world frame')
    children = {}
    for joint in robot.findall('joint'):
        children.setdefault(joint.find('parent').get('link'), []).append(joint)
    model = ET.Element('mujoco', model='openarm_web_v1_calculation')
    # The source finger inertia violates the triangle inequality. This repair
    # affects this numerical calculation model only, never the ROS URDF.
    ET.SubElement(model, 'compiler', angle='radian', fusestatic='false', balanceinertia='true')
    world = ET.SubElement(model, 'worldbody')

    def descend(parent, link_name):
        link = links[link_name]; inertial = link.find('inertial')
        if inertial is not None and parent.tag == 'body':
            position, rpy = origin(inertial); inertia = inertial.find('inertia')
            matrix = np.array([[float(inertia.get('ixx')), float(inertia.get('ixy')), float(inertia.get('ixz'))],
                               [float(inertia.get('ixy')), float(inertia.get('iyy')), float(inertia.get('iyz'))],
                               [float(inertia.get('ixz')), float(inertia.get('iyz')), float(inertia.get('izz'))]])
            rotation = Rotation.from_euler('xyz', rpy).as_matrix(); matrix = rotation @ matrix @ rotation.T
            ET.SubElement(parent, 'inertial', pos=vector(position), mass=inertial.find('mass').get('value'),
                          fullinertia=vector([matrix[0, 0], matrix[1, 1], matrix[2, 2], matrix[0, 1], matrix[0, 2], matrix[1, 2]]))
        for side in ('left', 'right'):
            if link_name == 'openarm_' + side + '_hand_tcp':
                attributes = {'name': side + '_ee_control_point', 'pos': '0 0 0', 'size': '.001'}
                if dora_v1_tool_frame:
                    # Dora's tool points along -Z; the v1 TCP points along +Z.
                    attributes['quat'] = '0 1 0 0'
                ET.SubElement(parent, 'site', **attributes)
        for joint in children.get(link_name, []):
            position, rpy = origin(joint); quat = Rotation.from_euler('xyz', rpy).as_quat()
            child_name = joint.find('child').get('link')
            body = ET.SubElement(parent, 'body', name=child_name, pos=vector(position), quat=vector(quat[[3, 0, 1, 2]]))
            kind = joint.get('type')
            if kind != 'fixed':
                if kind not in ('revolute', 'prismatic'):raise ValueError('Unsupported URDF joint: ' + kind)
                limit = joint.find('limit')
                ET.SubElement(body, 'joint', name=joint.get('name'), type='hinge' if kind == 'revolute' else 'slide',
                              axis=joint.find('axis').get('xyz'), limited='true', range=limit.get('lower') + ' ' + limit.get('upper'))
            descend(body, child_name)
    descend(world, 'world')
    actuators = ET.SubElement(model, 'actuator')
    for side in ('left', 'right'):
        for i in range(1, 8):
            ET.SubElement(actuators, 'motor', name=side + '_joint' + str(i) + '_ctrl', joint='openarm_' + side + '_joint' + str(i))
        ET.SubElement(actuators, 'motor', name=side + '_finger1_ctrl', joint='openarm_' + side + '_finger_joint1')
    ET.ElementTree(model).write(str(destination), encoding='utf-8', xml_declaration=True)
    return robot


class OfficialIK:
    dora_v1_tool_frame = False
    period = .02
    max_joint_speed = .3
    joint_speed_limits = None

    def __init__(self, xml, arm):
        if arm not in ('left', 'right'):raise ValueError('Unknown arm')
        if not ('openarm_v1.0' in xml or 'v10.urdf' in xml):raise ValueError('Official IK requires the running v1 model')
        import numpy as np
        from openarm_control import ArmSetup, Kinematics, IKParams
        self.np = np; self.arm = arm; self.active = False; self.warmed = False; self.signature = model_signature(xml)
        self.names = joint_names(arm)[:7]; self.offset = 0 if arm == 'right' else 8
        with tempfile.TemporaryDirectory(prefix='openarm-web-ik-') as folder:
            path = Path(folder) / 'model.xml'
            robot = build_calculation_model(xml, path, self.dora_v1_tool_frame)
            setup = ArmSetup.from_args(str(path), 'bimanual', 'right_ee_control_point', 'site',
                                       'left_ee_control_point', 'site', keyframe=None, origin_frame='world')
        setup.sides = [arm]
        speeds = self.joint_speed_limits or (self.max_joint_speed,) * len(self.names)
        params = IKParams(dt=self.period, max_iters=5, nullspace_cost=0.,
                          velocity_limits=dict(zip(self.names, speeds)))
        self.kin = Kinematics(setup, params)
        self.limits = {j.get('name'):(float(j.find('limit').get('lower')), float(j.find('limit').get('upper')))
                       for j in robot.findall('joint') if j.get('name') in self.names}

    def measured(self, values):
        try:result = self.np.array([values[name] for side in ('right', 'left') for name in joint_names(side)], dtype=float)
        except (KeyError, TypeError, ValueError) as exc:raise ValueError('Complete named joint feedback required') from exc
        if result.shape != (16,) or not self.np.isfinite(result).all():raise ValueError('Nonfinite joint feedback')
        for i, name in enumerate(self.names):
            low, high = self.limits[name]
            if not low <= result[self.offset+i] <= high:raise ValueError('Measured joint outside URDF limit: ' + name)
        return result

    def pose(self, values):
        measured = self.measured(values)
        return self.kin.fk_bimanual(measured[:8], measured[8:])[0 if self.arm == 'right' else 1].astype(float)

    def begin(self, values):
        self.active = False
        measured = self.measured(values); self.kin.sync(measured); self.kin.update_measured_state(measured)
        if not self.warmed:
            # Initialize the QP backend before the timed, leased control loop.
            # The neutral result is discarded and is never sent to a controller.
            self.kin.set_target(self.arm, self.pose(values))
            result = self.kin.solve()
            if result is None or result.shape != (16,) or not self.np.isfinite(result).all():raise ValueError('Official IK warmup failed')
            self.kin.sync(measured);self.kin.update_measured_state(measured);self.warmed = True
        self.orientation = self.pose(values)[3:].copy(); self.active = True

    def clear(self):
        self.active = False; self.kin.clear_measured_state()

    def step(self, values, linear):
        try:
            if not self.active:raise ValueError('Official IK session is not active')
            if len(linear) != 3 or not all(math.isfinite(v) for v in linear) or math.sqrt(sum(v*v for v in linear)) > .050001:
                raise ValueError('Invalid Cartesian velocity')
            measured = self.measured(values)
            if not any(linear):return dict.fromkeys(self.names, 0.)
            target = self.pose(values)
            target[:3] += self.np.asarray(linear) * self.period
            target[3:] = self.orientation
            # Rebase each small step on actual feedback. A delayed controller
            # never accumulates an unseen Cartesian target ahead of the robot.
            self.kin.sync(measured); self.kin.update_measured_state(measured)
            for side, offset in (('right', 0), ('left', 8)):self.kin.set_gripper(side, measured[offset+7])
            self.kin.set_target(self.arm, target); result = self.kin.solve()
            if result is None or result.shape != (16,) or not self.np.isfinite(result).all():raise ValueError('Official IK failed')
            other = 8 if self.offset == 0 else 0
            if self.np.max(self.np.abs(result[other:other+7]-measured[other:other+7])) > 1e-6:raise ValueError('Inactive arm drift in IK')
            velocity = (result[self.offset:self.offset+7]-measured[self.offset:self.offset+7])/self.period
            peak=float(self.np.max(self.np.abs(velocity)))
            if peak > self.max_joint_speed+1e-4:raise ValueError('IK exceeded joint velocity cap')
            # QP tolerances and its float32 result can slightly exceed the cap.
            # Scale the whole vector so the published cap remains strict.
            if peak > self.max_joint_speed:velocity *= self.max_joint_speed/peak
            for i, name in enumerate(self.names):
                low, high = self.limits[name]
                if not low <= result[self.offset+i] <= high:raise ValueError('IK exceeded URDF limit: ' + name)
            return {name:float(velocity[i]) for i, name in enumerate(self.names)}
        except Exception:
            self.clear();raise
