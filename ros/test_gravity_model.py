"""Independent gravity checks: sign, units, fixed payload and world rotation."""
import math
from pathlib import Path
import unittest

from gravity_model import GravityModel, joint_snapshot


def pendulum(extra='', base_rpy='0 0 0', mass='2', com='1 0 0', axis='0 1 0'):
    return '''<robot name="test"><link name="world"/><link name="base"/>
    <joint name="mount" type="fixed"><parent link="world"/><child link="base"/>
    <origin rpy="%s"/></joint><link name="bob"><inertial><mass value="%s"/>
    <origin xyz="%s"/></inertial></link><joint name="hinge" type="revolute">
    <parent link="base"/><child link="bob"/><axis xyz="%s"/></joint>%s</robot>''' % (
        base_rpy, mass, com, axis, extra)


class GravityTests(unittest.TestCase):
    def test_horizontal_pendulum_compensation_opposes_downward_fall(self):
        model = GravityModel(pendulum())
        self.assertAlmostEqual(model.torques({'hinge': 0})['hinge'], -19.62, places=8)
        self.assertAlmostEqual(model.torques({'hinge': math.pi})['hinge'], 19.62, places=8)
        self.assertAlmostEqual(model.torques({'hinge': math.pi/2})['hinge'], 0, places=8)

    def test_mount_rotation_is_in_world_frame(self):
        model = GravityModel(pendulum(base_rpy='3.141592653589793 0 0'))
        self.assertAlmostEqual(model.torques({'hinge': 0})['hinge'], 19.62, places=8)

    def test_fixed_tool_mass_and_offset_contribute(self):
        tool = '''<link name="tool"><inertial><mass value="3"/>
        <origin xyz="1 0 0"/></inertial></link><joint name="tool_mount" type="fixed">
        <parent link="bob"/><child link="tool"/><origin xyz="1 0 0"/></joint>'''
        model = GravityModel(pendulum(tool))
        self.assertAlmostEqual(model.torques({'hinge': 0})['hinge'], -78.48, places=8)

    def test_mimic_offset_and_derivative_are_both_applied(self):
        extra = '''<link name="finger"><inertial><mass value="1"/>
        <origin xyz="1 0 0"/></inertial></link><joint name="mirror" type="revolute">
        <parent link="bob"/><child link="finger"/><axis xyz="0 1 0"/>
        <mimic joint="hinge" multiplier="-1" offset="1.5707963267948966"/></joint>'''
        # Finger is always vertical in world (hinge + mirror = pi/2), hence dU/dq=0.
        model = GravityModel(pendulum(extra))
        self.assertAlmostEqual(model.torques({'hinge': .3})['hinge'], -19.62*math.cos(.3), places=8)

    def test_prismatic_compensation_is_force_in_newtons(self):
        xml = pendulum(com='0 0 0', axis='0 0 2').replace('type="revolute"', 'type="prismatic"')
        self.assertAlmostEqual(GravityModel(xml).torques({'hinge': .2})['hinge'], 19.62, places=8)

    def test_invalid_inertial_or_tree_is_rejected(self):
        for xml in (pendulum(mass='nan'), pendulum(mass='-1'), pendulum(com='1 2'),
                    pendulum(axis='0 0 0'), pendulum().replace('link="world"', 'link="absent"'),
                    pendulum().replace('</robot>', '<link name="orphan"/></robot>')):
            with self.subTest(xml=xml), self.assertRaises(ValueError):
                GravityModel(xml)

    def test_missing_joint_feedback_and_nonfinite_are_rejected(self):
        for positions in ({}, {'hinge': float('nan')}):
            with self.assertRaises(ValueError):
                GravityModel(pendulum()).torques(positions)

    def test_missing_and_zero_masses_are_diagnosed(self):
        model = GravityModel(pendulum(mass='0'))
        self.assertIn('bob', model.zero_mass_links)
        self.assertIn('world', model.missing_inertial_links)
        self.assertEqual(model.torques({'hinge': 0})['hinge'], 0)

    def test_snapshot_rejects_stale_future_duplicate_and_incomplete_data(self):
        for names, positions, stamp, now in ((['q'], [1], 1, 2000000000),
                (['q'], [1], 3000000000, 2000000000), (['q','q'], [1,2], 1, 1),
                (['q'], [], 1, 1), (['q'], [float('inf')], 1, 1), (['q'], [1], 0, 1)):
            with self.subTest(names=names, stamp=stamp), self.assertRaises(ValueError):
                joint_snapshot(names, positions, [], stamp, now, .5)
        positions, efforts, age = joint_snapshot(['q'], [1], [2], 1000000000, 1100000000, .5)
        self.assertEqual(positions, {'q': 1})
        self.assertEqual(efforts, {'q': 2})
        self.assertAlmostEqual(age, .1)

    def test_real_saved_urdf_matches_independent_potential_difference(self):
        path = Path(__file__).resolve().parent.parent/'docs/references/runtime-robot_state_publisher.urdf'
        model = GravityModel(path.read_text(encoding='utf-8'))
        positions = {name: .17 for name in model.independent_joints}
        result = model.torques(positions)
        for name in model.independent_joints:
            plus, minus = dict(positions), dict(positions)
            plus[name] += 1e-5
            minus[name] -= 1e-5
            numerical = (model.potential(plus)-model.potential(minus))/2e-5
            self.assertAlmostEqual(result[name], numerical, places=5, msg=name)

    def test_live_report_requires_world_frame_and_all_fourteen_arm_joints(self):
        from gravity_preview import build_report
        with self.assertRaises(ValueError):
            build_report(pendulum(), {'hinge': 0}, {}, .1)
        path = Path(__file__).resolve().parent.parent/'docs/references/runtime-robot_state_publisher.urdf'
        xml = path.read_text(encoding='utf-8')
        model = GravityModel(xml)
        positions = {name: 0. for name in model.independent_joints}
        report = build_report(xml, positions, {}, .1)
        self.assertEqual(len(report['joints']), 14)
        self.assertFalse(report['gravity_enabled'])
        self.assertTrue(all(row['measured_effort_Nm'] is None for row in report['joints']))
        self.assertGreater(report['arm_descendant_mass_kg']['left'], 1.)
        self.assertAlmostEqual(report['arm_descendant_mass_kg']['left'], report['arm_descendant_mass_kg']['right'], places=12)
        with self.assertRaises(ValueError):
            build_report(xml.replace('name="world"', 'name="earth"').replace('link="world"', 'link="earth"'), positions, {}, .1)
        positions.pop('openarm_left_joint4')
        with self.assertRaises(ValueError):
            build_report(xml, positions, {}, .1)


if __name__ == '__main__':
    unittest.main()
