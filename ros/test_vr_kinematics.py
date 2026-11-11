import math
import unittest
from vr_kinematics import FKModel, HandMapper

XML = '''<robot><link name="world"/>
<joint name="left_q" type="revolute"><parent link="world"/><child link="openarm_left_hand_tcp"/>
<origin xyz="1 2 3" rpy="0 0 0"/><axis xyz="0 0 1"/></joint>
<joint name="right_q" type="prismatic"><parent link="world"/><child link="openarm_right_hand_tcp"/>
<origin xyz="0 0 0"/><axis xyz="1 0 0"/></joint></robot>'''


class KinematicsTests(unittest.TestCase):
    def test_urdf_fk_uses_named_joints_and_origin_before_motion(self):
        model = FKModel(XML)
        left = model.tcp('left', {'left_q': math.pi / 2, 'right_q': .02})
        self.assertIsNotNone(left)
        self.assertEqual(left[0], [1., 2., 3.])
        self.assertAlmostEqual(abs(left[1][2]), math.sqrt(.5))
        self.assertEqual(model.tcp('right', {'right_q': .02})[0], [.02, 0., 0.])
        with self.assertRaises(ValueError): model.tcp('left', {})

    def test_grip_anchors_actual_tcp_and_release_clears_target(self):
        mapper = HandMapper()
        hand = dict(held=True, tracked=True, position=[0, 0, 0], quaternion=[0, 0, 0, 1])
        tcp = ([1., 2., 3.], [0., 0., 0., 1.])
        self.assertEqual(mapper.command('left', hand, tcp, True), ([0., 0., 0.], [0., 0., 0.]))
        hand['position'][2] = -1
        linear, angular = mapper.command('left', hand, tcp, True)
        self.assertEqual(linear, [.005, 0., 0.])
        self.assertEqual(angular, [0., 0., 0.])
        self.assertAlmostEqual(mapper.targets['left'][0][0], 1.05)
        hand['held'] = False
        self.assertEqual(mapper.command('left', hand, tcp, True)[0], [0., 0., 0.])
        self.assertNotIn('left', mapper.targets)
        hand['held'] = True
        self.assertEqual(mapper.command('left', hand, tcp, True)[0], [0., 0., 0.])

    def test_orientation_is_clamped_and_hand_tracking_must_be_finite(self):
        mapper = HandMapper()
        hand = dict(held=True, tracked=True, position=[0, 0, 0], quaternion=[0, 0, 0, 1])
        tcp = ([0., 0., 0.], [0., 0., 0., 1.])
        mapper.command('right', hand, tcp, True)
        hand['quaternion'] = [0, math.sin(.7), 0, math.cos(.7)]
        linear, angular = mapper.command('right', hand, tcp, True)
        self.assertLessEqual(math.sqrt(sum(v*v for v in angular)), .05 + 1e-10)
        self.assertAlmostEqual(2 * math.acos(mapper.targets['right'][1][3]), math.pi / 6)
        hand['position'][0] = float('nan')
        with self.assertRaises(ValueError): mapper.command('right', hand, tcp, True)


if __name__ == '__main__': unittest.main()
