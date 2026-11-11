import copy
import types
import unittest
import real_core

def grip_path(arm='right'):
    return {'joint_trajectory': {'joint_names': ['openarm_%s_finger_joint1' % arm], 'points': [
        {'positions': [0.], 'time_from_start': {'sec': 0, 'nanosec': 0}},
        {'positions': [.044], 'time_from_start': {'sec': 5, 'nanosec': 0}}]}}

class GripperTrajectoryTests(unittest.TestCase):
    def setUp(self):
        self.limits = {'openarm_right_finger_joint1': (0., .044, .02)}
        self.pose = {'openarm_right_finger_joint1': 0.}

    def test_valid_gripper_path_has_a_separate_validator_while_arm_validator_stays_strict(self):
        self.assertEqual(real_core.validate_gripper_trajectory(grip_path(), self.limits, self.pose, 'right'), 5.)
        with self.assertRaises(ValueError): real_core.validate_trajectory(grip_path(), self.limits, self.pose)

    def test_gripper_rejects_wrong_arm_mixed_duplicates_dimensions_bounds_speed_and_stale_start(self):
        for change in ('arm', 'mixed', 'duplicate', 'dimension', 'bounds', 'speed', 'start', 'effort'):
            data = grip_path(); jt = data['joint_trajectory']; pose = dict(self.pose)
            if change == 'arm': jt['joint_names'] = ['openarm_left_finger_joint1']
            if change == 'mixed': jt['joint_names'].append('openarm_right_joint1')
            if change == 'duplicate': jt['joint_names'] *= 2
            if change == 'dimension': jt['points'][1]['positions'].append(0.)
            if change == 'bounds': jt['points'][1]['positions'] = [.05]
            if change == 'speed': jt['points'][1]['time_from_start']['sec'] = 1
            if change == 'start': pose['openarm_right_finger_joint1'] = .001
            if change == 'effort': jt['points'][1]['effort'] = [1.]
            with self.subTest(change=change), self.assertRaises(ValueError):
                real_core.validate_gripper_trajectory(data, self.limits, pose, 'right')
