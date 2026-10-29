import json
import tempfile
import unittest
from pathlib import Path

import real_power
from real_core import ARM_JOINTS


def pose(arm='left', value=.3):
    return {name: value for name in ARM_JOINTS[arm]}


class ParkStoreTests(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.TemporaryDirectory()
        self.path = Path(self.dir.name) / 'parked.json'
        self.store = real_power.ParkStore(str(self.path))

    def tearDown(self):
        self.dir.cleanup()

    def test_a_missing_file_reads_as_no_record(self):
        self.assertIsNone(self.store.read('left'))

    def test_write_then_read_survives_a_new_instance(self):
        self.store.write('left', pose(), 12.5)
        again = real_power.ParkStore(str(self.path))
        self.assertEqual(again.read('left'), {'pose': pose(), 'at': 12.5})
        self.assertIsNone(again.read('right'))

    def test_both_arm_records_survive_a_reopening(self):
        # 下电仍会写记录（D32：只作诊断产物，上电不再读它），所以两臂记录必须都能存活重开。
        self.store.write('left', pose(value=.2), 10.)
        self.store.write('right', pose('right', value=-.4), 20.)
        reopened = real_power.ParkStore(str(self.path))
        self.assertEqual(reopened.read('left')['pose'], pose(value=.2))
        self.assertEqual(reopened.read('right')['pose'], pose('right', value=-.4))

    def test_corrupt_or_mistyped_files_read_as_no_record(self):
        for content in ('{not json', '[]', '{"left": 3}', '{"left": {"pose": [], "at": 1}}',
                        '{"left": {"pose": {"x": 1}, "at": 1}}',
                        '{"left": {"pose": ' + json.dumps(pose()) + ', "at": "soon"}}'):
            with self.subTest(content=content):
                self.path.write_text(content, encoding='utf8')
                self.assertIsNone(real_power.ParkStore(str(self.path)).read('left'))

    def test_reading_a_file_with_non_numeric_positions_does_not_raise(self):
        self.path.write_text(json.dumps({'left': {'pose': {n: 'zero' for n in ARM_JOINTS['left']},
                                                  'at': 1.}}), encoding='utf8')
        self.assertIsNone(real_power.ParkStore(str(self.path)).read('left'))


class MotionGateTests(unittest.TestCase):
    def test_zero_target_covers_exactly_the_seven_arm_joints(self):
        self.assertEqual(real_power.zero_target('right'), {n: 0. for n in ARM_JOINTS['right']})

    def test_motion_is_blocked_unless_both_arms_are_on(self):
        both = {'left': {'state': 'on'}, 'right': {'state': 'on'}}
        self.assertEqual(real_power.motion_blocked(both), '')
        for arms in (None, {}, 'x', {'left': 'on', 'right': {'state': 'on'}}, {'left': {'state': 'on'}},
                     {'left': {'state': 'off'}, 'right': {'state': 'on'}},
                     {'left': {'state': 'fault'}, 'right': {'state': 'on'}}):
            with self.subTest(arms=arms):
                self.assertIn('断电', real_power.motion_blocked(arms))

    def test_per_arm_gate_only_refuses_the_arm_that_is_powered_off(self):
        # D13: only the dead arm blocks motion; the live arm plans and executes as usual.
        arms = {'left': {'state': 'off'}, 'right': {'state': 'on'}}
        self.assertEqual(real_power.motion_blocked(arms, 'right'), '')
        self.assertIn('断电', real_power.motion_blocked(arms, 'left'))
        self.assertIn('断电', real_power.motion_blocked(arms))          # 不传 arm：保持旧语义
        both_on = {'left': {'state': 'on'}, 'right': {'state': 'on'}}
        self.assertEqual(real_power.motion_blocked(both_on, 'left'), '')
        self.assertEqual(real_power.motion_blocked(both_on, 'right'), '')
        self.assertIn('断电', real_power.motion_blocked(both_on, 'nobody'))   # 不认识的臂：fail closed

    def test_the_per_arm_reason_names_the_selected_arm(self):
        # The operator picked the dead arm, so the refusal must say "该臂" -- "有机械臂" reads as if
        # some other arm were at fault. The no-arm path keeps the wide wording (fail-closed rule).
        arms = {'left': {'state': 'off'}, 'right': {'state': 'on'}}
        self.assertEqual(real_power.motion_blocked(arms, 'left'),
                         '该臂处于断电状态，请先上电再规划')
        self.assertEqual(real_power.motion_blocked(arms, 'right'), '')
        self.assertEqual(real_power.motion_blocked(arms),
                         '有机械臂处于断电状态，请先上电再规划')
        self.assertNotEqual(real_power.MOTION_BLOCKED_ARM_REASON, real_power.MOTION_BLOCKED_REASON)

    def test_per_arm_gate_stays_total_on_malformed_payloads(self):
        # Anything the gate cannot read as "this arm is on" must refuse, never raise.
        for arms in (None, {}, 'x', 3, {'right': 'on'}, {'right': {'state': 'fault'}},
                     {'left': 'on', 'right': 7}):
            with self.subTest(arms=arms):
                self.assertIn('断电', real_power.motion_blocked(arms, 'right'))
                self.assertIn('断电', real_power.motion_blocked(arms))
        # Here the left arm is readable and on: per-arm lets it through, while the no-arm rule
        # still refuses because the right entry cannot be judged.
        for arms in ({'left': {'state': 'on'}},
                     {'left': {'state': 'on'}, 'right': {'state': 'fault'}}):
            with self.subTest(arms=arms):
                self.assertEqual(real_power.motion_blocked(arms, 'left'), '')
                self.assertIn('断电', real_power.motion_blocked(arms, 'right'))
                self.assertIn('断电', real_power.motion_blocked(arms))

    def test_the_other_arm_warning_names_the_untrusted_pose(self):
        # D25 ②: the operator has to be told why the collision check is unreliable.
        arms = {'left': {'state': 'off'}, 'right': {'state': 'on'}}
        self.assertEqual(real_power.other_arm_warning(arms, 'right'),
                         '另一臂处于断电状态，姿态不可信，本次运动的碰撞检查不可靠')
        self.assertEqual(real_power.other_arm_warning(arms, 'left'), '')
        both_on = {'left': {'state': 'on'}, 'right': {'state': 'on'}}
        self.assertEqual(real_power.other_arm_warning(both_on, 'left'), '')
        self.assertEqual(real_power.other_arm_warning(both_on, 'right'), '')
        for arms in (None, {}, 'x', 3, {'right': 0}, {'left': {'state': 'on'}},
                     {'left': {'state': 'on'}, 'right': 'on'}):
            with self.subTest(arms=arms):
                self.assertIn('姿态不可信', real_power.other_arm_warning(arms, 'left'))
        # Symmetric: a readable-and-on right arm warns about a broken left entry, and a
        # readable-and-on left arm does not warn about a readable-and-on right one.
        self.assertIn('姿态不可信', real_power.other_arm_warning({'left': 'on', 'right': {'state': 'on'}}, 'right'))
        self.assertEqual(real_power.other_arm_warning({'left': {'state': 'on'}, 'right': {'state': 'on'}}, 'left'), '')

    def test_pose_at_zero_is_false_unless_every_arm_joint_is_within_tolerance(self):
        joints = ARM_JOINTS['left']
        at = {n: 0. for n in joints}
        self.assertTrue(real_power.pose_at_zero('left', at))
        edge = dict(at, **{joints[0]: -real_power.ZERO_TOLERANCE})
        self.assertTrue(real_power.pose_at_zero('left', edge))
        over = dict(at, **{joints[3]: real_power.ZERO_TOLERANCE * 2})
        self.assertFalse(real_power.pose_at_zero('left', over))
        missing = {n: 0. for n in joints if n != joints[6]}
        for bad in (None, {}, {n: 0. for n in ARM_JOINTS['right']}, missing):
            with self.subTest(bad=bad):
                self.assertFalse(real_power.pose_at_zero('left', bad))

    def test_pose_at_zero_fails_closed_on_anything_it_cannot_judge(self):
        # A subscriptable that is not a dict (numpy arrays behave like this):
        # reading a joint name out of it raises IndexError, never KeyError.
        class Lookup:
            def __getitem__(self, key): raise IndexError('no such index')

        self.assertIs(real_power.pose_at_zero('left', Lookup()), False)
        for bad in (None, [0.0] * 7, 'x'):
            with self.subTest(bad=bad):
                self.assertIs(real_power.pose_at_zero('left', bad), False)

        target = real_power.zero_target('left')
        self.assertEqual(sorted(target), sorted(ARM_JOINTS['left']))
        self.assertNotIn('openarm_left_finger_joint1', target)

        # Extra keys are ignored -- a live pose carries all 14 joints -- and a
        # gripper held away from zero must not make the arm "not at zero".
        pose = dict({name: 0. for name in ARM_JOINTS['left']},
                    **{'openarm_left_finger_joint%d' % i: .044 for i in range(1, 8)})
        self.assertIs(real_power.pose_at_zero('left', pose), True)
        self.assertEqual(real_power.zero_target('nobody'), {})
        self.assertIs(real_power.pose_at_zero('nobody', pose), False)


class SettledArmTests(unittest.TestCase):
    """实机回位判据：只看该臂的七关节，夹爪不参与（它的 0.001 rad/s 门槛比臂严 25 倍）。"""

    @staticmethod
    def samples(arm='left', value=0., now=100., step=.5, count=3, velocity=.001):
        stamps = [now - step * (count - 1 - i) for i in range(count)]
        return {name: [(t, value, velocity) for t in stamps] for name in ARM_JOINTS[arm]}

    def test_clean_arm_samples_count_as_settled(self):
        self.assertIs(real_power.settled_arm('left', self.samples(), 100.), True)
        self.assertIs(real_power.settled_arm('right', self.samples('right'), 100.), True)
        # 夹爪的任意噪声都不影响判定：driver 泊位后夹爪仍在小幅移动。
        noisy = self.samples()
        noisy['openarm_left_finger_joint1'] = [(99., .038, .9), (99.5, .052, -1.2), (100., .044, .7)]
        noisy['openarm_left_finger_joint2'] = [(99., .21, 3.), (99.5, .02, -3.), (100., .11, 2.)]
        self.assertIs(real_power.settled_arm('left', noisy, 100.), True)
        # 夹爪样本缺失也算静止：这条判据根本不看它。
        self.assertIs(real_power.settled_arm(
            'left', {k: v for k, v in noisy.items() if 'finger' not in k}, 100.), True)

    def test_a_drifting_or_fast_arm_joint_is_not_settled(self):
        drifting = self.samples()
        name = ARM_JOINTS['left'][3]
        drifting[name] = [(99., 0., .001), (99.5, .01, .001), (100., 0., .001)]
        self.assertIs(real_power.settled_arm('left', drifting, 100.), False)
        fast = self.samples()
        fast[ARM_JOINTS['left'][0]] = [(99., 0., .001), (99.5, 0., .08), (100., 0., .001)]
        self.assertIs(real_power.settled_arm('left', fast, 100.), False)

    def test_settled_history_is_independent_of_polling_phase(self):
        # 100 Hz feedback and a separate polling timer cannot share an exact timestamp.
        samples = self.samples(now=100., step=.01, count=151, velocity=0.)
        for delay in (.002, .009, .049, .2):
            with self.subTest(delay=delay):
                self.assertTrue(real_power.settled_arm('left', samples, 100. + delay))

    def test_polling_delay_does_not_hide_recent_motion_or_short_history(self):
        short = self.samples(now=100., step=.01, count=100, velocity=0.)
        self.assertFalse(real_power.settled_arm('left', short, 100.009))
        moving = self.samples(now=100., step=.01, count=151, velocity=0.)
        moving[ARM_JOINTS['left'][0]][-20] = (99.81, .01, .08)
        self.assertFalse(real_power.settled_arm('left', moving, 100.009))

    def test_irregular_feedback_covers_the_whole_interval(self):
        stamps = (98.8, 99.11, 99.45, 99.8, 100.12)
        samples = {name: [(t, 0., 0.) for t in stamps] for name in ARM_JOINTS['left']}
        self.assertTrue(real_power.settled_arm('left', samples, 100.129))
        # The sample just before the interval must participate in drift checks.
        samples[ARM_JOINTS['left'][0]][1] = (99.11, .01, 0.)
        self.assertFalse(real_power.settled_arm('left', samples, 100.129))

    def test_stale_thin_or_gapped_history_is_not_settled(self):
        self.assertIs(real_power.settled_arm('left', self.samples(now=99.4), 100.), False)   # 最后一个样本 0.6 s 前
        self.assertIs(real_power.settled_arm('left', self.samples(count=2), 100.), False)    # 只有两个样本
        self.assertIs(real_power.settled_arm('left', self.samples(step=.4), 100.), False)    # 覆盖不足一个窗口
        self.assertIs(real_power.settled_arm('left', self.samples(step=1.2), 100.), False)   # 相邻间隔 > 0.5 s
        self.assertIs(real_power.settled_arm('left', self.samples(velocity=None), 100.), True)  # vel 缺失跳过
        missing = self.samples(); missing.pop(ARM_JOINTS['left'][6])
        self.assertIs(real_power.settled_arm('left', missing, 100.), False)                  # 少一根臂关节

    def test_settled_arm_fails_closed_on_anything_it_cannot_read(self):
        good = self.samples()
        for bad in (None, [], 'x', {}, {'left': []}, 3):
            with self.subTest(bad=bad):
                self.assertIs(real_power.settled_arm('left', bad, 100.), False)
        self.assertIs(real_power.settled_arm('nobody', good, 100.), False)
        self.assertIs(real_power.settled_arm('left', good, None), False)
        for broken in ([('soon', 0., 0.)] * 3, [(1., 'x', 0.)] * 3, [(1., 0., 'x')] * 3,
                       [(1., float('nan'), 0.)] * 3, [None, None, None], ['x'] * 3):
            edited = self.samples(); edited[ARM_JOINTS['left'][2]] = broken
            with self.subTest(broken=broken):
                self.assertIs(real_power.settled_arm('left', edited, 100.), False)


class RestoreHelpersRemovedTests(unittest.TestCase):
    """D32：回位被删掉，只服务于它的符号必须一起消失（hasattr 就是这条改动的契约）。"""

    def test_no_restore_only_helper_survives(self):
        # 反证方式（回退时自测）：任一符号复活、或 read/write 被顺手删掉，这条立刻红。
        for name in ('valid_parked', 'PARK_RESTORE_MIN', 'ARRIVE_TOLERANCE', 'RESTORE_WAIT_S'):
            self.assertFalse(hasattr(real_power, name), name)
        for name in ('write', 'read'):
            self.assertTrue(hasattr(real_power.ParkStore, name), name)
        self.assertFalse(hasattr(real_power.ParkStore, 'clear'))


if __name__ == '__main__': unittest.main()
