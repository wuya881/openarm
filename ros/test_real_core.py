import copy
import unittest
from pathlib import Path

import real_core
from real_core import PlanStore, RealModel, validate_hardware, validate_trajectory
validate_context = getattr(real_core, 'validate_context', None)


def hardware():
    return [{'name': 'openarm_' + arm + '_hardware_interface',
             'class_type': 'openarm_hardware/OpenArmHW', 'state': 'active'}
            for arm in ('left', 'right')]


def trajectory(arm='left'):
    return {'joint_trajectory': {
        'joint_names': ['openarm_%s_joint%d' % (arm, i) for i in range(1, 8)],
        'points': [{'positions': [0.] * 7, 'velocities': [0.] * 7,
                    'time_from_start': {'sec': 0, 'nanosec': 0}},
                   {'positions': [.02] + [0.] * 6, 'velocities': [0.] * 7,
                    'time_from_start': {'sec': 2, 'nanosec': 0}}]},
        'multi_dof_joint_trajectory': {'points': []}}


class RealCoreTests(unittest.TestCase):
    def setUp(self):
        self.assertIsNotNone(RealModel, 'Real hardware policy is not implemented')
        xml = (Path(__file__).parents[1] / 'public/model/openarm.urdf').read_text(encoding='utf8')
        import xml.etree.ElementTree as ET
        root = ET.fromstring(xml)
        for arm, can in [('left', 'can0'), ('right', 'can1')]:
            hw = root.find("ros2_control[@name='openarm_%s_hardware_interface']/hardware" % arm)
            hw.find('plugin').text = 'openarm_hardware/OpenArmHW'
            for key, value in [('can_interface', can), ('arm_prefix', arm + '_'), ('can_fd', 'true')]:
                ET.SubElement(hw, 'param', name=key).text = value
        self.xml = ET.tostring(root, encoding='unicode')
        self.model = RealModel(self.xml)
        self.pose = {n: 0. for n in trajectory()['joint_trajectory']['joint_names']}

    def test_accepts_only_original_hardware_classes(self):
        validate_hardware(hardware())
        for change in ('mock', 'duplicate'):
            hw = hardware()
            if change == 'mock': hw[0]['class_type'] = 'mock_components/GenericSystem'
            else: hw.append(hw[0])
            with self.subTest(change=change), self.assertRaises(ValueError): validate_hardware(hw)

    def test_rejects_a_non_original_driver_by_name(self):
        hw = hardware(); hw[0]['class_type'] = 'mock_components/GenericSystem'
        with self.assertRaisesRegex(ValueError, 'Both hardware components must be the original OpenArmHW driver'):
            validate_hardware(hw)

    def test_rejects_swapped_can_mapping(self):
        with self.assertRaises(ValueError): RealModel(self.xml.replace('can0', 'can1'))

    def test_model_provides_real_joint_limits(self):
        self.assertEqual(self.model.limits['openarm_left_joint4'][0], 0.)
        self.assertGreater(self.model.limits['openarm_left_joint4'][1], 2.)

    def test_planning_start_corrects_only_small_selected_arm_boundary_error(self):
        name = 'openarm_right_joint4'
        pose = dict(self.pose, **{n: 0. for n in trajectory('right')['joint_trajectory']['joint_names']})
        pose.update({name: -.0005722133211261138, 'openarm_left_joint4': -.0004,
                     'openarm_right_finger_joint1': -.0004})
        before = dict(pose)
        prepare = getattr(real_core, 'planning_start', None)
        self.assertTrue(callable(prepare), 'A separate bounded planning-state copy is required')
        start = prepare(pose, self.model.limits, 'right')
        self.assertEqual(start[name], 0.)
        self.assertEqual(start['openarm_left_joint4'], -.0004)
        self.assertEqual(start['openarm_right_finger_joint1'], -.0004)
        self.assertEqual(pose, before)
        data = trajectory('right')
        self.assertEqual(validate_trajectory(data, self.model.limits, pose, arm='right'), 2.)
        # Correcting a planning request must never legalize an out-of-bounds trajectory.
        data['joint_trajectory']['points'][0]['positions'][3] = pose[name]
        with self.assertRaisesRegex(ValueError, 'Trajectory exceeds joint limits'):
            validate_trajectory(data, self.model.limits, pose, arm='right')

    def test_planning_start_rejects_large_missing_or_invalid_measured_positions(self):
        prepare = getattr(real_core, 'planning_start', None)
        self.assertTrue(callable(prepare), 'A separate bounded planning-state copy is required')
        name = 'openarm_left_joint4'
        for value in (-.002, self.model.limits[name][1] + .002, float('nan'), float('inf'), None):
            pose = dict(self.pose); pose[name] = value
            with self.subTest(value=value), self.assertRaises(ValueError):
                prepare(pose, self.model.limits, 'left')
        with self.assertRaises(ValueError): prepare({}, self.model.limits, 'left')
        with self.assertRaises(ValueError): prepare(self.pose, self.model.limits, 'other')

    def test_planning_start_corrects_small_upper_boundary_error(self):
        prepare = getattr(real_core, 'planning_start', None)
        self.assertTrue(callable(prepare), 'A separate bounded planning-state copy is required')
        name = 'openarm_left_joint4'; hi = self.model.limits[name][1]
        pose = dict(self.pose); pose[name] = hi + .0006
        self.assertEqual(prepare(pose, self.model.limits, 'left')[name], hi)
        self.assertEqual(pose[name], hi + .0006)

    def test_accepts_complete_named_left_trajectory(self):
        self.assertEqual(validate_trajectory(trajectory(), self.model.limits, self.pose), 2.)

    def test_accepts_complete_named_right_trajectory(self):
        data = trajectory('right'); pose = {name: 0. for name in data['joint_trajectory']['joint_names']}
        self.assertEqual(validate_trajectory(data, self.model.limits, pose), 2.)

    def test_rejects_planner_response_for_the_wrong_requested_arm(self):
        with self.assertRaises(ValueError):
            validate_trajectory(trajectory(), self.model.limits, self.pose, arm='right')

    def test_rejects_mixed_arm_gripper_and_duplicate_joint_targets(self):
        for name in ('openarm_right_joint1', 'openarm_left_finger_joint1', 'openarm_left_joint2'):
            data = trajectory(); data['joint_trajectory']['joint_names'][0] = name
            with self.subTest(name=name), self.assertRaises(ValueError):
                validate_trajectory(data, self.model.limits, self.pose)

    def test_rejects_combined_bimanual_trajectory(self):
        data = trajectory(); data['joint_trajectory']['joint_names'] += trajectory('right')['joint_trajectory']['joint_names']
        with self.assertRaises(ValueError): validate_trajectory(data, self.model.limits, self.pose)

    def test_rejects_stale_start_and_nonfinite_or_out_of_range_points(self):
        for change in ('start', 'nan', 'limit', 'time', 'velocity', 'effort'):
            data = trajectory(); points = data['joint_trajectory']['points']
            if change == 'start': points[0]['positions'][0] = .02
            elif change == 'nan': points[1]['positions'][0] = float('nan')
            elif change == 'limit': points[1]['positions'][3] = -1.
            elif change == 'time': points[1]['time_from_start']['sec'] = 0
            elif change == 'velocity': points[1]['velocities'][0] = 100.
            else: points[1]['effort'] = [1.] * 7
            with self.subTest(change=change), self.assertRaises(ValueError):
                validate_trajectory(data, self.model.limits, self.pose)

    def test_only_recent_unchanged_moveit_plans_can_execute_once(self):
        store = PlanStore(); data = trajectory()
        with self.assertRaises(ValueError): store.consume(data, 1.)
        store.save(data, 1.)
        edited = copy.deepcopy(data); edited['joint_trajectory']['points'][1]['positions'][0] = .03
        with self.assertRaises(ValueError): store.consume(edited, 2.)
        store.consume(data, 2.)
        with self.assertRaises(ValueError): store.consume(data, 3.)
        store.save(data, 1.)
        with self.assertRaises(ValueError): store.consume(data, 40.)

    def test_browser_json_signed_zero_roundtrip_does_not_change_plan(self):
        store = PlanStore(); data = trajectory()
        data['joint_trajectory']['points'][0]['velocities'][0] = -0.0
        store.save(data, 1.)
        data['joint_trajectory']['points'][0]['velocities'][0] = 0.0
        store.consume(data, 2.)

    def test_other_arm_and_gripper_changes_invalidate_collision_context(self):
        self.assertIsNotNone(validate_context)
        checked = dict(self.pose, openarm_right_joint1=.2, openarm_left_finger_joint1=.01)
        validate_context(checked, dict(checked), list(self.pose))
        for name, value in [('openarm_right_joint1', .21), ('openarm_left_finger_joint1', .011)]:
            current = dict(checked); current[name] = value
            with self.subTest(name=name), self.assertRaises(ValueError):
                validate_context(checked, current, list(self.pose))

    def test_servo_outputs_require_short_bounded_single_arm_position_targets(self):
        validate = getattr(real_core, 'validate_servo_output', None)
        self.assertIsNotNone(validate)
        data=trajectory('right')['joint_trajectory'];data['points']=data['points'][1:]
        data['points'][0]['time_from_start']={'sec':0,'nanosec':100000000}
        pose={name:0. for name in data['joint_names']}
        validate(data,self.model.limits,pose)
        for change in ('mixed','limit','jump','effort','time','velocity'):
            edited=copy.deepcopy(data);point=edited['points'][0]
            if change=='mixed':edited['joint_names'][0]='openarm_left_joint1'
            elif change=='limit':point['positions'][3]=-1.
            elif change=='jump':point['positions'][0]=1.
            elif change=='effort':point['effort']=[1.]*7
            elif change=='time':point['time_from_start']['sec']=1
            else:point['velocities'][0]=100.
            with self.subTest(change=change),self.assertRaises(ValueError):validate(edited,self.model.limits,pose)

    def test_accepts_an_inactive_arm_and_derives_per_arm_state(self):
        hw = hardware()
        hw[1]['state'] = 'inactive'
        validate_hardware(hw)
        controllers = [{'name': a + '_joint_trajectory_controller', 'state': 'active'}
                       for a in ('left', 'right')]
        self.assertEqual(real_core.arm_state_real('left', hw, controllers), 'on')
        self.assertEqual(real_core.arm_state_real('right', hw, controllers), 'fault')
        controllers[1]['state'] = 'inactive'
        self.assertEqual(real_core.arm_state_real('right', hw, controllers), 'off')

    def test_arm_state_tolerates_a_missing_gripper_but_not_a_missing_trajectory_controller(self):
        hw = hardware()
        controllers = [{'name': a + '_joint_trajectory_controller', 'state': 'active'}
                       for a in ('left', 'right')]
        self.assertEqual(real_core.arm_state_real('left', hw, controllers), 'on')
        with_gripper = controllers + [{'name': 'left_gripper_controller', 'state': 'inactive'}]
        self.assertEqual(real_core.arm_state_real('left', hw, with_gripper), 'fault')
        self.assertEqual(real_core.controller_names_real('left', controllers),
                         ['left_joint_trajectory_controller'])
        self.assertEqual(real_core.arm_state_real('left', hw, controllers[1:]), 'fault')


if __name__ == '__main__': unittest.main()
