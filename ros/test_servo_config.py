import unittest
import importlib.util
from pathlib import Path
from unittest.mock import Mock,patch
from servo_config import make_servo_config


class ServoConfigTests(unittest.TestCase):
    def test_launcher_lists_all_parameter_namespaces_before_filtering(self):
        path=Path(__file__).with_name('launch-servo.py')
        spec=importlib.util.spec_from_file_location('servo_launcher',str(path));module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        names=['robot_description','robot_description_semantic','robot_description_kinematics.left_arm.kinematics_solver','robot_description_planning.joint_limits.j1.max_velocity']
        request=Mock();request.prefixes=None
        def call(kind,service,req):
            self.assertEqual(req.prefixes,[])
            return Mock(result=Mock(names=names))
        self.assertEqual(module.model_parameter_names(Mock(Request=lambda:request),call),names)

    def test_configuration_keeps_installed_defaults_but_uses_private_outputs(self):
        template={'smoothing_filter_plugin_name':'installed/plugin','move_group_name':'panda_arm','check_collisions':False}
        left=make_servo_config(template,'left');right=make_servo_config(template,'right')
        self.assertEqual(left['smoothing_filter_plugin_name'],'installed/plugin')
        self.assertEqual(left['planning_frame'],'world')
        self.assertEqual(left['move_group_name'],'left_arm')
        self.assertEqual(right['ee_frame_name'],'openarm_right_hand_tcp')
        self.assertEqual(left['command_out_topic'],'/openarm_web_servo_left/trajectory')
        self.assertTrue(left['check_collisions']);self.assertFalse(left['is_primary_planning_scene_monitor'])
        self.assertEqual(left['command_in_type'],'speed_units')
        self.assertEqual(template['move_group_name'],'panda_arm')

    def test_unknown_arm_fails_before_generating_ros_configuration(self):
        with self.assertRaises(ValueError):make_servo_config({},'third')

    def test_real_launcher_requires_explicit_real_mode_and_both_original_active_components(self):
        path=Path(__file__).with_name('launch-servo.py')
        spec=importlib.util.spec_from_file_location('servo_launcher_real',str(path));module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        hardware=[dict(name='openarm_'+arm+'_hardware_interface',class_type='openarm_hardware/OpenArmHW',state='active') for arm in ('left','right')]
        module.verify_hardware(hardware,real=True)
        with self.assertRaises(ValueError):module.verify_hardware(hardware)
        hardware[1]['state']='inactive'
        with self.assertRaises(ValueError):module.verify_hardware(hardware,real=True)

if __name__=='__main__':unittest.main()
