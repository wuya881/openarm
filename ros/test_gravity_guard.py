import unittest
from gravity_guard import GravityMonitor
from gravity_prepare import verify_driver


HASH = 'a'*64


def status(sequence=1, health=2, scale=.1, stamp=100.):
    return [stamp, sequence, health, scale, scale, .05]+[.05]*14


class GravityGuardTests(unittest.TestCase):
    def test_only_stable_compensation_can_be_captured(self):
        monitor = GravityMonitor()
        self.assertIsNone(monitor.capture(10., HASH, False))
        monitor.observe(status(health=1), HASH, 100.01, 10.)
        with self.assertRaisesRegex(ValueError, '渐变'):
            monitor.capture(10., HASH, True)
        monitor.observe(status(sequence=2), HASH, 100.01, 10.02)
        self.assertEqual(monitor.capture(10.03, HASH, True), (HASH, .1))

    def test_active_vr_stops_on_lost_feedback_or_scale_change(self):
        monitor = GravityMonitor()
        monitor.observe(status(), HASH, 100.01, 10.)
        monitor.check((HASH, .1), 10.1, HASH)
        with self.assertRaisesRegex(ValueError, '过期'):
            monitor.check((HASH, .1), 10.4, HASH)
        monitor.observe(status(sequence=2, scale=.2), HASH, 100.01, 10.1)
        with self.assertRaisesRegex(ValueError, '比例'):
            monitor.check((HASH, .1), 10.15, HASH)

    def test_replay_wrong_model_fault_and_nonfinite_are_refused(self):
        monitor = GravityMonitor()
        monitor.observe(status(), HASH, 100.01, 10.)
        with self.assertRaisesRegex(ValueError, '序号'):
            monitor.observe(status(), HASH, 100.01, 10.01)
        with self.assertRaisesRegex(ValueError, '模型'):
            monitor.capture(10.01, 'b'*64, True)
        monitor.observe(status(sequence=2, health=3), HASH, 100.01, 10.01)
        with self.assertRaisesRegex(ValueError, '故障'):
            monitor.capture(10.02, HASH, True)
        bad = status(sequence=3)
        bad[7] = float('nan')
        with self.assertRaises(ValueError):
            monitor.observe(bad, HASH, 100.01, 10.02)

    def test_compensation_cannot_start_silently_during_uncompensated_vr(self):
        monitor = GravityMonitor()
        monitor.check(None, 10., HASH)
        monitor.observe(status(), HASH, 100.01, 10.)
        with self.assertRaisesRegex(ValueError, '重力状态变化'):
            monitor.check(None, 10.01, HASH)

    def test_driver_requires_correct_mapping_interfaces_and_direct_mit_path(self):
        controls = []
        for arm, can in (('left_', 'can0'), ('right_', 'can1')):
            joints = ''.join('<joint name="openarm_'+arm+'joint'+str(i)+'"><command_interface name="position"/><command_interface name="effort"/></joint>' for i in range(1, 8))
            controls.append('<ros2_control><hardware><plugin>openarm_hardware/OpenArmHW</plugin>'
                            '<param name="arm_type">v10</param><param name="arm_prefix">'+arm+
                            '</param><param name="can_interface">'+can+
                            '</param><param name="can_fd">True</param></hardware>'+joints+'</ros2_control>')
        xml = '<robot><link name="world"/>'+''.join(controls)+'</robot>'
        source = '{kp_[i], kd_[i], pos_commands_[i], vel_commands_[i], tau_commands_[i]}'
        self.assertEqual(len(verify_driver(xml, source)), 64)
        for bad in (xml.replace('can1', 'can0'), xml.replace('name="effort"', 'name="other"'),
                    xml.replace('OpenArmHW', 'OtherHW'), xml.replace('name="world"', 'name="base"')):
            with self.assertRaises(ValueError):
                verify_driver(bad, source)
        with self.assertRaises(ValueError):
            verify_driver(xml, 'unverified motor mapping')
