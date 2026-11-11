from types import SimpleNamespace
import unittest
from unittest.mock import Mock, call, patch

from linux_workbench import CanFeedback, JointFeedback, official_dora_page


class JointFeedbackTest(unittest.TestCase):
    def test_can_model_preserves_each_wrist_direction_and_expires(self):
        feedback = CanFeedback()
        for side, position in (('left', 0.2), ('right', -0.3)):
            for can_id in range(0x11, 0x18):
                feedback.receive(side, can_id, position, now=100)
            feedback.receive(side, 0x18, -1.0472, now=100)
        sample = feedback.snapshot(now=100.25)
        self.assertEqual(sample['source'], 'can-v1')
        self.assertEqual(sample['positions']['openarm_left_joint5'], 0.2)
        self.assertEqual(sample['positions']['openarm_right_joint5'], -0.3)
        self.assertAlmostEqual(sample['positions']['openarm_left_finger_joint1'], 0.044)
        self.assertIsNone(feedback.snapshot(now=100.5))

    @patch('linux_workbench.http.client.HTTPSConnection')
    def test_entry_accepts_official_page_but_rejects_project_adapter(self, connection):
        client = connection.return_value
        client.getresponse.return_value = Mock(status=200)
        self.assertFalse(official_dora_page('127.0.0.1'))
        client.request.assert_called_once_with('GET', '/openarm-info')
        client.request.reset_mock()
        page = b'<title>OpenArm VR teleoperation</title><button id="start">Start</button>'
        client.getresponse.side_effect = [Mock(status=404), Mock(status=200, **{'read.return_value': page})]
        self.assertTrue(official_dora_page('127.0.0.1'))
        self.assertEqual(client.request.call_args_list, [call('GET', '/openarm-info'), call('GET', '/')])

    def test_model_sample_is_named_complete_and_expires(self):
        feedback = JointFeedback()
        names = ['openarm_{}_joint{}'.format(side, joint)
                 for side in ('right', 'left') for joint in range(7, 0, -1)]
        positions = [i / 10 for i in range(len(names))]
        sample = SimpleNamespace(name=names, position=positions, header=SimpleNamespace(
            stamp=SimpleNamespace(sec=100, nanosec=0)))
        feedback.receive(sample, wall_time=100.1, now=20)
        state = feedback.snapshot(now=20.1)
        self.assertEqual(state['positions']['openarm_right_joint7'], 0.0)
        self.assertEqual(state['positions']['openarm_left_joint1'], 1.3)
        self.assertAlmostEqual(state['age_ms'], 200)
        sample.position = positions[:-1] + [float('nan')]
        feedback.receive(sample, wall_time=100.2, now=20.2)
        self.assertIsNone(feedback.snapshot(now=20.6))

    def test_stale_ros_timestamp_does_not_start_live_display(self):
        feedback = JointFeedback()
        names = ['openarm_{}_joint{}'.format(side, joint)
                 for side in ('left', 'right') for joint in range(1, 8)]
        sample = SimpleNamespace(name=names, position=[0.0] * 14, header=SimpleNamespace(
            stamp=SimpleNamespace(sec=100, nanosec=0)))
        feedback.receive(sample, wall_time=101, now=20)
        self.assertIsNone(feedback.snapshot(now=20))
