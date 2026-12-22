from types import SimpleNamespace
from pathlib import Path
import io
import json
import tempfile
import unittest
from unittest.mock import Mock, patch

from linux_workbench import CanFeedback, JointFeedback, WorkbenchHandler, official_dora_page


class JointFeedbackTest(unittest.TestCase):
    def test_grippers_independent_expiry_and_motor_fault(self):
        from dora_live_feedback import FeedbackWriter, read_grippers
        with tempfile.TemporaryDirectory() as folder:
            writer = FeedbackWriter(Path(folder)/'pose.json')
            for side, stamp, status in [('left',10,'ENABLED'),('right',10.1,'SILENT')]:
                writer.receive(side, {'qpos':[0.]*7+[.25], 'bus':{'carrier':True},
                                      'motor_status':['ENABLED']*7+[status]},
                               {'observation_timestamp':round(stamp*1e9)},stamp)
            data = read_grippers(writer.grip_path,10.2)
            self.assertEqual(data['left']['angle'],.25)
            self.assertIsNone(data['right']['angle'])
            self.assertEqual(data['right']['motor'],'SILENT')
            self.assertNotIn('left',read_grippers(writer.grip_path,10.51))
            writer.clear()
            self.assertEqual(read_grippers(writer.grip_path,10.2),{})

    def test_capture_directory_uses_the_workbench_capture_store(self):
        handler = WorkbenchHandler.__new__(WorkbenchHandler)
        directory = {'raw_path': '/data/raw', 'dataset_path': '/data/openarm_dataset', 'episodes': []}
        handler.server = SimpleNamespace(capture=SimpleNamespace(directory=lambda: directory))
        handler.path = '/fruit-capture/directory'
        handler.permitted = lambda: True
        handler.send_json = Mock()
        handler.send_error = Mock()
        handler.do_GET()
        handler.send_json.assert_called_once_with(200, directory)
        handler.send_error.assert_not_called()

    def test_dora_measured_pose_updates_home_before_xr_and_expires(self):
        from dora_live_feedback import FeedbackWriter, read_feedback
        from coordinator_core import joint_names
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'dora-feedback.json'
            writer = FeedbackWriter(path)
            def state(side, value, stamp):
                writer.receive(side, {'qpos': [value] * 7 + [-.5236],
                                      'bus':{'carrier':True}, 'motor_status':['ENABLED']*8},
                               {'observation_timestamp':round(stamp*1e9)}, now=stamp)
            state('left', .2, 100.)
            self.assertIsNone(read_feedback(path, now=100.))
            state('right', -.3, 100.01)
            sample = read_feedback(path, now=100.02)
            self.assertEqual(sample['source'], 'dora-real-v1')
            self.assertAlmostEqual(sample['age_ms'], 20.)
            self.assertEqual(sample['positions'][joint_names('left')[4]], .2)
            self.assertEqual(sample['positions'][joint_names('right')[4]], -.3)
            self.assertAlmostEqual(sample['positions'][joint_names('left')[7]], .022)
            state('left', .5, 100.1)
            state('right', -.4, 100.11)
            sample = read_feedback(path, now=100.12)
            self.assertEqual(sample['positions'][joint_names('left')[4]], .5)
            handler = WorkbenchHandler.__new__(WorkbenchHandler)
            handler.server = SimpleNamespace(official_entry=True, start_pose={})
            handler.path = '/openarm-feedback'
            handler.permitted = lambda: True
            handler.headers_for = Mock()
            handler.wfile = io.BytesIO()
            with patch('linux_workbench.read_feedback', return_value=sample):
                handler.do_GET()
            self.assertEqual(json.loads(handler.wfile.getvalue()),
                             {'enabled':True, 'sample':sample, 'startup':{}})
            self.assertIsNone(read_feedback(path, now=100.70))
            writer.clear()
            self.assertIsNone(read_feedback(path, now=100.12))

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
    def test_entry_requires_the_workbench_real_v1_backend(self, connection):
        client = connection.return_value
        client.getresponse.return_value = Mock(status=404)
        self.assertFalse(official_dora_page('127.0.0.1'))
        client.request.assert_called_once_with('GET', '/openarm-info')
        client.request.reset_mock()
        client.getresponse.return_value = Mock(status=200, **{'read.return_value':b'{"mode":"simulation","actuators":false}'})
        self.assertFalse(official_dora_page('127.0.0.1'))
        client.getresponse.return_value = Mock(status=200, **{'read.return_value':b'{"mode":"dora-real-v1","protocol":1,"actuators":true}'})
        self.assertTrue(official_dora_page('127.0.0.1'))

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
