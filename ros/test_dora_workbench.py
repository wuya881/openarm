import tempfile
import unittest
import json
import xml.etree.ElementTree as ET
from importlib.util import find_spec
from pathlib import Path

from dora_workbench import PROBE_MODE, installed_v1_defaults, probe_graph, read_probe_state, valid_joints
from official_ik import build_calculation_model


class DoraWorkbenchTest(unittest.TestCase):
    @unittest.skipUnless(find_spec('numpy') and find_spec('scipy'), 'requires numpy and scipy')
    def test_v1_dora_tcp_uses_negative_z_tool_direction(self):
        with tempfile.TemporaryDirectory() as folder:
            model = Path(folder) / 'model.xml'
            urdf = Path(__file__).with_name('simulation_v1.urdf').read_text(encoding='utf8')
            build_calculation_model(urdf, model, dora_v1_tool_frame=True)
            root = ET.parse(str(model)).getroot()
            for side in ('left', 'right'):
                site = root.find(".//site[@name='{}_ee_control_point']".format(side))
                self.assertEqual(site.get('quat'), '0 1 0 0')
            build_calculation_model(urdf, model)
            root = ET.parse(str(model)).getroot()
            self.assertIsNone(root.find(".//site[@name='left_ee_control_point']").get('quat'))

    def test_probe_graph_has_no_hardware_or_control_outputs(self):
        repo = Path('official-repo').resolve()
        graph = probe_graph(repo, Path('runner.py'), Path('run'))
        webxr, ik, sink = graph['nodes']
        self.assertEqual(webxr['env']['PORT'], '8445')
        self.assertEqual(ik['inputs']['target_left']['source'], 'webxr/pose_left')
        self.assertEqual(sink['inputs']['right']['source'], 'ik/position_right')
        self.assertNotIn('outputs', sink)
        self.assertTrue({'pose_left', 'pose_right', 'vr_receive_times', 'status'}
                        .issubset(webxr['outputs']))
        self.assertIn('openarm_v1.xml', ik['args'])
        self.assertTrue(all('dora-openarm-driver' not in str(n) for n in graph['nodes']))

    def test_status_does_not_relabel_probe_as_live_feedback(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'status.json'
            self.assertEqual(read_probe_state(path, 10), {
                'mode': PROBE_MODE, 'protocol': 1, 'actuators': False, 'ready': False,
                'xr': False, 'left': False, 'right': False,
            })
            path.write_text('{"xr":9.9,"left":9.8,"right":8.0,"ik_ready":true,"heartbeat":9.9}',
                            encoding='utf8')
            self.assertTrue(read_probe_state(path, 10)['ready'])
            self.assertFalse(read_probe_state(path, 11)['ready'])
            self.assertEqual([read_probe_state(path, 10)[key] for key in
                              ('xr', 'left', 'right')], [True, True, False])

    def test_ik_report_requires_eight_finite_joint_values(self):
        self.assertTrue(valid_joints([0.] * 8))
        self.assertFalse(valid_joints([0.] * 7))
        self.assertFalse(valid_joints([0.] * 7 + [float('nan')]))

    def test_target_diagnostic_requires_fresh_xr_and_target(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'status.json'
            samples = {'xr': 9.9, 'target_left': 9.8, 'target_right': 8.0,
                       'target_left_pose': [0.1, -0.2, 0.3, 1, 0, 0, 0, 0],
                       'target_right_pose': [0.4, 0.5, 0.6, 1, 0, 0, 0, 0]}
            path.write_text(json.dumps(samples), encoding='utf8')
            self.assertEqual(read_probe_state(path, 10)['targets_xyz_m'], {'left': [0.1, -0.2, 0.3]})
            self.assertNotIn('targets_xyz_m', read_probe_state(path, 11))

    def test_model_positions_require_fresh_valid_inputs(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'status.json'
            samples = {'xr': 9.9, 'left': 9.9, 'right': 9.9,
                       'left_qpos': list(range(8)), 'right_qpos': list(range(10, 18))}
            path.write_text(json.dumps(samples), encoding='utf8')
            state = read_probe_state(path, 10)
            self.assertEqual(state['positions']['openarm_left_joint7'], 6)
            self.assertEqual(state['positions']['openarm_right_joint1'], 10)
            self.assertNotIn('positions', read_probe_state(path, 11))
            samples['left_qpos'] = [0] * 7
            path.write_text(json.dumps(samples), encoding='utf8')
            self.assertNotIn('positions', read_probe_state(path, 10))

    def test_read_only_v1_inventory_reads_known_header_without_inventing_fields(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'driver.hpp'
            self.assertIsNone(installed_v1_defaults(path))
            path.write_text('DEFAULT_MOTOR_TYPES = {MotorType::DM8009, // first\n'
                            'MotorType::DM4340};\n'
                            'DEFAULT_SEND_CAN_IDS = {0x01, 0x02};\n'
                            'GRIPPER_MOTOR_1_RADIANS = -1.0472;',
                            encoding='utf8')
            profile = installed_v1_defaults(path)
            self.assertEqual(profile['motor_types'], ['DM8009', 'DM4340'])
            self.assertEqual(profile['send_ids'], ['0x01', '0x02'])
            self.assertEqual(profile['recv_ids'], [])
            self.assertEqual(profile['gripper_motor_closed_rad'], '-1.0472')
