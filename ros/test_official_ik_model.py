"""Model equality must compare XML structure, not launch-time formatting."""
import unittest
from pathlib import Path
from official_ik import model_signature


class ModelSignatureTests(unittest.TestCase):
    pretty = '''<robot name="openarm">
  <joint name="j1" type="revolute">
    <parent link="base" />
    <child link="tip" />
    <origin xyz="0 0 1" rpy="0 0 0" />
    <limit lower="-1" upper="1" />
  </joint>
</robot>'''
    compact = '<robot name="openarm"><joint type="revolute" name="j1"><parent link="base"/><child link="tip"/><origin rpy="0 0 0" xyz="0 0 1"/><limit upper="1" lower="-1"/></joint></robot>'

    def test_launch_xml_whitespace_and_attribute_order_do_not_change_model(self):
        self.assertEqual(model_signature(self.pretty), model_signature(self.compact))

    def test_changed_transform_limit_or_parent_is_rejected(self):
        for before, after in [('0 0 1', '0 0 2'), ('lower="-1"', 'lower="-2"'), ('link="base"', 'link="other"')]:
            with self.subTest(change=before):
                self.assertNotEqual(model_signature(self.pretty), model_signature(self.pretty.replace(before, after)))

    def test_recorded_running_urdf_matches_servo_after_launch_normalization(self):
        references = Path(__file__).resolve().parents[1] / 'docs' / 'references'
        live = references / 'runtime-robot_state_publisher.urdf'
        servo = references / 'runtime-openarm_web_servo_left.urdf'
        if not live.exists() or not servo.exists():
            self.skipTest('Live diagnostic snapshots are not included in the deployment')
        self.assertEqual(model_signature(live.read_text(encoding='utf-8')),
                         model_signature(servo.read_text(encoding='utf-8')))


if __name__ == '__main__':
    unittest.main()
