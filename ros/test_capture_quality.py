import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from fruit_capture import FruitCapture


class CaptureQualityTest(unittest.TestCase):
    def setUp(self):
        directory = TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.root = Path(directory.name) / 'raw'
        self.episode_id = 'a' * 32
        self.folder = self.root / self.episode_id
        self.folder.mkdir(parents=True)
        self.manifest = {'id': self.episode_id, 'saved': True, 'outcome': 'success',
                         'samples': 3, 'sample_hz': 10}
        self.rows = []
        for i in range(3):
            stamp = 1_700_000_000_000_000_000 + i * 100_000_000
            images = {}
            for camera in ('overhead', 'wrist_right'):
                name = f'{camera}-{stamp}.jpg'
                images[camera] = {'file': name, 'timestamp_ns': stamp}
                (self.folder / name).write_bytes(b'\xff\xd8image\xff\xd9')
            self.rows.append({'timestamp_ns': stamp, 'images': images,
                              **{name: {'timestamp_ns': stamp, 'positions': [0] * 8}
                                 for name in ('state', 'action')}})

    def write(self):
        (self.folder / 'episode.json').write_text(json.dumps(self.manifest), encoding='utf-8')
        rows = [json.dumps(row) if isinstance(row, dict) else row for row in self.rows]
        (self.folder / 'samples.jsonl').write_text('\n'.join(rows), encoding='utf-8')
        return FruitCapture(self.root, {}).quality(self.episode_id)

    def test_healthy_round_and_operator_failure(self):
        report = self.write()
        self.assertEqual((report['status'], report['samples'], report['issues']), ('pass', 3, []))
        self.manifest['outcome'] = 'failure'
        self.assertEqual(self.write()['status'], 'fail')

    def test_missing_image_and_invalid_vector_point_to_exact_frame(self):
        frame = self.rows[1]
        (self.folder / frame['images']['wrist_right']['file']).unlink()
        frame['action']['positions'][0] = float('nan')
        report = self.write()
        self.assertEqual(report['status'], 'fail')
        issues = {item['code']: item for item in report['issues']}
        for code in ('image_wrist_right', 'positions_action'):
            self.assertEqual(issues[code]['frame'], 1)
            self.assertAlmostEqual(issues[code]['seconds'], 0.1)

    def test_invalid_line_keeps_later_frame_indices(self):
        self.rows[1] = 'bad row'
        self.rows[2]['timestamp_ns'] += 300_000_000
        report = self.write()
        issues = {item['code']: item for item in report['issues']}
        self.assertEqual(issues['row']['frame'], 1)
        self.assertEqual(issues['source_overhead']['frame'], 2)

    def test_gap_is_a_warning_and_absent_episode_is_unavailable(self):
        self.rows = self.rows[::2]
        self.manifest['samples'] = 2
        self.rows[-1]['timestamp_ns'] += 30_000_000
        self.assertEqual(self.write()['status'], 'warn')
        self.assertIsNone(FruitCapture(self.root, {}).quality('b' * 32))
