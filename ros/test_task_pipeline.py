import io
import tempfile
import unittest
from importlib.util import find_spec
from pathlib import Path
from zipfile import ZipFile

from fruit_capture import CaptureError, FruitCapture


class TaskPipelineTest(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.root = Path(directory.name) / 'basket_place' / 'raw'
        self.now = 10_000_000_000

    def sample(self):
        return {'epoch': 'test', 'state': (self.now, [0.1] * 8), 'action': (self.now, [0.2] * 8),
                'overhead': (self.now, b'jpeg'), 'wrist_right': (self.now, b'jpeg')}

    def test_unknown_task_cannot_select_a_directory(self):
        recorder = FruitCapture(self.root, self.sample)
        with self.assertRaises(CaptureError):
            recorder.directory('../other')

    @unittest.skipUnless(find_spec('dora_openarm_dataset_recorder'), 'requires official Dora recorder')
    def test_tasks_are_isolated_across_restart_and_export(self):
        import yaml
        from capture_export import export_batch

        recorder = FruitCapture(self.root, self.sample, clock=lambda: self.now)
        saved = {}
        for task, prop in [('sort_items', 'grapes'), ('pour_water', None), ('basket_place', 'banana')]:
            active = recorder.command('start', {'task': task, 'fruit': prop})['active']
            with self.assertRaises(CaptureError):
                recorder.command('start', {'task': 'pour_water'})
            self.now += 100_000_000
            recorder.tick()
            saved[task] = recorder.command('finish', {'id': active['id'], 'outcome': 'success'})['last']
        restarted = FruitCapture(self.root, self.sample)
        for task, result in saved.items():
            listing = restarted.directory(task)
            self.assertEqual([r['id'] for r in listing['episodes']], [result['id']])
            self.assertEqual(Path(listing['dataset_path']).parent.name, task)
            self.assertTrue(restarted.replay_path(result['id'], 'samples.jsonl').is_file())
            stream = io.BytesIO()
            export_batch(stream, Path(listing['dataset_path']), result['official_batch'])
            with ZipFile(stream) as archive:
                self.assertIsNone(archive.testzip())
                metadata = yaml.safe_load(archive.read('batch/metadata.yaml'))
                self.assertEqual(len(metadata['episodes']), 1)
                entry = metadata['episodes'][0]
                prompt = metadata['tasks'][entry['task_index']]['prompt']
                self.assertIn({'basket_place': 'basket', 'sort_items': 'grape', 'pour_water': 'water'}[task], prompt)
                self.assertIn('batch/episodes/0/action/arms/right/state.parquet', archive.namelist())
                self.assertIn('training/train_act.py', archive.namelist())

    def test_train_and_validation_are_disjoint(self):
        from training.train_act import split_episodes
        info = {'total_episodes': 4, 'splits': {'train': '0:3', 'val': '3:4'}}
        self.assertEqual(split_episodes(info), ([0, 1, 2], [3]))
        info['splits']['val'] = '2:4'
        with self.assertRaises(ValueError):
            split_episodes(info)
