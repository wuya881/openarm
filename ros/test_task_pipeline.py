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

    @unittest.skipUnless(find_spec('dora_openarm_dataset_recorder'), 'requires Dora recorder')
    def test_dual_wait_loss_replay_and_export(self):
        import json
        import pyarrow.parquet as pq
        from capture_export import audited_export
        from PIL import Image
        image = io.BytesIO()
        Image.new('RGB', (64,64)).save(image, 'JPEG')
        missing = {'action_left'}
        def source():
            data = self.sample()
            data.update(state_left=(self.now,[.4]*8), action_left=(self.now,[.7]*8))
            for key in ('overhead','wrist_right','wrist_left'):
                data[key] = self.now,image.getvalue()
            return {k:v for k,v in data.items() if k not in missing}
        recorder = FruitCapture(self.root, source, clock=lambda:self.now, dual=True, dora_ready=lambda:True)
        def tick():
            self.now += 100_000_000
            recorder.tick()
        active = recorder.command('start', {'task':'pour_water'})['active']
        tick()
        self.assertEqual(recorder.active['samples'],0)
        missing.clear()
        for _ in range(4):
            tick()
        saved = recorder.command('finish', {'id':active['id'],'outcome':'success'})['last']
        self.assertEqual(saved['duration_s'],.3)
        self.assertEqual(recorder.quality(saved['id'])['status'],'pass')
        replay = recorder.replay_path(saved['id'],'samples.jsonl')
        row = json.loads(replay.read_text().splitlines()[0])
        self.assertEqual(row['action_left']['positions'],[.7]*8)
        self.assertTrue(recorder.replay_path(saved['id'],row['images']['wrist_left']['file']).is_file())
        self.assertEqual(audited_export(recorder,'pour_water',dual=False)['eligible'],0)
        stream = io.BytesIO()
        self.assertEqual(audited_export(recorder,'pour_water',stream)['eligible'],1)
        with ZipFile(stream) as z:
            for side, value in [('right',.2),('left',.7)]:
                table = pq.read_table(io.BytesIO(z.read('batch/episodes/0/action/arms/'+side+'/state.parquet')))
                self.assertAlmostEqual(table['qpos'][0].as_py()[0],value)
        recorder.command('start',{'task':'pour_water'})
        tick()
        missing.add('wrist_left')
        tick()
        self.assertEqual(recorder.last['outcome'],'invalid')

    def test_both_drivers_must_supply_their_own_actions(self):
        from unittest.mock import patch
        import dora_live_feedback as live
        with patch.object(live,'feedback_path',return_value=self.root/'feedback.json'):
            for side, value in [('right',.1),('left',.6)]:
                live.write_snapshot(live.capture_feedback_path(side),
                                    {'epoch':side, 'state':[10,[value]*8], 'action':[12,[value]*8]})
                sample = live.read_bimanual_feedback()
                if side == 'right':
                    self.assertNotIn('epoch',sample)
                    self.assertNotIn('action_left',sample)
            self.assertEqual(sample['epoch'],'right/left')
            self.assertEqual(sample['action_left'][1],[.6]*8)
            self.assertEqual(sample['action'][1],[.1]*8)

    def test_train_and_validation_are_disjoint(self):
        from training.train_act import split_episodes
        info = {'total_episodes': 4, 'splits': {'train': '0:3', 'val': '3:4'}}
        self.assertEqual(split_episodes(info), ([0, 1, 2], [3]))
        info['splits']['val'] = '2:4'
        with self.assertRaises(ValueError):
            split_episodes(info)
