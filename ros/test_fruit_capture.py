import json
from pathlib import Path
import tempfile
from importlib.util import find_spec
from types import SimpleNamespace
import unittest
from unittest.mock import patch


OFFICIAL_RECORDER = find_spec('dora_openarm_dataset_recorder') is not None


class FruitCaptureTests(unittest.TestCase):
    @unittest.skipUnless(OFFICIAL_RECORDER, 'requires the official Dora recorder')
    def test_undo_only_latest_and_exclude_from_next_export(self):
        import yaml
        from fruit_capture import CaptureError, FruitCapture
        from capture_export import export_batch
        from io import BytesIO
        from zipfile import ZipFile
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)/'raw'
            now = [10000000000]
            recorder = FruitCapture(root, lambda: self.inputs(now[0]), clock=lambda: now[0])
            def record():
                active = recorder.command('start', {'fruit':'banana'})['active']
                now[0] += 100000000
                recorder.tick()
                return recorder.command('finish', {'id':active['id'], 'outcome':'success'})['last']
            first, wrong = record(), record()
            with self.assertRaises(CaptureError):
                recorder.command('undo', {'id': first['id']})
            self.assertIsNone(recorder.command('undo', {'id': wrong['id']})['last'])
            with self.assertRaises(CaptureError):
                recorder.command('undo', {'id': wrong['id']})
            self.assertTrue((root/('.removed-'+wrong['id'])/'episode.json').exists())
            third = record()
            stream = BytesIO()
            export_batch(stream, recorder.dataset_root, first['official_batch'])
            with ZipFile(stream) as archive:
                entries = yaml.safe_load(archive.read('batch/metadata.yaml'))['episodes']
                self.assertEqual([row['id'] for row in entries], ['0','2'])
                self.assertFalse(any('/episodes/1/' in path for path in archive.namelist()))
            restored = FruitCapture(root, lambda: {})
            self.assertEqual([e['id'] for e in restored.directory()['episodes']], [third['id'],first['id']])

    @unittest.skipUnless(OFFICIAL_RECORDER, 'requires the official Dora recorder')
    def test_three_models_share_the_basket_destination_and_apple_is_retired(self):
        from fruit_capture import CaptureError, FruitCapture, capture_root

        self.assertEqual(capture_root().parent.name, 'basket_place')
        with tempfile.TemporaryDirectory() as folder:
            now = 10_000_000_000
            recorder = FruitCapture(Path(folder) / 'raw', lambda: self.inputs(now), clock=lambda: now)
            prompts = recorder.dataset.metadata['tasks']
            self.assertEqual([task['prompt'] for task in prompts], [
                'Put the banana model into the basket.',
                'Put the grape model into the basket.',
                'Put the hamburger model into the basket.',
            ])
            for index, label in enumerate(('banana', 'grapes', 'hamburger')):
                current = recorder.command('start', {'fruit': label})['active']
                self.assertEqual(current['fruit'], label)
                self.assertEqual(recorder.recording.episode.task_index, index)
                recorder.command('cancel', {'id': current['id']})
            with self.assertRaises(CaptureError):
                recorder.command('start', {'fruit': 'apple'})

    @unittest.skipUnless(OFFICIAL_RECORDER, 'requires the official Dora recorder')
    def test_dora_entry_allows_arming_before_quest_inputs_exist(self):
        from fruit_capture import CaptureError, FruitCapture

        with tempfile.TemporaryDirectory() as folder:
            now = [10_000_000_000]
            dora_online = [False]
            inputs = {}
            root = Path(folder) / 'raw'
            recorder = FruitCapture(root, lambda: inputs, clock=lambda: now[0],
                                    dora_ready=lambda: dora_online[0])
            self.assertFalse(recorder.status()['ready'])
            with self.assertRaises(CaptureError):
                recorder.command('start', {'fruit': 'banana'})
            self.assertFalse(root.exists())

            dora_online[0] = True
            self.assertTrue(recorder.status()['ready'])
            active = recorder.command('start', {'fruit': 'banana'})['active']
            episode = active['id']
            self.assertEqual(active['samples'], 0)
            now[0] += 4_000_000_000
            recorder.tick()
            self.assertEqual(recorder.status()['active']['samples'], 0)
            with self.assertRaises(CaptureError):
                recorder.command('finish', {'id': episode, 'outcome': 'success'})
            self.assertFalse(list(recorder.dataset_root.glob('*/metadata.yaml')))

            inputs.update(self.inputs(now[0]))
            recorder.tick()
            self.assertEqual(recorder.status()['active']['samples'], 1)
            result = recorder.command('finish', {'id': episode, 'outcome': 'success'})['last']
            self.assertEqual((result['outcome'], result['epoch']), ('success', 'driver-1'))
            saved = (root / episode / 'samples.jsonl').read_text(encoding='utf-8').splitlines()
            self.assertEqual(len(saved), 1)
            self.assertEqual(json.loads(saved[0])['action']['positions'], [0.2] * 8)

    @unittest.skipUnless(find_spec('pyarrow'), 'requires the Dora Arrow runtime')
    def test_driver_telemetry_preserves_stock_state_fields(self):
        import pyarrow as pa
        from dora_capture_driver import install_telemetry

        class Driver:
            last_command_dispatch_timestamp_ns = 120
            last_command = [0.25] * 8
            _health_axes = [(str(index), 0, index) for index in range(8)]
            _health_collections = [SimpleNamespace(get_link_stats=lambda index: SimpleNamespace(
                seconds_since_response=lambda: .01 * (index + 1)))]

            def __init__(self):
                self.written = 0
                self.expected_writes = 8
                self.openarm = SimpleNamespace(get_bus_status=lambda: SimpleNamespace(writes_ok=self.written))

            def send_position(self, _position):
                self.written += self.expected_writes
                return True

            def fetch_state(self):
                return {'qpos': [0.125] * 8}

        def original_output(state, health):
            return pa.array([{'qpos': state['qpos'], 'motor_status': health}])

        official = SimpleNamespace(openarm_driver=SimpleNamespace(Config=object, SingleArmDriver=Driver),
                                   build_state_output=original_output)
        install_telemetry(official, pa)
        driver = official.openarm_driver.SingleArmDriver()
        self.assertTrue(driver.send_position([0.3] * 8))
        output = official.build_state_output(driver.fetch_state(), ['ENABLED'] * 8)[0].as_py()
        self.assertEqual(output['qpos'], [0.125] * 8)
        self.assertEqual(output['motor_status'], ['ENABLED'] * 8)
        self.assertEqual(output['capture_target'], [0.25] * 8)
        self.assertEqual(output['capture_dispatch_ns'], 120)
        self.assertGreater(output['capture_state_ns'], 120)
        driver.expected_writes = 7
        self.assertTrue(driver.send_position([0.4] * 8))
        self.assertIsNone(driver.fetch_state()['capture_dispatch_ns'])

    def test_telemetry_keeps_driver_checked_target_and_rejects_missing_dispatch(self):
        from dora_live_feedback import CaptureFeedback, read_capture_feedback

        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'capture.json'
            writer = CaptureFeedback(path)
            now = 10_000_000_000
            metadata = {'observation_timestamp': now - 10_000_000, 'start_epoch': 4}
            state = {'qpos': [0.1] * 8, 'capture_target': [0.2] * 8,
                     'capture_dispatch_ns': now - 20_000_000, 'capture_driver': 'instance',
                     'capture_state_ns': now - 40_000_000,
                     'bus': {'carrier': True}, 'motor_status': ['ENABLED'] * 8}
            writer.receive(state, metadata, now / 1e9)
            self.assertEqual(read_capture_feedback(path), {})
            writer.status('aligned', {'start_epoch': 4}, now / 1e9 - .03)
            writer.receive(state, metadata, now / 1e9)
            feedback = read_capture_feedback(path)
            self.assertEqual(feedback['action'], (now - 20_000_000, [0.2] * 8))
            self.assertEqual(feedback['state'], (now - 40_000_000, [0.1] * 8))
            state['capture_dispatch_ns'] = None
            writer.receive(state, metadata, now / 1e9)
            self.assertEqual(read_capture_feedback(path), {})

    @unittest.skipUnless(OFFICIAL_RECORDER, 'requires the official Dora recorder')
    def test_success_is_written_as_official_openarm_dataset_and_is_replayable(self):
        from fruit_capture import FruitCapture
        import pyarrow as pa
        import pyarrow.parquet as parquet
        import yaml

        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder) / 'raw'
            now = [10_000_000_000]
            recorder = FruitCapture(root, lambda: self.inputs(now[0]), clock=lambda: now[0])
            episode = recorder.command('start', {'fruit': 'banana'})['active']['id']
            now[0] += 200_000_000
            recorder.tick()
            result = recorder.command('finish', {'id': episode, 'outcome': 'success'})['last']
            saved = root / episode
            row = json.loads((saved / 'samples.jsonl').read_text(encoding='utf-8'))
            self.assertEqual(result['outcome'], 'success')
            self.assertEqual(row['state']['positions'], [0.1] * 8)
            self.assertEqual(row['action']['positions'], [0.2] * 8)
            self.assertNotEqual(row['state']['timestamp_ns'], row['action']['timestamp_ns'])
            dataset, = (root.parent / 'openarm_dataset').iterdir()
            metadata = yaml.safe_load((dataset / 'metadata.yaml').read_text(encoding='utf-8'))
            self.assertEqual(metadata['version'], '0.4.0')
            self.assertEqual(metadata['episodes'], [{'id': '0', 'success': True, 'task_index': 0}])
            official = dataset / 'episodes' / '0'
            for directory, channel in (('obs', 'state'), ('action', 'action')):
                stream = parquet.read_table(official / directory / 'arms' / 'right' / 'state.parquet')
                self.assertEqual(stream['timestamp'].cast(pa.int64()).to_pylist(), [row[channel]['timestamp_ns']])
                self.assertEqual(len(stream['qpos'][0].as_py()), 8)
                self.assertAlmostEqual(stream['qpos'][0].as_py()[7], row[channel]['positions'][7])
            for name in ('overhead', 'wrist_right'):
                camera = 'ceiling' if name == 'overhead' else name
                image = row['images'][name]
                expected = official / 'cameras' / camera / '{}.jpeg'.format(image['timestamp_ns'])
                self.assertEqual(expected.read_bytes(), b'jpeg')
                self.assertEqual(recorder.replay_path(episode, image['file']), expected)
                self.assertFalse((saved / image['file']).exists())

            now[0] += 200_000_000
            failure = recorder.command('start', {'fruit': 'grapes'})['active']['id']
            now[0] += 200_000_000
            recorder.tick()
            recorder.command('finish', {'id': failure, 'outcome': 'failure'})
            metadata = yaml.safe_load((dataset / 'metadata.yaml').read_text(encoding='utf-8'))
            self.assertEqual(metadata['episodes'][-1], {'id': '1', 'success': False, 'task_index': 1})

    @unittest.skipUnless(OFFICIAL_RECORDER, 'requires the official Dora recorder')
    def test_camera_loss_invalidates_episode_and_cancel_allows_a_new_one(self):
        from fruit_capture import CaptureError, FruitCapture

        with tempfile.TemporaryDirectory() as folder:
            now = [10_000_000_000]
            camera = [True]
            def sources():
                values = self.inputs(now[0])
                if not camera[0]:
                    values.pop('overhead')
                return values

            root = Path(folder) / 'raw'
            recorder = FruitCapture(root, sources, clock=lambda: now[0])
            episode = recorder.command('start', {'fruit': 'grapes'})['active']['id']
            now[0] += 200_000_000
            recorder.tick()
            camera[0] = False
            now[0] += 600_000_000
            recorder.tick()
            self.assertEqual(recorder.status()['last']['outcome'], 'invalid')
            with self.assertRaises(CaptureError):
                recorder.command('finish', {'id': episode, 'outcome': 'success'})
            camera[0] = True
            other = recorder.command('start', {'fruit': 'banana'})['active']['id']
            recorder.command('cancel', {'id': other})
            self.assertEqual([path.name for path in root.iterdir()], [episode])
            self.assertEqual(list((root.parent / 'openarm_dataset').glob('*/metadata.yaml')), [])
            row = json.loads((root / episode / 'samples.jsonl').read_text(encoding='utf-8'))
            self.assertEqual(recorder.replay_path(episode, row['images']['overhead']['file']).read_bytes(), b'jpeg')

    def test_original_replay_files_still_open(self):
        from fruit_capture import FruitCapture

        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            saved = root / ('a' * 32)
            saved.mkdir()
            (saved / 'episode.json').write_text('{"saved":true,"fruit":"apple"}', encoding='utf-8')
            frame = saved / 'overhead-000001.jpg'
            frame.write_bytes(b'old recording')
            recorder = FruitCapture(root, lambda: {})
            self.assertEqual(recorder.status()['last']['fruit'], 'apple')
            self.assertEqual(recorder.replay_path(saved.name, frame.name), frame)

    def test_directory_lists_saved_recordings_newest_first(self):
        from fruit_capture import FruitCapture

        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder) / 'raw'
            for name, prop, ended in [('a' * 32, 'apple', 100), ('b' * 32, 'banana', 200),
                                      ('.pending.partial', 'grapes', 300), ('unrelated', 'hamburger', 400)]:
                episode = root / name
                episode.mkdir(parents=True)
                (episode / 'episode.json').write_text(json.dumps({
                    'id': name, 'fruit': prop, 'ended_ns': ended, 'samples': 3, 'saved': True,
                    'outcome': 'success', 'sample_hz': 10,
                }), encoding='utf-8')
            directory = FruitCapture(root, lambda: {}).directory()
            self.assertEqual(directory['raw_path'], str(root.resolve()))
            self.assertEqual(directory['dataset_path'], str(root.resolve().parent / 'openarm_dataset'))
            self.assertEqual([entry['id'] for entry in directory['episodes']], ['b' * 32, 'a' * 32])
            self.assertEqual(directory['episodes'][1]['fruit'], 'apple')
            self.assertEqual(directory['episodes'][0]['samples'], 3)

    @unittest.skipUnless(OFFICIAL_RECORDER, 'requires the official Dora recorder')
    def test_replay_is_recovered_when_official_data_was_saved_before_index_rename_failed(self):
        from fruit_capture import FruitCapture

        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder) / 'raw'
            now = [10_000_000_000]
            recorder = FruitCapture(root, lambda: self.inputs(now[0]), clock=lambda: now[0])
            episode = recorder.command('start', {'fruit': 'banana'})['active']['id']
            now[0] += 200_000_000
            recorder.tick()
            replace = Path.replace

            def fail_last_rename(path, target):
                if path.name == 'episode.pending.json':
                    raise OSError('simulated interruption after dataset commit')
                return replace(path, target)

            with patch.object(Path, 'replace', fail_last_rename):
                result = recorder.command('finish', {'id': episode, 'outcome': 'success'})['last']
            self.assertTrue(result['saved'])
            self.assertEqual(result['outcome'], 'success')
            restarted = FruitCapture(root, lambda: {})
            self.assertEqual(restarted.status()['last']['id'], episode)
            row = json.loads((root / episode / 'samples.jsonl').read_text(encoding='utf-8'))
            self.assertEqual(restarted.replay_path(episode, row['images']['overhead']['file']).read_bytes(), b'jpeg')

    @staticmethod
    def inputs(now):
        return {'state': (now - 30_000_000, [0.1] * 8),
                'action': (now - 20_000_000, [0.2] * 8),
                'overhead': (now - 40_000_000, b'jpeg'),
                'wrist_right': (now - 10_000_000, b'jpeg'), 'epoch': 'driver-1'}


if __name__ == '__main__':
    unittest.main()
