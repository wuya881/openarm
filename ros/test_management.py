import io
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase, skipUnless
from importlib.util import find_spec
from zipfile import ZipFile

from capture_export import audited_export
from fruit_capture import FruitCapture
from training.bundle import ModelLibrary, write_bundle


class ManagementTest(TestCase):
    def setUp(self):
        directory = TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.root = Path(directory.name)

    @skipUnless(find_spec('dora_openarm_dataset_recorder') and find_spec('PIL'), 'requires recorder and Pillow')
    def test_merge_across_sessions_excludes_failed_corrupt_and_other_tasks(self):
        import yaml
        from PIL import Image
        image = io.BytesIO()
        Image.new('RGB', (32, 32)).save(image, 'JPEG')
        now = 10_000_000_000

        def sample():
            return {'epoch': 'demo', 'state': (now, [0.1]*8), 'action': (now, [0.2]*8),
                    'overhead': (now, image.getvalue()), 'wrist_right': (now, image.getvalue())}

        def record(task, fruit, outcome='success'):
            nonlocal now
            active = recorder.command('start', {'task': task, 'fruit': fruit})['active']
            for _ in range(3):
                now += 100_000_000
                recorder.tick()
            return recorder.command('finish', {'outcome': outcome, 'id': active['id']})['last']

        for fruit in ('grapes', 'banana'):
            recorder = FruitCapture(self.root/'basket_place'/'raw', sample, clock=lambda: now)
            record('sort_items', fruit)
            record('sort_items', fruit, 'failure')
            record('pour_water', None)
        bad = record('sort_items', 'hamburger')
        recorder.replay_path(bad['id'], 'overhead-{}.jpg'.format(now)).write_bytes(b'\xff\xd8bad\xff\xd9')
        stream = io.BytesIO()
        report = audited_export(recorder, 'sort_items', stream)
        self.assertEqual(report['eligible'], 2)
        self.assertEqual(len(report['results']), 5)
        self.assertEqual(report['results'][bad['id']]['status'], 'fail')
        with ZipFile(stream) as archive:
            metadata = yaml.safe_load(archive.read('batch/metadata.yaml'))
            self.assertEqual([(e['id'], e['task_index']) for e in metadata['episodes']], [('0',1), ('1',0)])
            self.assertIn('batch/episodes/1/obs/arms/right/state.parquet', archive.namelist())
            self.assertNotIn('batch/episodes/2/obs/arms/right/state.parquet', archive.namelist())
            self.assertIn('training/bundle.py', archive.namelist())

    def test_model_task_and_version_isolation(self):
        library = ModelLibrary(self.root/'library')
        checkpoint = self.root/'pretrained_model'
        checkpoint.mkdir()
        config = {'type':'act', 'input_features':{'observation.state': {'shape':[8]},
                  'observation.images.ceiling': {'shape':[3,32,32]},
                  'observation.images.wrist_right': {'shape':[3,32,32]}},
                  'output_features':{'action':{'shape':[8]}}}
        for name, data in [('config', config), ('train_config', {'dataset':{'repo_id':'local/openarm-pour_water'}}),
                           ('policy_preprocessor', {}), ('policy_postprocessor', {})]:
            (checkpoint/(name+'.json')).write_text(json.dumps(data))
        for i in range(2):
            (checkpoint/'model.safetensors').write_bytes(bytes([i])*100)
            package = self.root/('run{}.zip'.format(i))
            write_bundle(checkpoint, package, {'task':'pour_water', 'frames':5, 'episodes':1,
                                              'arm_mae_rad':0.1, 'gripper_mae_rad':0.2, 'trace':[]})
            with package.open('rb') as stream:
                version = library.install(stream, package.stat().st_size)
            if i == 0:
                first = version
        self.assertIsNone(library.selected('sort_items'))
        self.assertIsNone(library.selected('pour_water'))
        library.select('pour_water', first)
        self.assertEqual(ModelLibrary(library.root).selected('pour_water'), first)
        self.assertNotEqual(first, version)
        with self.assertRaises(ValueError):
            library.select('sort_items', first)
        library.select('pour_water', version)
        self.assertEqual(library.selected('pour_water'), version)

    def test_malformed_bundle_rejected(self):
        stream = io.BytesIO()
        with ZipFile(stream, 'w') as archive:
            archive.writestr('../bad.py', b'bad')
        stream.seek(0)
        library = ModelLibrary(self.root/'library')
        with self.assertRaises(ValueError):
            library.install(stream, len(stream.getvalue()))
        self.assertFalse((self.root/'bad.py').exists())
