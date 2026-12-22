import tempfile
from importlib.util import find_spec
import unittest
from pathlib import Path
from unittest.mock import patch, MagicMock
from passive_gripper import PassiveSession, wiring


class PassiveTests(unittest.TestCase):
    def setUp(self):
        self.reader = PassiveSession('.')
        self.reader.interfaces = dict(left='can0', right='can1')

    def sample(self, stamp, value, status=0):
        with patch('passive_gripper.time.monotonic', return_value=stamp):
            self.reader.receive('left', 0x18, value, status)

    def test_stable_fresh_disabled_only(self):
        self.assertEqual(self.reader.readings(0), {})
        self.sample(1., .32)
        self.assertFalse(self.reader.readings(1.1)['left']['stable'])
        for i in range(1,7):
            self.sample(1+i*.1, .32)
        row = self.reader.readings(1.65)['left']
        self.assertTrue(row['stable'])
        self.assertEqual(row['motor'],'DISABLED')
        self.assertAlmostEqual(row['angle'],.32)
        self.sample(1.7, .38)
        self.assertFalse(self.reader.readings(1.75)['left']['stable'])
        self.assertEqual(self.reader.readings(2.), {})

    def test_enabled_or_fault_latches_even_for_other_axis(self):
        self.sample(1.,.2,1)
        self.sample(1.1,.2)
        self.assertEqual(self.reader.readings(1.2),{})
        self.assertTrue(self.reader.stop.is_set())
        self.reader.stop.clear()
        self.reader.receive('right',0x11,0.,8)
        self.assertTrue(self.reader.stop.is_set())

    def test_lock_and_session(self):
        with tempfile.TemporaryDirectory() as tmp:
            reader = PassiveSession(tmp)
            lock = MagicMock()
            with patch.dict('sys.modules',{'fcntl':lock,'openarm_can':None}), patch('passive_gripper.wiring',return_value=self.reader.interfaces), patch('passive_gripper.threading.Thread'):
                lock.flock.side_effect=BlockingIOError
                with self.assertRaises(BlockingIOError):
                    reader.begin()
                self.assertFalse(reader.snapshot()['active'])
                lock.flock.side_effect=None
                reader.begin()
                with self.assertRaises(ValueError):
                    reader.close('wrong')
                self.assertTrue(reader.snapshot()['active'])
                reader.close(reader.session)
                self.assertFalse(reader.snapshot()['active'])

    @unittest.skipUnless(find_spec('yaml'), 'requires the Dora PyYAML environment')
    def test_wiring(self):
        with tempfile.TemporaryDirectory() as tmp:
            p=Path(tmp)/'modules'
            p.mkdir()
            f=p/'robot-pedestal.yaml'
            f.write_text('nodes:\n- {id: left, args: "--side left --can-interface can1"}\n- {id: right, args: "--side right --can-interface can0"}')
            self.assertEqual(wiring(p.parent),dict(left='can1',right='can0'))
            f.write_text(f.read_text().replace('--can-interface ', '--can-interface='))
            self.assertEqual(wiring(p.parent),dict(left='can1',right='can0'))
            f.write_text(f.read_text().replace('can0','can1'))
            with self.assertRaises(ValueError):
                wiring(p.parent)
