from pathlib import Path, PurePosixPath
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import Mock, patch

import setup_cameras


class CameraSetupTest(unittest.TestCase):
    def test_color_mode_requires_yuyv_size_and_fps_on_the_same_stream(self):
        color = """\
    [0]: 'YUYV' (YUYV 4:2:2)
        Size: Discrete 640x480
            Interval: Discrete 0.067s (15.000 fps)
"""
        depth = color.replace('YUYV', 'Z16 ')
        wrong_size = color.replace('640x480', '640x360')
        wrong_rate = color.replace('15.000 fps', '6.000 fps')
        self.assertTrue(setup_cameras.COLOR.supported(color))
        self.assertFalse(setup_cameras.COLOR.supported(depth))
        self.assertFalse(setup_cameras.COLOR.supported(wrong_size))
        self.assertFalse(setup_cameras.COLOR.supported(wrong_rate))

    def test_failed_concurrent_capture_preserves_previous_config(self):
        with TemporaryDirectory() as temp:
            config = Path(temp) / 'cameras.env'
            config.write_text('old config\n', encoding='utf-8')
            paths = [Path('/dev/right'), Path('/dev/left'), Path('/dev/color')]
            with patch('builtins.input'), patch('setup_cameras.pick_camera', side_effect=paths), \
                    patch('setup_cameras.test_streams', return_value=False):
                self.assertEqual(setup_cameras.configure(config), 1)
            self.assertEqual(config.read_text(encoding='utf-8'), 'old config\n')

    def test_selects_new_color_node_and_ignores_depth_and_existing_wrist(self):
        wrist, depth, color = map(Path, ('/dev/wrist', '/dev/depth', '/dev/color'))
        caps = "[0]: 'YUYV'\nSize: Discrete 640x480\nInterval: Discrete 0.067s (15.000 fps)"
        with patch('builtins.input'), \
                patch('setup_cameras.capture_paths', side_effect=[{wrist}, {wrist, depth, color}]), \
                patch('setup_cameras.formats', side_effect=lambda p: caps if p == color else caps.replace('YUYV', 'Z16 ')):
            self.assertEqual(setup_cameras.pick_camera('RealSense', setup_cameras.COLOR), color)

    def test_three_successful_captures_save_stable_paths_and_backup(self):
        with TemporaryDirectory() as temp:
            config = Path(temp) / 'cameras.env'
            config.write_text('old config\n', encoding='utf-8')
            paths = [PurePosixPath('/dev/v4l/by-path/right'), PurePosixPath('/dev/v4l/by-path/left'),
                     PurePosixPath('/dev/v4l/by-path/color stream')]
            logdir = Path(temp) / 'logs'
            logdir.mkdir()

            def capture(args, stdout, stderr):
                stdout.write(b'frame=150\nprogress=end\n')
                return Mock(wait=Mock(return_value=0), poll=Mock(return_value=0))

            with patch('builtins.input'), patch('setup_cameras.pick_camera', side_effect=paths), \
                    patch('setup_cameras.tempfile.mkdtemp', return_value=str(logdir)), \
                    patch('setup_cameras.time.sleep'), patch('setup_cameras.subprocess.Popen', side_effect=capture):
                self.assertEqual(setup_cameras.configure(config), 0)
            saved = config.read_text(encoding='utf-8')
            self.assertIn('export OPENARM_HEAD_CAMERA_FORMAT=yuyv422\n', saved)
            self.assertIn('export OPENARM_HEAD_CAMERA_FPS=15\n', saved)
            self.assertIn("export OPENARM_HEAD_CAMERA='/dev/v4l/by-path/color stream'\n", saved)
            backup, = config.parent.glob('cameras.env.before-*')
            self.assertEqual(backup.read_text(encoding='utf-8'), 'old config\n')


if __name__ == '__main__':
    unittest.main()
