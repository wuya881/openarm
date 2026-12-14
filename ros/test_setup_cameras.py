from pathlib import Path, PurePosixPath
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import Mock, call, patch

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
            with patch('builtins.input', return_value=''), patch('setup_cameras.pick_camera', side_effect=paths), \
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

    def test_skip_keeps_existing_camera_and_tests_only_selected_streams(self):
        with TemporaryDirectory() as temp:
            config = Path(temp) / 'cameras.env'
            old_right = "export OPENARM_RIGHT_WRIST_CAMERA='/dev/old right'\n"
            old_mode = 'export OPENARM_RIGHT_WRIST_CAMERA_FPS=30\n'
            old_left = 'export OPENARM_LEFT_WRIST_CAMERA=/dev/old-left\n'
            original = old_right + old_mode + old_left
            config.write_text(original, encoding='utf-8')
            left = PurePosixPath('/dev/v4l/by-path/new-left')
            color = PurePosixPath('/dev/v4l/by-path/color')
            with patch('builtins.input', side_effect=['', 's', '', '']) as prompts, \
                    patch('setup_cameras.pick_camera', side_effect=[left, color]) as pick, \
                    patch('setup_cameras.test_streams', return_value=True) as test:
                self.assertEqual(setup_cameras.configure(config), 0)
            self.assertIn('右腕', prompts.call_args_list[1][0][0])
            self.assertEqual(pick.call_args_list, [call('左腕', setup_cameras.WRIST),
                                                   call('RealSense 俯视', setup_cameras.COLOR)])
            test.assert_called_once_with({'OPENARM_LEFT_WRIST_CAMERA': left, 'OPENARM_HEAD_CAMERA': color})
            saved = config.read_text(encoding='utf-8')
            self.assertIn(old_right + old_mode, saved)
            self.assertNotIn(old_left, saved)
            self.assertIn('export OPENARM_LEFT_WRIST_CAMERA=/dev/v4l/by-path/new-left\n', saved)
            self.assertIn('export OPENARM_HEAD_CAMERA=/dev/v4l/by-path/color\n', saved)
            backup, = config.parent.glob('cameras.env.before-*')
            self.assertEqual(backup.read_text(encoding='utf-8'), original)

    def test_skip_all_does_not_test_or_write_config(self):
        with TemporaryDirectory() as temp:
            config = Path(temp) / 'cameras.env'
            with patch('builtins.input', side_effect=['', 's', 's', 's']), \
                    patch('setup_cameras.pick_camera') as pick, patch('setup_cameras.test_streams') as test:
                self.assertEqual(setup_cameras.configure(config), 0)
            pick.assert_not_called()
            test.assert_not_called()
            self.assertFalse(config.exists())

    def test_selected_realsense_stream_uses_color_mode(self):
        with TemporaryDirectory() as temp:
            device = PurePosixPath('/dev/v4l/by-path/color')

            def capture(args, stdout, stderr):
                stdout.write(b'frame=150\nprogress=end\n')
                return Mock(wait=Mock(return_value=0), poll=Mock(return_value=0))

            with patch('setup_cameras.tempfile.mkdtemp', return_value=temp), \
                    patch('setup_cameras.subprocess.Popen', side_effect=capture) as start:
                self.assertTrue(setup_cameras.test_streams({'OPENARM_HEAD_CAMERA': device}))
            start.assert_called_once()
            args = start.call_args[0][0]
            self.assertEqual(args[args.index('-input_format'):args.index('-t')],
                             ['-input_format', 'yuyv422', '-video_size', '640x480',
                              '-framerate', '15', '-i', str(device)])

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

            with patch('builtins.input', return_value=''), patch('setup_cameras.pick_camera', side_effect=paths), \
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
