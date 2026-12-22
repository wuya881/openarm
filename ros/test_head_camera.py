from contextlib import ExitStack
from io import BytesIO
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, call, patch

from head_camera import split_jpegs
import linux_workbench
from linux_workbench import WorkbenchHandler


class SplitJpegTests(unittest.TestCase):
    def test_partial_and_multiple_frames(self):
        first = b'\xff\xd8first\xff\xd9'
        second = b'\xff\xd8second\xff\xd9'
        frames, rest = split_jpegs(b'noise' + first + second[:5])
        self.assertEqual(frames, [first])
        frames, rest = split_jpegs(rest + second[5:])
        self.assertEqual(frames, [second])
        self.assertEqual(rest, b'')

    def test_discards_unbounded_garbage(self):
        frames, rest = split_jpegs(b'x' * 1024, limit=100)
        self.assertEqual(frames, [])
        self.assertLessEqual(len(rest), 1)


class CameraStartupTests(unittest.TestCase):
    def test_reader_recovers_one_dead_camera_and_stops(self):
        from head_camera import CameraPreview
        preview = CameraPreview('/dev/test')
        with patch('head_camera.subprocess.Popen', side_effect=[Mock(),Mock()]) as launch, \
             patch('head_camera.threading.Thread'), patch.object(preview, '_read') as read, \
             patch.object(preview.stopping, 'wait', side_effect=[False,True]):
            with preview:
                preview._supervise()
                self.assertEqual(read.call_count, 2)
                self.assertEqual(launch.call_count, 2)
                self.assertIsNone(preview.process)
            self.assertTrue(preview.stopping.is_set())

    def test_realsense_uses_its_own_input_after_the_wrist_cameras(self):
        env = {
            'OPENARM_RIGHT_WRIST_CAMERA': '/dev/right',
            'OPENARM_LEFT_WRIST_CAMERA': '/dev/left',
            'OPENARM_HEAD_CAMERA': '/dev/color',
            'OPENARM_HEAD_CAMERA_FORMAT': 'yuyv422',
            'OPENARM_HEAD_CAMERA_SIZE': '640x480',
            'OPENARM_HEAD_CAMERA_FPS': '15',
        }
        with ExitStack() as stack, patch('head_camera.subprocess.Popen') as ffmpeg, \
                patch('head_camera.threading.Thread'), patch('linux_workbench.time.sleep') as delay:
            previews = linux_workbench.open_cameras(stack, env)
            self.assertEqual(previews['/camera/head.jpg'].device, '/dev/color')
        inputs = [args[args.index('-f'):args.index('-i') + 2]
                  for args in (entry[0][0] for entry in ffmpeg.call_args_list)]
        self.assertEqual(inputs, [
            ['-f', 'v4l2', '-input_format', 'mjpeg', '-video_size', '800x600', '-i', '/dev/right'],
            ['-f', 'v4l2', '-input_format', 'mjpeg', '-video_size', '800x600', '-i', '/dev/left'],
            ['-f', 'v4l2', '-input_format', 'yuyv422', '-video_size', '640x480',
             '-framerate', '15', '-i', '/dev/color'],
        ])
        self.assertEqual(delay.call_args_list, [call(1), call(2)])


class CameraRoutesTests(unittest.TestCase):
    def setUp(self):
        self.handler = WorkbenchHandler.__new__(WorkbenchHandler)
        self.handler.permitted = Mock(return_value=True)
        self.handler.headers_for = Mock()
        self.handler.send_error = Mock()
        self.handler.wfile = BytesIO()
        self.handler.server = SimpleNamespace(official_entry=False, cameras={
            '/camera/head.jpg': Mock(**{'latest.return_value': None}),
            '/camera/left-wrist.jpg': Mock(**{'latest.return_value': b'left frame'}),
            '/camera/right-wrist.jpg': Mock(**{'latest.return_value': b'right frame'}),
        })

    def test_each_wrist_returns_its_own_frame(self):
        for side in ('left', 'right'):
            with self.subTest(side=side):
                self.handler.path = '/camera/{}-wrist.jpg?t=123'.format(side)
                self.handler.wfile = BytesIO()
                self.handler.do_GET()
                frame = (side + ' frame').encode()
                self.handler.headers_for.assert_called_with(200, 'image/jpeg', len(frame))
                self.assertEqual(self.handler.wfile.getvalue(), frame)
        self.handler.send_error.assert_not_called()

    def test_unconfigured_head_does_not_return_a_wrist_frame(self):
        self.handler.path = '/camera/head.jpg'
        self.handler.do_GET()
        self.assertEqual(self.handler.send_error.call_args[0][0], 503)
        self.assertEqual(self.handler.wfile.getvalue(), b'')

    def test_each_xr_camera_rejects_its_own_stale_frame_while_desktop_keeps_it(self):
        from head_camera import CameraPreview
        for route in self.handler.server.cameras:
            with self.subTest(route=route):
                preview = CameraPreview('/dev/test')
                preview.frame = route.encode()
                preview.received = 10
                self.handler.server.cameras[route] = preview
                self.handler.path = route + '?xr=1'
                self.handler.wfile = BytesIO()
                self.handler.send_error.reset_mock()
                with patch('head_camera.time.monotonic', return_value=10.25):
                    self.handler.do_GET()
                self.handler.send_error.assert_not_called()
                self.assertEqual(self.handler.wfile.getvalue(), preview.frame)
                self.handler.wfile = BytesIO()
                with patch('head_camera.time.monotonic', return_value=10.6):
                    self.handler.do_GET()
                    self.handler.send_error.assert_called_once()
                    self.assertEqual(self.handler.send_error.call_args[0][0], 503)
                    self.assertEqual(self.handler.wfile.getvalue(), b'')
                    self.handler.path = route + '?t=123'
                    self.handler.do_GET()
                self.assertEqual(self.handler.wfile.getvalue(), preview.frame)


if __name__ == '__main__':
    unittest.main()
