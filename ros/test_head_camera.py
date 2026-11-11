from io import BytesIO
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

from head_camera import split_jpegs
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


if __name__ == '__main__':
    unittest.main()
