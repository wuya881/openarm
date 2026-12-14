from email.message import Message
import io
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

from linux_workbench import WorkbenchHandler


class VoiceCommandsTest(unittest.TestCase):
    def handler(self, path='/voice/recognize', transcript='幫我倒杯水。'):
        handler = WorkbenchHandler.__new__(WorkbenchHandler)
        origin = 'https://192.168.1.2:8447'
        handler.path = path
        handler.server = SimpleNamespace(origin=origin, voice=Mock())
        handler.server.voice.transcribe.return_value = transcript
        handler.permitted = lambda: True
        handler.headers = Message()
        handler.headers['Origin'] = origin
        handler.headers['Content-Type'] = 'audio/webm;codecs=opus'
        handler.headers['Content-Length'] = '4'
        handler.rfile = io.BytesIO(b'test')
        handler.send_json = Mock()
        handler.send_error = Mock()
        return handler

    def test_recognizes_pour_without_claiming_to_start_motion(self):
        handler = self.handler()
        handler.do_POST()
        handler.server.voice.transcribe.assert_called_once_with(b'test', 'audio/webm')
        handler.send_json.assert_called_once_with(200, {
            'transcript': '幫我倒杯水。', 'command': 'pour_water', 'model_ready': False})

    def test_matches_complete_commands_and_rejects_negation(self):
        for transcript, command in [('開始分揀！', 'sort_items'), ('不要倒水', None)]:
            with self.subTest(transcript=transcript):
                handler = self.handler(transcript=transcript)
                handler.do_POST()
                handler.send_json.assert_called_once_with(200, {
                    'transcript': transcript, 'command': command, 'model_ready': False})

    def test_rejects_another_origin_before_recognition(self):
        handler = self.handler()
        handler.headers.replace_header('Origin', 'https://example.com')
        handler.do_POST()
        handler.send_error.assert_called_once_with(403)
        handler.server.voice.transcribe.assert_not_called()

    def test_matches_selected_version_without_enabling_motion(self):
        handler = self.handler()
        handler.server.models = Mock()
        handler.server.models.selected.return_value = 'abcdef0123456789'
        handler.do_POST()
        handler.server.models.selected.assert_called_once_with('pour_water')
        result = handler.send_json.call_args[0][1]
        self.assertEqual(result['matched_version'], 'abcdef0123456789')
        self.assertFalse(result['model_ready'])

    def test_reports_recognition_unavailable(self):
        handler = self.handler(path='/voice/status')
        handler.server.voice = None
        handler.do_GET()
        handler.send_json.assert_called_once_with(200, {'ready': False})
