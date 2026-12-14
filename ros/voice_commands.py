"""Recognize short Mandarin workbench commands with a local Whisper model."""

import os
from pathlib import Path
import shutil
import subprocess
import tempfile
from threading import Lock
import unicodedata
from training.tasks import POUR, SORT


AUDIO_MAX_BYTES = 1024 * 1024
AUDIO_FORMATS = {'audio/webm': 'matroska', 'audio/ogg': 'ogg', 'audio/mp4': 'mov'}
COMMANDS = {
    '倒水': POUR, '帮我倒水': POUR, '幫我倒水': POUR,
    '帮我倒杯水': POUR, '幫我倒杯水': POUR,
    '帮我倒一杯水': POUR, '幫我倒一杯水': POUR,
    '开始分拣': SORT, '開始分揀': SORT,
}


def match_command(transcript):
    text = unicodedata.normalize('NFKC', transcript).strip().strip('。.!！?？,，').strip()
    return COMMANDS.get(text)


class VoiceError(Exception):
    def __init__(self, status, message):
        super().__init__(message)
        self.status = status


class VoiceRecognizer:
    def __init__(self, ffmpeg, whisper, model):
        self.ffmpeg = ffmpeg
        self.whisper = whisper
        self.model = model
        self.lock = Lock()

    @classmethod
    def configured(cls):
        model = Path(os.environ.get('OPENARM_VOICE_MODEL',
                                    '~/.local/share/openarm/ggml-base.bin')).expanduser()
        whisper = shutil.which(os.environ.get('OPENARM_VOICE_WHISPER', 'whisper-cli'))
        ffmpeg = shutil.which('ffmpeg')
        if ffmpeg and whisper and model.is_file():
            return cls(ffmpeg, whisper, model.resolve())
        return None

    def transcribe(self, audio, media_type):
        if not self.lock.acquire(blocking=False):
            raise VoiceError(429, '正在识别另一条指令，请稍后再试。')
        try:
            with tempfile.TemporaryDirectory(prefix='openarm-voice-') as directory:
                source = Path(directory) / 'recording'
                source.write_bytes(audio)
                wav = source.with_suffix('.wav')
                result = source.with_suffix('.txt')
                subprocess.run([self.ffmpeg, '-nostdin', '-loglevel', 'error',
                                '-protocol_whitelist', 'file', '-f', AUDIO_FORMATS[media_type],
                                '-i', str(source), '-t', '6', '-vn', '-ac', '1', '-ar', '16000',
                                '-c:a', 'pcm_s16le', str(wav)],
                               check=True, capture_output=True, timeout=8)
                subprocess.run([self.whisper, '-m', str(self.model), '-l', 'zh', '-f', str(wav),
                                '-otxt', '-of', str(source)],
                               check=True, capture_output=True, timeout=20)
                return result.read_text(encoding='utf-8').strip()
        except subprocess.TimeoutExpired:
            raise VoiceError(504, '语音识别超时，请再试一次。')
        except (OSError, UnicodeError, subprocess.CalledProcessError):
            raise VoiceError(422, '识别失败，请重试，或检查 Ubuntu 语音配置。')
        finally:
            self.lock.release()
