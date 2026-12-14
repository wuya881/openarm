"""Read one USB camera for the workbench preview without controlling the robot."""

import subprocess
import threading
import time


def split_jpegs(data, limit=4 * 1024 * 1024):
    frames = []
    while True:
        start = data.find(b'\xff\xd8')
        if start < 0:
            return frames, data[-1:] if data.endswith(b'\xff') else b''
        data = data[start:]
        end = data.find(b'\xff\xd9', 2)
        if end < 0:
            return frames, data if len(data) <= limit else b''
        frames.append(data[:end + 2])
        data = data[end + 2:]


class CameraPreview:
    def __init__(self, device, *, input_format='mjpeg', video_size='800x600', framerate=None):
        self.device = device
        self.input_format = input_format
        self.video_size = video_size
        self.framerate = framerate
        self.frame = None
        self.received = 0
        self.received_ns = 0
        self.lock = threading.Lock()
        self.process = None

    def __enter__(self):
        if not self.device:
            return self
        input_args = ['-f', 'v4l2', '-input_format', self.input_format, '-video_size', self.video_size]
        if self.framerate:
            input_args.extend(['-framerate', self.framerate])
        self.process = subprocess.Popen([
            'ffmpeg', '-hide_banner', '-loglevel', 'error', '-nostdin',
            *input_args, '-i', self.device,
            '-vf', 'fps=15', '-q:v', '4',
            '-f', 'image2pipe', '-vcodec', 'mjpeg', 'pipe:1',
        ], stdout=subprocess.PIPE)
        threading.Thread(target=self._read, daemon=True).start()
        return self

    def _read(self):
        pending = b''
        while self.process and self.process.stdout:
            chunk = self.process.stdout.read1(16384)
            if not chunk:
                break
            frames, pending = split_jpegs(pending + chunk)
            if frames:
                with self.lock:
                    self.frame = frames[-1]
                    self.received = time.monotonic()
                    self.received_ns = time.time_ns()

    def sample(self, max_age=2):
        with self.lock:
            if self.frame and time.monotonic() - self.received < max_age:
                return self.received_ns, self.frame
        return None

    def latest(self, max_age=2):
        with self.lock:
            if self.frame and time.monotonic() - self.received < max_age:
                return self.frame
        return None

    def __exit__(self, *_):
        if self.process:
            self.process.terminate()
            try:
                self.process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait(timeout=3)
