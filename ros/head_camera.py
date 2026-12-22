"""Read one USB camera for the workbench preview without controlling the robot."""

import subprocess
import select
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
        self.stopping = threading.Event()

    def __enter__(self):
        if not self.device:
            return self
        input_args = ['-f', 'v4l2', '-input_format', self.input_format, '-video_size', self.video_size]
        if self.framerate:
            input_args.extend(['-framerate', self.framerate])
        self.command = [
            'ffmpeg', '-hide_banner', '-loglevel', 'error', '-nostdin',
            *input_args, '-i', self.device,
            '-vf', 'fps=15', '-q:v', '4',
            '-f', 'image2pipe', '-vcodec', 'mjpeg', 'pipe:1',
        ]
        self.process = subprocess.Popen(self.command, stdout=subprocess.PIPE)
        self.worker = threading.Thread(target=self._supervise, daemon=True)
        self.worker.start()
        return self

    def _supervise(self):
        while not self.stopping.is_set():
            try:
                if self.process is None:
                    self.process = subprocess.Popen(self.command, stdout=subprocess.PIPE)
                self._read()
            except OSError as error:
                print('Camera read failed:', self.device, error, flush=True)
            finally:
                self._release()
            if self.stopping.wait(2):
                break
            print('Reopening camera:', self.device, flush=True)

    def _read(self):
        pending = b''
        last = time.monotonic()
        while not self.stopping.is_set():
            if time.monotonic() - last > 5:
                break
            if not select.select([self.process.stdout], [], [], .25)[0]:
                continue
            chunk = self.process.stdout.read1(16384)
            if not chunk:
                break
            frames, pending = split_jpegs(pending + chunk)
            if frames:
                with self.lock:
                    self.frame = frames[-1]
                    self.received = last = time.monotonic()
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
        self.stopping.set()
        if self.device:
            self.worker.join()
            self._release()

    def _release(self):
        if self.process:
            self.process.terminate()
            try:
                self.process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait(timeout=3)
            self.process.stdout.close()
            self.process = None
