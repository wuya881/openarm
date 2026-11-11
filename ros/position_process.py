"""Bounded pipe to the existing Python 3.12 official IK environment."""
import hashlib
import json
import math
import os
from pathlib import Path
import queue
import subprocess
import threading
import time

MAX_LINE = 1048576


def finite_json(raw):
    def invalid(value):raise ValueError('Nonfinite IK JSON: '+value)
    return json.loads(raw, parse_constant=invalid)


class JsonProcess:
    def __init__(self, command, model_hash, env=None):
        self.model_hash, self.seq, self.closed = model_hash, 0, False
        self.lock, self.replies = threading.Lock(), queue.Queue(maxsize=2)
        self.proc = subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                     text=True, encoding='utf8', bufsize=1, env=env)
        threading.Thread(target=self.read, daemon=True).start()

    def read(self):
        try:
            while True:
                line = self.proc.stdout.readline(MAX_LINE+1)
                if not line:raise RuntimeError('Official IK process exited')
                if len(line) > MAX_LINE or not line.endswith('\n'):
                    raise ValueError('Official IK response exceeded pipe limit')
                self.replies.put_nowait(finite_json(line))
        except Exception as error:
            try:self.replies.put_nowait(error)
            except queue.Full:pass
        finally:
            self.proc.stdout.close()

    def request(self, payload, timeout):
        with self.lock:
            if self.closed:raise RuntimeError('Official IK process is closed; restart VR explicitly')
            try:
                deadline = time.monotonic()+timeout
                self.seq += 1
                data = dict(payload, id=self.seq, model_hash=self.model_hash)
                line = json.dumps(data, allow_nan=False, separators=(',',':'))+'\n'
                if len(line.encode('utf8')) > MAX_LINE:raise ValueError('Official IK request too large')
                written = queue.Queue(maxsize=1)
                def write():
                    try:
                        self.proc.stdin.write(line); self.proc.stdin.flush()
                        written.put_nowait(None)
                    except Exception as error:written.put_nowait(error)
                threading.Thread(target=write, daemon=True).start()
                try:failure = written.get(timeout=max(0.,deadline-time.monotonic()))
                except queue.Empty:raise TimeoutError('Official IK pipe write timed out')
                if failure:raise failure
                try:response = self.replies.get(timeout=max(0.,deadline-time.monotonic()))
                except queue.Empty:raise TimeoutError('Official position IK response timed out')
                if isinstance(response, Exception):raise response
                if (not isinstance(response,dict) or response.get('id') != self.seq or
                        response.get('model_hash') != self.model_hash):
                    raise ValueError('Stale or mismatched official IK response')
                if response.get('ok') is not True:
                    raise ValueError('Official IK: '+str(response.get('error','invalid result')))
                return response['result']
            except Exception:
                self.close()
                raise

    def close(self):
        self.closed = True
        if self.proc.poll() is None:
            self.proc.terminate()
            try:self.proc.wait(timeout=.5)
            except subprocess.TimeoutExpired:
                self.proc.kill(); self.proc.wait(timeout=.5)
        # The reader owns stdout until EOF. Closing stdin is enough to release
        # the write handle and never waits for a blocked reader on Windows.
        if self.proc.stdin:
            try:self.proc.stdin.close()
            except (OSError, ValueError):pass


class OfficialPositionProcess:
    def __init__(self, xml, reference, measured):
        executable = Path(os.environ.get('OPENARM_OFFICIAL_IK_PYTHON',
                          str(Path.home()/'dora-openarm-data-collection/.venv/bin/python')))
        if not executable.is_file():
            raise ValueError('Official IK Python missing: '+str(executable))
        self.hash = hashlib.sha256(xml.encode('utf8')).hexdigest()
        # ROS Humble's Python 3.10 paths must not enter the Dora 3.12 interpreter.
        environment = dict(os.environ)
        for name in ('PYTHONPATH','PYTHONHOME'):environment.pop(name, None)
        self.pipe = JsonProcess([str(executable), '-u', str(Path(__file__).with_name('position_worker.py'))], self.hash, environment)
        self.info = self.pipe.request(dict(op='init', xml=xml, reference=reference, measured=measured), 20.)
        if (not isinstance(self.info,dict) or self.info.get('protocol') != 1 or
                self.info.get('version') not in ('0.4.0','0.5.0')):
            self.close(); raise ValueError('Unsupported official IK worker version')

    def solve(self, reference, measured, targets, dt):
        result = self.pipe.request(dict(op='step', reference=reference, measured=measured,
                                       targets=targets, dt=dt), .08)
        if (not isinstance(result,dict) or set(result) != set(targets) or
                any(arm not in ('left','right') or not isinstance(q,list) or len(q)!=7 or
                    any(type(v) not in (int,float) or not math.isfinite(v) for v in q)
                    for arm,q in result.items())):
            self.close(); raise ValueError('Invalid official IK joint response')
        return result

    def close(self):self.pipe.close()
