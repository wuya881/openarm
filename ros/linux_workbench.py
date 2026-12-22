"""Serve the packaged workbench and relay signaling to local WebXR services."""
import argparse
from contextlib import ExitStack, contextmanager
import http.client
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import ipaddress
import json
import math
import mimetypes
import os
from pathlib import Path
import re
import shutil
import signal
import ssl
import subprocess
import tempfile
from threading import Event, Lock, Thread
import time
from urllib.parse import parse_qs, urlsplit
from capture_export import audited_export, export_batch
from training.bundle import ModelLibrary
from training.tasks import TASKS
from dora_start_pose import load_start_pose
from dora_live_feedback import read_bimanual_feedback, read_feedback, read_grippers
from fruit_capture import CaptureError, FruitCapture, capture_root
from official_webxr_assets import official_real_camera_panel, official_real_connection, official_real_module
from head_camera import CameraPreview
from voice_commands import AUDIO_FORMATS, AUDIO_MAX_BYTES, VoiceError, VoiceRecognizer, match_command


ROOT = Path(__file__).resolve().parent
SITE = ROOT / 'workbench'
MODELS = ModelLibrary(Path.home() / 'openarm-data' / 'models')
AUDIT = Lock()
LOCAL_TLS = ssl._create_unverified_context()
MAX_SIGNAL = 1024 * 1024
OFFICIAL_ASSETS = frozenset(('ar.js', 'connection.js', 'instructions.js', 'panel.js', 'stereo.js', 'video-source.js'))
ARM_JOINTS = {'openarm_{}_joint{}'.format(side, joint)
              for side in ('left', 'right') for joint in range(1, 8)}
DISPLAY_JOINTS = ARM_JOINTS | {'openarm_left_finger_joint1', 'openarm_right_finger_joint1'}
CAMERA_ENV = {
    '/camera/right-wrist.jpg': 'OPENARM_RIGHT_WRIST_CAMERA',
    '/camera/left-wrist.jpg': 'OPENARM_LEFT_WRIST_CAMERA',
    '/camera/head.jpg': 'OPENARM_HEAD_CAMERA',
}
CAPTURE_ROUTES = {'overhead': '/camera/head.jpg', 'wrist_right': '/camera/right-wrist.jpg',
                  'wrist_left': '/camera/left-wrist.jpg'}
CAPTURE_FILE = re.compile(r'/fruit-capture/([0-9a-f]{32})/(samples\.jsonl|(?:overhead|wrist_right|wrist_left)-[0-9]{6,}\.jpg)')
CAPTURE_QUALITY = re.compile(r'/fruit-capture/([0-9a-f]{32})/quality')
CAPTURE_DOWNLOAD = re.compile(r'/fruit-capture/batches/([a-z_]+)/([0-9a-f]{32})[.]zip')


def capture_inputs(cameras):
    inputs = read_bimanual_feedback()
    for name, route in CAPTURE_ROUTES.items():
        sample = cameras[route].sample()
        if sample:
            inputs[name] = sample
    return inputs


def open_cameras(stack, env):
    previews = {}
    started = False
    for route, variable in CAMERA_ENV.items():
        device = env.get(variable)
        if device and started:
            # Let each USB stream start before opening the next camera.
            time.sleep(2 if route == '/camera/head.jpg' else 1)
        previews[route] = stack.enter_context(CameraPreview(
            device,
            input_format=env.get(variable + '_FORMAT') or 'mjpeg',
            video_size=env.get(variable + '_SIZE') or '800x600',
            framerate=env.get(variable + '_FPS') or None,
        ))
        if device:
            started = True
    return previews


class JointFeedback:
    max_age = 0.5

    def __init__(self):
        self.sample = None

    def receive(self, message, wall_time=None, now=None):
        stamp = message.header.stamp
        timestamp = stamp.sec + stamp.nanosec / 1e9
        age = (time.time() if wall_time is None else wall_time) - timestamp
        if stamp.sec <= 0 or not 0 <= stamp.nanosec < 1e9 or not 0 <= age < self.max_age:
            return
        if len(message.name) != len(message.position) or len(set(message.name)) != len(message.name):
            return
        positions = {name: value for name, value in zip(message.name, message.position)
                     if name in DISPLAY_JOINTS}
        if ARM_JOINTS <= positions.keys() and all(math.isfinite(value) for value in positions.values()):
            self.sample = ((time.monotonic() if now is None else now) - age, positions)

    def snapshot(self, now=None):
        sample = self.sample
        if sample is None:
            return None
        age = (time.monotonic() if now is None else now) - sample[0]
        if 0 <= age < self.max_age:
            return {'source': 'ros-joint-states', 'age_ms': age * 1000, 'positions': sample[1]}
        return None


class CanFeedback:
    max_age = 0.5

    def __init__(self):
        self.positions = {}

    def receive(self, side, can_id, radians, now=None):
        index = can_id - 0x10
        if index == 8:
            name = 'openarm_{}_finger_joint1'.format(side)
            value = 0.044 * radians / -1.0472
        else:
            name = 'openarm_{}_joint{}'.format(side, index)
            value = radians
        self.positions[name] = (time.monotonic() if now is None else now, value)

    def fresh(self, now=None):
        now = time.monotonic() if now is None else now
        return {name: (now - stamp, value) for name, (stamp, value) in self.positions.copy().items()
                if 0 <= now - stamp < self.max_age}

    def snapshot(self, now=None):
        fresh = self.fresh(now)
        if not ARM_JOINTS <= fresh.keys():
            return None
        return {'source': 'can-v1', 'age_ms': max(age for age, _ in fresh.values()) * 1000,
                'positions': {name: value for name, (_, value) in fresh.items()}}


@contextmanager
def can_feedback(swap_can=False):
    import openarm_can
    from dora_can_v1 import INTERFACES, listen

    feedback = CanFeedback()
    stopped = Event()

    def receive():
        while not stopped.is_set():
            listen(openarm_can, seconds=0.5, on_position=feedback.receive, swap_can=swap_can)
            stopped.wait(0.05)

    worker = Thread(target=receive)
    left, right = INTERFACES['left'], INTERFACES['right']
    if swap_can:
        left, right = right, left
    print('CAN_FEEDBACK left={} right={} (read only)'.format(left, right), flush=True)
    worker.start()
    try:
        yield feedback
    finally:
        stopped.set()
        worker.join()


def official_dora_page(host, port=8443):
    """Only offer a real session routed through the workbench 1.0 solver."""
    connection = http.client.HTTPSConnection(host, port, context=LOCAL_TLS, timeout=1.5)
    try:
        connection.request('GET', '/openarm-info')
        response = connection.getresponse()
        if response.status != 200:
            return False
        info = json.loads(response.read(8192))
        return (isinstance(info,dict) and info.get('mode') == 'dora-real-v1' and
                info.get('protocol') == 1 and info.get('actuators') is True)
    except (OSError, ValueError, http.client.HTTPException):
        return False
    finally:
        connection.close()


def dora_entry_ready(server):
    return server.official_entry and official_dora_page('127.0.0.1', server.official_port)


@contextmanager
def ros_feedback(enabled):
    if not enabled:
        yield None
        return
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions
    from sensor_msgs.msg import JointState

    feedback = JointFeedback()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('openarm_workbench_feedback')
    node.create_subscription(JointState, '/joint_states', lambda msg: feedback.receive(msg), qos_profile_sensor_data)
    stopped = Event()

    def spin():
        while not stopped.is_set():
            rclpy.spin_once(node, timeout_sec=0.1)

    worker = Thread(target=spin)
    worker.start()
    try:
        yield feedback
    finally:
        stopped.set()
        worker.join()
        node.destroy_node()
        rclpy.shutdown()


class WorkbenchHandler(BaseHTTPRequestHandler):
    timeout = 15
    protocol_version = 'HTTP/1.1'

    def parse_request(self):
        self.protocol_version = 'HTTP/1.1'
        if not super().parse_request():
            return False
        # Reuse TLS only for bodyless XR snapshots. Keep all other routes
        # one request per connection, especially uploads and streaming ZIPs.
        if (self.command != 'GET' or self.path not in {p+'?xr=1' for p in CAMERA_ENV}
                or 'Content-Length' in self.headers or 'Transfer-Encoding' in self.headers):
            self.close_connection = True
            self.protocol_version = 'HTTP/1.0'
        return True

    def permitted(self):
        if ipaddress.ip_address(self.client_address[0]) in self.server.clients:
            return True
        self.send_error(403)
        return False

    def do_GET(self):
        if not self.permitted():
            return
        path = urlsplit(self.path)
        if path.path in ('/', '/real-preview'):
            self.send_response(302)
            self.send_header('Location', '/real-preview/')
            self.send_header('Content-Length', '0')
            self.end_headers()
        elif path.path.startswith('/real-preview/'):
            name = path.path[len('/real-preview/'):] or 'index.html'
            self.asset(SITE / name, SITE)
        elif path.path == '/workspace_transport.mjs':
            self.asset(ROOT / 'workspace_transport.mjs', ROOT)
        elif path.path == '/voice/status':
            self.send_json(200, {'ready': self.server.voice is not None})
        elif path.path == '/models':
            library = getattr(self.server, 'models', MODELS)
            self.send_json(200, {task: {'versions': library.versions(task), 'selected': library.selected(task)}
                                 for task in TASKS})
        elif path.path == '/workbench-check':
            library = getattr(self.server, 'models', MODELS)
            self.send_json(200, {
                'cameras': {route: self.server.cameras[route].latest(max_age=1) is not None for route in CAMERA_ENV},
                'dora': dora_entry_ready(self.server), 'voice': self.server.voice is not None,
                'models': {task: library.selected(task) for task in TASKS}
            })
        elif path.path.startswith('/fruit-capture/'):
            capture = getattr(self.server, 'capture', None)
            replay = CAPTURE_FILE.fullmatch(path.path)
            quality = CAPTURE_QUALITY.fullmatch(path.path)
            download = CAPTURE_DOWNLOAD.fullmatch(path.path)
            if capture is not None and path.path == '/fruit-capture/status':
                self.send_json(200, capture.status())
            elif capture is not None and path.path in ('/fruit-capture/audit', '/fruit-capture/merged.zip'):
                task = parse_qs(path.query).get('task', [''])[0]
                self.review_task(capture, task, path.path.endswith('.zip'),
                                 parse_qs(path.query).get('arms') != ['right'])
            elif capture is not None and path.path == '/fruit-capture/directory':
                task = parse_qs(path.query, keep_blank_values=True).get('task')
                try:
                    listing = capture.directory(task[0]) if task else capture.directory()
                except CaptureError as error:
                    self.send_json(400, {'error': str(error)})
                    return
                self.send_json(200, listing)
            elif capture is not None and download:
                self.download_batch(capture, download[1], download[2])
            elif capture is not None and quality:
                report = capture.quality(quality[1])
                if report is None:
                    self.send_error(404)
                else:
                    self.send_json(200, report)
            elif capture is not None and replay:
                candidate = capture.replay_path(replay[1], replay[2])
                if candidate is None:
                    self.send_error(404)
                    return
                folder = capture.episode_folder(replay[1])
                if folder is None:
                    self.send_error(404)
                    return
                base = folder if folder in candidate.parents else folder.parent.parent / 'openarm_dataset'
                self.asset(candidate, base)
            else:
                self.send_error(404)
        elif path.path == '/openarm-feedback':
            feedback = getattr(self.server, 'feedback', None)
            dora_enabled = getattr(self.server, 'official_entry', False)
            sample = read_feedback() if dora_enabled else None
            if sample is None and feedback is not None:
                sample = feedback.snapshot()
            payload = {'enabled': dora_enabled or feedback is not None, 'sample': sample,
                       'startup': self.server.start_pose}
            if sample is None and isinstance(feedback, CanFeedback):
                payload['missing_joints'] = sorted(ARM_JOINTS - feedback.fresh().keys())
            if dora_enabled and path.query == 'grippers=1':
                payload['grippers'] = read_grippers()
                if getattr(self.server,'passive',None):
                    payload['passive'] = self.server.passive.snapshot()
                    payload['passive']['local'] = self.client_address[0] == self.server.server_address[0]
            data = json.dumps(payload).encode('utf-8')
            self.headers_for(200, 'application/json', len(data))
            self.wfile.write(data)
        elif path.path in CAMERA_ENV:
            preview = self.server.cameras[path.path]
            frame = preview.latest(max_age=0.5) if path.query == 'xr=1' else preview.latest()
            if frame is None:
                self.send_error(503, 'Camera has no fresh frame')
                return
            self.headers_for(200, 'image/jpeg', len(frame))
            self.wfile.write(frame)
        elif path.path == '/dora-real-entry':
            port = self.server.official_port
            url = ('https://{}:{}/'.format(self.server.server_address[0], port)
                   if dora_entry_ready(self.server) else None)
            data = json.dumps({'url': url}).encode('utf-8')
            self.headers_for(200, 'application/json', len(data))
            self.wfile.write(data)
        elif path.path in ('/sim/openarm-info', '/sim/connection.js', '/dora/openarm-info', '/dora/connection.js'):
            self.forward(path.path)
        elif (self.server.official_entry and path.path.startswith('/official-real/') and not path.query and
              path.path[len('/official-real/'):] in OFFICIAL_ASSETS):
            self.forward(path.path)
        else:
            self.send_error(404)

    def review_task(self, capture, task, download, dual=True):
        if task not in TASKS:
            self.send_json(400, {'error': '请选择任务'})
            return
        if not AUDIT.acquire(False):
            self.send_json(409, {'error': '正在质检其他数据，请稍后重试'})
            return
        try:
            with tempfile.TemporaryFile() as output:
                try:
                    report = audited_export(capture, task, output if download else None, dual=dual)
                except ImportError:
                    self.send_json(503, {'error': '请检查工作台环境中的 PyAV、PyArrow 和 PyYAML'})
                    return
                except (ValueError, OSError) as error:
                    self.send_json(422, {'error': str(error)})
                    return
                if not download:
                    self.send_json(200, report)
                    return
                self.send_response(200)
                self.send_header('Content-Type', 'application/zip')
                self.send_header('Content-Length', str(output.tell()))
                self.send_header('Content-Disposition', 'attachment; filename="{}-{}-verified.zip"'.format(
                    task, 'dual' if dual else 'right'))
                self.send_header('Cache-Control', 'no-store')
                self.end_headers()
                output.seek(0)
                shutil.copyfileobj(output, self.wfile)
        finally:
            AUDIT.release()

    def download_batch(self, capture, task, batch):
        try:
            root = capture.dataset_path(task)
        except CaptureError:
            self.send_error(404)
            return
        folder = root / batch
        if folder.resolve() != folder or not (folder / 'metadata.yaml').is_file():
            self.send_error(404)
            return
        self.send_response(200)
        self.send_header('Content-Type', 'application/zip')
        self.send_header('Content-Disposition', 'attachment; filename="{}-{}.zip"'.format(task, batch))
        self.send_header('Cache-Control', 'no-store')
        self.send_header('Connection', 'close')
        self.end_headers()
        self.close_connection = True
        try:
            export_batch(self.wfile, root, batch)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def do_POST(self):
        if not self.permitted():
            return
        path = urlsplit(self.path)
        if path.path in ('/grippers/begin','/grippers/end'):
            observer = getattr(self.server, 'passive', None)
            if (not observer or self.client_address[0] != self.server.server_address[0]
                    or self.headers.get('Origin') != self.server.origin
                    or self.headers.get('X-Gripper-Mode') != 'passive'):
                self.send_json(403, {'error':'请在一体机本机用启动窗口显示的完整工作台地址打开标定页。'})
                return
            try:
                if path.path.endswith('/begin'):
                    observer.begin()
                else:
                    observer.close(self.headers.get('X-Gripper-Session',''))
                self.send_json(200, observer.snapshot())
            except BlockingIOError:
                self.send_json(409, {'error':'实机启动器正在运行，请先使用「OpenArm-关闭实机」。'})
            except Exception as error:
                print('Passive setup:',error,flush=True)
                self.send_json(409, {'error':'只读标定失败：'+type(error).__name__+' '+str(error)[:220]})
            return
        if path.path == '/voice/recognize':
            self.recognize_voice()
            return
        if path.path in ('/models/import', '/models/select'):
            self.manage_model(path.path == '/models/import')
            return
        if path.path in ('/fruit-capture/start', '/fruit-capture/finish', '/fruit-capture/cancel',
                         '/fruit-capture/stage', '/fruit-capture/undo'):
            self.capture_command(path.path.rsplit('/', 1)[1])
            return
        mode = {'/sim/offer': 'simulation', '/dora/offer': 'dora-probe'}.get(path.path)
        official = path.path == '/official-real/offer' and self.server.official_entry and not path.query
        if (not official and (mode is None or path.query != 'openarm_mode=' + mode) or
                self.headers.get('Origin') != self.server.origin):
            self.send_error(403)
            return
        try:
            size = int(self.headers.get('Content-Length', ''))
        except ValueError:
            self.send_error(400)
            return
        if not 0 < size <= MAX_SIGNAL:
            self.send_error(413)
            return
        self.forward(path.path, path.query, self.rfile.read(size))

    def manage_model(self, upload):
        expected = 'application/zip' if upload else 'application/json'
        if self.headers.get('Origin') != self.server.origin or self.headers.get_content_type() != expected:
            self.send_error(403)
            return
        library = getattr(self.server, 'models', MODELS)
        try:
            size = int(self.headers.get('Content-Length', '0'))
            if upload:
                version = library.install(self.rfile, size)
            else:
                if not 0 < size <= 512:
                    raise ValueError('请选择模型版本')
                payload = json.loads(self.rfile.read(size))
                version = payload['version']
                library.select(payload['task'], version)
            self.send_json(200, {'version': version})
        except (TypeError, KeyError, ValueError, RecursionError) as error:
            self.send_json(400, {'error': str(error)})
        except OSError:
            self.send_json(500, {'error': '模型保存失败，请检查磁盘和权限'})

    def recognize_voice(self):
        if self.headers.get('Origin') != self.server.origin:
            self.send_error(403)
            return
        recognizer = self.server.voice
        if recognizer is None:
            self.send_json(503, {'error': 'Ubuntu 语音服务未配置。'})
            return
        media_type = self.headers.get_content_type()
        if media_type not in AUDIO_FORMATS:
            self.send_json(415, {'error': '浏览器录音格式不受支持。'})
            return
        try:
            size = int(self.headers.get('Content-Length', '0'))
        except ValueError:
            size = 0
        if not 0 < size <= AUDIO_MAX_BYTES:
            self.send_json(413, {'error': '录音为空或过长，请重新说一遍。'})
            return
        audio = self.rfile.read(size)
        if len(audio) != size:
            self.send_json(400, {'error': '录音上传中断，请再试一次。'})
            return
        try:
            transcript = recognizer.transcribe(audio, media_type)
        except VoiceError as error:
            self.send_json(error.status, {'error': str(error)})
            return
        command = match_command(transcript)
        payload = {'transcript': transcript, 'command': command, 'model_ready': False}
        version = getattr(self.server, 'models', MODELS).selected(command)
        if version:
            payload['matched_version'] = version
        self.send_json(200, payload)

    def capture_command(self, operation):
        capture = getattr(self.server, 'capture', None)
        if capture is None:
            self.send_error(404)
            return
        if (self.headers.get('Origin') != self.server.origin or
                self.headers.get_content_type() != 'application/json'):
            self.send_error(403)
            return
        try:
            size = int(self.headers.get('Content-Length', '0'))
            if not 0 < size <= 1024:
                self.send_error(413)
                return
            payload = json.loads(self.rfile.read(size))
            if not isinstance(payload, dict):
                raise ValueError('Expected a JSON object')
        except ValueError:
            self.send_error(400)
            return
        try:
            self.send_json(200, capture.command(operation, payload))
        except CaptureError as error:
            self.send_json(409, {'error': str(error)})
        except OSError:
            self.send_json(500, {'error': '无法写入采集目录，请检查磁盘和权限。'})

    def send_json(self, status, payload):
        data = json.dumps(payload, ensure_ascii=False).encode('utf-8')
        self.headers_for(status, 'application/json; charset=utf-8', len(data))
        self.wfile.write(data)

    def asset(self, candidate, base):
        candidate = candidate.resolve()
        try:
            candidate.relative_to(base)
            stream = candidate.open('rb')
        except (ValueError, OSError):
            self.send_error(404)
            return
        with stream:
            kind = ('text/javascript; charset=utf-8' if candidate.suffix in ('.js', '.mjs')
                    else mimetypes.guess_type(str(candidate))[0] or 'application/octet-stream')
            self.headers_for(200, kind, candidate.stat().st_size)
            shutil.copyfileobj(stream, self.wfile)

    def headers_for(self, status, kind, length):
        self.send_response(status)
        self.send_header('Content-Type', kind)
        self.send_header('Content-Length', str(length))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()

    def forward(self, path, query='', body=None):
        dora = path.startswith('/dora/')
        official = path.startswith('/official-real/')
        route = path[path.index('/', 1):]
        target = route + ('?' + query if query else '')
        port = self.server.official_port if official else 8445 if dora else 8446
        if official and body is not None and not official_dora_page('127.0.0.1', port):
            self.send_error(503, 'Official Dora WebXR is unavailable')
            return
        connection = http.client.HTTPSConnection('127.0.0.1', port,
                                                  context=LOCAL_TLS, timeout=5 if body is None else 15)
        try:
            connection.request(self.command, target, body=body, headers={'Content-Type': 'application/json'})
            response = connection.getresponse()
            data = response.read(MAX_SIGNAL + 1)
            if len(data) > MAX_SIGNAL:
                raise ValueError('Oversized local response')
            if response.status == 200 and route == '/openarm-info':
                status = json.loads(data)
                if (not isinstance(status, dict) or status.get('actuators') is not False or
                        status.get('mode') != ('dora-probe' if dora else 'simulation')):
                    self.send_error(403, 'Workbench requires a simulation or Dora probe backend')
                    return
            if response.status == 200 and dora and route == '/connection.js':
                data, count = re.subn(rb'const CONFIGURATION\s*=\s*\{.*?\n\};',
                                      b'const CONFIGURATION = {iceServers: []};', data, count=1,
                                      flags=re.DOTALL)
                if count != 1:
                    raise ValueError('Dora browser ICE configuration changed')
            if response.status == 200 and official and route == '/ar.js':
                data = official_real_module(data.decode('utf-8')).encode('utf-8')
            if response.status == 200 and official and route == '/connection.js':
                data = official_real_connection(data.decode('utf-8')).encode('utf-8')
            if response.status == 200 and official and route == '/panel.js':
                data = official_real_camera_panel(data.decode('utf-8')).encode('utf-8')
            kind = response.getheader('Content-Type', 'application/octet-stream')
            self.headers_for(response.status, kind, len(data))
            self.wfile.write(data)
        except (OSError, http.client.HTTPException, ValueError, RuntimeError):
            self.send_error(503, 'Local WebXR service unavailable')
        finally:
            connection.close()


def certificate(address):
    directory = ROOT / '.workbench-tls'
    directory.mkdir(mode=0o700, exist_ok=True)
    cert = directory / (address + '.crt')
    key = directory / (address + '.key')
    if cert.is_file() and key.is_file():
        return cert, key
    with tempfile.TemporaryDirectory(dir=str(directory)) as temporary:
        config = Path(temporary) / 'openssl.cnf'
        config.write_text('[req]\ndistinguished_name=dn\nx509_extensions=tls\n'
                          '[dn]\nCN={0}\n[tls]\nsubjectAltName=IP:{0}\n'.format(address),
                          encoding='ascii')
        new_cert = config.with_name('server.crt')
        new_key = config.with_name('server.key')
        subprocess.run(['openssl', 'req', '-x509', '-newkey', 'rsa:2048', '-sha256', '-nodes',
                        '-days', '365', '-config', str(config), '-subj', '/CN=' + address,
                        '-keyout', str(new_key), '-out', str(new_cert)],
                       check=True, capture_output=True, timeout=20)
        new_key.chmod(0o600)
        new_key.replace(key)
        new_cert.replace(cert)
    return cert, key


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--listen', required=True, type=ipaddress.IPv4Address, help='Linux LAN IPv4 address')
    parser.add_argument('--clients', type=ipaddress.IPv4Network, help='Allowed subnet, defaults to the local /24')
    parser.add_argument('--cert', type=Path)
    parser.add_argument('--key', type=Path)
    feedback = parser.add_mutually_exclusive_group()
    feedback.add_argument('--ros-feedback', action='store_true', help='Subscribe to ROS /joint_states for display')
    feedback.add_argument('--can-feedback', action='store_true', help='Listen passively to the v1 CAN motor state')
    parser.add_argument('--swap-can', action='store_true', help='Display left from can1 and right from can0')
    parser.add_argument('--official-dora-entry', action='store_true', help='Show the official Dora WebXR entry')
    parser.add_argument('--official-port', type=int, choices=(8443, 8444), default=8443)
    args = parser.parse_args()
    if args.swap_can and not args.can_feedback:
        parser.error('--swap-can requires --can-feedback')
    address = str(args.listen)
    if args.listen.is_unspecified or args.listen.is_multicast:
        parser.error('--listen must be a specific local IPv4 address')
    if bool(args.cert) != bool(args.key):
        parser.error('--cert and --key must be supplied together')
    if not (SITE / 'index.html').is_file():
        parser.error('Workbench assets are missing. Extract the complete deployment ZIP.')
    context = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
    try:
        cert, key = (args.cert, args.key) if args.cert else certificate(address)
        context.load_cert_chain(str(cert), str(key))
    except (OSError, subprocess.SubprocessError) as error:
        parser.exit(1, 'Cannot load or create the HTTPS certificate: {}\n'.format(error))

    def stop_on_term(_signum, _frame):
        raise SystemExit(0)

    signal.signal(signal.SIGTERM, stop_on_term)
    with ExitStack() as cameras, ThreadingHTTPServer((address, 8447), WorkbenchHandler) as server:
        server.official_entry = args.official_dora_entry
        if server.official_entry and os.environ.get('OPENARM_DORA_DIR'):
            from passive_gripper import PassiveSession
            server.passive = PassiveSession(os.environ['OPENARM_DORA_DIR'])
            cameras.callback(server.passive.close)
        server.official_port = args.official_port
        server.voice = VoiceRecognizer.configured()
        server.cameras = open_cameras(cameras, os.environ)
        server.capture = (cameras.enter_context(FruitCapture(
            capture_root(), lambda: capture_inputs(server.cameras), dual=True, dora_ready=lambda: dora_entry_ready(server)))
            if server.official_entry else None)
        try:
            server.start_pose = load_start_pose()
        except (ImportError, OSError, KeyError, TypeError, ValueError) as error:
            server.start_pose = None
            print('DORA_STARTUP_UNAVAILABLE: {}'.format(error), flush=True)
        with (can_feedback(args.swap_can) if args.can_feedback else ros_feedback(args.ros_feedback)) as source:
            server.feedback = source
            server.clients = args.clients or ipaddress.ip_network(address + '/24', strict=False)
            server.origin = 'https://{}:8447'.format(address)
            server.socket = context.wrap_socket(server.socket, server_side=True)
            print('WEBXR_WORKBENCH_URL=' + server.origin + '/real-preview/', flush=True)
            server.serve_forever()


if __name__ == '__main__':
    main()
