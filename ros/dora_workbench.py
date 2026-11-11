"""Run the official WebXR and IK nodes against a read-only diagnostic sink."""
import argparse
import hashlib
import json
import math
import os
import re
import shlex
import subprocess
import sys
import tempfile
import time
from pathlib import Path

PROBE_MODE = 'dora-probe'
PORT = 8445
MAX_AGE = .75
XR_OUTPUTS = ('pose_right pose_left trigger_right trigger_left grip_right grip_left '
              'joystick_x_right joystick_y_right joystick_x_left joystick_y_left '
              'button_a button_b button_x button_y status vr_receive_times pose_reference command').split()


def probe_graph(repo, runner, run, cert=None):
    def latest(source):
        return {'source': source, 'queue_size': 1}

    def args(*values):
        return ' '.join(shlex.quote(str(v)) for v in values)

    python = str(repo / '.venv/bin/python')
    if cert is None:
        cert = repo / 'nodes/dora-openarm-webxr/example'
    return {'nodes': [
        {'id': 'webxr', 'path': python, 'args': args(runner, 'webxr', run),
         'env': {'HOST': os.getenv('OPENARM_XR_HOST', '0.0.0.0'), 'PORT': str(PORT), 'ICE_SERVERS': '[]',
                 'POSE_TIMEOUT': '0.25',
                 'TLS_CERTIFICATE_FILE': str(cert / 'server.crt'),
                 'TLS_KEY_FILE': str(cert / 'server.key'),
                 'VIEW_CONFIGURATION_FILE': str(run / 'view.yaml')},
         'inputs': {'tick': 'dora/timer/millis/4'},
         'outputs': list(XR_OUTPUTS)},
        {'id': 'ik', 'path': str(repo / '.venv/bin/dora-openarm-ik'),
         'args': args('--xml', run / 'openarm_v1.xml',
                      '--mode', 'bimanual', '--origin-frame', 'world',
                      '--frame-left', 'left_ee_control_point',
                      '--frame-right', 'right_ee_control_point',
                      '--tick-hz', 250, '--max-iters', 5, '--damping', .1,
                      '--posture-cost', 0, '--lm-damping', .01, '--limit-velocity'),
         'inputs': {'target_' + side: latest('webxr/pose_' + side)
                    for side in ('left', 'right')},
         'outputs': ['position_left', 'position_right', 'status']},
        {'id': 'report', 'path': python, 'args': args(runner, 'sink', run),
         'inputs': {'heartbeat': 'dora/timer/millis/250', 'ik_ready': 'ik/status',
                    'xr': latest('webxr/vr_receive_times'),
                    'target_left': latest('webxr/pose_left'), 'target_right': latest('webxr/pose_right'),
                    'left': latest('ik/position_left'), 'right': latest('ik/position_right')}},
    ]}


def valid_joints(values):
    return (isinstance(values, list) and len(values) == 8 and
            all(type(v) in (int, float) and math.isfinite(v) for v in values))


def read_probe_state(path, now=None, model=None):
    now = time.monotonic() if now is None else now
    try:
        samples = json.loads(path.read_text(encoding='utf8'))
        if not isinstance(samples, dict):
            samples = {}
    except (OSError, ValueError):
        samples = {}
    result = dict(mode=PROBE_MODE, protocol=1, actuators=False,
                ready=samples.get('ik_ready') is True and
                type(samples.get('heartbeat')) in (int, float) and
                0 <= now - samples['heartbeat'] <= MAX_AGE, **{
        key: type(samples.get(key)) in (int, float) and 0 <= now - samples[key] <= MAX_AGE
        for key in ('xr', 'left', 'right')
    })
    if result['xr'] and result['left'] and result['right']:
        joints = {side: samples.get(side + '_qpos') for side in ('left', 'right')}
        if all(valid_joints(values) for values in joints.values()):
            result['positions'] = {
                'openarm_{}_joint{}'.format(side, i + 1): values[i]
                for side, values in joints.items() for i in range(7)
            }
    targets = {}
    for side in ('left', 'right'):
        key = 'target_' + side
        target, stamp = samples.get(key + '_pose'), samples.get(key)
        if valid_joints(target) and type(stamp) in (int, float) and 0 <= now - stamp <= MAX_AGE:
            targets[side] = target[:3]
    if result['xr'] and targets:
        result['targets_xyz_m'] = targets
        if model is not None and 'positions' in result:
            result['tcp_xyz_m'] = {side: model.tcp(side, result['positions'])[0] for side in targets}
    return result


def sink(run):
    import dora
    path = run / 'status.json'
    staged = run / 'status.tmp'
    samples = {}
    written = 0.
    reported = False
    for event in dora.Node():
        if event['type'] == 'INPUT_CLOSED' and event.get('id') == 'ik_ready':
            samples['ik_ready'] = False
            continue
        if event['type'] != 'INPUT':
            continue
        key = event['id']
        if key == 'heartbeat':
            now = time.monotonic()
            samples['heartbeat'] = now
            staged.write_text(json.dumps(samples), encoding='utf8')
            staged.replace(path)
            written = now
            continue
        if key == 'ik_ready':
            samples['ik_ready'] = event['value'].to_pylist() == ['ready']
            continue
        if key not in ('xr', 'left', 'right', 'target_left', 'target_right') or len(event['value']) != 1:
            continue
        value = event['value'][0].as_py()
        if key == 'xr':
            if type(value) is not int or not 0 <= time.time_ns() - value < 750_000_000:
                continue
        elif key.startswith('target_'):
            if not isinstance(value, dict) or not valid_joints(value.get('pose')):
                continue
            samples[key + '_pose'] = value['pose']
        elif not isinstance(value, dict) or not valid_joints(value.get('qpos')):
            continue
        else:
            samples[key + '_qpos'] = value['qpos']
        now = time.monotonic()
        samples[key] = now
        if now - written >= .1:
            staged.write_text(json.dumps(samples), encoding='utf8')
            staged.replace(path)
            written = now
        if not reported and all(0 <= now - samples.get(k, -10.) < MAX_AGE
                                for k in ('xr', 'left', 'right')):
            print('DORA_WORKBENCH_BOTH_IK_OK: Quest frames and both IK outputs; no CAN', flush=True)
            reported = True


def webxr(run):
    from starlette.responses import JSONResponse, Response
    from dora_openarm_webxr import main as official
    from official_webxr_assets import replace_once
    from vr_kinematics import FKModel

    model = FKModel(Path(__file__).with_name('simulation_v1.urdf').read_text(encoding='utf8'))

    source = (Path(official.__file__).parent / 'static/connection.js').read_text(encoding='utf8')
    source = replace_once(source, 'signal = postOffer, onGathered',
                          'signal = postOffer, onGathered, abortSignal')
    source = replace_once(source, 'const pc = new RTCPeerConnection(CONFIGURATION);',
                          '''if (abortSignal?.aborted) throw new Error("connection cancelled");
  const pc = new RTCPeerConnection(CONFIGURATION);
  const abort = () => pc.close();
  abortSignal?.addEventListener("abort", abort, {once: true});''')
    source = replace_once(source, 'const payload = await configured;',
                          '''const payload = await configured;
  abortSignal?.removeEventListener("abort", abort);''')
    source = replace_once(source, 'await pc.setLocalDescription(await pc.createOffer());',
                          '''configured.catch(() => {});
  await pc.setLocalDescription(await pc.createOffer());''')

    @official.app.middleware('http')
    async def probe_only(request, call_next):
        path = request.url.path
        if request.method == 'GET' and path == '/openarm-info':
            return JSONResponse(read_probe_state(run / 'status.json', model=model),
                                headers={'Cache-Control': 'no-store'})
        if request.method == 'GET' and path == '/connection.js':
            return Response(source, media_type='text/javascript')
        if request.method == 'POST' and path == '/offer':
            if request.query_params.getlist('openarm_mode') != [PROBE_MODE]:
                return JSONResponse({'error': 'Unexpected mode'}, status_code=409)
        else:
            return JSONResponse({'error': 'Not found'}, status_code=404)
        return await call_next(request)

    sys.argv[1:] = []
    print('DORA_WORKBENCH_PROBE=NO_CAN', flush=True)
    official.main()


def installed_v1_defaults(header):
    """Read the existing ROS driver's constants as evidence, not a CAN profile."""
    try:
        source = header.read_text(encoding='utf8')
    except OSError:
        return None
    source = re.sub(r'//[^\n]*', '', source)

    def block(name):
        match = re.search(r'\b' + name + r'\s*=\s*\{([^}]+)\}', source)
        return match.group(1) if match else ''

    def scalar(name):
        match = re.search(r'\b' + name + r'\s*=\s*([^;]+);', source)
        return match.group(1).strip() if match else None

    return {
        'header_sha256': hashlib.sha256(header.read_bytes()).hexdigest(),
        'motor_types': re.findall(r'MotorType::(\w+)', block('DEFAULT_MOTOR_TYPES')),
        'send_ids': re.findall(r'0x[0-9a-fA-F]+', block('DEFAULT_SEND_CAN_IDS')),
        'recv_ids': re.findall(r'0x[0-9a-fA-F]+', block('DEFAULT_RECV_CAN_IDS')),
        'gripper_motor_type': (scalar('DEFAULT_GRIPPER_MOTOR_TYPE') or '').split('::')[-1],
        'gripper_send_id': scalar('DEFAULT_GRIPPER_SEND_CAN_ID'),
        'gripper_recv_id': scalar('DEFAULT_GRIPPER_RECV_CAN_ID'),
        'gripper_motor_open_rad': scalar('GRIPPER_MOTOR_0_RADIANS'),
        'gripper_motor_closed_rad': scalar('GRIPPER_MOTOR_1_RADIANS'),
    }


def capture(repo):
    def read(*command):
        try:
            result = subprocess.run(command, cwd=str(repo), timeout=6, stdout=subprocess.PIPE,
                                    stderr=subprocess.STDOUT, text=True)
            return result.stdout.strip()
        except (OSError, subprocess.TimeoutExpired) as exc:
            return str(exc)

    lock = repo / 'uv.lock'
    from importlib.metadata import PackageNotFoundError, version
    versions = {}
    for pkg in ('dora-rs', 'dora-openarm-webxr', 'dora-openarm-kinematics',
                'dora-openarm', 'openarm-driver', 'openarm-control', 'openarm-can'):
        try:
            versions[pkg] = version(pkg)
        except PackageNotFoundError:
            versions[pkg] = None
    return {
        'repo_commit': read('git', 'rev-parse', 'HEAD'),
        'submodules': read('git', 'submodule', 'status', '--recursive'),
        'local_changes': read('git', 'status', '--short'),
        'lock_sha256': hashlib.sha256(lock.read_bytes()).hexdigest() if lock.is_file() else None,
        'versions': versions,
        'can_interfaces': read('ip', '-details', 'link', 'show', 'type', 'can'),
        'v1_ros_source_defaults': installed_v1_defaults(
            Path.home() / 'openarm-official-compare/src/openarm_hardware/include'
            / 'openarm_hardware/openarm_simple_hardware.hpp'),
        'ros_control_pids': read('pgrep', '-x', 'ros2_control_no'),
        'dora_related_pids': read('pgrep', '-f', r'(^|/)(dora-openarm|dora run |dora daemon)'),
        'can_frames_sent': 0,
        'native_1_0_profile_confirmed': False,
    }


def probe_certificate(repo, run):
    official = repo / 'nodes/dora-openarm-webxr/example'
    if all(path.is_file() and path.stat().st_size
           for path in (official / 'server.crt', official / 'server.key')):
        return official
    config = run / 'openssl.cnf'
    config.write_text('[req]\ndistinguished_name=dn\nx509_extensions=tls\n'
                      '[dn]\nCN=localhost\n[tls]\nsubjectAltName=DNS:localhost\n',
                      encoding='ascii')
    try:
        subprocess.run(
            ['openssl', 'req', '-x509', '-newkey', 'rsa:2048', '-sha256', '-nodes',
             '-days', '30', '-config', str(config), '-subj', '/CN=localhost',
             '-keyout', str(run / 'server.key'), '-out', str(run / 'server.crt')],
            check=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE, timeout=20)
    except (OSError, subprocess.SubprocessError) as error:
        raise SystemExit('Cannot create the temporary WebXR TLS certificate: {}'.format(error))
    return run


def run_probe(repo):
    venv = repo / '.venv/bin'
    for path in (venv / 'dora', venv / 'dora-openarm-ik'):
        if not path.is_file() or not os.access(str(path), os.X_OK):
            raise SystemExit('Missing: ' + str(path))
    from official_ik import build_calculation_model
    run = Path(tempfile.mkdtemp(prefix='openarm-dora-workbench-'))
    cert = probe_certificate(repo, run)
    urdf = Path(__file__).with_name('simulation_v1.urdf').read_text(encoding='utf8')
    build_calculation_model(urdf, run / 'openarm_v1.xml', dora_v1_tool_frame=True)
    (run / 'view.yaml').write_text(
        'view: none\nsession:\n  mode: immersive-ar\npose:\n  mode: relative\n',
        encoding='utf8')
    graph = run / 'probe.yaml'
    graph.write_text(json.dumps(probe_graph(repo, Path(__file__).resolve(), run, cert)), encoding='utf8')
    print('Official WebXR + IK probe; no driver or CAN node. '
          'Open the workbench URL printed by your frontend service.', flush=True)
    os.chdir(str(repo))
    os.execv(str(venv / 'dora'), [str(venv / 'dora'), 'run', str(graph)])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=['check', 'probe', 'ready', 'can-listen', 'sink', 'webxr'])
    parser.add_argument('path', type=Path)
    args = parser.parse_args()
    path = args.path.resolve()
    if args.action == 'check':
        print(json.dumps(capture(path), indent=2, ensure_ascii=False))
    elif args.action == 'probe':
        run_probe(path)
    elif args.action in ('ready', 'can-listen'):
        import openarm_can
        from dora_can_v1 import listen, offline_check
        if args.action == 'ready':
            report = offline_check(openarm_can)
            print('DORA_V1_CAN_OFFLINE_OK ' + json.dumps(report), flush=True)
            run_probe(path)
        else:
            report = listen(openarm_can)
            print(json.dumps(report, ensure_ascii=False, indent=2))
            if all('socket_error' in arm for arm in report['arms'].values()):
                raise SystemExit(2)
    elif args.action == 'sink':
        sink(path)
    else:
        webxr(path)


if __name__ == '__main__':
    main()
