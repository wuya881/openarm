"""Build the workbench Dora graph and run its feedback-anchored OpenArm 1.0 IK node."""
import argparse
import json
import math
import os
from pathlib import Path
import shlex
import sys
import tempfile
import time

from coordinator_core import joint_names
from dora_capture_driver import configure_gripper, left_target
from dora_v1_motion import V1ArmIK, V1MotionIK, relative_target, simulation_hand
from official_webxr_core import hand as tracked_hand
from vr_kinematics import vector

SIDES = ('right', 'left')
MAX_AGE = .20
PERIOD = 1 / 250
GRIP_RELEASE_THRESHOLD = .60


class RealArmIK(V1ArmIK):
    period = PERIOD
    # Stock OpenArm IK caps, J1 to J7. J8 is independent.
    joint_speed_limits = (2., 2., 3.14, 3.14, 6.3, 6.3, 6.3)
    max_joint_speed = max(joint_speed_limits)


class RealMotionIK(V1MotionIK):
    arm_solver = RealArmIK
    linear_limit, angular_limit = 1., 6.
    max_joint_speed = RealArmIK.max_joint_speed


def build_solver():
    xml = Path(__file__).with_name('simulation_v1.urdf').read_text(encoding='utf8')
    # Warm up without hardware. Actual commands require fresh driver measurements.
    seed = {name: value for side in SIDES for name, value in
            zip(joint_names(side), [0., 0., 0., math.pi/2, 0., 0., 0., 0.])}
    return RealMotionIK(xml, seed, seed), seed


class RealArm:
    def __init__(self, side, solver):
        self.side = side
        self.names = joint_names(side)[:7]
        self.solver = solver
        self.reset()

    def reset(self):
        self.reference = None
        self.pause()

    def pause(self):
        self.released = False
        self.armed = False
        self.left_probe_ready = False
        self.anchor = None
        self.grip_held = False

    def step(self, measured, hand, trigger, held, gripper, dt):
        if not self.armed:
            if not held and trigger <= .25:
                self.released = True
            if held or not self.released or trigger < .85:
                return None
            if self.reference is None:
                self.reference = [measured[n] for n in self.names]
            self.armed = True
        elif held:
            if self.anchor is None:
                # Preserve the command that supports the load on a regrip.
                held_pose = dict(measured)
                held_pose.update(zip(self.names, self.reference))
                self.anchor = (hand, self.solver.model.tcp(self.side, held_pose))
            else:
                start, origin = self.anchor
                target = relative_target(start, hand, origin)
                reference = dict(measured)
                reference.update(zip(self.names, self.reference))
                self.reference = self.solver.step(reference, measured, {self.side:target}, dt)[self.side]
        else:
            self.anchor = None
        if self.side == 'left':
            # Never use the alignment squeeze as the test motion, including
            # after tracking loss. Derive J8 here to reject stale mappings.
            if trigger <= .05 and not held:
                self.left_probe_ready = True
            gripper = left_target(trigger) if self.left_probe_ready else left_target(0.)
        return self.reference + [gripper]


def render_graph(repo, destination, *, config_factory, right_open):
    import yaml
    def load(name):
        return yaml.safe_load((repo/name).read_text(encoding='utf8'))
    def save(name, value):
        path = destination/name
        path.parent.mkdir(exist_ok=True, parents=True)
        with tempfile.NamedTemporaryFile(mode='w', dir=path.parent, delete=False, encoding='utf8') as f:
            yaml.safe_dump(value, f, sort_keys=False)
        os.replace(f.name, path)
        return path
    def by_id(graph):
        return {node['id']:node for node in graph['nodes']}
    def latest(source):
        return {'source':source, 'queue_size':1}

    graph = load('dataflow.yaml')
    leader = load('modules/leader-webxr.yaml')
    robot = load('modules/robot-pedestal.yaml')
    top, leaders, followers = map(by_id, (graph, leader, robot))
    ik = leaders['ik']
    for side in SIDES:
        if (followers[side]['inputs']['move_position'] != '_mod/position_'+side or
                'state' not in followers[side]['outputs'] or
                not {'pose_'+side, 'trigger_'+side, 'grip_'+side} <= set(leaders['webxr']['outputs'])):
            raise ValueError('Unsupported installed Dora graph for '+side)
        followers[side]['inputs']['request_state'] = latest('_mod/camera_tick')
        # Keep each driver's original side, CAN and alignment arguments.
        driver = followers[side]
        driver['path'] = sys.executable
        wrapper = Path(__file__).with_name('dora_capture_driver.py').resolve()
        args = shlex.split(driver['args'])
        if args.count('--config') != 1 or args[args.index('--side')+1] != side:
            raise ValueError('Unexpected Dora driver arguments for '+side)
        index = args.index('--config') + 1
        config = config_factory(args[index])
        configure_gripper(config, side, right_open)
        args[index] = str(save('.workbench-v1-'+side+'.yaml', config._config).resolve())
        driver['args'] = shlex.join([str(wrapper)] + args)
    ik['path'] = sys.executable
    ik['args'] = shlex.join([str(Path(__file__).resolve()), 'node'])
    ik['inputs'] = {'session':'webxr/status', 'arm_command':'_mod/arm_command',
                    'command':'_mod/command', 'frame':latest('webxr/workbench_frame')}
    leader['module']['inputs'].extend(['arm_command','command'])
    top['leader']['inputs']['arm_command'] = 'ui/arm_command'
    top['leader']['inputs']['command'] = 'ui/command'
    for side in SIDES:
        state = 'state_'+side
        leader['module']['inputs'].append(state)
        top['leader']['inputs'][state] = 'robot/'+state
        ik['inputs'][state] = latest('_mod/'+state)
    # Publish one coherent raw hand/button frame, in the same WebXR local
    # reference space as the simulator. The official head-relative pose and
    # other upstream outputs continue to be available to the original graph.
    leaders['webxr']['path'] = sys.executable
    leaders['webxr']['args'] = shlex.join([str(Path(__file__).resolve()), 'webxr'])
    leaders['webxr']['outputs'].append('workbench_frame')
    leaders['webxr'].setdefault('env', {})['POSE_TIMEOUT'] = '0.12'
    top['leader']['module'] = 'modules/.workbench-v1-leader.yaml'
    top['robot']['module'] = 'modules/.workbench-v1-robot.yaml'
    graph['nodes'].append({
        'id':'workbench-feedback', 'path':sys.executable,
        'args':shlex.quote(str(Path(__file__).with_name('dora_live_feedback.py').resolve())),
        'inputs':{'command':'ui/command', 'arm_command':'ui/arm_command',
                  'capture_status':latest('robot/status_right'),
                  'capture_status_left':latest('robot/status_left'),
                  **{'state_'+side:latest('robot/state_'+side) for side in SIDES}},
    })
    save(top['leader']['module'], leader)
    save(top['robot']['module'], robot)
    return save('.workbench-v1.yaml', graph)


def trigger_target(trigger, side, official):
    if side == 'left':
        return left_target(trigger)
    return official._map_trigger_to_gripper(trigger, side)


def run_webxr():
    import pyarrow as pa
    from dora_openarm_webxr import main as official
    from starlette.responses import JSONResponse
    @official.app.middleware('http')
    async def identify(request, call_next):
        if request.method == 'GET' and request.url.path == '/openarm-info':
            return JSONResponse({'mode':'dora-real-v1','protocol':1,'actuators':True},
                                headers={'Cache-Control':'no-store'})
        return await call_next(request)

    process = official._process_frame
    end = official._on_session_end

    def publish(frame):
        official.node.send_output('workbench_frame', pa.array([json.dumps(frame)]),
                                  {'timestamp':time.time_ns()})

    def receive(raw, state):
        previous = state.last_sequence
        process(raw, state)
        if state.last_sequence <= previous:
            return
        frame = {key:raw.get(key) for key in ('space_id','visibility','sequence')}
        for side in SIDES:
            for field in ('pose','trigger','grip'):
                key = field+'_'+side
                frame[key] = raw.get(key)
            trigger = frame['trigger_'+side]
            if isinstance(trigger,(int,float)) and math.isfinite(trigger) and 0 <= trigger <= 1:
                frame['gripper_'+side] = trigger_target(trigger, side, official)
        if not raw.get('pose_reference'):
            frame['visibility'] = 'untracked'
        publish(frame)

    def session_end():
        end()
        publish({})

    official._process_frame = receive
    official._on_session_end = session_end
    # Do not let the wrapper's 'webxr' subcommand reach upstream argparse.
    sys.argv = [sys.argv[0]]
    official.main()


def measured_positions(states):
    measured = {}
    for side in SIDES:
        state = states[side][1]
        q = vector(state['qpos'], 8)
        if state.get('bus', {}).get('carrier') is False:
            raise ValueError(side+' CAN carrier lost')
        if 'motor_status' in state and state['motor_status'] != ['ENABLED']*8:
            raise ValueError(side+' motors unavailable: '+str(state['motor_status']))
        # J8 is motor radians here; this independent finger does not move the TCP.
        measured.update(zip(joint_names(side), q[:7]+[0.]))
    return measured


def run_events(events, solver, send, clock=time.time, meter=None):
    arms = {side:RealArm(side,solver) for side in SIDES}
    states = {}
    last = dict.fromkeys(SIDES, 0.)
    space = None
    last_frame = 0.
    enabled = True

    def pause():
        for arm in arms.values():
            arm.pause()

    for event in events:
        kind = event['type']
        key = event.get('id', '')
        if kind == 'STOP' or (kind == 'INPUT_CLOSED' and key in
                              ('command','frame','state_left','state_right','arm_command')):
            return
        if kind != 'INPUT':
            continue
        value = event['value'][0].as_py()
        if key == 'command':
            if value == 'quit':
                return
            continue
        if key == 'arm_command':
            enabled = value == 'start'
            states.clear()
            for arm in arms.values():
                arm.reset()
            continue
        if key == 'session':
            pause()
            continue
        if not enabled:
            continue
        now = clock()
        meta = event['metadata']
        stamp = meta.get('observation_timestamp', meta.get('timestamp'))
        if type(stamp) is not int or not 0 <= now-stamp/1e9 <= MAX_AGE:
            pause()
            continue
        ts = stamp/1e9
        if key.startswith('state_'):
            side = key[6:]
            previous = states.get(side)
            epoch = meta.get('start_epoch')
            if previous:
                if ts < previous[0]:
                    continue
                if epoch != previous[2]:
                    arms[side].reset()
                elif ts-previous[0] > MAX_AGE:
                    pause()
            states[side] = (ts,value,epoch)
            continue
        if key != 'frame' or ts <= last_frame:
            continue
        try:
            frame = json.loads(value)
            if not isinstance(frame, dict):
                raise ValueError('Invalid WebXR frame')
        except (TypeError, ValueError):
            pause()
            continue
        if ts-last_frame > MAX_AGE or frame.get('space_id') != space:
            pause()
        last_frame, space = ts, frame.get('space_id')
        if (not space or frame.get('visibility') != 'visible' or
                any(s not in states or not 0 <= now-states[s][0] <= MAX_AGE for s in SIDES)):
            pause()
            continue
        try:
            measured = measured_positions(states)
            for side in SIDES:
                solver.solvers[side].measured(measured)
        except (KeyError, TypeError, ValueError):
            pause()
            continue
        oldest = min(ts, *(s[0] for s in states.values()))
        for side, arm in arms.items():
            try:
                hand = tracked_hand(frame, side)
                # Use a lower release threshold once engaged so small changes in
                # grip pressure cannot repeatedly clear the relative pose anchor.
                grip = hand['held'] or (arm.grip_held and frame['grip_'+side] > GRIP_RELEASE_THRESHOLD)
                arm.grip_held = grip
                trigger = frame['trigger_'+side]
                gripper = frame['gripper_'+side]
                if not (0 <= trigger <= 1 and math.isfinite(gripper)):
                    raise ValueError('Invalid trigger')
                # Observe releases even between two solver steps.
                if not grip:
                    arm.anchor = None
                # Compare deadlines directly to avoid subtraction at the period boundary.
                if now < last[side] + PERIOD:
                    continue
                last[side] = now
                output = arm.step(measured, simulation_hand(hand), trigger, grip, gripper, PERIOD)
            except (KeyError, TypeError, ValueError) as error:
                if arm.armed:
                    print('V1 follow paused:', side, error, flush=True)
                arm.pause()
                continue
            if output is not None:
                if not 0 <= clock()-oldest <= MAX_AGE:
                    arm.pause()
                    continue
                metadata = {'timestamp':int(clock()*1e9)}
                if states[side][2] is not None:
                    metadata['start_epoch'] = states[side][2]
                send(side,output,metadata)
                if meter is not None:
                    sent = clock()
                    meter.record(side, sent, sent-ts, trigger, output[7], states[side][1])


def run_node():
    import dora
    import pyarrow as pa
    solver, _ = build_solver()
    node = dora.Node()
    output_type = pa.struct({'qpos':pa.list_(pa.float32())})
    def send(side, values, metadata):
        node.send_output('position_'+side,pa.array([{'qpos':values}],type=output_type),metadata)
    node.send_output('status', pa.array(['ready']))
    from dora_live_feedback import OutputMeter
    with OutputMeter() as meter:
        run_events(node,solver,send,meter=meter)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode',choices=('node','webxr','check','prepare'))
    args = parser.parse_args()
    if args.mode == 'node':
        run_node()
        return
    if args.mode == 'webxr':
        run_webxr()
        return
    repo = Path(os.environ['OPENARM_DORA_DIR'])
    from dora_openarm_webxr import main as webxr
    for name in ('_process_frame','_on_session_end','_map_trigger_to_gripper','main'):
        if not callable(getattr(webxr, name, None)):
            raise SystemExit('Unsupported official WebXR API: '+name)
    from official_webxr_assets import official_real_module
    official_real_module((Path(webxr.__file__).parent/'static/ar.js').read_text(encoding='utf8'))
    solver, initial = build_solver()
    from openarm_driver.config import Config
    options = dict(config_factory=Config, right_open=float(trigger_target(0., 'right', webxr)))
    if args.mode == 'check':
        with tempfile.TemporaryDirectory() as folder:
            render_graph(repo,Path(folder), **options)
        for side in SIDES:
            arm = RealArm(side,solver)
            hand = ([0.,0.,0.], [0.,0.,0.,1.])
            arm.step(initial,hand,0.,False,0.,PERIOD)
            aligned = arm.step(initial,hand,1.,False,0.,PERIOD)
            arm.step(initial,hand,0.,True,0.,PERIOD)
            still = arm.step(initial,hand,0.,True,0.,PERIOD)
            if aligned != still or still[:7] != [initial[n] for n in arm.names]:
                raise RuntimeError(side+' stationary wrist handover failed')
        print('OPENARM_V1_IK_OK')
    else:
        print(render_graph(repo,repo, **options))


if __name__ == '__main__':
    main()
