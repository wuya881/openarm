import math
import json
import shlex
import tempfile
import unittest
from pathlib import Path
from importlib.util import find_spec
from types import SimpleNamespace


class DoraV1RealTests(unittest.TestCase):
    def test_real_period_and_shared_translation(self):
        from dora_v1_real import PERIOD, RealMotionIK
        from dora_v1_motion import relative_target, V1MotionIK
        self.assertEqual(PERIOD, .004)
        self.assertEqual((RealMotionIK.linear_limit, RealMotionIK.angular_limit), (1., 6.))
        self.assertEqual(RealMotionIK.arm_solver.joint_speed_limits, (2.,2.,3.14,3.14,6.3,6.3,6.3))
        self.assertEqual((V1MotionIK.linear_limit, V1MotionIK.angular_limit), (.15, 1.2))
        self.assertEqual(RealMotionIK.arm_solver.period, PERIOD)
        self.assertEqual(V1MotionIK.arm_solver.period, .020)
        origin = ([0.,0.,0.], [0.,0.,0.,1.])
        for distance, expected in [(.2,.2), (-.2,-.2), (.3,.3), (.8,.3)]:
            goal = relative_target(origin, ([distance,0.,0.], origin[1]), origin)
            self.assertAlmostEqual(goal[0][0], expected)
            self.assertEqual(goal[1], origin[1])
        start = ([.1, .2, .3], origin[1])
        goal = relative_target(start, ([.2, .1, .4], origin[1]), start)
        for value, expected in zip(goal[0], [.2, .1, .4]):
            self.assertAlmostEqual(value, expected)

    def test_output_measurement_counts_each_arm_and_expires(self):
        from dora_live_feedback import OutputMeter
        meter = OutputMeter()
        for i in range(100):
            meter.record('right', 10.001+i*.01, .003)
            if i%2 == 0:
                meter.record('left', 10.001+i*.01, .005)
        self.assertEqual(meter.snapshot(11.)['right'], {'hz':100, 'ms':3.})
        self.assertEqual(meter.snapshot(11.)['left'], {'hz':50, 'ms':5.})
        self.assertEqual(meter.snapshot(12.), {})
        for i in range(251):
            meter.record('right', 11+i*.004, .002)
        self.assertEqual(meter.snapshot(12.)['right']['hz'], 250)
        state = {'capture_target': [0.]*7+[-.02], 'capture_dispatch_ns': 11990000000,
                 'qpos': [0.]*7+[-.78]}
        meter.record('left', 12., .005, 1., -.019646, state)
        self.assertEqual(meter.snapshot(12.)['left'], dict(hz=1, ms=5., trigger=100,
                         requested=-.02, sent=-.02, measured=-.78))
        meter.record('left', 13., .005, 0., -.785, state)
        self.assertIsNone(meter.snapshot(13.)['left']['sent'])

    def test_grip_jitter_keeps_following_and_release_holds(self):
        from coordinator_core import joint_names
        from dora_v1_real import run_events

        now = [100.]
        sides = ('right', 'left')
        pose = dict(x=.3, y=.1, z=-.4, qx=0., qy=0., qz=0., qw=1.)
        validator = SimpleNamespace(measured=lambda values: None)
        model = SimpleNamespace(tcp=lambda side, values: ([0., 0., 0.], [0., 0., 0., 1.]))
        solver = SimpleNamespace(solvers=dict.fromkeys(sides, validator), model=model)

        def solve(reference, measured, targets, dt):
            side, = targets
            return {side: [reference[name] + .01 for name in joint_names(side)[:7]]}

        solver.step = solve

        def event(name, value):
            return {'id': name, 'type': 'INPUT', 'value': [SimpleNamespace(as_py=lambda: value)],
                    'metadata': {'timestamp': round(now[0] * 1e9), 'start_epoch': 1}}

        def trace():
            for grip, trigger in [(0., 0.), (0., 1.), (.67, 0.), (.72, 0.), (.73, 0.),
                                  (.69, 0.), (.71, 0.), (0., 0.), (.67, 0.), (.74, 0.), (.75, 0.)]:
                now[0] = round(now[0] + .0041, 6)
                frame = {'space_id': 'test', 'visibility': 'visible'}
                for side in sides:
                    yield event('state_' + side, {'qpos': [0.] * 8})
                    frame.update({'pose_' + side: pose, 'grip_' + side: grip,
                                  'trigger_' + side: trigger, 'gripper_' + side: 0.})
                yield event('frame', json.dumps(frame))
                now[0] = round(now[0] + .002, 6)
                yield event('frame', json.dumps(frame))
                now[0] = round(now[0] - .002, 6)

        outputs = {side: [] for side in sides}
        run_events(trace(), solver, lambda side, q, _: outputs[side].append(round(q[0], 3)),
                   clock=lambda: now[0])
        for arm in outputs.values():
            self.assertEqual(arm, [0., 0., 0., .01, .02, .03, .03, .03, .03, .04])

    @unittest.skipUnless(find_spec('openarm_control'), 'requires the Dora IK environment')
    def test_first_press_release_and_regrip_use_measured_v1_pose(self):
        from dora_v1_real import RealArm, build_solver
        from dora_v1_motion import V1MotionIK
        from webxr_simulation import SimulationIK
        from coordinator_core import joint_names
        solver, initial = build_solver()
        self.assertIs(SimulationIK, V1MotionIK)
        self.assertTrue(solver.solvers['left'].dora_v1_tool_frame)
        arm = RealArm('left', solver)
        q = [initial[j] for j in joint_names('left')[:7]]
        hand = ([.3, .1, .2], [0., 0., 0., 1.])
        def step(trigger, grip, pose=hand):
            return arm.step(initial, pose, trigger, grip, .01, .02)
        self.assertIsNone(step(1., False))
        self.assertIsNone(step(0., False))
        self.assertEqual(step(1., False)[:7], q)
        self.assertEqual(step(0., True)[:7], q)
        turned = (hand[0], [0., math.sin(.1), 0., math.cos(.1)])
        moved = step(0., True, turned)
        self.assertNotEqual(moved[:7], q)
        self.assertEqual(step(0., False, turned)[:7], moved[:7])
        # The drive is holding a reference under load. Regripping must not write
        # the load-induced deflection back as a new joint command.
        initial['openarm_left_joint4'] -= .09
        self.assertEqual(step(0., True, turned)[:7], moved[:7])
        self.assertEqual(step(0., True, turned)[:7], moved[:7])
        arm.pause()
        self.assertIsNone(step(1., False, turned))
        self.assertIsNone(step(0., False, turned))
        self.assertEqual(step(1., False, turned)[:7], moved[:7])
        arm.reset()
        self.assertIsNone(step(1., True, turned))

    def test_left_trigger_and_alignment(self):
        from dora_capture_driver import left_target, install_alignment
        from dora_v1_real import trigger_target
        mapper = SimpleNamespace(_map_trigger_to_gripper=lambda t, side: (t, side))
        self.assertEqual(trigger_target(.4, 'right', mapper), (.4, 'right'))
        angles = [trigger_target(i/10, 'left', mapper) for i in range(11)]
        self.assertEqual(angles[0], 0.)
        self.assertAlmostEqual(angles[-1], .06)
        self.assertTrue(all(a < b for a,b in zip(angles, angles[1:])))
        for invalid in (float('nan'), -1., 1.1):
            with self.assertRaises(ValueError):
                left_target(invalid)
        official = SimpleNamespace(_align=lambda *args, **kwargs: 'checked')
        install_alignment(official)
        def align(t, side='left_arm'):
            return official._align(None, None, [left_target(t)], side, .01, trigger='gripper')
        self.assertEqual(align(0), 'checked')
        self.assertFalse(align(.84))
        self.assertFalse(align(.85))
        self.assertEqual(align(0, 'right_arm'), 'checked')

    def test_probe_requires_second_press_after_every_alignment(self):
        from dora_v1_real import RealArm, PERIOD
        arm = RealArm('left', None)
        measured = dict.fromkeys(arm.names, 0.)
        def step(t):
            return arm.step(measured, None, t, False, -.785, PERIOD)
        for _ in range(2):
            self.assertIsNone(step(1))
            self.assertIsNone(step(0))
            self.assertEqual(step(1)[7], 0.)
            self.assertEqual(step(.6)[7], 0.)
            self.assertEqual(step(0)[7], 0.)
            self.assertEqual(step(.5), [0.]*7+[.03])
            self.assertEqual(step(1)[7], .06)
            self.assertEqual(step(0)[7], 0.)
            arm.pause()

    def test_graph_preserves_hardware_args_and_collects_feedback_independently(self):
        if not find_spec('yaml'):
            self.skipTest('requires PyYAML from the Dora environment')
        import yaml
        from dora_v1_real import render_graph
        fixture = Path(__file__).resolve().parents[2] / 'downloads/openarm-webxr-src'
        if not fixture.is_dir():
            self.skipTest('local official graph fixture unavailable')
        with tempfile.TemporaryDirectory() as folder:
            from dora_capture_driver import configure_gripper, left_target
            def config_factory(name):
                source = fixture/'lib/openarm_driver/src/openarm_driver/configs'/(name+'.yaml')
                data = yaml.safe_load(source.read_text(encoding='utf8'))
                return SimpleNamespace(_config=data, get_start_config=lambda:data['start'],
                    get_stop_config=lambda:data['stop'], get_joint_offsets=lambda arm:data['joint_offsets'][arm])
            for key, value in [('joint_limits', [-.4, 0.]), ('joint_offsets', .1)]:
                custom = config_factory('openarm_pedestal')
                custom._config[key]['left_arm'][7] = value
                with self.assertRaises(ValueError):
                    configure_gripper(custom, 'left', -math.pi/4)
            path = render_graph(fixture, Path(folder), config_factory=config_factory, right_open=-math.pi/4)
            graph = yaml.safe_load(path.read_text(encoding='utf8'))
            nodes = {n['id']: n for n in graph['nodes']}
            def module(key):
                return yaml.safe_load((path.parent / nodes[key]['module']).read_text(encoding='utf8'))
            robot = {n['id']: n for n in module('robot')['nodes']}
            leader = {n['id']: n for n in module('leader')['nodes']}
            original = yaml.safe_load((fixture / 'modules/robot-pedestal.yaml').read_text(encoding='utf8'))
            for side in ('left','right'):
                args = shlex.split(robot[side]['args'])
                self.assertTrue(args.pop(0).endswith('dora_capture_driver.py'))
                index = args.index('--config')+1
                actual = yaml.safe_load(Path(args[index]).read_text(encoding='utf8'))
                args[index] = 'openarm_pedestal'
                self.assertEqual(args, shlex.split(next(n['args'] for n in original['nodes'] if n['id']==side)))
                expected = config_factory(args[index])._config
                expected['start']['moves'][0]['position'][side+'_arm'][7] = (
                    left_target(0.) if side=='left' else -math.pi/4)
                if side == 'left':
                    expected['joint_limits']['left_arm'][7] = [-.02, .06]
                    expected['joint_velocity_limits'][7] = .12
                    expected['gripper_posforce_limits'] = [.12,.25]
                self.assertEqual(actual, expected)
                self.assertNotIn('position', str(robot[side]['inputs']['request_state']))
                self.assertEqual(nodes['leader']['inputs']['state_'+side], 'robot/state_'+side)
                self.assertEqual(leader['ik']['inputs']['frame']['source'], 'webxr/workbench_frame')
            self.assertIn('dora_v1_real.py', leader['ik']['args'])
            self.assertEqual(leader['ik']['inputs']['command'], '_mod/command')
            self.assertEqual(nodes['leader']['inputs']['command'], 'ui/command')
            display = nodes['workbench-feedback']
            self.assertNotIn('outputs', display)
            self.assertEqual(display['inputs']['capture_status_left']['source'], 'robot/status_left')
            for side in ('left', 'right'):
                self.assertEqual(display['inputs']['state_'+side]['source'], 'robot/state_'+side)

    @unittest.skipUnless(find_spec('openarm_control'), 'requires the Dora IK environment')
    def test_replay_raw_quest_frames_matches_simulation_and_stops_on_fault_and_quit(self):
        from coordinator_core import joint_names
        from dora_v1_real import build_solver, run_events
        from webxr_simulation import SimulationAdapter
        from official_webxr_core import hand
        solver, seed = build_solver()
        sim = SimulationAdapter(Path(__file__).with_name('simulation_v1.urdf').read_text(encoding='utf8'),
                                solver=solver, initial_positions=seed)
        sides = ('left','right')
        now = [100.]
        outputs = []
        sim_positions = dict(seed)
        def event(key, value):
            return {'id':key,'type':'INPUT','value':[SimpleNamespace(as_py=lambda:value)],
                    'metadata':{'timestamp':round(now[0]*1e9),'start_epoch':2}}
        def sample(index, grip, trigger, fault=False):
            now[0] += .025
            frame = {'sequence':index,'visibility':'visible','space_id':'test'}
            for side in sides:
                q = [sim_positions[n] for n in joint_names(side)]
                yield event('state_'+side, {'qpos':q, 'bus':{'carrier':not fault}})
                angle = .1 if index >= 4 else 0.
                frame.update({'pose_'+side:{'x':.3,'y':.1,'z':-.4,'qx':0.,'qy':math.sin(angle),
                                            'qz':0.,'qw':math.cos(angle)}, 'grip_'+side:grip,
                              'trigger_'+side:trigger, 'gripper_'+side:-.1 if side=='left' else .1})
            yield event('frame',json.dumps(frame))
            if index in (3,4):
                sim.positions = dict(sim_positions)
                goals = {s:sim.target(s,hand(frame,s)) for s in sides}
                from dora_v1_real import PERIOD
                expected = solver.step(sim.positions,sim.positions,goals,PERIOD)
                for side in sides:
                    sent = [q for s,q,_ in outputs[-2:] if s == side][0]
                    for a,b in zip(sent[:7],expected[side]):
                        self.assertAlmostEqual(a,b,places=6)
                    sim_positions.update(zip(joint_names(side)[:7],expected[side]))
        def trace():
            yield from sample(1,0.,0.)
            self.assertFalse(outputs)
            yield from sample(2,0.,1.)
            for side,q,metadata in outputs:
                self.assertEqual(q[:7], [seed[n] for n in joint_names(side)[:7]])
                self.assertEqual(metadata['start_epoch'],2)
            yield from sample(3,1.,0.)
            yield from sample(4,1.,0.)
            self.assertEqual(len(outputs),6)
            self.assertNotEqual(sim_positions,seed)
            yield from sample(5,1.,0.,fault=True)
            yield from sample(6,1.,1.)
            self.assertEqual(len(outputs),6)
            yield event('command','quit')
            self.fail('quit failed to break the Dora feedback cycle')
        try:
            run_events(trace(),solver,lambda *msg:outputs.append(msg),clock=lambda:now[0])
        finally:
            sim.close()
