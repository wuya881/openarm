import asyncio
import json
import os
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch
from test_official_webxr_core import frame


class SimulationTests(unittest.TestCase):
    def adapter(self, **options):
        import webxr_simulation
        self.assertTrue(hasattr(webxr_simulation, 'SimulationAdapter'), 'Missing independent v1 simulation')
        self.clock, self.events = [1.], []
        solver = Mock()
        from coordinator_core import joint_names
        options.setdefault('initial_positions', {
            name: (2. if name.endswith('_joint4') else 0.)
            for side in ('left', 'right') for name in joint_names(side)})
        solver.step.side_effect = lambda q,actual,targets,dt:{a:[q['openarm_'+a+'_joint'+str(i)] for i in range(1,8)] for a in targets}
        xml = (Path(__file__).with_name('simulation_v1.urdf')).read_text(encoding='utf8')
        adapter = webxr_simulation.SimulationAdapter(xml, now=lambda:self.clock[0], emit=self.events.append, solver=solver, **options)
        self.addCleanup(adapter.close)
        adapter.begin()
        return adapter,solver

    def test_simulation_has_no_ros_link_and_starts_in_hands_up(self):
        adapter,solver = self.adapter()
        self.assertFalse(hasattr(adapter,'ros'))
        self.assertEqual(adapter.positions['openarm_left_joint4'],2.)
        self.assertFalse(adapter.enabled)
        self.assertTrue(all(e.get('real') is not True for e in self.events))

    def test_each_simulation_session_restarts_at_the_configured_pose(self):
        initial, _ = self.adapter()
        preset = dict(initial.positions, openarm_left_joint4=1.57, openarm_right_joint4=1.53)
        adapter, _ = self.adapter(initial_positions=preset)
        self.assertEqual(adapter.positions, preset)
        adapter.positions['openarm_left_joint4'] = 0.8
        adapter.end()
        adapter.begin()
        self.assertEqual(adapter.positions, preset)

    def test_startup_uses_the_last_configured_move_with_v1_finger_units(self):
        from dora_start_pose import load_start_pose
        target = {'left_arm': [0, 0, 0, 1.57, 0, 0, 0, 0.4],
                  'right_arm': [0, 0, 0, 1.53, 0, 0, 0, -0.4]}
        config = Mock()
        config.return_value.get_start_config.return_value = {'moves': [{}, {'position': target}]}
        with patch.dict(sys.modules, {'openarm_driver.config': SimpleNamespace(Config=config)}):
            with patch.dict(os.environ, {'OPENARM_DORA_CONFIG': 'custom-pose.yaml'}):
                pose = load_start_pose()
        config.assert_called_once_with('custom-pose.yaml')
        self.assertEqual(pose['openarm_left_joint4'], 1.57)
        self.assertEqual(pose['openarm_right_joint4'], 1.53)
        self.assertEqual(pose['openarm_right_finger_joint1'], 0.0)

    def test_virtual_gripper_starts_closed_and_waits_for_its_own_press(self):
        adapter,_ = self.adapter()
        left = 'openarm_left_finger_joint1'
        right = 'openarm_right_finger_joint1'
        self.assertEqual((adapter.positions[left], adapter.positions[right]), (0., 0.))
        for seq in range(1, 19):
            self.clock[0] += .02
            adapter.receive(dict(frame(seq), trigger_left=0., trigger_right=0.))
            asyncio.run(adapter.tick())
        self.assertTrue(adapter.enabled)
        self.assertEqual((adapter.positions[left], adapter.positions[right]), (0., 0.))

        adapter.receive(dict(frame(19), trigger_left=1., trigger_right=0.))
        adapter.receive(dict(frame(20), trigger_right=0.))
        self.assertEqual(adapter.positions[left], 0.)
        adapter.receive(dict(frame(21), trigger_left=0., trigger_right=0.))
        asyncio.run(adapter.tick())
        model = self.events[-1]['positions']
        self.assertEqual((model[left], model[right]), (.044, 0.))

        adapter.receive(dict(frame(22), trigger_left=1., trigger_right=0.))
        self.assertEqual(adapter.positions[left], 0.)
        adapter.receive(dict(frame(23), trigger_left=0., button_b=True))
        self.assertEqual(adapter.positions[left], 0.)

    def test_release_and_tracking_loss_invalidate_an_inflight_solution(self):
        adapter,_ = self.adapter()
        adapter.enabled=True
        adapter.receive(frame(1,.9))
        version=adapter.epoch
        adapter.receive(frame(2,0.))
        self.assertGreater(adapter.epoch,version)
        version=adapter.epoch
        adapter.receive(dict(frame(3),pose_left=None))
        self.assertGreater(adapter.epoch,version)
        self.assertFalse(adapter.enabled)

    def test_b_stop_needs_fresh_released_x_to_resume(self):
        adapter,_ = self.adapter()
        adapter.receive(dict(frame(1),button_b=True))
        self.assertTrue(adapter.blocked)
        adapter.receive(dict(frame(2,.9),button_x=True))
        self.assertFalse(adapter.enabled)
        for i in range(3,24):
            self.clock[0]+=.02
            adapter.receive(frame(i))
        adapter.receive(dict(frame(24),button_x=True))
        self.assertFalse(adapter.blocked)

    def test_space_reset_requires_release_and_discards_old_target(self):
        adapter,_ = self.adapter()
        adapter.enabled=True;adapter.receive(frame(1,.9))
        adapter.receive(dict(frame(2,.9),space_id='reset-room'))
        self.assertFalse(adapter.enabled)
        self.assertEqual(adapter.anchors,{})

    def test_tracking_error_and_reset_cannot_clear_b_stop_latch(self):
        adapter,_=self.adapter()
        adapter.receive(dict(frame(1),button_b=True))
        adapter.receive(dict(frame(2),pose_left=None))
        self.assertTrue(adapter.blocked)
        adapter.receive(dict(frame(3),space_id='new-space'))
        self.assertTrue(adapter.blocked)

    def test_simulation_low_frame_rate_is_bounded_and_does_not_change_real_window(self):
        from official_webxr_core import FrameStream
        adapter,_=self.adapter()
        adapter.receive(frame(1))
        real=FrameStream();real.accept(frame(1),1.)
        self.assertTrue(adapter.stream.fresh(1.15))
        self.assertFalse(real.fresh(1.15))
        self.assertFalse(adapter.stream.fresh(1.26))


@unittest.skipUnless(os.environ.get('OPENARM_IK_TEST_SNAPSHOT'), 'Requires installed official IK')
class NumericalSimulationTests(unittest.TestCase):
    def test_three_axis_rotation_is_solved_on_the_v1_model(self):
        from webxr_simulation import SimulationIK
        from coordinator_core import joint_names
        from vr_kinematics import FKModel,axis_angle,multiply,inverse,rotation_vector,norm
        xml=Path(__file__).with_name('simulation_v1.urdf').read_text(encoding='utf8')
        seed={n:(2. if n.endswith('_joint4') else 0.) for a in ('left','right') for n in joint_names(a)}
        solver=SimulationIK(xml,seed,seed);model=FKModel(xml)
        for axis in ([1.,0.,0.],[0.,1.,0.],[0.,0.,1.]):
            q=dict(seed);before=model.tcp('left',q);target=(list(before[0]),multiply(axis_angle(axis,.15),before[1]))
            for _ in range(100):
                result=solver.step(q,q,{'left':target},.02)
                q.update(zip(joint_names('left')[:7],result['left']))
            after=model.tcp('left',q)
            self.assertGreater(norm(rotation_vector(multiply(after[1],inverse(before[1])))),.08)

    def test_dual_arm_hand_replay_moves_model_then_release_holds(self):
        from webxr_simulation import SimulationAdapter
        from coordinator_core import joint_names
        from vr_kinematics import FKModel,norm
        xml=Path(__file__).with_name('simulation_v1.urdf').read_text(encoding='utf8')
        async def run():
            clock=[1.];events=[]
            seed = {name: (1.5707963267948966 if name.endswith('_joint4') else 0.)
                    for side in ('left', 'right') for name in joint_names(side)}
            adapter=SimulationAdapter(xml,now=lambda:clock[0],emit=events.append,initial_positions=seed)
            try:
                adapter.begin()
                before=dict(adapter.positions)
                model=FKModel(xml)
                for i in range(1,201):
                    clock[0]+=.02
                    payload=frame(i, .9 if i>24 else 0.)
                    payload['grip_right']=payload['grip_left']
                    if i>25:
                        for a in ('left','right'):
                            payload['pose_'+a]['y']+=min((i-25)*.001,.15)
                    adapter.receive(payload)
                    await adapter.tick()
                    await asyncio.sleep(.005)
                for arm in ('left','right'):
                    delta=[b-a for a,b in zip(model.tcp(arm,before)[0],model.tcp(arm,adapter.positions)[0])]
                    self.assertGreater(delta[2],.015)
                    self.assertLess(norm(delta),.31)
                adapter.receive(frame(202))
                released=dict(adapter.positions)
                await asyncio.sleep(.03);await adapter.tick()
                self.assertEqual(released,adapter.positions)
                self.assertGreater(adapter.solved,20)
                self.assertTrue(all(not e.get('real',False) for e in events))
            finally:adapter.close()
        asyncio.run(run())
