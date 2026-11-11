import collections
from concurrent.futures import Future
import threading
import time
import sys
import types
import unittest
from types import SimpleNamespace as NS
from unittest.mock import Mock
from unittest.mock import patch
from coordinator_core import OperationGate
from vr_core import VRLease
from vr_servo import DualVRServo
from servo_jog import ServoJog
from vr_reference import ReferenceTracker


class DualVRTests(unittest.TestCase):
    def adapter(self):
        adapter = DualVRServo.__new__(DualVRServo)
        adapter.node = NS(guard=threading.RLock(), gate=OperationGate(), snapshot={})
        adapter.node.gate.acquire('motion')
        adapter.lease = VRLease()
        adapter.lease.start('s', 1, 'hash', time.monotonic())
        adapter.starting = adapter.stopping = adapter.stop_requested = False
        adapter.pending = {}
        adapter.stop_fault = None
        adapter.challenges = collections.deque([('fresh', 10.)], maxlen=8)
        adapter.jog = NS(call_trigger=Mock(), wait_still=Mock())
        adapter.send_twist = Mock()
        adapter.worker_lock = threading.Lock()
        adapter.references = ReferenceTracker()
        adapter.clutch={}
        adapter.prime_until=None
        return adapter

    def test_stop_zeros_both_hands_and_invalidates_pending_output(self):
        adapter = self.adapter()
        adapter.pending = {'left': object(), 'right': object()}
        adapter.stop('exit')
        self.assertEqual(adapter.lease.phase, 'stopping')
        self.assertEqual(adapter.pending, {})
        self.assertEqual(adapter.send_twist.call_count, 2)

    def test_failed_pause_attempts_both_sides_and_keeps_the_motion_lock(self):
        adapter = self.adapter()
        adapter.lease.stop('exit')
        adapter.jog.call_trigger.side_effect = [TimeoutError('left pause timeout'), None]
        adapter.finish_stop()
        self.assertEqual(adapter.jog.call_trigger.call_count, 2)
        self.assertEqual(adapter.node.gate.current(), 'motion')
        self.assertEqual(adapter.lease.phase, 'fault')
        self.assertIn('latched_error', adapter.node.snapshot)

    def test_confirmed_pause_and_both_stationary_release_the_shared_lock(self):
        adapter = self.adapter()
        adapter.lease.stop('exit')
        adapter.finish_stop()
        self.assertEqual(adapter.jog.wait_still.call_count, 2)
        self.assertIsNone(adapter.node.gate.current())
        self.assertEqual(adapter.lease.phase, 'stopped')

    def test_old_challenge_cannot_renew_delayed_frames(self):
        adapter = self.adapter()
        self.assertTrue(adapter.fresh_challenge('fresh', 10.2))
        self.assertFalse(adapter.fresh_challenge('fresh', 10.36))
        self.assertFalse(adapter.fresh_challenge('wrong', 10.1))

    def test_existing_servo_relay_delegates_owned_vr_output(self):
        vr = self.adapter()
        vr.relay = Mock()
        vr.node.vr = vr
        jog = ServoJog.__new__(ServoJog)
        jog.node, jog.real = vr.node, True
        jog.starting = False
        jog.lease = NS(arm=None, phase='stopped')
        message = object()
        jog.relay('left', message)
        vr.relay.assert_called_once_with('left', message)

    def test_existing_stop_button_delegates_owned_vr_session(self):
        vr = self.adapter()
        vr.request_stop = Mock(return_value='VR_STOP')
        vr.node.vr = vr
        jog = ServoJog.__new__(ServoJog)
        jog.node, jog.real = vr.node, True
        jog.starting = jog.stopping = False
        jog.lease = NS(arm=None, phase='stopped', stop=Mock())
        self.assertEqual(jog.request_stop(None, NS()), 'VR_STOP')

    def test_existing_stop_button_also_cancels_starting_vr(self):
        vr = self.adapter()
        vr.lease.phase = 'stopped'
        vr.starting = True
        vr.request_stop = Mock(return_value='VR_START_CANCELLED')
        vr.node.vr = vr
        jog = ServoJog.__new__(ServoJog)
        jog.node, jog.real = vr.node, True
        jog.starting = jog.stopping = False
        jog.lease = NS(arm=None, phase='stopped', stop=Mock())
        self.assertEqual(jog.request_stop(None, NS()), 'VR_START_CANCELLED')

    def test_combined_check_covers_both_independent_progress_axes(self):
        adapter = self.adapter()
        adapter.Validity = NS(Request=lambda: NS(robot_state=NS(joint_state=NS())))
        checked = []
        self.record_validity(adapter, checked)
        messages = {arm: NS(joint_names=[arm], points=[NS(positions=[1.])]) for arm in ('left', 'right')}
        adapter.check_combined(messages, {'left': 0., 'right': 0.})
        self.assertEqual({(p['left'], p['right']) for p in checked}, {(a,b) for a in (0.,.5,1.) for b in (0.,.5,1.)})

    def pair(self):
        adapter = self.adapter()
        adapter.lease.phase = 'active'
        adapter.epoch = 1
        now = time.monotonic()
        adapter.pending = {arm: (now, 1, object()) for arm in ('left', 'right')}
        adapter.feedback = Mock(return_value={})
        adapter.validate_output = Mock()
        adapter.jog.outputs = {arm: Mock() for arm in ('left', 'right')}
        adapter.lease.hands = {arm:dict(held=True,linear=[0.]*3,angular=[0.]*3) for arm in ('left','right')}
        adapter.clutch={arm:dict(ready=True) for arm in ('left','right')}
        adapter.references = NS(prepare=Mock(return_value={arm:dict(start=[0.]*7,end=[0.]*7) for arm in ('left','right')}),
                                confirm=Mock(return_value=True), commit=Mock(), predicted=Mock(return_value=[0.]*7), targets={arm:[0.]*7 for arm in ('left','right')})
        adapter.node.model=NS(limits={})
        adapter.command_message=Mock(side_effect=lambda arm,plan: NS(joint_names=['openarm_'+arm+'_joint'+str(i) for i in range(1,8)], points=[NS(positions=plan['start']),NS(positions=plan['end'])]))
        adapter.output_velocity=Mock(return_value=[0.]*7)
        return adapter

    def test_single_held_arm_never_overwrites_released_arm_hold_reference(self):
        adapter=self.pair();adapter.lease.hands['right']['held']=False
        adapter.pending.pop('right')
        adapter.references.prepare.return_value={'left':dict(start=[0.]*7,end=[0.]*7)}
        adapter.check_combined=Mock();adapter.forward_pair()
        adapter.jog.outputs['left'].publish.assert_called_once()
        adapter.jog.outputs['right'].publish.assert_not_called()
        adapter.references.commit.assert_called_once()

    def test_transformed_output_has_explicit_hold_start_and_no_old_derivatives(self):
        adapter=self.adapter()
        adapter.Trajectory=lambda:NS(header=NS(stamp=NS(sec=42,nanosec=1)))
        adapter.Point=lambda:NS(time_from_start=NS(sec=0,nanosec=0),velocities=[],accelerations=[],effort=[])
        plan=dict(start=[0.,0.,0.,2.,0.,0.,0.],end=[0.,0.,0.,2.001,0.,0.,0.])
        message=adapter.command_message('left',plan)
        self.assertEqual(message.header.stamp.sec,0)
        self.assertEqual(message.points[0].time_from_start.nanosec,0)
        self.assertEqual(message.points[0].positions[3],2.)
        self.assertEqual(message.points[1].positions[3],2.001)
        self.assertEqual(message.points[1].time_from_start.nanosec,20000000)
        self.assertEqual(message.points[1].velocities,[])

    def test_candidate_is_discarded_if_command_plan_advanced_during_check(self):
        adapter=self.pair();adapter.check_combined=Mock();adapter.references.confirm.return_value=False
        adapter.forward_pair()
        for publisher in adapter.jog.outputs.values():publisher.publish.assert_not_called()
        adapter.references.commit.assert_not_called()

    def test_collision_check_includes_explicit_start_on_reversal(self):
        adapter=self.adapter();adapter.Validity=NS(Request=lambda:NS(robot_state=NS(joint_state=NS())))
        checked=[]
        self.record_validity(adapter, checked)
        messages={arm:NS(joint_names=[arm],points=[NS(positions=[.106]),NS(positions=[.104])]) for arm in ('left','right')}
        adapter.check_combined(messages,{'left':0.,'right':0.})
        self.assertTrue(any(p['left']==.106 and p['right']==.106 for p in checked))

    def test_collision_check_includes_multijoint_start_to_end_segment(self):
        adapter=self.adapter();adapter.Validity=NS(Request=lambda:NS(robot_state=NS(joint_state=NS())))
        checked=[]
        self.record_validity(adapter, checked)
        messages={arm:NS(joint_names=[arm+'1',arm+'2'],points=[NS(positions=[.106,0.]),NS(positions=[0.,.106])]) for arm in ('left','right')}
        adapter.check_combined(messages,dict.fromkeys(['left1','left2','right1','right2'],0.))
        self.assertTrue(any(abs(p['left1']-.053)<1e-8 and abs(p['left2']-.053)<1e-8 for p in checked))

    def record_validity(self, adapter, checked):
        def submit(request):
            checked.append(dict(zip(request.robot_state.joint_state.name,request.robot_state.joint_state.position)))
            result = Future()
            result.set_result(NS(valid=True))
            return result
        from vr_validity import check_validity_batch
        adapter.node.vr_check = lambda requests: check_validity_batch(NS(call_async=submit), requests)

    def test_vr_response_is_driven_even_when_main_executor_does_not_spin(self):
        from vr_validity import check_validity_batch
        futures = [Future(), Future()]
        client = NS(call_async=Mock(side_effect=futures))
        executor = Mock()
        executor.spin_until_future_complete.side_effect = lambda f, timeout_sec: f.set_result(NS(valid=True))
        check_validity_batch(client, [object(), object()], executor)
        self.assertEqual(executor.spin_until_future_complete.call_count, 2)

    def test_dedicated_executor_timeout_cancels_batch(self):
        from vr_validity import check_validity_batch
        futures = [Future(), Future()]
        with self.assertRaisesRegex(TimeoutError, '1/2'):
            check_validity_batch(NS(call_async=Mock(side_effect=futures)), [object(), object()], Mock())
        self.assertTrue(all(f.cancelled() for f in futures))

    def test_no_trajectory_during_zero_input_preparation(self):
        adapter = self.pair()
        adapter.prime_until = time.monotonic() + .3
        adapter.forward_pair()
        for publisher in adapter.jog.outputs.values():
            publisher.publish.assert_not_called()

    def test_batch_rejection_cancels_unfinished_checks(self):
        from vr_validity import check_validity_batch
        rejected, pending = Future(), Future()
        rejected.set_result(NS(valid=False))
        client = NS(call_async=Mock(side_effect=[rejected, pending]))
        with self.assertRaises(ValueError):
            check_validity_batch(client, [object(), object()])
        self.assertTrue(pending.cancelled())

    def test_regrip_drains_nonzero_output_before_any_new_reference_step(self):
        adapter=self.adapter();adapter.lease.phase='active'
        adapter.lease.hands={'left':dict(held=True,linear=[0.]*3,angular=[0.]*3)}
        adapter.clutch={'left':dict(ready=False,at=time.monotonic()-.1,zeros=0)}
        adapter.feedback=Mock(return_value={});adapter.validate_output=Mock()
        late=NS(points=[NS(velocities=[.1]*7)])
        adapter.relay('left',late)
        self.assertNotIn('left',adapter.pending)
        zero=NS(points=[NS(velocities=[0.]*7)])
        for _ in range(2):adapter.relay('left',zero)
        self.assertNotIn('left',adapter.pending)
        adapter.relay('left',zero)
        self.assertTrue(adapter.clutch['left']['ready'])

    def test_collision_rejection_cannot_publish_either_trajectory(self):
        adapter = self.pair()
        adapter.check_combined = Mock(side_effect=ValueError('collision'))
        with self.assertRaises(ValueError): adapter.forward_pair()
        for publisher in adapter.jog.outputs.values(): publisher.publish.assert_not_called()

    def test_clutch_change_during_check_discards_both_outputs(self):
        adapter = self.pair()
        adapter.check_combined = lambda messages, values: setattr(adapter, 'epoch', adapter.epoch+1)
        adapter.forward_pair()
        for publisher in adapter.jog.outputs.values(): publisher.publish.assert_not_called()

    def test_feedback_drift_after_combined_check_discards_both_outputs(self):
        adapter = self.pair()
        adapter.feedback = Mock(side_effect=[{'joint':0.}, {'joint':.01}])
        adapter.check_combined = Mock()
        adapter.forward_pair()
        for publisher in adapter.jog.outputs.values(): publisher.publish.assert_not_called()

    def test_released_hand_late_motion_output_is_discarded_without_ending_other_hand(self):
        adapter = self.adapter()
        names = ['openarm_left_joint'+str(i) for i in range(1,8)]
        point = NS(positions=[0.]*7, velocities=[.01]*7, time_from_start=NS(sec=0,nanosec=20000000))
        message = NS(joint_names=names,points=[point],header=NS(stamp=NS(sec=0,nanosec=0)))
        values = dict.fromkeys(names,0.)
        adapter.node.model = NS(limits={name:(-2.,2.,.3) for name in names})
        adapter.feedback = Mock(return_value=values)
        module=types.ModuleType('rosidl_runtime_py.convert')
        module.message_to_ordereddict=lambda msg:dict(joint_names=names,points=[dict(positions=point.positions,velocities=point.velocities,accelerations=[],effort=[],time_from_start=dict(sec=0,nanosec=20000000))])
        with patch.dict(sys.modules,{'rosidl_runtime_py':types.ModuleType('rosidl_runtime_py'),'rosidl_runtime_py.convert':module}):
            adapter.relay('left',message)
        self.assertEqual(adapter.lease.phase,'armed')
        self.assertNotIn('left',adapter.pending)


if __name__ == '__main__': unittest.main()
