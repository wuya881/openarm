import threading
import json
import time
import unittest
import sys
import types
from types import SimpleNamespace
from unittest.mock import Mock,patch
from servo_jog import ServoJog
from jog_core import JogLease
from coordinator_core import OperationGate
from real_power import motion_blocked


class ServoJogTests(unittest.TestCase):
    def adapter(self):
        adapter=ServoJog.__new__(ServoJog);adapter.real=False
        adapter.node=Mock();adapter.node.guard=threading.RLock();adapter.node.gate=OperationGate()
        adapter.node.snapshot={'ready':True,'session':'s','generation':2,'arms':{'left':{'state':'on'},'right':{'state':'on'}}}
        adapter.lease=JogLease();adapter.starting=False;adapter.stopping=False;adapter.stop_requested=False
        adapter.last_status={};adapter.status_time={};adapter.diagnostic='';adapter.configured={'left':True,'right':True}
        adapter.collision_scales={};adapter.collision_times={}
        adapter.send_joints=Mock();adapter.call_trigger=Mock();adapter.validate_runtime=Mock()
        adapter.send_twist=Mock()
        adapter.solvers={'left':Mock(),'right':Mock()};adapter.tick_lock=threading.Lock()
        return adapter

    def test_start_reply_does_not_release_motion_gate(self):
        adapter=self.adapter();adapter.node.gate.acquire('motion')
        adapter.lease.start('left','s',2,10)
        adapter.stop('release')
        self.assertEqual(adapter.lease.phase,'stopping')
        self.assertEqual(adapter.node.gate.current(),'motion')

    def test_power_stop_also_stops_servo_and_zeroes_command(self):
        adapter=self.adapter();adapter.lease.start('left','s',2,10)
        adapter.stop('power')
        adapter.send_joints.assert_called_with('left',[0]*7)
        self.assertEqual(adapter.lease.reason,'power')

    def test_stop_timeout_latches_fault_and_retains_gate(self):
        adapter=self.adapter();adapter.node.gate.acquire('motion')
        adapter.lease.start('left','s',2,10);adapter.lease.stop('release')
        adapter.call_trigger.side_effect=TimeoutError('pause timeout')
        adapter.finish_stop()
        self.assertEqual(adapter.node.gate.current(),'motion')
        self.assertEqual(adapter.lease.phase,'fault')
        self.assertIn('latched_error',adapter.node.snapshot)

    def test_start_rollback_timeout_reports_unknown_and_keeps_motion_locked(self):
        adapter=self.adapter();adapter.node.snapshot['checked_at']=time.time()
        adapter.node.read_state.side_effect=ValueError('hardware unavailable')
        adapter.call_trigger.side_effect=TimeoutError('stop timeout')
        response=adapter.start('left',Mock())
        self.assertFalse(response.success)
        self.assertEqual(json.loads(response.message)['outcome'],'unknown')
        self.assertEqual(adapter.node.gate.current(),'motion')

    def test_start_admission_refusal_is_definitive(self):
        adapter=self.adapter();adapter.configured['left']=False
        response=adapter.start('left',Mock())
        self.assertFalse(response.success)
        self.assertEqual(json.loads(response.message)['outcome'],'rejected')

    def test_stop_success_requires_both_servo_ack_and_continuous_standstill(self):
        adapter=self.adapter();adapter.node.gate.acquire('motion')
        adapter.lease.start('left','s',2,10);adapter.lease.stop('release')
        adapter.wait_still=Mock();adapter.finish_stop()
        adapter.call_trigger.assert_called_with('left','stop')
        adapter.wait_still.assert_called_with('left')
        self.assertEqual(adapter.node.gate.current(),None)
        self.assertEqual(adapter.lease.phase,'stopped')

    def active(self):
        adapter=self.adapter();now=time.monotonic()
        adapter.node.gate.acquire('motion');adapter.node.snapshot['checked_at']=time.time()
        token=adapter.lease.start('left','s',2,now)
        adapter.lease.command(dict(token=token,arm='left',session='s',generation=2,seq=1,linear=[1,0,0],speed=.005),now)
        adapter.last_status['left']=0;adapter.status_time['left']=now
        adapter.collision_scales['left']=1.;adapter.collision_times['left']=now
        adapter.node.joints.pose.side_effect=lambda arm,now:{'openarm_'+arm+'_joint'+str(i):0 for i in range(1,8)}
        return adapter

    def test_release_during_solve_discards_nonzero_result(self):
        adapter=self.active()
        def solve(*args):
            adapter.stop('release during solve')
            return {'openarm_left_joint'+str(i):.05 for i in range(1,8)}
        adapter.solvers['left'].step.side_effect=solve
        adapter.stopping=True;adapter.tick()
        self.assertEqual(adapter.lease.phase,'stopping')
        self.assertTrue(all(not any(call.args[1]) for call in adapter.send_joints.call_args_list))

    def test_solver_failure_stops_without_publishing_nonzero(self):
        adapter=self.active();adapter.solvers['left'].step.side_effect=ValueError('no solution')
        adapter.stopping=True;adapter.tick()
        self.assertEqual(adapter.lease.phase,'stopping')
        self.assertTrue(all(not any(call.args[1]) for call in adapter.send_joints.call_args_list))

    def test_collision_cap_scales_saturated_joint_command_not_ik_target(self):
        for raw, expected, effective in [(.8,.1875,.5),(.056,.3,.056),(1.,.3,1.)]:
            with self.subTest(raw=raw):
                adapter=self.active();adapter.collision_scales['left']=raw
                # Even a saturated IK result must receive the extra slowdown.
                adapter.solvers['left'].step.return_value={'openarm_left_joint'+str(i):.3 for i in range(1,8)}
                adapter.tick()
                measured, linear=adapter.solvers['left'].step.call_args[0]
                self.assertAlmostEqual(linear[0],.005)
                self.assertEqual(linear[1:],[0,0])
                published=adapter.send_joints.call_args[0][1]
                for velocity in published:
                    self.assertAlmostEqual(velocity,expected)
                    self.assertAlmostEqual(velocity*raw,.3*effective)

    def test_collision_becoming_closer_during_solve_discards_fast_result(self):
        adapter=self.active()
        def solve(*args):
            adapter.on_collision('left',.8)
            return {'openarm_left_joint'+str(i):.05 for i in range(1,8)}
        adapter.solvers['left'].step.side_effect=solve
        adapter.tick()
        self.assertTrue(all(not any(call[0][1]) for call in adapter.send_joints.call_args_list))

    def test_collision_feedback_expiring_during_solve_discards_result(self):
        adapter=self.active();adapter.stopping=True
        def solve(*args):
            adapter.collision_times['left']=time.monotonic()-1
            return {'openarm_left_joint'+str(i):.05 for i in range(1,8)}
        adapter.solvers['left'].step.side_effect=solve
        adapter.tick()
        self.assertEqual(adapter.lease.phase,'stopping')
        self.assertTrue(all(not any(call[0][1]) for call in adapter.send_joints.call_args_list))

    def test_stale_missing_zero_or_invalid_collision_feedback_cannot_move(self):
        for raw in [0.,None,float('nan')]:
            adapter=self.active();adapter.stopping=True
            adapter.on_collision('left',raw);adapter.tick()
            self.assertEqual(adapter.lease.phase,'stopping')
            self.assertTrue(all(not any(call[0][1]) for call in adapter.send_joints.call_args_list))
        adapter=self.active();adapter.collision_times['left']=time.monotonic()-1
        adapter.stopping=True;adapter.tick()
        self.assertEqual(adapter.lease.phase,'stopping')
        self.assertFalse(adapter.solvers['left'].step.called)

    def test_relay_rejects_queued_output_after_collision_feedback_expires(self):
        adapter=self.active();adapter.outputs={'left':Mock()}
        adapter.collision_times['left']=time.monotonic()-1
        point=Mock(positions=[.001]*7,velocities=[.05]*7,accelerations=[],effort=[])
        point.time_from_start.sec=0;point.time_from_start.nanosec=20000000
        message=Mock(joint_names=['openarm_left_joint'+str(i) for i in range(1,8)],points=[point])
        adapter.relay('left',message)
        adapter.outputs['left'].publish.assert_not_called()

    def test_relay_rejects_queued_output_after_heartbeat_expires(self):
        adapter=self.active();adapter.outputs={'left':Mock()}
        adapter.lease.received=time.monotonic()-1
        point=Mock(positions=[.001]*7,velocities=[.05]*7,accelerations=[],effort=[])
        point.time_from_start.sec=0;point.time_from_start.nanosec=20000000
        message=Mock(joint_names=['openarm_left_joint'+str(i) for i in range(1,8)],points=[point])
        adapter.relay('left',message)
        adapter.outputs['left'].publish.assert_not_called()
        self.assertEqual(adapter.lease.phase,'stopping')

    def test_release_blocks_already_queued_servo_trajectory(self):
        adapter=self.active();adapter.outputs={'left':Mock()}
        point=Mock(positions=[.001]*7,velocities=[.05]*7,accelerations=[],effort=[])
        point.time_from_start.sec=0;point.time_from_start.nanosec=20000000
        message=Mock(joint_names=['openarm_left_joint'+str(i) for i in range(1,8)],points=[point])
        adapter.relay('left',message)
        adapter.outputs['left'].publish.assert_called_once_with(message)
        adapter.outputs['left'].publish.reset_mock()
        adapter.stop('release')
        adapter.relay('left',message)
        adapter.outputs['left'].publish.assert_not_called()

    def real_active(self):
        adapter=self.active();adapter.real=True;adapter.node.snapshot['checked_at']=time.monotonic()
        adapter.send_twist=Mock()
        return adapter

    def test_real_jog_uses_direct_servo_twist_without_optional_ik(self):
        adapter=self.real_active();adapter.solvers={}
        adapter.tick()
        adapter.send_twist.assert_called_once_with('left',[.005,0.,0.])
        adapter.send_joints.assert_not_called()

    def test_real_heartbeat_expiry_sends_zero_twist_and_keeps_gate_until_still(self):
        adapter=self.real_active();adapter.lease.received-=1;adapter.stopping=True
        adapter.tick()
        self.assertEqual(adapter.lease.phase,'stopping')
        adapter.send_twist.assert_called_with('left',[0,0,0])
        self.assertEqual(adapter.node.gate.current(),'motion')

    def test_real_start_uses_real_state_contract_without_mock_or_ik(self):
        adapter=self.adapter();adapter.real=True;adapter.solvers={};adapter.send_twist=Mock()
        adapter.node.snapshot['checked_at']=time.monotonic()
        adapter.node.read_state.return_value=({},SimpleNamespace())
        def start(arm,action):
            adapter.status_time[arm]=time.monotonic();adapter.collision_times[arm]=time.monotonic()
            adapter.collision_scales[arm]=1.;adapter.last_status[arm]=0
        adapter.call_trigger.side_effect=start
        response=adapter.start('right',SimpleNamespace())
        self.assertTrue(response.success)
        self.assertEqual(adapter.lease.arm,'right')
        self.assertEqual(adapter.node.gate.current(),'motion')
        adapter.node.plans.clear.assert_called_once()

    def test_real_jog_rejects_a_rate_above_twenty_mm_per_second(self):
        adapter=self.real_active()
        message=dict(token=adapter.lease.token,arm='left',session='s',generation=2,seq=2,linear=[1,0,0],speed=.05)
        adapter.on_command(SimpleNamespace(data=json.dumps(message)))
        self.assertEqual(adapter.lease.phase,'stopping')

    def test_real_relay_accepts_humble_zero_stamp_but_rejects_stale_nonzero_stamp(self):
        adapter=self.real_active();adapter.outputs={'left':Mock()}
        names=['openarm_left_joint%d'%i for i in range(1,8)]
        point=SimpleNamespace(positions=[.001]*7,velocities=[.05]*7,accelerations=[],effort=[],
            time_from_start=SimpleNamespace(sec=0,nanosec=20000000))
        msg=SimpleNamespace(joint_names=names,points=[point],header=SimpleNamespace(stamp=SimpleNamespace(sec=0,nanosec=0)))
        data={'joint_names':names,'points':[dict(positions=point.positions,velocities=point.velocities,
            time_from_start={'sec':0,'nanosec':20000000})]}
        adapter.node.model=SimpleNamespace(limits={n:(-3.,3.,.3) for n in names})
        adapter.node.pose=lambda:{n:0. for n in names}
        adapter.node.get_clock.return_value.now.return_value.nanoseconds=100000000000
        convert=types.ModuleType('rosidl_runtime_py.convert');convert.message_to_ordereddict=lambda message:data
        with patch.dict(sys.modules,{'rosidl_runtime_py':types.ModuleType('rosidl_runtime_py'),'rosidl_runtime_py.convert':convert}):
            adapter.relay('left',msg)
            adapter.outputs['left'].publish.assert_called_once_with(msg)
            adapter.outputs['left'].publish.reset_mock();msg.header.stamp.sec=1
            adapter.relay('left',msg)
            adapter.outputs['left'].publish.assert_not_called()
        self.assertEqual(adapter.lease.phase,'stopping')

    def test_real_stop_confirmation_uses_measured_encoder_noise_tolerance(self):
        adapter=self.real_active()
        with patch('servo_jog.time.monotonic',side_effect=[10.,11.2,11.2,11.2]):
            adapter.wait_still('left')
        adapter.node.joints.stationary.assert_called_once_with('left',11.2,joint_velocity_tolerance=.025)

    def failed_real_stop(self):
        adapter=self.real_active();adapter.stop('release')
        adapter.wait_still=Mock(side_effect=TimeoutError('still moving'))
        adapter.finish_stop()
        self.assertEqual(adapter.lease.phase,'fault')
        return adapter

    def test_real_stop_retry_clears_only_its_fault_after_pause_ack_and_stillness(self):
        adapter=self.failed_real_stop()
        with patch('servo_jog.threading.Thread') as thread:
            response=adapter.request_stop(None,SimpleNamespace())
        self.assertTrue(response.success);thread.assert_called_once()
        self.assertEqual(adapter.lease.phase,'stopping')
        self.assertEqual(adapter.node.gate.current(),'motion')
        adapter.wait_still=Mock();adapter.call_trigger.reset_mock()
        adapter.finish_stop()
        adapter.call_trigger.assert_called_once_with('left','stop')
        adapter.wait_still.assert_called_once_with('left')
        self.assertEqual(adapter.lease.phase,'stopped')
        self.assertNotIn('latched_error',adapter.node.snapshot)
        self.assertIsNone(adapter.node.gate.current())

    def test_real_stop_retry_failure_keeps_motion_locked(self):
        adapter=self.failed_real_stop()
        with patch('servo_jog.threading.Thread'):adapter.request_stop(None,SimpleNamespace())
        adapter.finish_stop()
        self.assertEqual(adapter.lease.phase,'fault')
        self.assertEqual(adapter.node.gate.current(),'motion')
        self.assertIn('latched_error',adapter.node.snapshot)

    def test_real_stop_retry_cannot_clear_an_unrelated_execution_fault(self):
        adapter=self.failed_real_stop();adapter.node.snapshot['latched_error']='execution result unknown'
        with patch('servo_jog.threading.Thread'):adapter.request_stop(None,SimpleNamespace())
        adapter.wait_still=Mock();adapter.finish_stop()
        self.assertEqual(adapter.node.snapshot['latched_error'],'execution result unknown')

    def power_start_case(self, off=None):
        adapter=self.adapter();adapter.real=True;adapter.solvers={};adapter.send_twist=Mock()
        adapter.node.snapshot['checked_at']=time.monotonic()
        adapter.node.read_state.return_value=({},SimpleNamespace())
        if off is not None:adapter.node.snapshot['arms'][off]['state']='off'
        # D13/D21: the judgement is per arm -- the double applies the same rclpy-free predicate the
        # node uses, for the arm being jogged only.
        adapter.node.motion_ready=lambda arm=None:not motion_blocked(adapter.node.snapshot.get('arms'),arm)
        return adapter

    def test_servo_jog_allows_the_powered_arm_while_the_other_arm_is_powered_off(self):
        # One case per arm. The dead arm's frozen feedback is D25's warning, not a refusal.
        for off,arm in (('left','right'),('right','left')):
            with self.subTest(off=off):
                adapter=self.power_start_case(off)
                def start(arm,action):
                    adapter.status_time[arm]=time.monotonic();adapter.collision_times[arm]=time.monotonic()
                    adapter.collision_scales[arm]=1.;adapter.last_status[arm]=0
                adapter.call_trigger.side_effect=start
                response=adapter.start(arm,SimpleNamespace())
                self.assertTrue(response.success)
                self.assertNotEqual(json.loads(response.message).get('reason'),'该臂处于断电状态，不能点动')

    def test_servo_jog_rejects_the_arm_that_is_itself_powered_off(self):
        for arm in ('left','right'):
            with self.subTest(arm=arm):
                adapter=self.power_start_case(arm)
                response=adapter.start(arm,SimpleNamespace())
                self.assertFalse(response.success)
                # The node reports a refusal as JSON, so the reason has to be read back through it
                # (same idiom as the unknown/rejected cases above).
                self.assertEqual(json.loads(response.message)['reason'],'该臂处于断电状态，不能点动')
                self.assertIsNone(adapter.node.gate.current())  # a refused start must not hold the motion lock

    def test_real_start_is_not_rejected_by_the_two_arm_power_rule_when_both_are_on(self):
        adapter=self.power_start_case()
        def start(arm,action):
            adapter.status_time[arm]=time.monotonic();adapter.collision_times[arm]=time.monotonic()
            adapter.collision_scales[arm]=1.;adapter.last_status[arm]=0
        adapter.call_trigger.side_effect=start
        response=adapter.start('left',SimpleNamespace())
        self.assertNotEqual(json.loads(response.message).get('reason'),'两臂都通电才能点动')
        self.assertTrue(response.success)


if __name__=='__main__':unittest.main()
