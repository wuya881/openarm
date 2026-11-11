import collections
import threading
import time
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock
from vr_core import VRLease
from vr_kinematics import FKModel, HandMapper
from vr_reference import ReferenceTracker, names
import test_vr_servo as prior


class OfficialVRTests(unittest.TestCase):
    def adapter(self):
        import vr_official
        self.assertTrue(hasattr(vr_official, 'OfficialVRServo'), 'Official numerical IK is not connected to VR')
        original = prior.DualVRTests().pair()
        original.__class__ = vr_official.OfficialVRServo
        original.nominal_worker = NS(solve=Mock(return_value={'left':[0.]*7,'right':[0.]*7}))
        original.references.prepare_positions = Mock(return_value={arm:dict(start=[0.]*7,end=[0.]*7) for arm in ('left','right')})
        original.mapper = HandMapper()
        original.mapper.targets = {arm:([0.,0.,0.],[0.,0.,0.,1.]) for arm in ('left','right')}
        original.actual_anchors = {}
        original.last_forward = time.monotonic()-.03
        original.references.sent = {a:time.monotonic()-.03 for a in ('left','right')}
        original.jog.collision_scales = {a:1. for a in ('left','right')}
        original.model = NS(tcp=lambda arm,q:([0.,0.,0.],[0.,0.,0.,1.]))
        original.node.model.limits = {n:(-3.,3.,.3) for a in ('left','right') for n in names(a)}
        original.references.targets = {a:[0.]*7 for a in ('left','right')}
        original.clutch = {a:dict(ready=True, at=time.monotonic()-.1) for a in ('left','right')}
        original.check_combined = Mock()
        return original

    def test_held_only_position_output_ignores_private_servo_cache(self):
        adapter = self.adapter()
        adapter.lease.hands['right']['held'] = False
        adapter.nominal_worker.solve.return_value = {'left':[0.]*7}
        adapter.references.prepare_positions.return_value = {'left':dict(start=[0.]*7,end=[0.]*7)}
        adapter.relay('left', object())
        adapter.forward_pair()
        adapter.jog.outputs['left'].publish.assert_called_once()
        adapter.jog.outputs['right'].publish.assert_not_called()
        self.assertEqual(set(adapter.nominal_worker.solve.call_args[0][2]), {'left'})

    def test_collision_failure_sends_nothing_and_does_not_commit(self):
        adapter = self.adapter()
        adapter.check_combined.side_effect = ValueError('collision')
        with self.assertRaises(ValueError):adapter.forward_pair()
        for p in adapter.jog.outputs.values():p.publish.assert_not_called()
        adapter.references.commit.assert_not_called()

    def test_release_or_regrip_while_solving_discards_candidate(self):
        for action in ('release','regrip','timeout'):
            adapter = self.adapter()
            def interrupt(*args):
                if action=='release':adapter.lease.hands['left']['held']=False;adapter.lease.phase='armed'
                if action=='regrip':adapter.epoch+=1
                if action=='timeout':adapter.lease.received-=1
                return {'left':[0.]*7,'right':[0.]*7}
            adapter.nominal_worker.solve.side_effect = interrupt
            adapter.forward_pair()
            for p in adapter.jog.outputs.values():p.publish.assert_not_called()

    def test_release_during_collision_check_sends_nothing(self):
        adapter = self.adapter()
        adapter.check_combined.side_effect = lambda *args: setattr(adapter.lease,'phase','armed')
        adapter.forward_pair()
        for p in adapter.jog.outputs.values():p.publish.assert_not_called()

    def test_ik_failure_sends_nothing(self):
        adapter = self.adapter();adapter.nominal_worker.solve.side_effect=TimeoutError('IK')
        with self.assertRaises(TimeoutError):adapter.forward_pair()
        adapter.check_combined.assert_not_called()
        for p in adapter.jog.outputs.values():p.publish.assert_not_called()

    def test_neutral_anchor_uses_nominal_tcp_but_workspace_uses_actual(self):
        adapter = self.adapter()
        reference = {a:[0.,0.,0.,2.,0.,0.,0.] for a in ('left','right')}
        adapter.references.targets = reference
        adapter.model = NS(tcp=lambda arm, q: ([q[names(arm)[3]],0.,0.],[0.,0.,0.,1.]))
        actual = {n:v for a in ('left','right') for n,v in zip(names(a),reference[a])}
        actual[names('left')[3]]=1.92
        hand = dict(position=[0.,0.,0.],quaternion=[0.,0.,0.,1.],held=True,tracked=True)
        adapter.lease.released['left']=True
        adapter.map_hand('left',hand,actual)
        self.assertEqual(adapter.mapper.targets['left'][0],[2.,0.,0.])
        actual[names('left')[3]] += .061
        with self.assertRaisesRegex(ValueError,'workspace'):adapter.map_hand('left',hand,actual)

    def test_invalid_worker_jump_is_not_clipped_into_validity(self):
        adapter = self.adapter()
        adapter.nominal_worker.solve.return_value['left'][0] = .1
        with self.assertRaisesRegex(ValueError,'step/limit'):adapter.forward_pair()
        for p in adapter.jog.outputs.values():p.publish.assert_not_called()

    def test_collision_scale_is_applied_without_relying_on_servo_output(self):
        adapter = self.adapter()
        adapter.jog.collision_scales['left'] = .1
        adapter.forward_pair()
        self.assertAlmostEqual(adapter.nominal_worker.solve.call_args[0][3], .002)

    def test_stop_keeps_ownership_until_old_worker_cleanup_finishes(self):
        adapter = self.adapter()
        adapter.lease.stop('operator')
        adapter.stopping = True
        closing, proceed = threading.Event(), threading.Event()
        def close():closing.set();proceed.wait(1)
        adapter.nominal_worker = NS(close=close)
        thread = threading.Thread(target=adapter.finish_stop)
        thread.start()
        try:
            self.assertTrue(closing.wait(.5))
            self.assertEqual(adapter.lease.phase, 'stopping')
            self.assertTrue(adapter.stopping)
            self.assertEqual(adapter.node.gate.current(), 'motion')
        finally:proceed.set();thread.join(1)
        self.assertEqual(adapter.lease.phase, 'stopped')
        self.assertIsNone(adapter.nominal_worker)

    def test_cancel_during_backend_warmup_never_starts_private_servo(self):
        from unittest.mock import patch
        from coordinator_core import OperationGate
        adapter = self.adapter()
        adapter.lease.phase = 'stopped'
        adapter.node.gate = OperationGate()
        adapter.jog.starting = adapter.jog.stopping = False
        adapter.jog.lease = NS(phase='stopped')
        adapter.jog.configured = dict(left=True,right=True)
        adapter.jog.status_time = {}
        adapter.jog.collision_times = {}
        def started(arm, action):
            adapter.jog.status_time[arm] = time.monotonic()
            adapter.jog.collision_times[arm] = time.monotonic()
        adapter.jog.call_trigger.side_effect = started
        adapter.node.snapshot = dict(ready=True,generation=1,session='s')
        adapter.node.read_state = Mock()
        adapter.node.motion_ready = Mock(return_value=True)
        adapter.node.joints = NS(pose=Mock(return_value={}))
        adapter.jog.validate_runtime = Mock(return_value='<robot/>')
        adapter.reference_graph = Mock()
        adapter.controller_tolerances = Mock(return_value={})
        adapter.references.begin = Mock()
        adapter.prepare_backend = Mock(side_effect=lambda *args:setattr(adapter,'stop_requested',True))
        adapter.finish_backend = Mock()
        with patch('vr_servo.FKModel'):
            response = adapter.start(None, NS())
        self.assertFalse(response.success)
        adapter.jog.call_trigger.assert_not_called()
        adapter.finish_backend.assert_called_once()
        self.assertIsNone(adapter.node.gate.current())
