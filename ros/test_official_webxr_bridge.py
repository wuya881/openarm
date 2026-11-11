import asyncio
import copy
import unittest
from official_webxr_bridge import Adapter, ServiceRejected
from test_official_webxr_core import frame, lease

class FakeROS:
    connected=True
    def __init__(self): self.calls=[];self.sent=[];self.result=None;self.waiter=None
    async def call(self,action):
        self.calls.append(action)
        if self.waiter is not None:return await self.waiter
        if isinstance(self.result,Exception):raise self.result
        return self.result or lease()
    async def publish(self,message):self.sent.append(copy.deepcopy(message))

def status():
    return dict(ready=True,busy=False,session='ros-session',generation=3,jog=dict(available=dict(left=True,right=True)),vr=dict(phase='stopped',token=None,reference_policy='preserve-controller-reference-v1'))

class AdapterTest(unittest.TestCase):
    def run_async(self,function):asyncio.run(function())
    def setup_adapter(self,real=True):
        clock=[1.];ros=FakeROS();events=[]
        adapter=Adapter(ros,real=real,now=lambda:clock[0],emit=events.append)
        adapter.on_status(status());adapter.begin()
        return adapter,ros,clock,events
    async def ready(self,adapter,clock):
        for seq in range(1,18):
            clock[0]=1.+seq*.02
            payload=frame(seq);payload['button_x']=(seq==2)
            adapter.receive(payload);await adapter.tick();await asyncio.sleep(0)

    def test_preview_never_calls_or_publishes_control(self):
        async def case():
            a,r,c,e=self.setup_adapter(False);await self.ready(a,c)
            self.assertEqual(r.calls,[]);self.assertEqual(r.sent,[])
        self.run_async(case)

    def test_local_success_immediately_seeds_only_a_fresh_released_frame(self):
        async def case():
            a,r,c,e=self.setup_adapter();await self.ready(a,c)
            self.assertEqual(r.calls,['start']);self.assertTrue(r.sent)
            self.assertFalse(any(h['held'] for h in r.sent[0]['hands'].values()))
            self.assertTrue(any(x.get('challenge')=='fresh' for x in e))
        self.run_async(case)

    def test_cancelled_or_stale_delayed_start_does_not_forward_or_stop_another_lease(self):
        async def case(cancel):
            a,r,c,e=self.setup_adapter();r.waiter=asyncio.get_running_loop().create_future();await self.ready(a,c)
            if cancel:a.end('cancelled')
            else:c[0]+=1.
            r.waiter.set_result(lease());await asyncio.sleep(0);await asyncio.sleep(0)
            self.assertEqual(r.sent,[]);self.assertNotIn('stop',r.calls)
        for cancel in (True,False):self.run_async(lambda:case(cancel))

    def test_rejected_start_does_not_issue_global_stop_and_latches_until_new_session(self):
        async def case():
            a,r,c,e=self.setup_adapter();r.result=ServiceRejected('already owned');await self.ready(a,c)
            self.assertEqual(r.calls,['start']);self.assertTrue(a.blocked)
            await a.tick();self.assertEqual(r.calls,['start']);self.assertEqual(r.sent,[])
        self.run_async(case)

    def test_no_new_source_frame_cannot_renew_heartbeat_and_stale_input_latches(self):
        async def case():
            a,r,c,e=self.setup_adapter();await self.ready(a,c);before=len(r.sent)
            await a.tick();self.assertEqual(len(r.sent),before)
            c[0]+=.1;await a.tick();self.assertTrue(a.blocked);self.assertIsNone(a.control)
            self.assertNotIn('stop',r.calls)
        self.run_async(case)

    def test_ros_token_replacement_stops_forwarding_without_unscoped_stop(self):
        async def case():
            a,r,c,e=self.setup_adapter();await self.ready(a,c)
            s=status();s['vr'].update(token='token',phase='armed',challenge='fresh');a.on_status(s)
            s['vr']['token']='other';a.on_status(s);await a.tick()
            self.assertTrue(a.blocked);self.assertEqual(r.calls,['start'])
        self.run_async(case)

    def test_hidden_or_changed_space_or_b_button_blocks_current_session(self):
        async def case(change):
            a,r,c,e=self.setup_adapter();await self.ready(a,c)
            payload=frame(30);payload.update(change);a.receive(payload)
            await a.tick();self.assertTrue(a.blocked);self.assertIsNone(a.control)
        for change in (dict(visibility='hidden'),dict(space_id='different'),dict(button_b=True)):
            self.run_async(lambda:case(change))

    def test_disconnect_requires_new_headset_session(self):
        async def case():
            a,r,c,e=self.setup_adapter();await self.ready(a,c);a.disconnected()
            self.assertTrue(a.blocked);self.assertIsNone(a.control)
        self.run_async(case)

    def test_real_mode_does_not_arm_without_new_x_press(self):
        async def case():
            a,r,c,e=self.setup_adapter()
            for seq in range(1,22):
                c[0]=1.+seq*.02;a.receive(frame(seq));await a.tick();await asyncio.sleep(0)
            self.assertEqual(r.calls,[])
        self.run_async(case)

    def test_old_backend_cannot_arm_even_with_valid_x_and_tracking(self):
        async def case():
            a,r,c,e=self.setup_adapter();s=status();s['vr'].pop('reference_policy');a.on_status(s)
            await self.ready(a,c)
            self.assertEqual(r.calls,[])
        self.run_async(case)

    def test_x_in_hidden_or_ros_not_ready_frame_cannot_arm_later(self):
        async def case():
            a,r,c,e=self.setup_adapter();s=status();s['ready']=False;a.on_status(s)
            a.receive(frame(1))
            bad=frame(2);bad.update(button_x=True,visibility='hidden');a.receive(bad)
            for seq in range(3,24):
                c[0]=1.+seq*.02;a.receive(frame(seq));await a.tick();await asyncio.sleep(0)
            a.on_status(status());await a.tick();await asyncio.sleep(0)
            self.assertEqual(r.calls,[])
        self.run_async(case)
