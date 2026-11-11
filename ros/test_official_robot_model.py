import unittest
import time
from official_webxr_bridge import RosLink


class RobotModelStateTest(unittest.TestCase):
    def test_valid_joint_states_are_readonly_and_invalid_samples_do_not_refresh(self):
        events = []
        class Observer:
            emit = staticmethod(events.append)
        link = RosLink('unused')
        link.adapter = Observer()
        names = ['openarm_%s_joint%d' % (side, i) for side in ('left', 'right') for i in range(1, 8)]
        sample = dict(name=names, position=[0.] * 14,header={'stamp':{'sec':int(time.time()),'nanosec':int(time.time()%1*1e9)}})
        link.message(dict(op='publish', topic='/joint_states', msg=sample))
        self.assertEqual(len(events), 1)
        self.assertEqual(events[0]['type'], 'openarm-model-state')
        self.assertEqual(events[0]['positions']['openarm_left_joint1'], 0.)
        self.assertTrue(events[0]['complete'])
        sample['position'][0] = float('nan')
        link.message(dict(op='publish', topic='/joint_states', msg=sample))
        self.assertEqual(len(events), 1)

    def test_partial_joint_states_are_not_claimed_complete(self):
        events = []
        class Observer:
            emit = staticmethod(events.append)
        link = RosLink('unused'); link.adapter = Observer()
        link.message(dict(op='publish', topic='/joint_states', msg=dict(name=['openarm_left_joint1'], position=[.2],header={'stamp':{'sec':int(time.time()),'nanosec':int(time.time()%1*1e9)}})))
        self.assertEqual(len(events), 1)
        self.assertFalse(events[0]['complete'])

    def test_unstamped_and_old_samples_never_claim_live_model_telemetry(self):
        events=[]
        class Observer:emit=staticmethod(events.append)
        link=RosLink('unused');link.adapter=Observer()
        for header in ({},{'stamp':{}},{'stamp':{'sec':0,'nanosec':0}},{'stamp':{'sec':int(time.time())-10,'nanosec':0}}):
            link.message(dict(op='publish',topic='/joint_states',msg=dict(name=['openarm_left_joint1'],position=[.2],header=header)))
        self.assertEqual(events,[])

