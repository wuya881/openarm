import asyncio
import json
import sys
import time
import types
import unittest
from unittest.mock import patch

from coordinator_core import joint_names
from probe_official_v1 import quaternion_distance, snapshot


class ProbeTests(unittest.TestCase):
    def run_snapshot(self, duplicate=False, invalid_reference=False):
        sent = []
        now = time.time()
        stamp = dict(sec=int(now), nanosec=int((now-int(now))*1e9))
        names = [n for a in ('right', 'left') for n in joint_names(a)]
        if duplicate:
            names[-1] = names[0]
        messages = [
            dict(op='service_response', id='readonly-clock', result=True, values=dict(time=stamp)),
            dict(op='service_response', id='readonly-description', result=True,
                 values=dict(values=[dict(type=4, string_value='<robot/>')])),
            dict(op='publish', topic='/joint_states', msg=dict(header=dict(stamp=stamp),
                 name=names, position=list(range(16))))]
        for arm in ('left', 'right'):
            messages.append(dict(op='publish', topic='/'+arm+'_joint_trajectory_controller/controller_state',
                msg=dict(header=dict(stamp=stamp), joint_names=joint_names(arm)[:7],
                         reference=dict(positions=[] if invalid_reference else [.1]*7))))

        class Connection:
            async def __aenter__(self):return self
            async def __aexit__(self, *args):return False
            async def send(self, raw):sent.append(json.loads(raw))
            async def recv(self):return json.dumps(messages.pop(0))

        websocket = types.SimpleNamespace(connect=lambda *args, **kwargs: Connection())
        with patch.dict(sys.modules, {'websockets': websocket}):
            result = asyncio.run(snapshot('ws://unused'))
        return result, sent

    def test_reads_named_measured_and_reference_without_motion_commands(self):
        (xml, measured, reference), sent = self.run_snapshot()
        self.assertEqual(xml, '<robot/>')
        self.assertEqual(len(measured), 16)
        self.assertEqual(reference['openarm_left_joint4'], .1)
        self.assertTrue(all(m['op'] in ('subscribe', 'call_service') for m in sent))
        self.assertEqual({m['service'] for m in sent if m['op'] == 'call_service'},
                         {'/robot_state_publisher/get_parameters', '/rosapi/get_time'})

    def test_duplicate_feedback_and_invalid_reference_are_refused(self):
        for args in (dict(duplicate=True), dict(invalid_reference=True)):
            with self.assertRaises(ValueError):
                self.run_snapshot(**args)

    def test_quaternion_sign_does_not_change_orientation(self):
        self.assertEqual(quaternion_distance([0., 0., 0., 1.], [0., 0., 0., -1.]), 0.)
