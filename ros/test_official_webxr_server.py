import asyncio
import unittest
from official_webxr_server import Overlay
from unittest.mock import patch

class OverlayTest(unittest.TestCase):
    def test_simulation_offer_cannot_connect_to_a_real_server(self):
        async def case():
            called=[];events=[]
            async def app(*args):called.append(True)
            async def send(value):events.append(value)
            owner=type('Owner',(),{'openarm_mode':'real'})()
            overlay=Overlay(app,{},owner)
            await overlay(dict(type='http',path='/offer',method='POST',query_string=b'openarm_mode=simulation'),None,send)
            self.assertEqual(called,[])
            self.assertEqual(events[0]['status'],409)
            self.assertFalse(overlay.claimed)
        asyncio.run(case())
    def test_simulation_factory_never_constructs_ros_transport(self):
        import official_webxr_server as server
        with patch.object(server,'RosLink',side_effect=AssertionError('ROS transport forbidden')):
            with patch('webxr_simulation.SimulationAdapter') as adapter:
                result,ros=server.make_adapter('simulation',lambda data:None)
                self.assertIsNone(ros)
                self.assertIs(result,adapter.return_value)

    def test_readonly_info_reports_mode(self):
        async def case():
            events=[]
            async def send(value):events.append(value)
            owner=type('Owner',(),{'openarm_mode':'simulation'})()
            overlay=Overlay(None,{},owner)
            await overlay(dict(type='http',path='/openarm-info',method='GET'),None,send)
            self.assertIn(b'"simulation"',events[-1]['body'])
        asyncio.run(case())
    def test_extra_offer_is_rejected_until_full_close(self):
        async def case():
            class Owner:pass
            events=[];calls=[]
            async def app(scope,receive,send):
                calls.append(scope['path']);await send(dict(type='http.response.start',status=200,headers=[]));await send(dict(type='http.response.body',body=b'ok'))
            async def receive():return {}
            async def send(message):events.append(message)
            overlay=Overlay(app,{},Owner())
            scope=dict(type='http',path='/offer',method='POST')
            await overlay(scope,receive,send);await overlay(scope,receive,send)
            self.assertEqual(len(calls),1);self.assertEqual(events[-2]['status'],409)
            await overlay.release();await overlay(scope,receive,send);self.assertEqual(len(calls),2)
        asyncio.run(case())
    def test_static_extension_and_non_http_passthrough(self):
        async def case():
            calls=[];events=[]
            async def app(*args):calls.append(args[0]['type'])
            async def send(message):events.append(message)
            overlay=Overlay(app,{'ar.js':'patched'},object())
            await overlay(dict(type='http',path='/ar.js',method='GET'),None,send)
            self.assertEqual(events[-1]['body'],b'patched')
            await overlay(dict(type='websocket'),None,send);self.assertEqual(calls,['websocket'])
        asyncio.run(case())

    def test_failed_peer_removed_before_session_start_allows_new_offer(self):
        async def case():
            class Peer:connectionState='connected'
            class Server:
                def __init__(self):self._pcs=set()
                async def close(self):self._pcs.clear()
            class Owner:pass
            owner=Owner();owner.webrtc_server=Server();calls=[];events=[]
            async def app(scope,receive,send):
                calls.append(1);owner.webrtc_server._pcs.add(Peer())
                await send(dict(type='http.response.start',status=200,headers=[]))
            async def send(message):events.append(message)
            overlay=Overlay(app,{},owner);scope=dict(type='http',path='/offer',method='POST')
            await overlay(scope,None,send)
            owner.webrtc_server._pcs.clear()
            await overlay(scope,None,send)
            self.assertEqual(len(calls),2)
        asyncio.run(case())
