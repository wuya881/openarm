"""Official WebXR node with an optional, allowlisted Ubuntu-local v1 ROS adapter.
The official installed package and source assets are never edited.
"""
import asyncio
import json
import os
from pathlib import Path
from urllib.parse import parse_qs
from official_webxr_assets import build_assets
from official_webxr_bridge import Adapter,RosLink


class Overlay:
    def __init__(self,app,assets,owner):
        self.app,self.assets,self.owner=app,assets,owner
        self.lock=asyncio.Lock()
        self.claimed=False
        self.cleaning=False

    async def release(self):
        if self.cleaning:return
        self.cleaning=True
        try:
            server=getattr(self.owner,'webrtc_server',None)
            if server is not None:await server.close()
        finally:
            self.claimed=False;self.cleaning=False

    async def reply(self,send,status,data,kind):
        await send(dict(type='http.response.start',status=status,headers=[(b'content-type',kind.encode()),(b'cache-control',b'no-store'),(b'content-length',str(len(data)).encode())]))
        await send(dict(type='http.response.body',body=data))

    async def __call__(self,scope,receive,send):
        if scope['type']!='http':return await self.app(scope,receive,send)
        name=scope['path'].lstrip('/')
        if name=='openarm-info' and scope['method']=='GET':
            mode=getattr(self.owner,'openarm_mode','preview')
            data=json.dumps(dict(mode=mode,protocol=1,model='openarm_v1.0',actuators=mode=='real',
                                 startup=getattr(self.owner,'openarm_startup',None))).encode('utf8')
            return await self.reply(send,200,data,'application/json; charset=utf-8')
        if name in self.assets and scope['method']=='GET':
            kind='application/json; charset=utf-8' if name.endswith('.json') else 'text/javascript; charset=utf-8'
            return await self.reply(send,200,self.assets[name].encode('utf8'),kind)
        if scope['path']=='/offer' and scope['method']=='POST':
            expected=parse_qs(scope.get('query_string',b'').decode('ascii')).get('openarm_mode')
            if expected is not None and expected != [getattr(self.owner,'openarm_mode','preview')]:
                return await self.reply(send,409,b'XR backend mode changed. Refresh the workbench.','text/plain')
            async with self.lock:
                if self.claimed:
                    server=getattr(self.owner,'webrtc_server',None)
                    peers=getattr(server,'_pcs',())
                    if server is not None and (not peers or all(pc.connectionState in ('failed','closed') for pc in peers)):await self.release()
                    else:return await self.reply(send,409,b'Only one headset peer is admitted. Close the existing session first.','text/plain')
                self.claimed=True
                async def offer_send(message):
                    if message['type']=='http.response.start' and message['status']>=400:await self.release()
                    await send(message)
                try:return await self.app(scope,receive,offer_send)
                except BaseException:
                    await self.release();raise
        return await self.app(scope,receive,send)


def make_adapter(mode,emit):
    if mode=='simulation':
        from webxr_simulation import SimulationAdapter
        xml=Path(__file__).with_name('simulation_v1.urdf').read_text(encoding='utf8')
        return SimulationAdapter(xml,emit=emit),None
    if mode not in ('real','preview'):raise ValueError('Unknown XR backend mode')
    ros=RosLink(os.getenv('OPENARM_ROSBRIDGE','ws://192.168.0.54:9090'))
    adapter=Adapter(ros,real=mode=='real',emit=emit)
    ros.adapter=adapter
    return adapter,ros


def main():
    import dora_openarm_webxr.main as official
    assets=build_assets(Path(official.__file__).parent/'static')
    real=os.getenv('OPENARM_XR_REAL','0')=='1'
    simulation=os.getenv('OPENARM_XR_SIM','0')=='1'
    if simulation and real:raise ValueError('Simulation cannot enable a real backend')
    mode='simulation' if simulation else 'real' if real else 'preview'
    official.openarm_mode=mode
    last_message=['']
    def emit(payload):
        server=getattr(official,'webrtc_server',None)
        if server is not None:server.send_control(payload)
        if payload.get('type')=='openarm-model-state':return
        summary=payload['title']+' : '+payload['lines'][0]
        if summary!=last_message[0]:print('OFFICIAL_XR_ADAPTER '+summary,flush=True);last_message[0]=summary
    adapter,ros=make_adapter(mode,emit)
    if simulation:official.openarm_startup=adapter.initial_positions
    overlay_holder=[]
    class Middleware(Overlay):
        def __init__(self,app):
            super().__init__(app,assets,official);overlay_holder.append(self)
    official.app.add_middleware(Middleware)
    original_frame=official._on_frame
    original_start=official._on_session_start
    original_end=official._on_session_end
    original_async=official._main_async
    def frame(payload):
        if not simulation:original_frame(payload)
        adapter.receive(payload)
    def begin():
        original_start();adapter.begin()
    def end():
        original_end();adapter.end()
        if overlay_holder and not overlay_holder[0].cleaning:asyncio.create_task(overlay_holder[0].release())
    async def tick():
        while True:
            await adapter.tick()
            await asyncio.sleep(.02)
    async def run():
        tasks=[asyncio.create_task(tick())]
        if ros is not None:tasks.append(asyncio.create_task(ros.run()))
        try:await original_async()
        finally:
            adapter.end('服务已关闭')
            if adapter.enable_task is not None:tasks.append(adapter.enable_task)
            for task in tasks:task.cancel()
            await asyncio.gather(*tasks,return_exceptions=True)
            if simulation:adapter.close()
    official._on_frame,official._on_session_start,official._on_session_end=frame,begin,end
    official._main_async=run
    print('OFFICIAL_XR_MODE='+('SIMULATION: official IK, v1 model, NO ROS/CAN' if simulation else 'REAL: left X explicitly enables, B stops' if real else 'PREVIEW: no actuator or enable commands'),flush=True)
    official.main()


if __name__=='__main__':main()
