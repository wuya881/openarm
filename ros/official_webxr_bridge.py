"""Ubuntu-local ROS bridge for official WebXR raw frames; no CAN/JTC writes."""
import asyncio
import json
import math
import time
from official_webxr_core import FrameStream


class ServiceRejected(RuntimeError):
    pass


class Adapter:
    def __init__(self, ros, real=False, now=time.monotonic, emit=lambda message:None):
        self.ros, self.real, self.now, self.emit = ros, real, now, emit
        self.stream = FrameStream()
        self.status, self.status_at = {}, float('-inf')
        self.epoch, self.live, self.blocked = 0, False, False
        self.starting, self.control, self.lease_seen = False, None, False
        self.started_at, self.last_emit = 0., float('-inf')
        self.enable_task = None
        self.arm_requested=False; self.arm_until=0.; self.x_down=True; self.b_down=False; self.packet_sequence=-1
        self.message = '等待头显连接'

    def push(self):
        control = self.control or {}
        vr = self.status.get('vr', {})
        challenge = vr.get('challenge') if vr.get('token') == control.get('token') else control.get('challenge')
        self.emit(dict(type='openarm-status',challenge=challenge,
                       title='实机跟随' if self.control else ('已停止' if self.blocked else '等待实机' if self.real else '只读预览'),
                       lines=[self.message,('握持键控制对应手臂；B键停止' if self.control else '松开双手后按左X启用；B停止') if self.real else '预览模式，X不会启用实机',
                              '上限5毫米/秒；松手保持' if self.real else '本模式不发送运动或使能'],
                       source_sequence=self.stream.last_sequence,real=self.real))
        self.last_emit = self.now()

    def on_status(self, status):
        if not isinstance(status,dict): return
        self.status, self.status_at = status, self.now()
        vr = status.get('vr', {})
        if self.control and vr.get('token') == self.control['token']:
            self.lease_seen = True
            self.stream.challenge(vr.get('challenge'),self.now())
            if vr.get('phase') not in ('armed','active'):
                self.fail(vr.get('reason') or 'ROS已结束VR会话')
        elif self.control and self.lease_seen:
            self.fail('ROS控制租约已变化')
        self.push()

    def begin(self, manual=False):
        # A pending older start is not cancelled: a late success may only expire,
        # never become the new session's control lease.
        self.epoch += 1
        self.live, self.blocked, self.control, self.lease_seen = True, False, None, False
        self.stream.reset()
        if not manual: self.packet_sequence=-1
        self.arm_requested=False; self.x_down=True; self.b_down=False
        self.message = '请关闭系统菜单，松开两手握持键'
        self.push()

    def fail(self, reason):
        self.epoch += 1
        self.blocked, self.control, self.arm_requested = True, None, False
        self.message = str(reason)
        # vr_stop is an unscoped Trigger. Never risk stopping a replacement
        # owner's lease: cease forwarding; existing ROS watchdog expires <=250ms.
        self.push()

    def end(self, reason='头显会话已退出'):
        self.live = False
        self.fail(reason)

    def disconnected(self):
        if self.live and (self.real or self.control or self.starting):
            self.fail('ROS连接中断，请重新进入会话')

    def receive(self, payload):
        if not self.live or not isinstance(payload,dict): return
        sequence=payload.get('sequence')
        if type(sequence) is not int or sequence<=self.packet_sequence: return
        self.packet_sequence=sequence
        x=payload.get('button_x') is True
        edge=x and not self.x_down
        self.x_down=x
        self.b_down=payload.get('button_b') is True
        if self.b_down:
            if not self.blocked: self.fail('B键停止；松开双手后按左X恢复')
            return
        if edge and self.real and self.control is None:
            if self.starting:
                self.message='等待上次启用结束，再按一次X'
                return
            candidate=FrameStream()
            try:
                candidate.accept(payload,self.now())
                released=not any(hand['held'] for hand in candidate.latest['hands'].values())
            except (ValueError,TypeError):released=False
            if not (released and self.status_fresh() and self.status.get('ready') and
                    not self.status.get('busy') and not self.status.get('latched_error') and
                    self.status.get('vr',{}).get('phase')=='stopped' and
                    all(self.status.get('jog',{}).get('available',{}).get(arm) for arm in ('left','right'))):
                self.message='ROS或双手追踪未就绪；就绪后重新按X'
                self.push()
                return
            self.begin(manual=True)
            self.x_down=True
            self.arm_requested=True
            self.arm_until=self.now()+1.
        if self.blocked: return
        if self.control is None and not self.starting and self.stream.space != payload.get('space_id'):
            self.stream.reset()
        try:
            self.stream.accept(payload,self.now())
        except ValueError as error:
            if self.control or self.starting: self.fail(str(error))
            else: self.message=str(error)

    def status_fresh(self):
        return self.ros.connected and 0 <= self.now()-self.status_at < .6

    async def enable(self, epoch):
        try:
            result = await self.ros.call('start')
            if epoch != self.epoch or self.blocked or not self.live: return
            if not self.status_fresh() or not self.stream.ready(self.now()):
                self.fail('启动完成时手柄追踪失效，请重新进入')
                return
            command = self.stream.command(result,self.now(),first=True)
            if command is None:
                self.fail('ROS启动返回的会话无效，请核实停止状态')
                return
            self.control, self.started_at, self.lease_seen = result, self.now(), False
            self.stream.challenge(result.get('challenge'),self.now())
            self.message = '已接通ROS；先松开，再按住握持键'
            self.push()
            # Seed only a fresh, truly released sample immediately inside Ubuntu.
            await self.ros.publish(command)
        except Exception as error:
            if epoch == self.epoch: self.fail('启动未完成：'+str(error))
        finally:
            self.starting = False

    async def tick(self):
        if self.arm_requested and self.now()>self.arm_until:
            self.arm_requested=False
            self.message='启用请求已过期，松开双手后重新按X'
        if self.control:
            if not self.status_fresh() or not self.stream.fresh(self.now()):
                self.fail('输入或ROS状态过期，请重新进入')
            elif self.status.get('session') != self.control['session'] or self.status.get('generation') != self.control['generation']:
                self.fail('ROS控制状态已变化')
            elif not self.lease_seen and self.now()-self.started_at >= .25:
                self.fail('ROS未确认首帧，请查看协调器状态')
            else:
                command = self.stream.command(self.control,self.now())
                if command:
                    try: await self.ros.publish(command)
                    except Exception as error: self.fail('ROS发送失败：'+str(error))
        elif self.live and not self.blocked and not self.starting and self.stream.ready(self.now()):
            if not self.real:
                self.message = '已收到双手姿态；只读预览正常'
            elif not self.status_fresh():
                self.message = '等待新鲜ROS状态'
            elif self.status.get('vr',{}).get('reference_policy')!='preserve-controller-reference-v1':
                self.message = '请先更新保持参考适配包；当前仅可预览'
            elif (self.arm_requested and not self.b_down and self.status.get('ready') and not self.status.get('busy') and not self.status.get('latched_error') and
                  self.status.get('vr',{}).get('phase') == 'stopped' and
                  all(self.status.get('jog',{}).get('available',{}).get(arm) for arm in ('left','right'))):
                self.starting = True
                self.arm_requested=False
                self.message = '正在连接已有的1.0驱动'
                self.enable_task = asyncio.create_task(self.enable(self.epoch))
        if self.now()-self.last_emit >= .2: self.push()


class RosLink:
    """Small allowlisted client. Imported websockets already belongs to Dora's venv."""
    def __init__(self, uri):
        self.uri, self.connected, self.socket = uri, False, None
        self.pending, self.next_id, self.adapter = {}, 0, None
        self.model_sent_at = float('-inf')

    def model_state(self, sample):
        """Read-only measured telemetry. Invalid samples never refresh the display."""
        if not isinstance(sample,dict):return
        names,values=sample.get('name'),sample.get('position')
        if not isinstance(names,list) or not isinstance(values,list) or not 0<len(names)<=128 or len(names)!=len(values):return
        if any(not isinstance(n,str) or len(n)>100 for n in names) or len(set(names))!=len(names):return
        if any(type(v) not in (int,float) or not math.isfinite(v) or abs(v)>=10 for v in values):return
        positions={n:v for n,v in zip(names,values) if n.startswith('openarm_')}
        if not positions:return
        header=sample.get('header',{})
        if not isinstance(header,dict):return
        stamp=header.get('stamp',{})
        if not isinstance(stamp,dict):return
        try:
            sec,nanosec=stamp['sec'],stamp['nanosec']
            if type(sec)is not int or type(nanosec)is not int or sec<=0 or not 0<=nanosec<1000000000:return
            timestamp=sec+nanosec/1e9
            age=(time.time()-timestamp)*1000
            if not math.isfinite(age) or not 0<=age<=600:return
        except (ValueError,TypeError,KeyError,OverflowError):return
        now=time.monotonic()
        if now-self.model_sent_at<.1:return
        self.model_sent_at=now
        required=['openarm_%s_joint%d'%(side,i) for side in ('left','right') for i in range(1,8)]
        stream=getattr(self.adapter,'stream',None)
        echo=stream.source_time if stream is not None and stream.fresh(now) else None
        self.adapter.emit(dict(type='openarm-model-state',positions=positions,complete=all(n in positions for n in required),age_ms=age,headset_time_ms=echo))

    async def send(self, message):
        if not self.connected or self.socket is None: raise RuntimeError('ROS桥未连接')
        await self.socket.send(json.dumps(message))

    async def publish(self, command):
        await self.send(dict(op='publish',topic='/openarm_web/vr_command',msg=dict(data=json.dumps(command))))

    async def call(self, action):
        if action != 'start': raise ValueError('Only explicit VR start is allowed')
        self.next_id += 1
        request_id = 'official-vr-'+str(self.next_id)
        future = asyncio.get_running_loop().create_future()
        self.pending[request_id] = future
        try:
            await self.send(dict(op='call_service',id=request_id,service='/openarm_web/vr_start',type='std_srvs/srv/Trigger',args={}))
            print('VR_START requested',flush=True)
            return await asyncio.wait_for(future,12.)
        finally:
            self.pending.pop(request_id,None)

    def message(self, message):
        request = self.pending.get(message.get('id'))
        if request is not None and not request.done():
            if message.get('op') == 'status' and message.get('level') == 'error':
                request.set_exception(ServiceRejected(str(message.get('msg','ROS调用失败'))))
            elif message.get('op') == 'service_response':
                values = message.get('values')
                if message.get('result') and isinstance(values,dict) and values.get('success'):
                    try: request.set_result(json.loads(values['message']))
                    except (ValueError,KeyError,TypeError): request.set_exception(ServiceRejected('ROS会话响应格式无效'))
                else:
                    request.set_exception(ServiceRejected(str(values.get('message') if isinstance(values,dict) else values)))
        if self.adapter is None: return
        try:
            if message.get('op') == 'publish' and message.get('topic') == '/joint_states':
                self.model_state(message.get('msg'))
            elif message.get('op') == 'publish' and message.get('topic') == '/openarm_web/status':
                self.adapter.on_status(json.loads(message['msg']['data']))
            elif message.get('op') == 'service_response' and message.get('id') == 'readonly-status':
                if message.get('result') and message.get('values',{}).get('success'):
                    self.adapter.on_status(json.loads(message['values']['message']))
        except (ValueError,KeyError,TypeError): pass

    async def run(self):
        import websockets
        while True:
            try:
                async with websockets.connect(self.uri,open_timeout=5,ping_interval=3,ping_timeout=3,max_queue=4) as socket:
                    self.socket, self.connected = socket, True
                    await self.send(dict(op='subscribe',topic='/openarm_web/status',type='std_msgs/msg/String',queue_length=1))
                    await self.send(dict(op='subscribe',topic='/joint_states',type='sensor_msgs/msg/JointState',queue_length=1,throttle_rate=100))
                    if self.adapter.real:
                        await self.send(dict(op='advertise',topic='/openarm_web/vr_command',type='std_msgs/msg/String'))
                    await self.send(dict(op='call_service',id='readonly-status',service='/openarm_web/get_status',type='std_srvs/srv/Trigger',args={}))
                    print('ROS_BRIDGE_CONNECTED '+self.uri,flush=True)
                    async for raw in socket:
                        try: self.message(json.loads(raw))
                        except (ValueError,TypeError): pass
            except asyncio.CancelledError: raise
            except Exception as error: print('ROS_BRIDGE_ERROR '+str(error),flush=True)
            finally:
                self.connected, self.socket = False, None
                for future in list(self.pending.values()):
                    if not future.done(): future.set_exception(RuntimeError('ROS连接已断开'))
                if self.adapter: self.adapter.disconnected()
            await asyncio.sleep(1)
