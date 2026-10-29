"""Transport-independent, mock jog lease. Uses server monotonic time only."""
import math
import uuid


class JogLease:
    def __init__(self):
        self.phase='stopped';self.arm=None;self.token=None;self.reason='';self.seq=0
        self.session=None;self.generation=None;self.received=0;self.linear=[0,0,0]

    def start(self,arm,session,generation,now):
        if self.phase!='stopped' or arm not in ('left','right'):
            raise ValueError('Jog session is not available')
        self.arm=arm;self.session=session;self.generation=generation
        self.token=str(uuid.uuid4());self.seq=0;self.received=now
        self.linear=[0,0,0];self.reason='';self.phase='armed'
        return self.token

    def command(self,message,now):
        if self.phase not in ('armed','active'):return False
        if now-self.received>=0.25:
            self.stop('输入心跳过期');return False
        if any(message.get(k)!=getattr(self,k) for k in ('token','arm','session','generation')):return False
        seq=message.get('seq');linear=message.get('linear');speed=message.get('speed')
        if type(seq) is not int or seq<=self.seq:return False
        if type(speed) not in (int,float) or speed not in (0.005,0.01,0.02,0.05):return False
        if not isinstance(linear,list) or len(linear)!=3:return False
        if any(type(v) not in (int,float) or not math.isfinite(v) or abs(v)>1 for v in linear):return False
        length=math.sqrt(sum(v*v for v in linear));self.seq=seq;self.received=now
        if length==0:self.stop('按键已释放');return True
        self.linear=[v/max(1,length)*speed for v in linear];self.phase='active'
        return True

    def velocity(self,now):
        if self.phase in ('armed','active') and now-self.received>=0.25:self.stop('输入心跳过期')
        return list(self.linear) if self.phase=='active' else [0,0,0]

    def stop(self,reason):
        if self.phase in ('armed','active'):
            self.phase='stopping';self.linear=[0,0,0];self.reason=reason

    def confirm_stopped(self):
        if self.phase!='stopping':raise ValueError('No stopping jog to confirm')
        self.phase='stopped';self.linear=[0,0,0]

    def fault(self,reason):self.phase='fault';self.linear=[0,0,0];self.reason=reason

    def status(self):
        return dict(phase=self.phase,arm=self.arm,token=self.token,reason=self.reason)
