"""Passive J8 observation. No motor initialization or outgoing CAN packets."""
from collections import deque
from pathlib import Path
import shlex
import threading
import time
from uuid import uuid4

from dora_can_v1 import listen, INTERFACES


def wiring(repo):
    import yaml
    nodes = yaml.safe_load((repo/'modules/robot-pedestal.yaml').read_text(encoding='utf8'))['nodes']
    mapping = {}
    for node in nodes:
        side = node['id']
        if side not in INTERFACES:
            continue
        raw = node['args']
        fields = raw if isinstance(raw,list) else shlex.split(raw)
        args = []
        for field in fields:
            args.extend(field.split('=',1) if field.startswith(('--side=','--can-interface=')) else [field])
        if args.count('--side')!=1 or args.count('--can-interface')!=1:
            raise ValueError('请检查 '+side+' 的 --side 和 --can-interface 配置')
        if args[args.index('--side')+1] != side or side in mapping:
            raise ValueError('CAN side mismatch')
        mapping[side] = args[args.index('--can-interface')+1]
    if set(mapping.values()) != set(INTERFACES.values()):
        raise ValueError('Unknown CAN mapping')
    return mapping


class PassiveSession:
    def __init__(self, repo):
        self.repo = Path(repo)
        self.guard = threading.Lock()
        self.events = threading.Lock()
        self.handle = None
        self.stop = threading.Event()
        self.reset()

    def reset(self):
        self.session = uuid4().hex
        self.frames = {s:deque(maxlen=1024) for s in INTERFACES}
        self.error = ''
        self.interfaces = {}
        self.counts = dict.fromkeys(INTERFACES,0)

    def begin(self):
        import fcntl
        with self.guard:
            if self.handle:
                raise ValueError('只读标定已开启，请刷新页面。')
            self.reset()
            try:
                self.interfaces = wiring(self.repo)
            except Exception as error:
                raise ValueError('读取 robot-pedestal.yaml 失败：'+str(error)[:160]) from error
            handle = (self.repo/'.openarm-real.lock').open('a')
            try:
                fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
                self.stop.clear()
                self.worker = threading.Thread(target=self.run, daemon=True)
                self.worker.start()
                self.handle = handle
            except Exception:
                handle.close()
                raise

    def close(self, session=None):
        with self.guard:
            if self.handle:
                if session is not None and session != self.session:
                    raise ValueError('会话已更换，请刷新。')
                self.stop.set()
                self.worker.join()
                self.handle.close()
                self.handle = None

    def run(self):
        while not self.stop.is_set():
            try:
                result = listen(None, seconds=.5, swap_can=self.interfaces != INTERFACES,
                                on_state=self.receive)
                if self.stop.is_set():
                    return
                bad = [v['expected_interface']+' '+v['socket_error'] for v in result['arms'].values() if 'socket_error' in v]
                self.error = '无法监听 ' + ', '.join(bad) if bad else ''
            except Exception as error:
                self.error = '监听失败：'+type(error).__name__+' '+str(error)[:120]
                print('Passive CAN:', error, flush=True)
                return
            if bad:
                self.stop.wait(.5)

    def receive(self, side, can_id, angle, code):
        with self.events:
            if code != 0:
                self.error = '{} J{} 状态码 {}，检测到已使能或故障，请勿接触机械臂。'.format(self.interfaces[side],can_id-16,code)
                self.stop.set()
            if can_id == 0x18:
                self.counts[side]+=1
                self.frames[side].append((time.monotonic(), angle))

    def readings(self, now):
        result = {}
        with self.events:
            if self.error or self.stop.is_set():
                return result
            for side, frames in self.frames.items():
                recent = [(t,q) for t,q in frames if 0 <= now-t <= .8]
                if not recent or now-recent[-1][0] >= .25:
                    continue
                stamp, angle = recent[-1]
                values = [q for _,q in recent]
                stable = (len(values)>=4 and stamp-recent[0][0]>=.4 and
                          all(b[0]-a[0]<.25 for a,b in zip(recent,recent[1:])) and
                          max(values)-min(values)<.01)
                result[side] = dict(angle=angle, stable=stable, motor='DISABLED',
                                    driver=self.session, interface=self.interfaces[side],
                                    age_ms=round((now-stamp)*1000))
        return result

    def snapshot(self):
        with self.guard:
            if not self.handle:
                return {'active':False}
            return dict(active=True, session=self.session, grippers=self.readings(time.monotonic()),
                        interfaces=self.interfaces, frames=dict(self.counts), error=self.error)
