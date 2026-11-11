"""Quest -> official IK -> v1 virtual joints. No ROS/CAN/actuator transport."""
import asyncio
from concurrent.futures import ThreadPoolExecutor
import hashlib
import math
import time
from coordinator_core import joint_names
from official_ik import OfficialIK
from official_position import NominalIK
from official_webxr_core import FrameStream, ARMS, finite
from vr_kinematics import FKModel, multiply, inverse, limited, rotation_vector, axis_angle, norm


class SimulationArmIK(OfficialIK):
    max_joint_speed = 1.5


class SimulationIK(NominalIK):
    arm_solver = SimulationArmIK
    linear_limit, angular_limit, max_joint_speed = .15, 1.2, 1.5


class SimulationFrames(FrameStream):
    def fresh(self, now):
        # Simulation tolerates slower rendering; this never changes the real
        # input admission window. Explicit missing tracking still pauses at once.
        return self.latest is not None and 0 <= now-self.received < .25


class SimulationAdapter:
    def __init__(self, xml, now=time.monotonic, emit=lambda message:None, solver=None, *, initial_positions=None):
        self.now, self.emit = now, emit
        self.model, self.model_hash = FKModel(xml), hashlib.sha256(xml.encode('utf8')).hexdigest()
        if initial_positions is None:
            from dora_start_pose import load_start_pose
            initial_positions = load_start_pose()
        self.initial_positions = dict(initial_positions)
        self.positions = dict(self.initial_positions)
        self.solver = solver if solver is not None else SimulationIK(xml,self.positions,self.positions)
        self.executor = ThreadPoolExecutor(max_workers=1)
        self.pending = None
        self.enable_task = None
        self.stream, self.anchors = SimulationFrames(), {}
        self.gripper_phase = {}
        self.epoch, self.solved, self.frames = 0, 0, 0
        self.solve_ms, self.input_hz = 0., 0.
        self.last_report, self.rate_at = float('-inf'), now()
        self.rate_count = 0
        self.enabled = self.live = self.blocked = False
        self.x_down = True
        self.message = '仿真已就绪：无需启动实机驱动'

    def begin(self):
        self.epoch += 1
        self.positions = dict(self.initial_positions)
        self.stream.reset();self.anchors.clear()
        self.gripper_phase.clear()
        self.live, self.enabled, self.blocked, self.x_down = True,False,False,True
        self.message = '松开双手约半秒，再按住握持键移动虚拟机械臂'
        self.push()

    def halt(self, reason, blocked=None):
        self.epoch += 1
        self.enabled=False;self.anchors.clear()
        self.gripper_phase.clear()
        if blocked is not None:self.blocked=blocked
        self.message=reason

    def end(self, reason='头显会话已退出'):
        self.live=False;self.halt(reason);self.push()

    def close(self):
        self.end('仿真服务已停止')
        self.executor.shutdown(wait=False)

    def receive(self, payload):
        if not self.live or not isinstance(payload,dict):return
        old = self.stream.latest
        now = self.now()
        try:
            if self.stream.space and payload.get('space_id') != self.stream.space:
                self.halt('坐标已重置：松开双手后继续仿真')
                self.stream.reset()
            was_fresh = self.stream.fresh(now)
            if not self.stream.accept(payload, now):return
            if not was_fresh:
                self.gripper_phase.clear()
            self.frames += 1;self.rate_count += 1
            if old and any(old['hands'][a]['held'] != self.stream.latest['hands'][a]['held'] for a in ARMS):
                self.epoch += 1
            for a in ARMS:
                if not self.stream.latest['hands'][a]['held']:self.anchors.pop(a,None)
            x = payload.get('button_x') is True
            edge = x and not self.x_down
            self.x_down = x
            if payload.get('button_b') is True:
                self.halt('B键已停止仿真；松开双手后按左X恢复',blocked=True)
            elif edge and self.blocked and self.stream.ready(now):
                self.blocked=False
            if self.enabled:
                self.update_grippers(payload)
        except (ValueError,TypeError) as error:
            self.halt(str(error)+'；松开双手恢复')

    def update_grippers(self, payload):
        for arm in ARMS:
            trigger = payload.get('trigger_' + arm)
            if not finite(trigger) or not 0 <= trigger <= 1:
                continue
            phase = self.gripper_phase.get(arm, 'wait_release')
            if phase == 'wait_release':
                if trigger <= .25:
                    self.gripper_phase[arm] = 'wait_press'
                continue
            joint = joint_names(arm)[-1]
            if trigger >= .7:
                self.gripper_phase[arm] = 'active'
                self.positions[joint] = 0.
            elif phase == 'active' and trigger <= .25:
                self.positions[joint] = .044  # Open limit of the v1 finger joint, in meters.

    def target(self, arm, hand):
        if arm not in self.anchors:
            self.anchors[arm]=(list(hand['position']),list(hand['quaternion']),self.model.tcp(arm,self.positions))
        start,rotation,origin=self.anchors[arm]
        p=hand['position']
        delta=limited([-(p[2]-start[2])*.5,-(p[0]-start[0])*.5,(p[1]-start[1])*.5],.3)
        mapping=[.5,-.5,-.5,.5]
        turn=multiply(multiply(mapping,multiply(hand['quaternion'],inverse(rotation))),inverse(mapping))
        rv=limited(rotation_vector(turn),math.pi*.75);angle=norm(rv)
        q=multiply(axis_angle(rv,angle),origin[1]) if angle>1e-10 else list(origin[1])
        return ([a+b for a,b in zip(origin[0],delta)],q)

    def push(self):
        now=self.now()
        self.emit(dict(type='openarm-status',title='1.0 虚拟模型 · 仿真',real=False,mode='simulation',
            lines=[self.message,'握持键跟随；松手保持；B停止，松手后X恢复',
                   '输入 %.0f Hz · IK %.1f ms · 已求解 %d'%(self.input_hz,self.solve_ms,self.solved)],
            source_sequence=self.stream.last_sequence))
        self.last_report=now

    def model_state(self, age_ms=0.):
        self.emit(dict(type='openarm-model-state',positions=dict(self.positions),complete=True,
            age_ms=age_ms,headset_time_ms=self.stream.source_time,simulated=True,model_hash=self.model_hash))

    async def tick(self):
        now=self.now()
        if now-self.rate_at>=1.:
            self.input_hz=self.rate_count/(now-self.rate_at)
            self.rate_count=0;self.rate_at=now
        if not self.live:return
        if not self.stream.fresh(now):
            if self.enabled:self.halt('等待新鲜手柄追踪，松开双手恢复')
        elif not self.blocked and not self.enabled and self.stream.ready(now):
            self.enabled=True;self.message='仿真跟随已就绪，前扳机扣合、松开张开'
        if self.pending is not None and self.pending[0].done():
            future,epoch,held,started=self.pending
            self.pending=None
            try:
                result,duration=future.result();self.solve_ms=duration*1000
                current=tuple(a for a in ARMS if self.stream.latest and self.stream.latest['hands'][a]['held'])
                if self.enabled and self.stream.fresh(now) and epoch==self.epoch and held==current and now-started<.15:
                    if set(result)!=set(held):raise ValueError('仿真IK关节组不匹配')
                    candidate=dict(self.positions)
                    for arm,q in result.items():
                        if len(q)!=7 or not all(math.isfinite(v) for v in q):raise ValueError('仿真IK输出无效')
                        candidate.update(zip(joint_names(arm)[:7],q))
                    self.positions=candidate;self.solved+=1
            except Exception as error:self.halt('仿真求解失败：'+str(error),blocked=True)
        if self.enabled and self.pending is None:
            held=tuple(a for a in ARMS if self.stream.latest['hands'][a]['held'])
            if held:
                goals={a:self.target(a,self.stream.latest['hands'][a]) for a in held}
                reference=dict(self.positions)
                def solve():
                    started=time.monotonic()
                    result=self.solver.step(reference,reference,goals,.02)
                    return result,time.monotonic()-started
                future=asyncio.get_running_loop().run_in_executor(self.executor,solve)
                self.pending=(future,self.epoch,held,now)
        self.model_state()
        if now-self.last_report>=.25:self.push()
