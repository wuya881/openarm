"""Coordinator-owned dual-arm VR relay; never talks to CAN or power services."""
import collections
import hashlib
import json
import math
import secrets
import threading
import time
from coordinator_core import joint_names
from collision_speed import collision_speed
from real_core import validate_servo_output
from vr_core import VRLease, ARMS
from vr_kinematics import FKModel, HandMapper
from vr_reference import ReferenceTracker, names as reference_names
from gravity_guard import GravityMonitor


class HoldTransition(ValueError):
    """A late Servo output from before a clutch release must be discarded."""


class DualVRServo:
    def __init__(self, node, jog):
        from std_msgs.msg import String, Float64MultiArray
        from std_srvs.srv import Trigger
        from moveit_msgs.srv import GetStateValidity
        from control_msgs.msg import JointTrajectoryControllerState
        from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
        from action_msgs.msg import GoalStatusArray
        from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
        self.node, self.jog = node, jog
        self.Validity = GetStateValidity
        self.lease = VRLease()
        self.starting = self.stopping = self.stop_requested = False
        self.pending = {}
        self.stop_fault = None
        self.worker_lock = threading.Lock()
        self.challenges = collections.deque(maxlen=8)
        self.mapper, self.model, self.space = HandMapper(), None, None
        self.epoch = 0
        self.last_forward = time.monotonic()
        self.references = ReferenceTracker()
        self.Point = JointTrajectoryPoint
        self.Trajectory = JointTrajectory
        self.reference_clients = {}
        self.graph_checked_at = 0.
        self.clutch = {}
        self.gravity = GravityMonitor()
        self.gravity_signature = None
        self.prime_until = None
        self.forward_stage = '等待 Servo 输出'
        state_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        action_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                               durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for arm in ARMS:
            prefix = '/'+arm+'_joint_trajectory_controller'
            node.create_subscription(JointTrajectoryControllerState, prefix+'/controller_state',
                lambda msg,a=arm:self.on_controller(a,msg), state_qos, callback_group=node.group)
            node.create_subscription(GoalStatusArray, prefix+'/follow_joint_trajectory/_action/status',
                lambda msg,a=arm:self.on_goals(a,msg), action_qos, callback_group=node.group)
            self.reference_clients[arm] = node.create_client(jog.GetParameters,prefix+'/get_parameters',callback_group=node.group)
        node.create_service(Trigger, '/openarm_web/vr_start', self.start, callback_group=node.group)
        node.create_service(Trigger, '/openarm_web/vr_stop', self.request_stop, callback_group=node.group)
        node.create_subscription(String, '/openarm_web/vr_command', self.on_command, 1, callback_group=node.group)
        node.create_subscription(Float64MultiArray, '/openarm_gravity/status',
                                 self.on_gravity, 1, callback_group=node.group)
        node.create_timer(.02, self.tick, callback_group=node.group)
        threading.Thread(target=self.worker, daemon=True).start()

    def status(self):
        data = self.lease.status()
        if self.lease.phase in ('armed', 'active'):
            challenge = secrets.token_hex(12)
            self.challenges.append((challenge, time.monotonic()))
            data['challenge'] = challenge
        data['starting'] = self.starting
        data['targets'] = dict(self.mapper.targets)
        data['reference_policy'] = 'preserve-controller-reference-v1'
        if self.gravity.sample is not None:
            data['gravity'] = dict(self.gravity.sample)
        return data

    def on_gravity(self, message):
        with self.node.guard:
            try:
                label = message.layout.dim[0].label if len(message.layout.dim) == 1 else ''
                self.gravity.observe(message.data, label,
                    self.node.get_clock().now().nanoseconds/1e9, time.monotonic())
            except (ValueError, TypeError, IndexError):
                self.gravity.sample = None

    def on_controller(self, arm, message):
        with self.node.guard:
            try:
                stamp=message.header.stamp.sec+message.header.stamp.nanosec/1e9
                if not -.05 <= self.node.get_clock().now().nanoseconds/1e9-stamp < .2:
                    raise ValueError('控制器反馈时间戳过期')
                age=max(0.,self.node.get_clock().now().nanoseconds/1e9-stamp)
                self.references.observe(arm,message,time.monotonic()-age)
            except (ValueError,TypeError,AttributeError):
                self.references.samples[arm].clear()

    def on_goals(self, arm, message):
        with self.node.guard:
            try:self.references.goals(arm,[int(item.status) for item in message.status_list],time.monotonic())
            except (ValueError,TypeError,AttributeError):self.references.action_states.pop(arm,None)

    def reference_graph(self, force=False):
        now=time.monotonic()
        if not force and now-self.graph_checked_at < .2:return
        for arm in ARMS:
            publishers=self.node.get_publishers_info_by_topic('/'+arm+'_joint_trajectory_controller/joint_trajectory')
            if len(publishers)!=1 or publishers[0].node_name!=self.node.get_name() or publishers[0].node_namespace!=self.node.get_namespace():
                raise ValueError('发现其他轨迹发布者，拒绝VR接管：'+arm)
            source=self.node.get_publishers_info_by_topic('/openarm_web_servo_'+arm+'/trajectory')
            if len(source)!=1 or source[0].node_name!='openarm_web_servo_'+arm:
                raise ValueError('Servo轨迹来源不唯一：'+arm)
        self.graph_checked_at=now

    def controller_tolerances(self):
        result={}
        for arm in ARMS:
            client=self.reference_clients[arm]
            if not client.service_is_ready():raise ValueError('等待控制器参数服务：'+arm)
            request=self.jog.GetParameters.Request()
            request.names=['constraints.'+name+'.trajectory' for name in reference_names(arm)]
            request.names+=['cmd_timeout','constraints.goal_time']
            values=self.node.await_future(client.call_async(request),3).values
            if len(values)!=9 or any(value.type not in (2,3) for value in values):
                raise ValueError('无法核实控制器路径容差：'+arm)
            numbers=[float(value.integer_value if value.type==2 else value.double_value) for value in values]
            if any(not math.isfinite(v) or v!=0. for v in numbers[7:]):
                raise ValueError('控制器启用了超时或有限完成时限，拒绝VR接管：'+arm)
            result[arm]=numbers[:7]
        return result

    def fresh_challenge(self, value, now):
        return any(value == token and 0 <= now-created < .35 for token, created in self.challenges)

    def prepare_backend(self, xml, measured):
        """Optional numerical backend warmup, before starting the leased loop."""

    def finish_backend(self):
        """Release numerical resources before making the motion gate available."""

    def map_hand(self, arm, hand, values):
        return self.mapper.command(arm, hand, self.model.tcp(arm, values), self.lease.released[arm])

    def send_twist(self, arm, linear, angular):
        message = self.jog.TwistStamped()
        message.header.stamp = self.node.get_clock().now().to_msg()
        message.header.frame_id = 'world'
        message.twist.linear.x, message.twist.linear.y, message.twist.linear.z = linear
        message.twist.angular.x, message.twist.angular.y, message.twist.angular.z = angular
        self.jog.inputs[arm].publish(message)

    def feedback(self):
        now = time.monotonic()
        state = self.node.snapshot
        if (not state.get('ready') or state.get('latched_error') or
                state.get('generation') != self.lease.generation or
                state.get('session') != self.lease.session or
                now-state.get('checked_at', 0) >= 2.5 or
                self.node.gate.current() != 'motion' or self.node.gate.motion_should_stop()):
            raise ValueError('VR控制状态或运动锁已变化')
        if self.gravity_signature is not None:
            if not state.get('gravity_active'):
                raise ValueError('VR期间重力控制器已停止')
            self.gravity.check(self.gravity_signature, now, self.lease.model_hash)
        elif state.get('gravity_active'):
            if self.gravity.capture(now, self.lease.model_hash, present=True) is not None:
                raise ValueError('VR期间重力比例已改变，请稳定后重新启用')
        values = {}
        for arm in ARMS:
            if not self.node.motion_ready(arm):
                raise ValueError('VR要求两臂均已上电')
            if now-self.jog.status_time.get(arm, 0) >= .5 or self.jog.last_status.get(arm) not in (0, 1, 3, 6):
                raise ValueError('Servo状态失效：'+arm)
            if not 0 <= now-self.jog.collision_times.get(arm, 0) < .5:
                raise ValueError('Servo碰撞反馈过期：'+arm)
            if collision_speed(self.jog.collision_scales.get(arm))['effective_scale'] == 0:
                raise ValueError('Servo碰撞保护要求停止：'+arm)
            values.update(self.node.joints.pose(arm, now))
        self.reference_graph()
        self.references.check(values,now)
        return values

    def start(self, request, response):
        attempted = False
        with self.node.guard:
            if (self.starting or self.stopping or self.lease.phase != 'stopped' or
                    self.jog.starting or self.jog.stopping or self.jog.lease.phase != 'stopped' or
                    not all(self.jog.configured.get(arm) for arm in ARMS) or
                    not self.node.snapshot.get('ready') or self.node.snapshot.get('latched_error')):
                response.success, response.message = False, 'VR或其他运动尚未就绪'
                return response
            if not self.node.gate.acquire('motion'):
                response.success, response.message = False, '已有规划、运动或上下电操作'
                return response
            self.starting, self.stop_requested = True, False
            generation = self.node.snapshot['generation']
        try:
            self.node.read_state()
            if not all(self.node.motion_ready(arm) for arm in ARMS):
                raise ValueError('VR要求两臂均已上电')
            xml = self.jog.validate_runtime('left')
            if xml != self.jog.validate_runtime('right'):
                raise ValueError('左右Servo模型不一致')
            model = FKModel(xml)
            model_hash = hashlib.sha256(xml.encode('utf-8')).hexdigest()
            with self.node.guard:
                self.gravity_signature = (self.gravity.capture(
                    time.monotonic(), model_hash, present=True)
                    if self.node.snapshot.get('gravity_active') else None)
            self.reference_graph(force=True)
            tolerances=self.controller_tolerances()
            with self.node.guard:
                measured={name:value for arm in ARMS for name,value in self.node.joints.pose(arm,time.monotonic()).items()}
                self.references.begin(measured,self.node.model.limits,time.monotonic(),tolerances)
            self.prepare_backend(xml, measured)
            with self.node.guard:
                if self.stop_requested or generation != self.node.snapshot['generation'] or self.node.gate.motion_should_stop():
                    raise ValueError('VR预热期间控制状态变化或操作者停止')
                # Warmup is outside the guard. Recheck stationary handover using
                # current feedback rather than authorizing the old warmup sample.
                measured={name:value for arm in ARMS for name,value in self.node.joints.pose(arm,time.monotonic()).items()}
                self.references.begin(measured,self.node.model.limits,time.monotonic(),tolerances)
            for arm in ARMS:
                self.jog.status_time.pop(arm, None)
                self.jog.collision_times.pop(arm, None)
                attempted = True
                self.jog.call_trigger(arm, 'start')
            deadline = time.monotonic()+2
            while time.monotonic() < deadline:
                for arm in ARMS: self.send_twist(arm, [0.]*3, [0.]*3)
                if all(arm in self.jog.status_time and arm in self.jog.collision_times for arm in ARMS): break
                time.sleep(.02)
            with self.node.guard:
                if self.stop_requested or generation != self.node.snapshot['generation'] or self.node.gate.motion_should_stop():
                    raise ValueError('VR启动期间控制状态变化')
                self.mapper, self.model, self.space = HandMapper(), model, None
                self.clutch.clear()
                self.prime_until = None
                self.pending.clear()
                self.epoch += 1
                self.lease.start(self.node.snapshot['session'], generation, model_hash, time.monotonic())
                values = self.feedback()
                for arm in ARMS: model.tcp(arm, values)
                self.node.plans.clear()
                self.last_forward = time.monotonic()
                response.success = True
                response.message = json.dumps(self.status(), ensure_ascii=False)
        except Exception as error:
            response.success, response.message = False, str(error)
            if attempted:
                if self.lease.phase == 'stopped': self.lease.phase = 'armed'
                self.stop(str(error))
                self.finish_stop()
            else:
                try:self.finish_backend()
                except Exception as cleanup_error:
                    response.message += '; 数值后端清理失败：'+str(cleanup_error)
                finally:self.node.gate.release('motion')
        finally:
            self.starting = False
        return response

    def on_command(self, message):
        try:
            data = json.loads(message.data)
            with self.node.guard:
                now = time.monotonic()
                self.lease.velocities(now)
                if self.starting or self.lease.phase not in ('armed', 'active') or not isinstance(data, dict): return
                if any(data.get(key) != getattr(self.lease, key) for key in ('token', 'session', 'generation', 'model_hash')): return
                if type(data.get('seq')) is not int or data['seq'] <= self.lease.seq: return
                if not self.fresh_challenge(data.get('challenge'), now): return
                space = data.get('space')
                if not isinstance(space, str) or not 1 <= len(space) <= 100: return
                if self.space is not None and self.space != space:
                    self.stop('XR参考空间变化，请重新启用')
                    return
                hands = data.get('hands')
                if not isinstance(hands, dict) or set(hands) != set(ARMS): return
                if any(not isinstance(hand, dict) or type(hand.get('held')) is not bool or type(hand.get('tracked')) is not bool for hand in hands.values()): return
                values = self.feedback()
                converted = dict(data, hands={})
                previous = {arm: bool(self.lease.hands.get(arm, {}).get('held')) for arm in ARMS}
                for arm in ARMS:
                    hand = hands[arm]
                    if hand['held'] and not hand['tracked']:
                        self.stop('手柄追踪丢失')
                        return
                    linear, angular = self.map_hand(arm, hand, values)
                    converted['hands'][arm] = dict(held=hand['held'], tracked=hand['tracked'], linear=linear, angular=angular)
                if not self.lease.command(converted, now): return
                self.space = space
                current = {arm: bool(self.lease.hands.get(arm, {}).get('held')) for arm in ARMS}
                if previous != current:
                    self.prime_until = now + .4 if not any(previous.values()) and any(current.values()) else None
                    self.forward_stage = '等待 Servo 输出'
                    self.pending.clear()
                    self.epoch += 1
                    self.last_forward = now
                    for arm in ARMS:
                        if current[arm] and not previous[arm]:self.clutch[arm]=dict(ready=False,at=now,zeros=0)
                        if not current[arm]:self.clutch.pop(arm,None)
        except (ValueError, TypeError, KeyError) as error:
            # Malformed input cannot renew the monotonic lease.
            if self.lease.phase in ('armed', 'active'): self.stop(str(error))

    def stop(self, reason):
        with self.node.guard:
            self.stop_requested = True
            if self.lease.phase not in ('armed', 'active', 'stopping'): return
            self.lease.stop(reason)
            self.pending.clear()
            for arm in ARMS: self.send_twist(arm, [0.]*3, [0.]*3)

    def request_stop(self, request, response):
        with self.node.guard:
            if self.lease.phase == 'fault' and self.node.gate.current() == 'motion' and not self.stopping:
                self.lease.phase = 'stopping'
            self.stop('操作者请求停止VR')
        response.success, response.message = True, '已请求停止VR，等待双臂暂停与静止核验'
        return response

    def finish_stop(self):
        errors = []
        try:
            for arm in ARMS:
                self.send_twist(arm, [0.]*3, [0.]*3)
                try: self.jog.call_trigger(arm, 'stop')
                except Exception as error: errors.append(str(error))
            if errors: raise RuntimeError('; '.join(errors))
            for arm in ARMS: self.jog.wait_still(arm)
            with self.worker_lock:
                self.finish_backend()
                with self.node.guard:
                    self.pending.clear()
                    self.lease.confirm_stopped()
                    if self.stop_fault and self.node.snapshot.get('latched_error') == self.stop_fault:
                        self.node.snapshot.pop('latched_error')
                    self.stop_fault = None
                    self.node.gate.release('motion')
        except Exception as error:
            with self.node.guard:
                self.lease.fault(str(error))
                previous = self.stop_fault
                self.stop_fault = 'VR停止结果未知：'+str(error)
                if not self.node.snapshot.get('latched_error') or self.node.snapshot.get('latched_error') == previous:
                    self.node.snapshot['latched_error'] = self.stop_fault
        finally:
            self.stopping = False

    def tick(self):
        with self.node.guard:
            if self.starting: return
            velocities = self.lease.velocities(time.monotonic())
            if self.lease.phase in ('armed', 'active'):
                try:
                    self.feedback()
                    now = time.monotonic()
                    if self.prime_until is not None and now >= self.prime_until:
                        raise ValueError('握持准备超过 400 ms，未收到足够零速输出')
                    if self.lease.phase == 'active' and self.prime_until is None and now-self.last_forward > .2:
                        held = [a for a in ARMS if self.lease.hands.get(a, {}).get('held')]
                        stage = self.forward_stage
                        for arm in held:
                            clutch = self.clutch.get(arm, {})
                            if not clutch.get('ready'):
                                stage = f"{arm} 等待零速输出 {clutch.get('zeros', 0)}/3"
                                break
                        raise ValueError(f"握持 {','.join(held)}，200 ms 内未转发：{stage}")
                    for arm in ARMS:
                        factor = collision_speed(self.jog.collision_scales[arm])['input_scale']
                        permitted=self.prime_until is None and self.clutch.get(arm,{}).get('ready')
                        self.send_twist(arm, [v*factor if permitted else 0. for v in velocities[arm][0]], [v*factor if permitted else 0. for v in velocities[arm][1]])
                except Exception as error: self.stop(str(error))
            else: self.pending.clear()
            if self.lease.phase == 'stopping' and not self.stopping:
                self.stopping = True
                threading.Thread(target=self.finish_stop, daemon=True).start()

    def relay(self, arm, message):
        with self.node.guard:
            if self.starting or self.lease.phase not in ('armed', 'active'): return
            if not self.lease.hands.get(arm,{}).get('held'):return
            try:
                values = self.feedback()
                self.validate_output(arm, message, values)
                clutch=self.clutch.get(arm)
                if not clutch:return
                if not clutch['ready']:
                    velocity=message.points[0].velocities
                    zero=len(velocity)==7 and all(math.isfinite(v) and abs(v)<=1e-6 for v in velocity)
                    clutch['zeros']=clutch['zeros']+1 if zero and time.monotonic()-clutch['at']>=.08 else 0
                    if clutch['zeros']<3:return
                    clutch['ready']=True
                if self.prime_until is not None:
                    now = time.monotonic()
                    if now >= self.prime_until:
                        raise ValueError('握持准备超过 400 ms，未转发')
                    if not all(self.clutch.get(a, {}).get('ready') for a in ARMS if self.lease.hands.get(a, {}).get('held')):
                        return
                    self.prime_until = None
                    self.last_forward = now
                self.pending[arm] = (time.monotonic(), self.epoch, message)
            except HoldTransition:
                return
            except Exception as error: self.stop(str(error))

    def validate_output(self, arm, message, values):
        from rosidl_runtime_py.convert import message_to_ordereddict
        if len(message.points) != 1 or set(message.joint_names) != set(joint_names(arm)[:7]):
            raise ValueError('VR仅接受该臂的单点Servo输出')
        point = message.points[0]
        duration = point.time_from_start.sec+point.time_from_start.nanosec/1e9
        if not 0 < duration <= .1: raise ValueError('VR输出时间窗超限')
        stamp = message.header.stamp.sec+message.header.stamp.nanosec/1e9
        if stamp and not -.1 <= self.node.get_clock().now().nanoseconds/1e9-stamp <= .1:
            raise ValueError('VR Servo输出时间戳过期')
        validate_servo_output(message_to_ordereddict(message), self.node.model.limits, values)
        held = self.lease.hands.get(arm, {}).get('held')
        if not held:
            if len(point.velocities) != 7 or any(abs(v) > .001 for v in point.velocities):
                raise HoldTransition('已松手的机械臂仍收到非零速度输出')
            if any(abs(value-values[name]) > .001 for name, value in zip(message.joint_names, point.positions)):
                raise HoldTransition('已松手的机械臂目标偏离实测姿态')

    def output_velocity(self, arm, message):
        point=message.points[0]
        if len(point.velocities)!=7 or any(not math.isfinite(v) for v in point.velocities):
            raise ValueError('VR Servo缺少七轴有限速度')
        velocity=dict(zip(message.joint_names,point.velocities))
        return [velocity[name] for name in reference_names(arm)]

    def command_message(self, arm, plan):
        message=self.Trajectory()
        message.header.stamp.sec=0;message.header.stamp.nanosec=0
        message.header.frame_id='world';message.joint_names=reference_names(arm)
        message.points=[]
        for index,key in enumerate(('start','end')):
            point=self.Point();point.positions=list(plan[key])
            point.time_from_start.sec=0;point.time_from_start.nanosec=index*20000000
            # Position-only = bounded linear interpolation; no stale Servo derivatives.
            message.points.append(point)
        return message

    def check_combined(self, messages, values):
        # Sample independent progress to cover skew between the two JTCs.
        checked = set()
        requests = []
        samples={}
        for arm in ARMS:
            message=messages[arm]
            points=[dict(zip(message.joint_names,point.positions)) for point in message.points]
            samples[arm]=[dict(values)]
            for point in points:
                for factor in (.5,1.):
                    pose=dict(values)
                    for name,target in point.items():pose[name]+=factor*(target-pose[name])
                    samples[arm].append(pose)
            for first,second in zip(points,points[1:]):
                pose=dict(values)
                for name in message.joint_names:pose[name]=(first[name]+second[name])*.5
                samples[arm].append(pose)
        for left in samples['left']:
            for right in samples['right']:
                pose = dict(values)
                for arm, candidate in (('left', left), ('right', right)):
                    message = messages[arm]
                    for name in message.joint_names:pose[name]=candidate[name]
                key = tuple(round(pose[name], 10) for name in sorted(pose))
                if key in checked: continue
                checked.add(key)
                request = self.Validity.Request()
                request.robot_state.joint_state.name = list(pose)
                request.robot_state.joint_state.position = list(pose.values())
                request.robot_state.is_diff = False
                request.group_name = ''
                requests.append(request)
        self.node.vr_check(requests)

    def forward_pair(self):
        with self.node.guard:
            held=tuple(arm for arm in ARMS if self.lease.hands.get(arm,{}).get('held'))
            if self.prime_until is not None:return
            if any(not self.clutch.get(arm,{}).get('ready') for arm in held):return
            if self.lease.phase != 'active' or not held or not all(arm in self.pending for arm in held): return
            batch = {arm: self.pending[arm] for arm in held}
            self.pending.clear()
            now = time.monotonic()
            if any(now-item[0] > .1 or item[1] != self.epoch for item in batch.values()): return
            if len(batch)==2 and abs(batch['left'][0]-batch['right'][0]) > .04: return
            values = self.feedback()
            messages = {arm: batch[arm][2] for arm in held}
            for arm in held:self.validate_output(arm,messages[arm],values)
            proposal=self.references.prepare({arm:self.output_velocity(arm,messages[arm]) for arm in held},
                                            values,self.node.model.limits,now)
            commands={arm:self.command_message(arm,plan) for arm,plan in proposal.items()}
            collision_messages=dict(commands)
            for arm in ARMS:
                if arm not in held:
                    collision_messages[arm]=self.command_message(arm,dict(start=self.references.predicted(arm,now),end=self.references.targets[arm]))
            epoch, token = self.epoch, self.lease.token
            self.forward_stage = '正在检查双臂组合姿态'
        checked_values = dict(values)
        self.check_combined(collision_messages, checked_values)
        with self.node.guard:
            self.lease.velocities(time.monotonic())
            if self.lease.phase != 'active' or self.lease.token != token or self.epoch != epoch: return
            if any(time.monotonic()-item[0] > .1 for item in batch.values()):
                self.forward_stage = '碰撞查询结束时 Servo 样本已超过 100 ms'
                return
            values = self.feedback()
            if set(values) != set(checked_values) or any(
                    abs(values[name]-checked_values[name]) > (.0001 if 'finger' in name else .001)
                    for name in checked_values):
                self.forward_stage = '碰撞查询期间关节反馈变化'
                return
            for arm in held:self.validate_output(arm,messages[arm],values)
            if not self.references.confirm(proposal,values,time.monotonic()):
                self.forward_stage = '控制器保持参考需要重新校验'
                return
            for arm in held:
                self.jog.outputs[arm].publish(commands[arm])
                self.references.commit(arm,proposal[arm],time.monotonic())
            self.last_forward = time.monotonic()
            self.forward_stage = '等待下一组 Servo 输出'

    def worker(self):
        while self.node.running:
            try:
                with self.worker_lock:
                    if not self.node.running: return
                    self.forward_pair()
            except HoldTransition:
                pass
            except Exception as error: self.stop(str(error))
            time.sleep(.01)
