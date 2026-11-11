"""Coordinator-owned MoveIt Servo bridge with a verified, expiring motion lease."""
import json
import math
import threading
import time
from jog_core import JogLease
from coordinator_core import require_mock, arm_state, joint_names
from official_ik import OfficialIK,model_signature
from ik_process import IKProcess
from collision_speed import collision_speed,COLLISION_SPEED_LIMIT
from vr_servo import DualVRServo


class ServoJog:
    def __init__(self,node,real=False):
        from control_msgs.msg import JointJog
        from trajectory_msgs.msg import JointTrajectory
        from std_msgs.msg import String,Int8,Float64
        from std_srvs.srv import Trigger
        from rcl_interfaces.srv import GetParameters
        self.real=real;self.node=node;self.JointJog=JointJog;self.Trigger=Trigger;self.GetParameters=GetParameters
        if real:
            from geometry_msgs.msg import TwistStamped
            self.TwistStamped=TwistStamped
        self.lease=JogLease();self.starting=False;self.stopping=False;self.stop_requested=False
        self.configured={};self.last_status={};self.status_time={};self.diagnostic='请安装并启动配套 MoveIt Servo'
        self.collision_scales={};self.collision_times={}
        self.clients={};self.inputs={};self.outputs={};self.last_probe=0;self.solvers={};self.tick_lock=threading.Lock()
        for arm in ('left','right'):
            namespace='/openarm_web_servo_'+arm
            self.inputs[arm]=node.create_publisher(self.TwistStamped if real else JointJog,namespace+('/delta_twist_cmds' if real else '/delta_joint_cmds'),1 if real else 10)
            self.outputs[arm]=node.create_publisher(JointTrajectory,'/'+arm+'_joint_trajectory_controller/joint_trajectory',1 if real else 10)
            for action in ('start','stop'):
                self.clients[(arm,action)]=node.create_client(Trigger,namespace+'/'+action+'_servo',callback_group=node.group)
            self.clients[(arm,'params')]=node.create_client(GetParameters,namespace+'/get_parameters',callback_group=node.group)
            node.create_subscription(Int8,namespace+'/status',lambda msg,a=arm:self.on_status(a,msg.data),10,callback_group=node.group)
            node.create_subscription(Float64,namespace+'/collision_velocity_scale',lambda msg,a=arm:self.on_collision(a,msg.data),10,callback_group=node.group)
            node.create_subscription(JointTrajectory,namespace+'/trajectory',lambda msg,a=arm:self.relay(a,msg),1 if real else 10,callback_group=node.group)
            node.create_service(Trigger,'/openarm_web/'+arm+'_jog_start',lambda req,res,a=arm:self.start(a,res),callback_group=node.group)
        node.create_service(Trigger,'/openarm_web/jog_stop',self.request_stop,callback_group=node.group)
        node.create_subscription(String,'/openarm_web/jog_command',self.on_command,10,callback_group=node.group)
        node.create_timer(0.02,self.tick,callback_group=node.group)

    def probe(self):
        if time.monotonic()-self.last_probe<5 or self.starting or self.lease.phase!='stopped':return
        self.last_probe=time.monotonic()
        for arm in ('left','right'):
            try:
                xml=self.validate_runtime(arm)
                if not self.real and (arm not in self.solvers or self.solvers[arm].signature!=model_signature(xml)):
                    if arm in self.solvers:self.solvers[arm].close()
                    self.solvers[arm]=IKProcess(xml,arm)
                self.configured[arm]=True
            except Exception as exc:self.configured[arm]=False;self.diagnostic=str(exc)

    def validate_runtime(self,arm):
        for action in ('start','stop','params'):
            if not self.clients[(arm,action)].service_is_ready():raise ValueError('等待配套 Servo 节点：'+arm)
        request=self.GetParameters.Request()
        keys=['robot_description','robot_description_semantic','moveit_servo.move_group_name','moveit_servo.planning_frame','moveit_servo.ee_frame_name','moveit_servo.command_out_topic','moveit_servo.command_in_type','moveit_servo.check_collisions','moveit_servo.joint_command_in_topic']
        request.names=keys
        values=self.node.await_future(self.clients[(arm,'params')].call_async(request),3).values
        if len(values)!=len(keys):raise ValueError('Servo 参数不完整')
        data={name:value.string_value for name,value in zip(keys,values)}
        if not ('openarm_v1.0' in data[keys[0]] or 'v10.urdf' in data[keys[0]]):raise ValueError('Servo 模型不是 OpenArm 1.0')
        if arm+'_arm' not in data[keys[1]]:raise ValueError('Servo 缺少规划组')
        expected={keys[2]:arm+'_arm',keys[3]:'world',keys[4]:'openarm_'+arm+'_hand_tcp',keys[5]:'/openarm_web_servo_'+arm+'/trajectory',keys[6]:'speed_units',keys[8]:'/openarm_web_servo_'+arm+'/delta_joint_cmds'}
        if self.real:
            req=self.GetParameters.Request();req.names=['moveit_servo.cartesian_command_in_topic']
            topic=self.node.await_future(self.clients[(arm,'params')].call_async(req),3).values[0].string_value
            if topic!='/openarm_web_servo_'+arm+'/delta_twist_cmds':raise ValueError('Servo 笛卡尔输入话题不匹配')
        if any(data[key]!=value for key,value in expected.items()) or not values[7].bool_value:raise ValueError('Servo 配置未通过点动合同检查')
        request=self.GetParameters.Request();request.names=['robot_description']
        current=self.node.call('description',request).values[0].string_value
        if model_signature(current)!=model_signature(data[keys[0]]):raise ValueError('Servo 与当前 ROS 模型不同')
        return current

    def status(self):
        data=self.lease.status()
        data.update(available=dict(self.configured),starting=self.starting,diagnostic=self.diagnostic,servo_status=self.last_status.get(self.lease.arm),solver='openarm_control',compute_mode='isolated-process-v1',frame='world',tcp='openarm_{side}_hand_tcp',max_speed=.05,max_joint_speed=OfficialIK.max_joint_speed,solve_time_ms=getattr(self,'solve_time_ms',None))
        if self.real:data.update(solver='moveit_servo',compute_mode='servo-twist-v1',max_speed=.02)
        data.update(collision_policy='cap-50-v1',collision_slowdown_limit=COLLISION_SPEED_LIMIT,collision={})
        for arm in ('left','right'):
            try:
                info=collision_speed(self.collision_scales.get(arm))
                fresh=0<=time.monotonic()-self.collision_times.get(arm,0)<.5
                data['collision'][arm]={**info,'fresh':fresh} if fresh else {'fresh':False}
            except ValueError:data['collision'][arm]={'fresh':False}
        return data

    def call_trigger(self,arm,action):
        response=self.node.await_future(self.clients[(arm,action)].call_async(self.Trigger.Request()),3)
        if not response.success:raise RuntimeError('Servo '+action+' 未确认：'+response.message)

    def start(self,arm,response):
        node=self.node
        with node.guard:
            state=node.snapshot
            if self.starting or self.lease.phase!='stopped' or not self.configured.get(arm) or not state.get('ready') or state.get('latched_error') or self.state_age()>2.5:
                response.success=False;response.message=json.dumps(dict(outcome='rejected',reason='点动尚未就绪，请检查 Servo 与硬件状态'));return response
            if not node.gate.acquire('motion'):
                response.success=False;response.message=json.dumps(dict(outcome='rejected',reason='当前正在运动或切换上下电'));return response
            self.starting=True;self.stop_requested=False
            generation=state['generation'];session=state['session']
        try:
            if self.real:
                node.read_state();node.plans.clear()
                # D13/D21: only the jogged arm's own power state blocks jogging. The other arm
                # being off no longer refuses the start -- its frozen feedback only weakens the
                # collision check for this arm, which is D25's warning.
                if not node.motion_ready(arm):raise ValueError('该臂处于断电状态，不能点动')
            else:
                hw,controllers=node.read_state();require_mock(hw)
                if arm_state(arm,hw,controllers)!='on':raise ValueError('所选臂未使能')
            xml=self.validate_runtime(arm)
            if not self.real:
                solver=self.solvers[arm]
                if solver.signature!=model_signature(xml):raise ValueError('官方逆解模型已过期，请等待重新核实')
                measured={name:value for a in ('left','right') for name,value in node.joints.pose(a,time.monotonic()).items()}
                solver.begin(measured)
                # Re-anchor after optional solver warmup, before enabling Servo.
                measured={name:value for a in ('left','right') for name,value in node.joints.pose(a,time.monotonic()).items()}
                solver.begin(measured)
            # Do not let a previous Servo status satisfy this start.
            self.status_time.pop(arm,None)
            self.collision_times.pop(arm,None)
            self.call_trigger(arm,'start')
            end=time.monotonic()+2
            while (arm not in self.status_time or arm not in self.collision_times) and time.monotonic()<end:
                self.send_joints(arm,[0]*7);time.sleep(0.02)
            if arm not in self.status_time or arm not in self.collision_times:raise TimeoutError('Servo 启动后没有新状态或碰撞比例')
            if collision_speed(self.collision_scales.get(arm))['effective_scale']==0:raise ValueError('碰撞保护要求停止')
            with node.guard:
                if self.stop_requested or node.gate.motion_should_stop() or generation!=node.snapshot['generation'] or not node.snapshot.get('ready') or node.snapshot.get('latched_error') or self.state_age()>2.5:raise ValueError('点动启动期间已请求停止或状态失效')
                for side in ('left','right'):node.joints.pose(side,time.monotonic())
                token=self.lease.start(arm,session,generation,time.monotonic())
                response.success=True;response.message=json.dumps(dict(token=token,arm=arm,session=session,generation=generation))
        except Exception as exc:
            # Even a late start service response cannot leave an unowned Servo running.
            self.lease.arm=arm;self.lease.phase='stopping';self.lease.reason=str(exc)
            self.finish_stop()
            response.success=False;response.message=json.dumps(dict(outcome='rejected' if self.lease.phase=='stopped' else 'unknown',reason=str(exc)))
        finally:self.starting=False
        return response

    def on_command(self,msg):
        try:data=json.loads(msg.data)
        except (ValueError,TypeError):return
        if not isinstance(data,dict):return
        with self.node.guard:
            if self.real and isinstance(data.get('speed'),(int,float)) and data['speed']>.02:
                self.stop('实机点动速度上限为 20 mm/s');return
            self.lease.command(data,time.monotonic())

    def send_joints(self,arm,velocity):
        if self.real:
            self.send_twist(arm,[0,0,0]);return
        msg=self.JointJog();msg.header.stamp=self.node.get_clock().now().to_msg();msg.header.frame_id='world'
        msg.joint_names=joint_names(arm)[:7];msg.velocities=[float(v) for v in velocity];msg.duration=.02
        self.inputs[arm].publish(msg)

    def send_twist(self,arm,linear):
        msg=self.TwistStamped();msg.header.stamp=self.node.get_clock().now().to_msg();msg.header.frame_id='world'
        msg.twist.linear.x,msg.twist.linear.y,msg.twist.linear.z=map(float,linear)
        self.inputs[arm].publish(msg)

    def state_age(self):
        clock=time.monotonic if self.real else time.time
        return clock()-self.node.snapshot.get('checked_at',0)

    def on_status(self,arm,code):
        with self.node.guard:
            self.last_status[arm]=code;self.status_time[arm]=time.monotonic()
            if arm==self.lease.arm and self.lease.phase in ('armed','active') and code not in (0,1,3,6):
                self.stop('Servo 限制或停止，状态码 '+str(code))

    def on_collision(self,arm,scale):
        with self.node.guard:
            try:
                info=collision_speed(scale);self.collision_scales[arm]=scale
                reason='碰撞保护要求停止' if info['effective_scale']==0 else None
            except ValueError:
                self.collision_scales[arm]=None;reason='碰撞速度比例缺失或无效'
            self.collision_times[arm]=time.monotonic()
            if reason and arm==self.lease.arm and self.lease.phase in ('armed','active'):self.stop(reason)

    def stop(self,reason):
        with self.node.guard:
            self.stop_requested=True;self.lease.stop(reason)
            if self.lease.arm and self.lease.phase=='stopping':self.send_joints(self.lease.arm,[0]*7)

    def request_stop(self,request,response):
        vr=getattr(self.node,'vr',None)
        if self.real and isinstance(vr,DualVRServo) and (vr.starting or vr.lease.phase!='stopped'):
            return vr.request_stop(request,response)
        with self.node.guard:
            self.stop('网页请求停止')
            if self.real and self.lease.phase=='fault' and not self.starting and not self.stopping:
                if self.node.gate.current()!='motion':
                    response.success=False;response.message='点动锁归属异常，请核实 ROS';return response
                self.lease.phase='stopping';self.lease.reason='正在重新核实暂停和静止';self.stopping=True
                threading.Thread(target=self.finish_stop,daemon=True).start()
        response.success=True;response.message='已请求停止，等待连续静止反馈';return response

    def tick(self):
        if not self.tick_lock.acquire(blocking=False):return
        try:
            with self.node.guard:
                if self.starting or self.lease.phase not in ('armed','active','stopping'):return
                now=time.monotonic();linear=self.lease.velocity(now);arm=self.lease.arm;token=self.lease.token
                try:measured=self.runtime_feedback(now)
                except Exception as exc:self.stop(str(exc));measured=None
                raw_scale=self.collision_scales.get(arm)
            zero=[0]*(3 if self.real else 7);velocity=list(zero)
            if self.lease.phase=='active' and measured is not None:
                try:
                    factor=collision_speed(raw_scale)['input_scale']
                    if self.real:velocity=[value*factor for value in linear]
                    else:
                        command=self.solvers[arm].step(measured,linear)
                        velocity=[command[name]*factor for name in joint_names(arm)[:7]]
                    self.solve_time_ms=(time.monotonic()-now)*1000
                    if self.solve_time_ms>80:raise TimeoutError('逆解计算过期（%.0f ms），停止点动'%self.solve_time_ms)
                except Exception as exc:self.stop(str(exc));velocity=list(zero)
            # The solver runs outside the control guard so release/stop and
            # heartbeats remain responsive. Recheck before publishing its result.
            with self.node.guard:
                self.lease.velocity(time.monotonic())
                try:self.runtime_feedback(time.monotonic())
                except Exception as exc:self.stop(str(exc))
                if self.lease.phase!='active' or token!=self.lease.token or self.collision_scales.get(arm)!=raw_scale:velocity=list(zero)
                if self.real:self.send_twist(arm,velocity)
                else:self.send_joints(arm,velocity)
                if self.lease.phase=='stopping' and not self.stopping:
                    self.stopping=True;threading.Thread(target=self.finish_stop,daemon=True).start()
        finally:self.tick_lock.release()

    def runtime_feedback(self,now):
        if self.lease.phase not in ('armed','active'):return None
        state=self.node.snapshot
        if not state.get('ready') or state.get('latched_error') or state['generation']!=self.lease.generation or self.node.gate.motion_should_stop() or self.state_age()>2.5:raise ValueError('控制状态变化')
        if now-self.status_time.get(self.lease.arm,0)>.5:raise ValueError('Servo 状态过期')
        if self.last_status.get(self.lease.arm) not in (0,1,3,6):raise ValueError('Servo 已限制运动')
        if not 0<=now-self.collision_times.get(self.lease.arm,0)<.5:raise ValueError('碰撞速度比例过期')
        if collision_speed(self.collision_scales.get(self.lease.arm))['effective_scale']==0:raise ValueError('碰撞保护要求停止')
        return {name:value for a in ('left','right') for name,value in self.node.joints.pose(a,now).items()}

    def wait_still(self,arm):
        start=time.monotonic()
        while time.monotonic()-start<5:
            # Measured stationary motor velocity reaches 0.021978 rad/s (quantized).
            # Keep the position window and gripper checks unchanged.
            options={'joint_velocity_tolerance':.025} if self.real else {}
            if time.monotonic()-start>=1 and self.node.joints.stationary(arm,time.monotonic(),**options):return
            time.sleep(0.02)
        raise TimeoutError('停止后未能确认连续静止')

    def finish_stop(self):
        try:
            self.send_joints(self.lease.arm,[0]*7);self.call_trigger(self.lease.arm,'stop')
            self.wait_still(self.lease.arm)
            # Drain an in-flight solve before allowing another session.
            with self.tick_lock:
                if self.lease.arm in self.solvers:self.solvers[self.lease.arm].clear()
            with self.node.guard:
                self.lease.confirm_stopped()
                fault=getattr(self,'stop_fault',None)
                if self.real and fault and self.node.snapshot.get('latched_error')==fault:
                    self.node.snapshot.pop('latched_error');self.lease.reason='已重新确认静止'
                self.stop_fault=None
                self.node.gate.release('motion')
        except Exception as exc:
            with self.node.guard:
                self.lease.fault(str(exc))
                previous=getattr(self,'stop_fault',None)
                self.stop_fault='点动停止结果未知：'+str(exc)
                if not self.node.snapshot.get('latched_error') or self.node.snapshot.get('latched_error')==previous:
                    self.node.snapshot['latched_error']=self.stop_fault
        finally:self.stopping=False

    def relay(self,arm,msg):
        vr=getattr(self.node,'vr',None)
        if self.real and isinstance(vr,DualVRServo) and vr.lease.phase in ('armed','active'):
            vr.relay(arm,msg);return
        # Servo publishes only to this private relay. Paused/stale/unowned output
        # can never overwrite a later MoveIt trajectory on the controller topic.
        with self.node.guard:
            if self.starting or self.lease.arm!=arm or self.lease.phase not in ('armed','active') or self.node.gate.current()!='motion':return
            if not self.node.snapshot.get('ready') or self.node.snapshot.get('latched_error'):return
            if set(msg.joint_names)!=set(joint_names(arm)[:7]) or len(msg.joint_names)!=7:return
            if not msg.points:return
            now=time.monotonic();self.lease.velocity(now)
            if self.lease.phase not in ('armed','active'):return
            try:self.runtime_feedback(now)
            except Exception as exc:self.stop(str(exc));return
            for point in msg.points:
                duration=point.time_from_start.sec+point.time_from_start.nanosec/1e9
                if not 0<duration<=0.5:return
                for values in (point.positions,point.velocities,point.accelerations,point.effort):
                    if values and (len(values)!=7 or any(not math.isfinite(v) for v in values)):return
                if len(point.positions)!=7:return
            if self.real:
                from rosidl_runtime_py.convert import message_to_ordereddict
                from real_core import validate_servo_output
                try:
                    stamp=msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
                    # Humble Servo uses zero to request immediate controller execution.
                    # Zero-stamped output is bounded by the live lease, depth-1 queue,
                    # fresh state/collision feedback and short trajectory horizon.
                    if stamp:
                        age=self.node.get_clock().now().nanoseconds/1e9-stamp
                        if not -.1<=age<=.2:raise ValueError('Servo 输出时间戳过期')
                    validate_servo_output(message_to_ordereddict(msg),self.node.model.limits,self.node.pose())
                except Exception as exc:self.stop(str(exc));return
            self.outputs[arm].publish(msg)
