#!/usr/bin/env python3
"""Mock-only ROS coordinator. Never use this node for physical motor control."""
import json
import math
import threading
import time
import uuid
import xml.etree.ElementTree as ET
import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.action import ActionClient, ActionServer, GoalResponse, CancelResponse
from controller_manager_msgs.srv import ListHardwareComponents, ListControllers, SwitchController, SetHardwareComponentState
from rcl_interfaces.srv import GetParameters
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger
from moveit_msgs.action import ExecuteTrajectory
from coordinator_core import JointWindow, OperationGate, require_mock, arm_state, joint_names, controller_names
from servo_jog import ServoJog

class Coordinator(Node):
    def __init__(self):
        super().__init__("openarm_web_coordinator")
        self.group=ReentrantCallbackGroup(); self.gate=OperationGate(); self.joints=JointWindow()
        self.guard=threading.RLock(); self.snapshot={"ready":False,"mode":"mock","arms":{},"operation":None,"error":"正在核实 ROS 状态"}
        self.hardware=[]; self.controllers=[]; self.running=True; self.downstream=None; self.deadline=threading.local()
        self.snapshot["generation"]=0; self.snapshot["session"]=str(uuid.uuid4())
        self.publisher=self.create_publisher(String,"/openarm_web/status",10)
        self.stopper=self.create_publisher(String,"/trajectory_execution_event",10)
        self.create_subscription(JointState,"/joint_states",self.on_joints,10,callback_group=self.group)
        self.service_clients={key:self.create_client(kind,name,callback_group=self.group) for key,kind,name in [
            ("hardware",ListHardwareComponents,"/controller_manager/list_hardware_components"),
            ("controllers",ListControllers,"/controller_manager/list_controllers"),
            ("switch",SwitchController,"/controller_manager/switch_controller"),
            ("state",SetHardwareComponentState,"/controller_manager/set_hardware_component_state"),
            ("description",GetParameters,"/robot_state_publisher/get_parameters")]}
        for arm in ("left","right"):
            for on in (True,False):
                self.create_service(Trigger,"/openarm_web/"+arm+("_enable" if on else "_disable"),lambda req,res,a=arm,o=on:self.request_power(a,o,res),callback_group=self.group)
        self.create_service(Trigger,"/openarm_web/get_status",self.get_status,callback_group=self.group)
        self.action_client=ActionClient(self,ExecuteTrajectory,"/execute_trajectory",callback_group=self.group)
        self.server=ActionServer(self,ExecuteTrajectory,"/openarm_web/execute_trajectory",execute_callback=self.execute,goal_callback=self.accept_goal,cancel_callback=self.cancel_goal,callback_group=self.group)
        self.jog=ServoJog(self)
        self.create_timer(0.2,self.publish_status,callback_group=self.group)
        threading.Thread(target=self.poll,daemon=True).start()
    def on_joints(self,msg): self.joints.update(msg.name,msg.position,msg.velocity,time.monotonic())
    def await_future(self,future,timeout=8):
        end=min(time.monotonic()+timeout,getattr(self.deadline,"end",float("inf")))
        while not future.done() and time.monotonic()<end and rclpy.ok(): time.sleep(0.01)
        if not future.done(): raise TimeoutError("ROS 响应超时；操作结果未知，请核实 ROS 后重启协调服务")
        result=future.result()
        if result is None: raise RuntimeError("ROS 返回空响应")
        return result
    def call(self,key,request):
        if time.monotonic()>=getattr(self.deadline,"end",float("inf")): raise TimeoutError("上下电流程超过总时限，结果待核实")
        if not self.service_clients[key].wait_for_service(timeout_sec=1): raise RuntimeError("ROS 服务不可用："+key)
        return self.await_future(self.service_clients[key].call_async(request))
    def read_state(self):
        hw=self.call("hardware",ListHardwareComponents.Request()).component
        ct=self.call("controllers",ListControllers.Request()).controller
        hardware=[{"name":h.name,"class_type":h.class_type,"state":h.state.label} for h in hw]
        controllers=[{"name":c.name,"state":c.state} for c in ct]
        require_mock(hardware)
        expected={n for a in ("left","right") for n in controller_names(a)}
        if not expected.issubset({c["name"] for c in controllers}): raise ValueError("缺少指定的双臂关节或夹爪控制器")
        with self.guard:
            self.hardware=hardware; self.controllers=controllers
            self.snapshot.update(ready=True,error="",arms={a:{"state":arm_state(a,hardware,controllers),"hardware":next(h["state"] for h in hardware if h["name"]=="openarm_"+a+"_hardware_interface"),"controllers":{n:next(c["state"] for c in controllers if c["name"]==n) for n in controller_names(a)}} for a in ("left","right")},checked_at=time.time())
        return hardware,controllers
    def poll(self):
        while self.running and rclpy.ok():
            try:
                self.read_state()
                self.jog.probe()
            except Exception as exc:
                with self.guard: self.snapshot.update(ready=False,error=str(exc),arms={})
            time.sleep(0.7)
    def state_json(self):
        with self.guard:
            data=dict(self.snapshot); owner=self.gate.current(); data["busy"]=owner is not None; data["owner"]=owner
            data['jog']=self.jog.status();data['features']={'cartesian_jog':'official-ik-servo-v1','gripper':{a:True for a in ('left','right')}}
            if time.time()-data.get("checked_at",0)>3: data["ready"]=False
            return json.dumps(data,ensure_ascii=False)
    def get_status(self,req,res): res.success=True;res.message=self.state_json();return res
    def publish_status(self): self.publisher.publish(String(data=self.state_json()))
    def phase(self,op,stage,error=""):
        with self.guard: self.snapshot["operation"]={"id":op["id"],"arm":op["arm"],"target":op["target"],"stage":stage,"error":error}
    def request_power(self,arm,on,res):
        op={"id":str(uuid.uuid4()),"arm":arm,"target":"on" if on else "off"}
        with self.guard:
            ready=self.snapshot["ready"] and not self.snapshot.get("latched_error") and time.time()-self.snapshot.get("checked_at",0)<3
            if not ready: res.success=False;res.message="控制端未就绪或存在锁存故障，请核实 ROS";return res
            if not self.gate.reserve_power(op["id"],allow_motion=not on): res.success=False;res.message="正在切换或等待停止，拒绝重复请求";return res
            self.snapshot["generation"]=self.snapshot.get("generation",0)+1
            self.phase(op,"accepted")
        threading.Thread(target=self.power,args=(op,on),daemon=True).start()
        res.success=True;res.message=json.dumps(op);return res
    def wait_still(self,arm,op,stage,hold=None):
        self.phase(op,stage); end=min(time.monotonic()+10,self.deadline.end);start=time.monotonic()
        while time.monotonic()<end:
            if hold is not None:self.joints.check_hold(hold)
            if time.monotonic()-start>=1 and self.joints.stationary(arm,time.monotonic()): return
            time.sleep(0.05)
        if time.monotonic()>=self.deadline.end:raise TimeoutError("上下电总时限已到")
        raise RuntimeError("未取得连续静止且新鲜的关节反馈，停止切换")
    def request_stop(self):
        self.jog.stop('停止运动或上下电请求')
        self.stopper.publish(String(data="stop"))
        if self.downstream is not None:self.downstream.cancel_goal_async()
    def wait_post_activation(self,arm,barrier,hold):
        end=min(time.monotonic()+5,self.deadline.end)
        while time.monotonic()<end:
            self.joints.check_hold(hold)
            try:return self.joints.pose(arm,time.monotonic(),after=barrier)
            except ValueError:time.sleep(0.02)
        raise TimeoutError("激活后没有完整新反馈，禁止恢复运动")
    def switch(self,arm,on):
        req=SwitchController.Request(); names=controller_names(arm)
        req.activate_controllers=names if on else [];req.deactivate_controllers=[] if on else names
        req.strictness=2;req.timeout.sec=5
        if not self.call("switch",req).ok: raise RuntimeError("控制器切换被 ROS 拒绝")
    def set_hardware(self,arm,on):
        req=SetHardwareComponentState.Request();req.name="openarm_"+arm+"_hardware_interface";req.target_state.id=3 if on else 2
        response=self.call("state",req)
        if not response.ok or response.state.id!=req.target_state.id: raise RuntimeError("虚拟硬件状态切换未完成")
    def power(self,op,on):
        uncertain=False; arm=op["arm"];hold=None;mock_verified=False;self.deadline.end=time.monotonic()+30
        try:
            hw,ct=self.read_state();mock_verified=True
            if arm_state(arm,hw,ct)==op["target"]:
                self.phase(op,"done");return
            if not on:
                self.phase(op,"stopping");self.request_stop()
                while self.gate.current()!=op["id"]:
                    if time.monotonic()>=self.deadline.end:raise TimeoutError("运动停止结果未知，保留切换锁")
                    self.request_stop();time.sleep(0.1)
            with self.guard:
                if self.snapshot.get("latched_error"):raise TimeoutError("存在未核实故障，保留切换锁")
            hw,ct=self.read_state();state=arm_state(arm,hw,ct)
            if state==op["target"]: self.phase(op,"done");return
            if state not in ("on","off"): raise RuntimeError("硬件与控制器状态不一致，请先检查 ROS")
            before=self.joints.pose(arm,time.monotonic())
            if on:
                hold=self.joints.begin_hold(arm,before)
                self.phase(op,"activating_hardware");self.set_hardware(arm,True)
                self.wait_post_activation(arm,time.monotonic(),hold)
                self.phase(op,"activating_controllers");self.switch(arm,True)
                self.wait_still(arm,op,"verifying_hold",hold)
                after=self.joints.pose(arm,time.monotonic())
                if any(abs(after[n]-before[n])>(0.0001 if "finger" in n else 0.001) for n in before): raise RuntimeError("重新使能后姿态发生变化，禁止网页执行并检查 ROS")
            else:
                self.phase(op,"stopping");self.stopper.publish(String(data="stop"))
                self.wait_still(arm,op,"waiting_stationary")
                self.phase(op,"deactivating_controllers");self.switch(arm,False)
                self.wait_still(arm,op,"verifying_stationary")
                self.phase(op,"deactivating_hardware");self.set_hardware(arm,False)
            hw,ct=self.read_state()
            if arm_state(arm,hw,ct)!=op["target"]: raise RuntimeError("最终状态核验失败")
            if hold is not None:self.joints.check_hold(hold)
            self.phase(op,"done")
        except Exception as exc:
            uncertain=isinstance(exc,TimeoutError);self.phase(op,"fault",str(exc))
            with self.guard: self.snapshot["latched_error"]=str(exc)
            if mock_verified:self.request_stop()
        finally:
            if hold is not None:self.joints.end_hold(hold)
            del self.deadline.end
            if not uncertain:self.gate.release(op["id"])
    def accept_goal(self,request):
        with self.guard:
            if not self.snapshot["ready"] or self.snapshot.get("latched_error") or time.time()-self.snapshot.get("checked_at",0)>3:return GoalResponse.REJECT
        return GoalResponse.ACCEPT if self.gate.acquire("motion") else GoalResponse.REJECT
    def cancel_goal(self,goal):
        self.request_stop()
        return CancelResponse.ACCEPT
    def validate_motion(self,goal):
        jt=goal.trajectory.joint_trajectory; names=list(jt.joint_names)
        arm=next((a for a in ("left","right") if (set(names)==set(joint_names(a)[:7]) and len(names)==7) or names==[joint_names(a)[7]]),None)
        if arm is None or not jt.points or goal.trajectory.multi_dof_joint_trajectory.points: raise ValueError("只允许单臂七关节或单夹爪规划路径")
        hw,ct=self.read_state()
        if arm_state(arm,hw,ct)!="on": raise ValueError("目标臂未使能")
        for a in ("left","right"): self.joints.pose(a,time.monotonic())
        req=GetParameters.Request();req.names=["robot_description"];xml=self.call("description",req).values[0].string_value
        limits={j.attrib["name"]:(float(j.find("limit").attrib["lower"]),float(j.find("limit").attrib["upper"])) for j in ET.fromstring(xml).findall("joint") if j.find("limit") is not None and "lower" in j.find("limit").attrib}
        previous=-1
        for p in jt.points:
            seconds=p.time_from_start.sec+p.time_from_start.nanosec/1e9
            if len(p.positions)!=len(names) or seconds<=previous or seconds>120: raise ValueError("路径时间或维度无效")
            previous=seconds
            for values in (p.velocities,p.accelerations,p.effort):
                if values and (len(values)!=len(names) or any(not math.isfinite(v) for v in values)):raise ValueError("路径导数或力矩数据无效")
            for n,v in zip(names,p.positions):
                if not math.isfinite(v) or n not in limits or not limits[n][0]<=v<=limits[n][1]: raise ValueError("路径超出限位")
        pose=self.joints.pose(arm,time.monotonic())
        if any(abs(pose[n]-v)>(.0001 if 'finger' in n else .025) for n,v in zip(names,jt.points[0].positions)): raise ValueError("轨迹起点已过期")
    def execute(self,goal):
        result=ExecuteTrajectory.Result();result.error_code.val=-1; uncertain=False
        try:
            self.validate_motion(goal.request)
            if self.gate.motion_should_stop():goal.abort();return result
            if goal.is_cancel_requested: goal.canceled();result.error_code.val=-7;return result
            if not self.action_client.wait_for_server(timeout_sec=2): raise RuntimeError("MoveIt 执行服务不可用")
            self.downstream=self.await_future(self.action_client.send_goal_async(goal.request))
            if not self.downstream.accepted: raise RuntimeError("MoveIt 拒绝轨迹")
            future=self.downstream.get_result_async(); end=time.monotonic()+140
            while not future.done():
                if goal.is_cancel_requested or self.gate.motion_should_stop():
                    self.downstream.cancel_goal_async();self.stopper.publish(String(data="stop"))
                if time.monotonic()>end: raise TimeoutError("执行结果未知，请在 ROS 检查")
                time.sleep(0.1)
            response=future.result();result=response.result
            if goal.is_cancel_requested:goal.canceled();result.error_code.val=-7
            elif result.error_code.val==1 and response.status==4:goal.succeed()
            else:goal.abort()
        except Exception as exc:
            uncertain=isinstance(exc,TimeoutError);self.get_logger().error(str(exc));goal.abort()
            if uncertain:
                self.request_stop()
                with self.guard:self.snapshot["latched_error"]=str(exc)
        finally:
            self.downstream=None
            if not uncertain:self.gate.release("motion")
        return result

def main():
    rclpy.init();node=Coordinator();executor=MultiThreadedExecutor(num_threads=2);executor.add_node(node)
    try:executor.spin()
    finally:node.running=False;executor.shutdown();node.destroy_node();rclpy.shutdown()
if __name__=="__main__":main()
