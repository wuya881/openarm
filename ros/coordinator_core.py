import math
import threading
from collections import deque

def joint_names(arm):
    if arm not in ("left", "right"): raise ValueError("Unknown arm")
    return ["openarm_"+arm+"_joint"+str(i) for i in range(1,8)]+["openarm_"+arm+"_finger_joint1"]

def controller_names(arm):
    joint_names(arm)
    return [arm+"_joint_trajectory_controller",arm+"_gripper_controller"]

def require_mock(hardware):
    expected={"openarm_"+a+"_hardware_interface" for a in ("left","right")}
    if {c["name"] for c in hardware}!=expected or any(c["class_type"]!="mock_components/GenericSystem" for c in hardware):
        raise ValueError("Only the two OpenArm GenericSystem mock components are permitted")

def arm_state(arm,hardware,controllers):
    hw=next((h for h in hardware if h["name"]=="openarm_"+arm+"_hardware_interface"),{})
    states=[hw.get("state")]+[next((c["state"] for c in controllers if c["name"]==n),None) for n in controller_names(arm)]
    if all(s=="active" for s in states): return "on"
    if all(s=="inactive" for s in states): return "off"
    return "fault"

class OperationGate:
    def __init__(self): self.lock=threading.Lock(); self.owner=None; self.pending=None
    def current(self):
        with self.lock: return self.owner
    def motion_should_stop(self):
        with self.lock: return self.pending is not None
    def reserve_power(self,owner,allow_motion=False):
        with self.lock:
            if self.pending is not None: return False
            if self.owner is None: self.owner=owner; return True
            if allow_motion and self.owner=="motion": self.pending=owner; return True
            return False
    def acquire(self,owner):
        with self.lock:
            if self.owner is not None: return False
            self.owner=owner; return True
    def release(self,owner):
        with self.lock:
            if self.owner==owner: self.owner=self.pending; self.pending=None
            elif self.pending==owner: self.pending=None

class JointWindow:
    def __init__(self): self.samples={}; self.lock=threading.Lock(); self.holds={}; self.sequence=0
    def begin_hold(self,arm,baseline):
        with self.lock:
            self.sequence+=1; token=self.sequence
            self.holds[token]={"baseline":dict(baseline),"error":None}; return token
    def check_hold(self,token):
        with self.lock:
            if self.holds[token]["error"]: raise ValueError(self.holds[token]["error"])
    def end_hold(self,token):
        with self.lock: self.holds.pop(token,None)
    def update(self,names,positions,velocities,now):
        with self.lock:
            for i,n in enumerate(names):
                p=positions[i] if i<len(positions) else float("nan")
                v=velocities[i] if i<len(velocities) else None
                history=self.samples.setdefault(n,deque(maxlen=300))
                for hold in self.holds.values():
                    if n in hold["baseline"] and (not math.isfinite(p) or (v is not None and not math.isfinite(v)) or abs(p-hold["baseline"][n])>(0.0001 if "finger" in n else 0.001)):
                        hold["error"]="重新使能期间反馈无效或姿态发生跳变："+n
                if not math.isfinite(p) or (v is not None and not math.isfinite(v)):
                    history.clear(); continue
                history.append((now,p,v))
    def pose(self,arm,now,after=None):
        with self.lock:
            result={}
            for n in joint_names(arm):
                history=self.samples.get(n,[])
                if not history or now-history[-1][0]>0.5 or (after is not None and history[-1][0]<=after): raise ValueError("Fresh feedback missing: "+n)
                result[n]=history[-1][1]
            return result
    def stationary(self,arm,now,window=1.0,*,joint_velocity_tolerance=0.01):
        with self.lock:
            for n in joint_names(arm):
                history=list(self.samples.get(n,[]))
                if not history or now-history[-1][0]>0.5: return False
                start=next((i for i,s in enumerate(history) if s[0]>=now-window-0.15),len(history))
                samples=history[start:]
                if len(samples)<3 or samples[-1][0]-samples[0][0]<window-0.001: return False
                if any(b[0]-a[0]>0.5 for a,b in zip(samples,samples[1:])): return False
                grip="finger" in n
                if max(s[1] for s in samples)-min(s[1] for s in samples)>(0.0001 if grip else 0.001): return False
                if any(s[2] is not None and abs(s[2])>(0.001 if grip else joint_velocity_tolerance) for s in samples): return False
            return True
