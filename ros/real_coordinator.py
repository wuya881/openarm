#!/usr/bin/env python3
"""Selected-arm Web planning/execution through an already running official demo."""
import copy
import hashlib
from contextlib import nullcontext
import json
import math
import os
import threading
import time
import types
import uuid

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient, ActionServer, GoalResponse, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from controller_manager_msgs.srv import ListHardwareComponents, ListControllers, SwitchController, SetHardwareComponentState
from rcl_interfaces.srv import GetParameters
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger
from moveit_msgs.action import ExecuteTrajectory
from control_msgs.action import FollowJointTrajectory
from moveit_msgs.msg import Constraints, JointConstraint
from moveit_msgs.srv import GetMotionPlan, GetStateValidity
from rosidl_runtime_py.convert import message_to_ordereddict

from coordinator_core import JointWindow, OperationGate
from real_core import (ARM_JOINTS, PlanStore, RealModel, arm_state_real, controller_names_real,
                       validate_hardware, validate_trajectory, validate_context, planning_start,
                       validate_gripper_trajectory, validate_command_trajectory, gripper_controller_ready)
from real_power import (PARKED_FILE_DEFAULT, SLOW_SCALING, STATIONARY_VELOCITY, ZERO_TOLERANCE,
                        ZERO_WAIT_S, ParkStore, motion_blocked, other_arm_warning, pose_at_zero,
                        settled_arm, zero_target)
from servo_jog import ServoJog
from vr_servo import DualVRServo
from vr_validity import check_validity_batch

HANDOVER_WAIT_S = 5.0     # D29: how long the escape hatch waits for the motion lock handover


def trajectory_arm(request):
    """D31: read the arm a goal moves from the trajectory's own joint names.

    rclpy hands `goal_callback` the ExecuteTrajectory.Goal itself, not a handle, so the old
    `request.motion_plan_request.group_name` lookup could never see anything and every real goal
    looked arm-less. Only a trajectory whose joint names all belong to one arm names that arm; an
    empty, mixed or unrecognised list returns None so the caller keeps the both-arms rule instead of
    letting an unreadable request slip past the power gate (fail closed).
    """
    trajectory = getattr(getattr(request, 'trajectory', None), 'joint_trajectory', None)
    names = getattr(trajectory, 'joint_names', None)
    if not names: return None
    try: names = list(names)
    except TypeError: return None
    for arm in ('left', 'right'):
        if names == ['openarm_%s_finger_joint1' % arm]: return arm
        prefix = 'openarm_%s_joint' % arm
        if names and all(isinstance(name, str) and name.startswith(prefix) for name in names):
            return arm
    return None


class RealCoordinator(Node):
    def __init__(self, vr_check):
        super().__init__('openarm_web_real_coordinator')
        self.vr_check = vr_check
        self.group = ReentrantCallbackGroup(); self.guard = threading.RLock()
        self.gate = OperationGate(); self.joints = JointWindow(); self.plans = PlanStore()
        self.model = None; self.signature = None; self.downstream = None
        self.stop_requested = False; self.active_goal = None; self.running = True
        self.deadline = threading.local()
        self.parked = ParkStore(self.declare_parameter('parked_file', PARKED_FILE_DEFAULT).value)
        self.live_ops = set()
        self.snapshot = dict(ready=False, mode='real', session=str(uuid.uuid4()), generation=0,
                             arms={}, operation=None, error='正在核实官方实机 demo',
                             features={'trajectory': {'left': True, 'right': True}, 'power': True,
                                       'home': True, 'cartesian_jog': 'servo-twist-v1',
                                       'plan_service': '/openarm_web/plan_kinematic_path'})
        self.publisher = self.create_publisher(String, '/openarm_web/status', 10)
        self.create_subscription(JointState, '/joint_states', self.on_joints, 10, callback_group=self.group)
        self.service_clients = {key: self.create_client(kind, name, callback_group=self.group)
                                for key, kind, name in [
                                    ('hardware', ListHardwareComponents, '/controller_manager/list_hardware_components'),
                                    ('controllers', ListControllers, '/controller_manager/list_controllers'),
                                    ('switch', SwitchController, '/controller_manager/switch_controller'),
                                    ('state', SetHardwareComponentState, '/controller_manager/set_hardware_component_state'),
                                    ('description', GetParameters, '/robot_state_publisher/get_parameters'),
                                    ('plan', GetMotionPlan, '/plan_kinematic_path'),
                                    ('validity', GetStateValidity, '/check_state_validity')]}
        self.action_client = ActionClient(self, ExecuteTrajectory, '/execute_trajectory', callback_group=self.group)
        self.gripper_action_clients = {arm: ActionClient(
            self, FollowJointTrajectory, '/%s_gripper_controller/follow_joint_trajectory' % arm,
            callback_group=self.group) for arm in ('left', 'right')}
        for arm in ('left', 'right'):
            for on in (True, False):
                self.create_service(Trigger, '/openarm_web/' + arm + ('_enable' if on else '_disable'),
                                    lambda request, response, arm=arm, on=on: self.request_power(arm, on, response),
                                    callback_group=self.group)
            # The escape hatch has no web button: it is reachable only from the ROS command line.
            self.create_service(Trigger, '/openarm_web/' + arm + '_force_disable',
                                lambda request, response, arm=arm: self.force_disable(arm, response),
                                callback_group=self.group)
        self.create_service(Trigger, '/openarm_web/get_status', self.get_status, callback_group=self.group)
        self.create_service(GetMotionPlan, '/openarm_web/plan_kinematic_path', self.plan, callback_group=self.group)
        self.server = ActionServer(self, ExecuteTrajectory, '/openarm_web/execute_trajectory',
                                   execute_callback=self.execute, goal_callback=self.accept_goal,
                                   cancel_callback=self.cancel_goal, callback_group=self.group)
        self.jog = ServoJog(self, real=True)
        if os.environ.get('OPENARM_VR_BACKEND') == 'official-position':
            from vr_official import OfficialVRServo
            self.vr = OfficialVRServo(self, self.jog)
        else:
            self.vr = DualVRServo(self, self.jog)
        self.create_timer(.2, self.publish_status, callback_group=self.group)
        threading.Thread(target=self.poll, daemon=True).start()
        threading.Thread(target=self.probe_jog, daemon=True).start()

    def on_joints(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
        age = self.get_clock().now().nanoseconds / 1e9 - stamp
        if not -.1 <= age <= .5 or len(msg.name) != len(msg.position) or len(set(msg.name)) != len(msg.name):
            return
        self.joints.update(msg.name, msg.position, msg.velocity, time.monotonic())

    def pose(self):
        now = time.monotonic()
        return dict(self.joints.pose('left', now), **self.joints.pose('right', now))

    def await_future(self, future, timeout=8):
        end = time.monotonic() + timeout
        while not future.done() and time.monotonic() < end and rclpy.ok(): time.sleep(.01)
        if not future.done(): raise TimeoutError('ROS 响应超时')
        result = future.result()
        if result is None: raise RuntimeError('ROS 返回空响应')
        return result

    def call(self, key, request, timeout=8):
        client = self.service_clients[key]
        if not client.wait_for_service(timeout_sec=1): raise RuntimeError('ROS 服务不可用：' + key)
        future = client.call_async(request)
        if key == 'validity':
            # Several samples share one short trajectory window. Wake on the ROS
            # reply instead of paying a 10 ms polling interval for each sample.
            ready = threading.Event()
            future.add_done_callback(lambda _: ready.set())
            if not future.done():
                ready.wait(timeout)
            if not future.done():
                raise TimeoutError('碰撞查询响应超时')
            result = future.result()
            if result is None:
                raise RuntimeError('碰撞查询返回空响应')
            return result
        return self.await_future(future, timeout)

    def phase(self, op, stage, error=''):
        with self.guard:
            self.snapshot['operation'] = {'id': op['id'], 'arm': op['arm'], 'target': op['target'],
                                          'stage': stage, 'error': error}
        if error:
            # D25 ③: a warning must not race the 0.2 s publish timer -- the next stage write can land
            # microseconds later and replace this text before it was ever published. Routine stage
            # changes (empty error) keep the old cadence, so the sentinel behaviour is unchanged.
            self.publish_status()

    def motion_ready(self, arm=None):
        # D13/D21: with an arm the judgement is per arm -- only that arm's own state counts.
        # Without one it keeps the old both-arms rule, which is the fail-closed answer for a
        # caller that could not work out which arm is moving. Total by construction: a malformed
        # snapshot must refuse the motion, never raise -- accept_goal, plan and the jog stub all
        # call this on the admission path.
        return not motion_blocked(self.snapshot.get('arms'), arm)

    def switch(self, arm, on):
        with self.guard:
            arms = self.snapshot.get('arms'); record = arms.get(arm) if isinstance(arms, dict) else None
            controllers = record.get('controllers') if isinstance(record, dict) else None
        if isinstance(controllers, list):
            records = [c for c in controllers if isinstance(c, dict) and 'name' in c]
            # The gripper controller is optional (real_core); asking ROS to switch a controller this
            # machine never loaded fails the whole call, and power-off would fail with it.
            if (arm + '_joint_trajectory_controller') not in [c['name'] for c in records]:
                raise RuntimeError('缺少轨迹控制器')
            names = controller_names_real(arm, records)
        else:
            # Nothing published yet (this node never read state): keep the historical two-name request.
            names = [arm + '_joint_trajectory_controller', arm + '_gripper_controller']
        req = SwitchController.Request()
        req.activate_controllers = names if on else []; req.deactivate_controllers = [] if on else names
        req.strictness = 2; req.timeout.sec = 5
        if not self.call('switch', req, 5).ok: raise RuntimeError('控制器切换被 ROS 拒绝')

    def set_hardware(self, arm, on):
        req = SetHardwareComponentState.Request()
        req.name = 'openarm_' + arm + '_hardware_interface'; req.target_state.id = 3 if on else 2
        response = self.call('state', req, 5)
        if not response.ok or response.state.id != req.target_state.id:
            raise RuntimeError('实机硬件组件状态切换未完成')

    def read_state(self):
        if self.count_publishers('/openarm_web/status') != 1:
            raise ValueError('发现另一套网页协调服务，请先停止旧服务')
        hw = self.call('hardware', ListHardwareComponents.Request()).component
        hardware = [dict(name=h.name, class_type=h.class_type, state=h.state.label) for h in hw]
        validate_hardware(hardware)
        entries = self.call('controllers', ListControllers.Request()).controller
        def claimed(entry):
            value = getattr(entry, 'claimed_interfaces', None)
            return () if value is None else tuple(value)
        controllers = [dict(name=c.name, state=c.state, type=getattr(c, 'type', ''), claimed_interfaces=claimed(c)) for c in entries]
        for arm in ('left', 'right'):
            matches = [c for c in controllers if c['name'] == arm + '_joint_trajectory_controller']
            if len(matches) != 1:
                raise ValueError('轨迹控制器缺失：' + arm)
            expected = {'openarm_%s_joint%d/position' % (arm, i) for i in range(1, 8)}
            # Only an active controller must hold the seven position interfaces: deactivating one
            # releases them, and a powered-off arm is exactly that shape. Demanding the configured
            # set from the current set would lock the power-on path out for good.
            if matches[0]['state'] == 'active' and set(matches[0]['claimed_interfaces']) != expected:
                raise ValueError('轨迹控制器接口不匹配：' + arm)
        req = GetParameters.Request(); req.names = ['robot_description']
        xml = self.call('description', req).values[0].string_value
        signature = (xml, tuple(sorted((c.name, c.state, getattr(c, 'type', ''), tuple(sorted(c.claimed_interfaces))) for c in entries)))
        pose = self.pose()
        with self.guard:
            if signature != self.signature:
                self.model = RealModel(xml); self.signature = signature
                self.snapshot['model_hash'] = hashlib.sha256(xml.encode('utf8')).hexdigest()
                self.snapshot['generation'] += 1; self.plans.clear()
            arms = {}
            for arm in ('left', 'right'):
                owned = [c for c in controllers
                         if c['name'] in (arm + '_joint_trajectory_controller', arm + '_gripper_controller')]
                component = next((h for h in hardware if h['name'] == 'openarm_' + arm + '_hardware_interface'), None)
                record = self.parked.read(arm)
                arms[arm] = {'state': arm_state_real(arm, hardware, owned),
                             'hardware': None if component is None else component['state'],
                             'controllers': owned, 'parked': record, 'at_zero': pose_at_zero(arm, pose)}
            self.snapshot.update(ready=not bool(self.snapshot.get('latched_error')), error='',
                                 checked_at=time.monotonic(), arms=arms)
            self.snapshot['gravity_active'] = any(c.name == 'openarm_gravity' and c.state == 'active' for c in entries)
            self.snapshot.setdefault('features', {})['gripper'] = {a: gripper_controller_ready(a, arms[a]) for a in ARM_JOINTS}
            return pose, self.model

    def poll(self):
        while self.running and rclpy.ok():
            try: self.read_state()
            except Exception as exc:
                with self.guard: self.snapshot.update(ready=False, error=str(exc))
                self.plans.clear()
            time.sleep(.5)

    def probe_jog(self):
        while self.running and rclpy.ok():
            if self.gate.current() is None: self.jog.probe()
            time.sleep(.5)

    def status(self):
        with self.guard:
            data = copy.deepcopy(self.snapshot)
            data['jog'] = self.jog.status()
            vr = getattr(self, 'vr', None)
            if isinstance(vr, DualVRServo): data['vr'] = vr.status()
            data['owner'] = self.gate.current(); data['busy'] = data['owner'] is not None
            # A motion fault does not invalidate a later successful, fresh ROS observation.
            # Expose it for display only; ready and the fault latch still gate every command.
            data['state_fresh'] = bool(data.get('checked_at') and not data.get('error')
                                       and time.monotonic() - data['checked_at'] < 2.5)
            data['ready'] = bool(data['ready'] and data['state_fresh'])
            return json.dumps(data, ensure_ascii=False)

    def get_status(self, request, response):
        response.success = True; response.message = self.status(); return response

    def publish_status(self): self.publisher.publish(String(data=self.status()))

    def plan(self, request, response):
        if not self.gate.acquire('planning'):
            response.motion_plan_response.error_code.val = -1; return response
        try:
            self.plans.clear()
            group = getattr(request.motion_plan_request, 'group_name', None)
            groups = {'%s_%s' % (a, kind): a for a in ARM_JOINTS for kind in ('arm', 'gripper')}
            arm = groups.get(group) if isinstance(group, str) else None
            # D13: with a known group only the arm being planned counts. An unreadable or unknown
            # group keeps the both-arms rule -- fail closed, never "no arm is off, go ahead".
            reason = motion_blocked(self.snapshot.get('arms'), arm)
            if reason: raise ValueError(reason)
            pose, model = self.read_state()
            if self.snapshot.get('latched_error'): raise ValueError('请先核实锁存故障')
            req = copy.deepcopy(request); motion = req.motion_plan_request
            if motion.group_name not in groups: raise ValueError('请选择单臂或单夹爪规划组')
            arm = groups[motion.group_name]; gripper = motion.group_name.endswith('_gripper')
            if gripper and not gripper_controller_ready(arm, self.snapshot['arms'].get(arm)):
                raise ValueError('夹爪控制器未激活或position接口不匹配')
            for name in ('max_velocity_scaling_factor', 'max_acceleration_scaling_factor'):
                value = getattr(motion, name)
                if not math.isfinite(value) or not 0 < value <= .1:
                    raise ValueError('当前实机规划速度和加速度范围为 0～10%')
            start = planning_start(pose, model.limits, arm)
            if gripper:
                name = 'openarm_%s_finger_joint1' % arm
                value = start.get(name); limit = model.limits.get(name)
                if value is None or limit is None or not math.isfinite(value) or not limit[0] <= value <= limit[1]:
                    raise ValueError('夹爪实际反馈缺失或越界，请核实ROS')
            motion.start_state.joint_state.name = list(start)
            motion.start_state.joint_state.position = list(start.values())
            motion.start_state.joint_state.velocity = []; motion.start_state.joint_state.effort = []
            motion.start_state.is_diff = True
            response = self.call('plan', req, 20)
            if response.motion_plan_response.error_code.val == 1:
                data = message_to_ordereddict(response.motion_plan_response.trajectory)
                validator = validate_gripper_trajectory if gripper else validate_trajectory
                validator(data, model.limits, self.pose(), arm=arm)
                self.plans.save(data, time.monotonic())
        except Exception as exc:
            self.get_logger().error(str(exc)); response.motion_plan_response.error_code.val = -1
        finally:
            self.gate.release('planning'); self.publish_status()
        return response

    def accept_goal(self, request):
        with self.guard:
            if not self.snapshot['ready'] or self.snapshot.get('latched_error') or time.monotonic() - self.snapshot.get('checked_at', 0) > 2.5:
                return GoalResponse.REJECT
            # D13/D31: judge the arm the goal actually moves. rclpy hands `goal_callback` the
            # ExecuteTrajectory.Goal itself, so the arm comes from the trajectory's own joint names
            # (the old `request.motion_plan_request.group_name` lookup could never see a real goal).
            # A goal whose trajectory cannot name one arm must fail closed: `None` keeps the
            # both-arms rule instead of letting an unreadable request slip past the power gate.
            arm = trajectory_arm(request)
            if not self.motion_ready(arm): return GoalResponse.REJECT
            names = getattr(getattr(getattr(request, 'trajectory', None), 'joint_trajectory', None), 'joint_names', [])
            if arm and list(names) == ['openarm_%s_finger_joint1' % arm] and not gripper_controller_ready(arm, self.snapshot['arms'].get(arm)):
                return GoalResponse.REJECT
            if not self.gate.acquire('motion'): return GoalResponse.REJECT
            self.stop_requested = False
            self.active_goal = str(uuid.uuid4())
            return GoalResponse.ACCEPT

    def request_stop(self):
        with self.guard:
            self.stop_requested = True
            if self.downstream is not None: self.downstream.cancel_goal_async()
            if getattr(self, 'jog', None) is not None: self.jog.stop('停止运动请求')
            vr = getattr(self, 'vr', None)
            if isinstance(vr, DualVRServo): vr.stop('停止运动请求')

    def request_power(self, arm, on, res):
        op = {'id': str(uuid.uuid4()), 'arm': arm, 'target': 'on' if on else 'off'}
        with self.guard:
            ready = (self.snapshot['ready'] and not self.snapshot.get('latched_error')
                     and time.monotonic() - self.snapshot.get('checked_at', 0) < 2.5)
            if not ready:
                res.success = False; res.message = '控制端未就绪或存在锁存故障，请核实 ROS'; return res
            if not self.gate.reserve_power(op['id'], allow_motion=not on):
                res.success = False; res.message = '正在切换或等待停止，拒绝重复请求'; return res
            # I2: the instant this operation owns the switch lock it must be visible as live, otherwise
            # an escape hatch landing in the window before the thread below registers itself would
            # mistake a live lock for an orphan and drive the same arm through switch/set_hardware
            # twice. The registration in the thread body stays (it is idempotent).
            self.live_ops.add(op['id'])
            try:
                self.snapshot['generation'] += 1; self.phase(op, 'accepted')
                self.get_logger().info('POWER_REQUEST service=/openarm_web/%s_%s id=%s target=%s' % (
                    arm, 'enable' if on else 'disable', op['id'], op['target']))
                threading.Thread(target=self.power, args=(op, on), daemon=True).start()
            except Exception:
                # A registration without a thread is worse than the window: the hatch would refuse
                # itself forever, so hand the lock back and leave no trace.
                with self.guard: self.live_ops.discard(op['id'])
                self.gate.release(op['id'])
                raise
        res.success = True; res.message = json.dumps(op); return res

    def force_disable(self, arm, res):
        # Escape hatch: cut this arm's power without planning, homing or recording a pose. Admission
        # judges one thing only -- that this node has read ROS state at least once. "ready" and its
        # freshness window belong to planning, and a latched error keeps "ready" false for good,
        # which is exactly the case the hatch exists for.
        op = {'id': str(uuid.uuid4()), 'arm': arm, 'target': 'off'}
        with self.guard:
            if not self.snapshot.get('checked_at'):
                res.success = False; res.message = '尚未与 ROS 建立联系，无法切换'; return res
            if not self.gate.reserve_power(op['id'], allow_motion=True):
                owner = self.gate.current()
                # Take over a lock left behind by a dead operation, never one a live operation holds.
                if owner is None or owner in self.live_ops:
                    res.success = False; res.message = '另一个切换操作正在进行，请稍后重试'; return res
                self.gate.release(owner)
                if not self.gate.reserve_power(op['id'], allow_motion=True):
                    res.success = False; res.message = '另一个切换操作正在进行，请稍后重试'; return res
            # I2 (escape hatch): the instant this operation owns the switch lock it must be visible as
            # live, otherwise a second hatch landing in the window before the thread below registers
            # itself would mistake a live lock for an orphan: it would release it, reserve again and
            # then drive the same arm through switch/set_hardware twice, concurrently.
            self.live_ops.add(op['id'])
            try:
                self.phase(op, 'accepted')
                threading.Thread(target=self.disable_hardware_only, args=(op,), daemon=True).start()
            except Exception:
                # A registration without a thread is worse than the window: the hatch would refuse
                # itself forever, so hand the lock back and leave no trace.
                with self.guard: self.live_ops.discard(op['id'])
                self.gate.release(op['id'])
                raise
        res.success = True; res.message = json.dumps(op); return res

    def disable_hardware_only(self, op):
        arm = op['arm']
        self.deadline.end = time.monotonic() + 30
        # Registered by force_disable before this thread starts, which is what closes the window a
        # second hatch could slip through; the discard in the finally below is still this thread's job.
        try:
            # P24.2/D29: cut this arm's power only once the motion side has stopped. `reserve_power`
            # admits the hatch as `pending` while a motion op still owns the switch lock, so waiting
            # for `gate.current() == op['id']` is what turns "stop before de-energizing" into a real
            # step instead of a decorative one. The wait is bounded: an arm whose motion cannot be
            # confirmed stopped must still be cut.
            self.request_stop()
            end = min(time.monotonic() + HANDOVER_WAIT_S, self.deadline.end)
            while self.gate.current() != op['id'] and time.monotonic() < end: time.sleep(.05)
            if self.gate.current() == op['id']:
                self.phase(op, 'stopping'); self.phase(op, 'deactivating_controllers')
            else:
                # One write per stage: this text has to be the last thing said about the stage, or
                # the page would replace it with an empty description (the C1 lesson).
                self.phase(op, 'deactivating_controllers', '未能确认运动停止，直接断电')
            self.switch(arm, False)
            try: self.wait_still_real(arm, op, 'deactivating_controllers', self.deadline.end)
            except TimeoutError: pass     # a stop we could not confirm must not keep the arm powered
            self.phase(op, 'deactivating_hardware'); self.set_hardware(arm, False)
            # Read the latch text before clearing it: this is the only path that clears a latch, so
            # the operation log has to say which fault it just cleared (P24.3/D30).
            cleared = self.snapshot.get('latched_error')
            with self.guard: self.snapshot.update(latched_error=None, ready=False)
            if cleared: self.phase(op, 'done', '已清除故障锁存：' + cleared)
            else: self.phase(op, 'done')
        except Exception as exc:
            self.phase(op, 'fault', str(exc)); self.latch(str(exc))
        finally:
            del self.deadline.end
            with self.guard: self.live_ops.discard(op['id'])
            # D12 does not apply here: the hatch must let go of the switch lock in every outcome.
            self.gate.release(op['id'])

    def power(self, op, on):
        uncertain = False; arm = op['arm']
        self.deadline.end = time.monotonic() + 30
        with self.guard: self.live_ops.add(op['id'])
        try:
            if on:
                self.read_state()
                # D20/A3: a powered-off arm's trajectory controller is inactive with an empty
                # claimed_interfaces set, so reading this arm's own state is exactly what the
                # relaxed interface rule exists for.
                with self.guard:
                    self.stop_requested = False     # 抢占已完成：停止标志只用于打断上一轮运动，本分支自己的停止请求会重新置位
                if self.snapshot['arms'][arm]['state'] == 'on':
                    self.phase(op, 'done'); return
                warning = other_arm_warning(self.snapshot.get('arms'), arm)
                # D25 ②（D32 调整）：官方驱动一通电就开始回零，所以断电臂的碰撞检查警示必须挂在
                # 第一次运动这一次写上。一个 (op.id, stage) 只写一次：空 error 的第二写会覆盖它。
                if warning:
                    self.phase(op, 'activating_hardware', warning)
                else:
                    self.phase(op, 'activating_hardware')
                self.set_hardware(arm, True)
                # The official driver's on_activate enables the motors and returns to zero in one
                # step: the arm starts moving the moment it is powered. Wait for that homing to
                # settle BEFORE the trajectory controller takes over, or it would claim an arm that
                # is still moving.
                self.phase(op, 'waiting_home')
                deviation = ''
                try:
                    self.wait_at(arm, zero_target(arm), ZERO_TOLERANCE, op, 'waiting_home',
                                 self.deadline.end, ZERO_WAIT_S)
                except TimeoutError:
                    # D26: the official driver homes by position control, so a gravity-loaded joint
                    # can settle a few degrees off zero instead of exactly on it. Latching that as
                    # "result unknown" is what left the page unable to power on at all, so when the
                    # arm is provably standing still and within 0.3 rad (~17 degrees) the flow goes
                    # on -- loudly, with the measured deviation. Still moving, or standing further
                    # away than that, keeps the old verdict (D12 keeps the switch lock).
                    try:
                        pose = self.joints.pose(arm, time.monotonic())
                    except ValueError:
                        raise       # unreadable feedback is not "close enough"
                    if not self.joints.stationary(arm, time.monotonic(),
                                                  joint_velocity_tolerance=STATIONARY_VELOCITY):
                        raise
                    offset = max(abs(pose[name] - 0.0) for name in ARM_JOINTS[arm])
                    if offset > ZERO_TOLERANCE * 6: raise
                    deviation = ('驱动未在 8 秒内把该臂送到零位，最大偏差 %+.3f rad；已按静止状态继续'
                                 % offset)
                # One write per (op.id, stage): 'waiting_home' was published just above and the page
                # logs one line per stage change, so a second write on that key would replace this
                # text before it is ever read. The deviation therefore rides on the NEXT stage.
                self.phase(op, 'activating_controllers', deviation); self.switch(arm, True)
                self.phase(op, 'verifying_ready')
                self.wait_still_real(arm, op, 'verifying_ready', self.deadline.end)
                # 与下电分支的最终核验同构：done 之前必须有一次新的 ROS 读回，并读到该臂已激活。
                # 没有这次核验，'done' 就只是「我们发过命令」，不是「该臂真的带电」。
                self.read_state()
                if self.snapshot['arms'][arm]['state'] != 'on':
                    raise RuntimeError('最终状态核验失败：上电后未读到该臂已激活')
                self.phase(op, 'done')
            else:
                self.read_state()
                if self.snapshot['arms'][arm]['state'] == 'off':
                    self.phase(op, 'done'); return
                self.phase(op, 'stopping'); self.request_stop()
                while self.gate.current() != op['id']:
                    if time.monotonic() >= self.deadline.end:
                        raise TimeoutError('运动停止结果未知，保留切换锁')
                    self.request_stop(); time.sleep(.1)
                # Preemption is over. The flag exists to interrupt a motion already running, and
                # check_path refuses every trajectory point while it is set: without this reset the
                # homing plan below could never be executed.
                with self.guard: self.stop_requested = False
                self.phase(op, 'waiting_stationary')
                self.wait_still_real(arm, op, 'waiting_stationary', self.deadline.end)
                self.phase(op, 'recording')
                before = self.joints.pose(arm, time.monotonic())
                self.parked.write(arm, {n: before[n] for n in ARM_JOINTS[arm]}, time.monotonic())
                warning = other_arm_warning(self.snapshot.get('arms'), arm)
                if warning:
                    # D25 ②: no more skipping -- homing runs anyway. The other arm being dead only
                    # means the collision check for this homing motion judges a frozen pose of that
                    # arm, so say it out loud and keep going. One phase write per stage: a second
                    # 'homing' entry would publish the same stage with an empty error, and the page
                    # logs one line per stage change, so the warning would never reach the operator.
                    self.phase(op, 'homing', warning)
                else:
                    self.phase(op, 'homing')
                prepared = self.plan_to(arm, zero_target(arm))
                self.budget_motion(prepared)
                self.run_plan(prepared, self.deadline.end)
                self.phase(op, 'verifying_home')
                self.wait_at(arm, zero_target(arm), ZERO_TOLERANCE, op, 'verifying_home',
                             self.deadline.end, ZERO_WAIT_S)
                self.phase(op, 'deactivating_controllers'); self.switch(arm, False)
                self.phase(op, 'verifying_off')
                self.wait_still_real(arm, op, 'verifying_off', self.deadline.end)
                self.phase(op, 'deactivating_hardware'); self.set_hardware(arm, False)
                self.read_state()
                if self.snapshot['arms'][arm]['state'] != 'off': raise RuntimeError('最终状态核验失败')
                self.phase(op, 'done')
        except Exception as exc:
            uncertain = isinstance(exc, TimeoutError)
            self.phase(op, 'fault', str(exc)); self.latch(str(exc)); self.request_stop()
        finally:
            del self.deadline.end
            with self.guard: self.live_ops.discard(op['id'])
            # D12: only an unknown result (a timeout) keeps the switch lock for the operator to clear.
            if not uncertain: self.gate.release(op['id'])

    def budget_motion(self, prepared):
        # D23: a trajectory's own duration is only known after planning, while run_plan caps its
        # polling at now + duration + 15. The 30 s switch budget is a floor, not a ceiling: without
        # this a slow homing is cut short and latched as an unknown result.
        self.deadline.end = max(self.deadline.end, time.monotonic() + prepared[4] + 15)

    def plan_to(self, arm, target, timeout=20):
        # Homing never goes through the plan service handler: no PlanStore entry is written or
        # consumed, and the trajectory is checked here instead. Any failure propagates to power,
        # which is the single place that decides to latch.
        measured = self.pose(); model = self.model
        start = planning_start(measured, model.limits, arm)
        req = GetMotionPlan.Request(); motion = req.motion_plan_request
        motion.group_name = arm + '_arm'
        motion.start_state.joint_state.name = list(start)
        motion.start_state.joint_state.position = list(start.values())
        motion.start_state.joint_state.velocity = []; motion.start_state.joint_state.effort = []
        motion.start_state.is_diff = True
        goals = Constraints()
        for name in ARM_JOINTS[arm]:
            joint = JointConstraint()
            joint.joint_name = name; joint.position = float(target[name])
            joint.tolerance_above = joint.tolerance_below = 1e-4; joint.weight = 1.
            goals.joint_constraints.append(joint)
        motion.goal_constraints = [goals]
        motion.max_velocity_scaling_factor = motion.max_acceleration_scaling_factor = SLOW_SCALING
        response = self.call('plan', req, timeout)
        if response.motion_plan_response.error_code.val != 1: raise RuntimeError('规划被 MoveIt 拒绝')
        message = response.motion_plan_response.trajectory
        data = message_to_ordereddict(message)
        pose = self.pose()
        duration = validate_trajectory(data, model.limits, pose, arm=arm)
        if not self.check_path(message, pose, types.SimpleNamespace(is_cancel_requested=False)):
            raise RuntimeError('轨迹复核被停止请求中断')
        return message, data, pose, model, duration

    def run_plan(self, prepared, deadline):
        message, data, checked_pose, model, duration = prepared
        if not self.action_client.wait_for_server(timeout_sec=2): raise RuntimeError('MoveIt 执行接口不可用')
        self.read_state()
        with self.guard:
            if (not self.snapshot['ready'] or self.snapshot.get('latched_error')
                    or time.monotonic() - self.snapshot.get('checked_at', 0) >= 2.5):
                raise ValueError('发送前实机状态失效，请核实 ROS')
            if self.model is not model: raise ValueError('模型或控制器已变化，请重新规划')
            pose = self.pose()
            validate_context(checked_pose, pose, message.joint_trajectory.joint_names)
            validate_trajectory(data, model.limits, pose)
            if self.stop_requested: raise RuntimeError('已请求停止，放弃轨迹')
            request = ExecuteTrajectory.Goal(); request.trajectory = message
            # P24.1: the same guards a manual execute() gets. The handle has to become `downstream`
            # or `request_stop()` has nothing to cancel while this internal trajectory runs.
            identity = self.active_goal
            pending = self.action_client.send_goal_async(request)
        pending.add_done_callback(lambda future: self.attach_goal(future, identity))
        handle = self.await_future(pending)
        self.attach_goal(pending, identity)
        if not handle.accepted: raise RuntimeError('MoveIt 拒绝轨迹')
        try:
            future = handle.get_result_async(); end = min(deadline, time.monotonic() + duration + 15)
            while not future.done():
                if self.stop_requested:
                    handle.cancel_goal_async()
                    raise TimeoutError('轨迹被停止请求取消，结果未知')
                # P24.1: every outcome of this loop still cancels the goal first, so an internal
                # trajectory cannot keep moving an arm after the caller has been told otherwise.
                with self.guard:
                    ready = self.snapshot['ready'] and time.monotonic() - self.snapshot.get('checked_at', 0) < 2.5
                if not ready:
                    handle.cancel_goal_async()
                    raise TimeoutError('执行期间实机状态失效，请核实 ROS')
                try: self.pose()
                except ValueError:
                    handle.cancel_goal_async()
                    raise TimeoutError('执行期间关节反馈过期，请核实 ROS')
                if time.monotonic() > end:
                    handle.cancel_goal_async()
                    raise TimeoutError('轨迹执行结果未知，请在 ROS 核实')
                time.sleep(.05)
            response = future.result()
            if response.status == 4 and response.result.error_code.val == 1: return
            if response.status == 5: raise RuntimeError('轨迹被取消')
            raise RuntimeError('MoveIt 执行失败：' + str(response.result.error_code.val))
        finally:
            with self.guard:
                if self.downstream is handle: self.downstream = None

    def wait_still_real(self, arm, op, stage, deadline):
        # stage is carried for the caller's bookkeeping only: this helper never reports a phase, so
        # the status stream shows one entry per step instead of two.
        start = time.monotonic(); end = min(start + 10, deadline)
        while time.monotonic() < end:
            if time.monotonic() - start >= 1 and self.joints.stationary(
                    arm, time.monotonic(), joint_velocity_tolerance=STATIONARY_VELOCITY):
                return
            time.sleep(.05)
        raise TimeoutError('未取得连续静止且新鲜的关节反馈，结果待核实')

    def wait_at(self, arm, target, tolerance, op, stage, deadline, timeout):
        end = min(time.monotonic() + timeout, deadline)
        diagnostic = '未取得到位反馈'
        while time.monotonic() < end:
            try: pose = self.joints.pose(arm, time.monotonic())
            except ValueError as exc:
                diagnostic = '反馈不可用：' + str(exc)
                time.sleep(.05); continue
            # Only the seven arm joints count: the official driver parks the gripper at 0.044.
            # The stillness half must NOT be JointWindow.stationary: it judges the gripper too, at
            # 0.0001 rad / 0.001 rad/s (25x tighter than the arm's own tolerance), so an arm that has
            # arrived still reads "not settled" while the gripper keeps drifting -- on the real
            # machine a *successful* arrival then timed out after 8 s and latched.
            # settled_arm (real_power, rclpy-free and unit-tested) is the same judgement over the
            # seven arm joints only; the pre-power-off stillness check keeps JointWindow.stationary.
            worst = max(ARM_JOINTS[arm], key=lambda name: abs(pose[name] - target[name]))
            error = abs(pose[worst] - target[worst])
            diagnostic = ('最大偏差 %s：实际=%.5f，目标=%.5f，偏差=%.5f rad，容差=%.5f rad'
                          % (worst, pose[worst], target[worst], error, tolerance))
            if error <= tolerance:
                # Callback updates must not mutate a deque while it is being copied.
                with getattr(self.joints, 'lock', None) or nullcontext():
                    histories = {name: list(rows) for name, rows in
                                 getattr(self.joints, 'samples', {}).items() if name in ARM_JOINTS[arm]}
                if settled_arm(arm, histories, time.monotonic()):
                    return
                diagnostic += '；位置已在容差内，但七关节连续1秒静止反馈未通过'
            time.sleep(.05)
        raise TimeoutError('超时未确认到达' + stage + '目标位置；' + diagnostic)

    def cancel_goal(self, goal):
        self.request_stop(); return CancelResponse.ACCEPT

    def attach_goal(self, future, identity):
        try:
            handle = future.result()
            with self.guard:
                if identity != self.active_goal:
                    if handle.accepted: handle.cancel_goal_async()
                    return
                self.downstream = handle if handle.accepted else None
                if self.stop_requested and self.downstream is not None: handle.cancel_goal_async()
        except Exception as exc:
            with self.guard:
                if identity == self.active_goal: self.latch(str(exc))

    def latch(self, error):
        # D27: a latch greys out both power buttons (canPower requires no latched_error), so the
        # message itself has to carry the way out -- the command-line escape hatch, or restarting
        # the bridge. One change here covers every latch path.
        with self.guard: self.snapshot.update(
            ready=False,
            latched_error=str(error) + '；核实机械臂后可用命令行 force_disable 断电，或重启 ~/openarm-web-ros/start-real.sh')
        self.plans.clear()

    def check_path(self, trajectory, pose, goal):
        end = time.monotonic() + 20
        names = trajectory.joint_trajectory.joint_names
        for point in trajectory.joint_trajectory.points:
            if goal.is_cancel_requested or self.stop_requested: return False
            if time.monotonic() > end: raise TimeoutError('碰撞复核超时，请重新规划')
            state = dict(pose); state.update(zip(names, point.positions))
            req = GetStateValidity.Request()
            req.robot_state.joint_state.name = list(state)
            req.robot_state.joint_state.position = list(state.values()); req.robot_state.is_diff = True
            if not self.call('validity', req, min(2, max(.01, end - time.monotonic()))).valid:
                raise ValueError('当前规划场景中路径有碰撞，请重新规划')
        return True

    def confirm_gripper_arrival(self, arm, target, generation, goal, deadline):
        end = min(time.monotonic() + 2., deadline)
        name = 'openarm_%s_finger_joint1' % arm
        diagnostic = '等待新鲜夹爪反馈：' + name
        while time.monotonic() < end:
            if goal.is_cancel_requested or self.stop_requested:
                self.request_stop(); return False
            with self.guard:
                if (not self.snapshot['ready'] or self.snapshot.get('latched_error') or
                        time.monotonic() - self.snapshot.get('checked_at', 0) >= 2.5 or
                        generation != self.snapshot['generation']):
                    raise ValueError('夹爪到位核验期间控制状态已变化，请核实ROS')
            try:
                value = self.pose().get(name)
                if value is None or not math.isfinite(value): raise ValueError('缺少有效夹爪位置：' + name)
                error = abs(value - target)
                diagnostic = ('%s 目标=%.3f mm，实际=%.3f mm，偏差=%.3f mm' %
                              (name, target * 1000, value * 1000, error * 1000))
                if error <= .001: return True
            except ValueError as exc:
                diagnostic = '反馈不可用：' + str(exc)
            time.sleep(.05)
        raise ValueError('夹爪未到位：' + diagnostic + '；控制器返回成功但未确认实际到位，未自动重试')

    def execute(self, goal):
        result = ExecuteTrajectory.Result(); result.error_code.val = -1
        sent = False; terminal = False
        try:
            pose, model = self.read_state()
            generation = self.snapshot['generation']
            data = message_to_ordereddict(goal.request.trajectory)
            duration = validate_command_trajectory(data, model.limits, pose)
            arm = trajectory_arm(goal.request)
            gripper = data['joint_trajectory']['joint_names'] == ['openarm_%s_finger_joint1' % arm]
            if gripper and not gripper_controller_ready(arm, self.snapshot['arms'].get(arm)):
                raise ValueError('夹爪控制器状态已变化')
            direct_gripper = gripper and any(
                c.get('name') == arm + '_gripper_controller' and c.get('type') == 'joint_trajectory_controller/JointTrajectoryController'
                for c in self.snapshot['arms'][arm]['controllers'])
            client = self.gripper_action_clients[arm] if direct_gripper else self.action_client
            self.plans.consume(data, time.monotonic())
            if not self.check_path(goal.request.trajectory, pose, goal):
                goal.canceled(); result.error_code.val = -7; return result
            checked_pose = pose
            if not client.wait_for_server(timeout_sec=2): raise RuntimeError('夹爪轨迹执行接口不可用' if direct_gripper else 'MoveIt 执行接口不可用')
            pose, model = self.read_state()
            downstream_request = FollowJointTrajectory.Goal() if direct_gripper else ExecuteTrajectory.Goal()
            downstream_request.trajectory = goal.request.trajectory.joint_trajectory if direct_gripper else goal.request.trajectory
            with self.guard:
                if goal.is_cancel_requested or self.stop_requested:
                    goal.canceled(); result.error_code.val = -7; return result
                if not self.snapshot['ready'] or self.snapshot.get('latched_error') or time.monotonic() - self.snapshot.get('checked_at', 0) >= 2.5:
                    raise ValueError('发送前实机状态失效，请核实 ROS')
                if generation != self.snapshot['generation']: raise ValueError('模型或控制器已变化，请重新规划')
                pose = self.pose()
                validate_context(checked_pose, pose, goal.request.trajectory.joint_trajectory.joint_names)
                validate_command_trajectory(data, model.limits, pose)
                sent = True
                identity = self.active_goal
                pending = client.send_goal_async(downstream_request)
            pending.add_done_callback(lambda future: self.attach_goal(future, identity))
            handle = self.await_future(pending)
            self.attach_goal(pending, identity)
            if not handle.accepted:
                terminal = True; raise ValueError('夹爪控制器拒绝轨迹' if direct_gripper else 'MoveIt 拒绝轨迹')
            future = handle.get_result_async(); deadline = time.monotonic() + duration + 15
            while not future.done():
                if goal.is_cancel_requested or self.stop_requested: self.request_stop()
                with self.guard:
                    ready = self.snapshot['ready'] and time.monotonic() - self.snapshot.get('checked_at', 0) < 2.5
                if not ready:
                    self.request_stop(); self.latch('执行期间实机状态失效，请核实 ROS')
                try: self.pose()
                except ValueError:
                    self.request_stop(); self.latch('执行期间关节反馈过期，请核实 ROS')
                if time.monotonic() > deadline: raise TimeoutError('执行结果未知，请在 ROS 核实后重启网页服务')
                time.sleep(.05)
            response = future.result(); terminal = True
            if direct_gripper:
                # FollowJointTrajectory success is 0; MoveIt success is 1.
                # Do not expose the controller's incompatible result message.
                result.error_code.val = 1 if response.status == 4 and response.result.error_code == 0 and not self.stop_requested else -4
                if response.status != 4 or result.error_code.val != 1:
                    self.get_logger().error('GRIPPER_EXECUTION arm=%s status=%s code=%s detail=%s' % (
                        arm, response.status, response.result.error_code, response.result.error_string))
            else: result = response.result
            if gripper and response.status == 4 and result.error_code.val == 1:
                # A lifecycle-active controller can finish its reference while
                # the motor remains still. Check feedback before reporting success.
                result.error_code.val = -4
                arrived = self.confirm_gripper_arrival(arm, data['joint_trajectory']['points'][-1]['positions'][0], generation, goal, deadline)
                result.error_code.val = 1 if arrived else -7
            with self.guard:
                # Polling and cancellation may change state during the final
                # feedback read. Commit the outcome under the same state lock.
                if gripper and response.status == 4 and result.error_code.val == 1:
                    if goal.is_cancel_requested or self.stop_requested:
                        result.error_code.val = -7
                    elif (not self.snapshot['ready'] or self.snapshot.get('latched_error') or
                          time.monotonic() - self.snapshot.get('checked_at', 0) >= 2.5 or
                          generation != self.snapshot['generation']):
                        result.error_code.val = -4
                        self.get_logger().error('夹爪到位确认后控制状态已变化，拒绝报告成功')
                if response.status == 4 and result.error_code.val == 1 and not self.stop_requested:
                    goal.succeed()
                elif response.status == 5 or result.error_code.val == -7:
                    goal.canceled(); result.error_code.val = -7
                else: goal.abort()
        except Exception as exc:
            self.get_logger().error(str(exc))
            if sent and not terminal:
                self.request_stop(); self.latch(str(exc))
            goal.abort()
        finally:
            if not sent or terminal:
                with self.guard: self.downstream = None; self.active_goal = None
                self.gate.release('motion')
            self.publish_status()
        return result


def main():
    from rclpy.executors import SingleThreadedExecutor
    rclpy.init()
    collision_node = Node('openarm_web_vr_collision')
    collision_executor = SingleThreadedExecutor()
    collision_executor.add_node(collision_node)
    try:
        client = collision_node.create_client(GetStateValidity, '/check_state_validity')
        def vr_check(requests):
            # Only the VR worker spins this executor. Its replies do not queue
            # behind joint-state, hand tracking or controller callbacks.
            check_validity_batch(client, requests, collision_executor)
        node = RealCoordinator(vr_check)
        executor = MultiThreadedExecutor(num_threads=4)
        executor.add_node(node)
        print('VR_COLLISION_EXECUTOR=dedicated', flush=True)
        try:
            executor.spin()
        except KeyboardInterrupt:
            pass
        finally:
            node.running = False
            node.request_stop()
            executor.shutdown()
            with node.vr.worker_lock:
                node.destroy_node()
    finally:
        collision_executor.shutdown()
        collision_node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()


if __name__ == '__main__': main()
