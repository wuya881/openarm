"""Exercise the real adapter against ROS transport doubles, without hardware."""
import contextlib
import json
import sys
import time
import types
import unittest
import threading
from concurrent.futures import Future
from unittest.mock import Mock, patch
import test_coordinator_workflow  # Supplies the existing ROS message stubs.
sys.modules['std_msgs.msg'].Float64MultiArray = type('Float64MultiArray', (), {})

sys.modules.setdefault('control_msgs', types.ModuleType('control_msgs'))
sys.modules.setdefault('control_msgs.action', types.ModuleType('control_msgs.action'))
sys.modules['control_msgs.action'].FollowJointTrajectory = type('FollowJointTrajectory', (), {})
sys.modules.setdefault('control_msgs.msg',types.ModuleType('control_msgs.msg'))
sys.modules['control_msgs.msg'].JointTrajectoryControllerState=type('JointTrajectoryControllerState',(),{})
sys.modules.setdefault('trajectory_msgs.msg',types.ModuleType('trajectory_msgs.msg'))
sys.modules['trajectory_msgs.msg'].JointTrajectoryPoint=type('JointTrajectoryPoint',(),{})
sys.modules['trajectory_msgs.msg'].JointTrajectory=type('JointTrajectory',(),{})
sys.modules.setdefault('action_msgs.msg',types.ModuleType('action_msgs.msg'))
sys.modules['action_msgs.msg'].GoalStatusArray=type('GoalStatusArray',(),{})
sys.modules.setdefault('rclpy.qos',types.ModuleType('rclpy.qos'))
sys.modules['rclpy.qos'].QoSProfile=lambda **kwargs:types.SimpleNamespace(**kwargs)
sys.modules['rclpy.qos'].ReliabilityPolicy=types.SimpleNamespace(BEST_EFFORT=1,RELIABLE=2)
sys.modules['rclpy.qos'].DurabilityPolicy=types.SimpleNamespace(TRANSIENT_LOCAL=1)

sys.modules.setdefault('moveit_msgs.srv', types.ModuleType('moveit_msgs.srv'))
for name in ('GetMotionPlan', 'GetStateValidity'):
    setattr(sys.modules['moveit_msgs.srv'], name, type(name, (), {}))
# The homing planner builds real JointConstraint messages, so the transport doubles need that module
# to exist before the adapter is imported. Nothing here executes the builder.
sys.modules.setdefault('moveit_msgs.msg', types.ModuleType('moveit_msgs.msg'))
for name in ('Constraints', 'JointConstraint'):
    setattr(sys.modules['moveit_msgs.msg'], name, type(name, (), {}))
sys.modules.setdefault('rosidl_runtime_py', types.ModuleType('rosidl_runtime_py'))
sys.modules.setdefault('rosidl_runtime_py.convert', types.ModuleType('rosidl_runtime_py.convert'))
sys.modules['rosidl_runtime_py.convert'].message_to_ordereddict = lambda message: message.data

try:
    from real_coordinator import RealCoordinator
except ImportError:
    RealCoordinator = None
from coordinator_core import JointWindow, OperationGate, joint_names
from real_core import ARM_JOINTS, PlanStore
from real_power import STATIONARY_VELOCITY, ZERO_TOLERANCE, zero_target
from test_real_core import trajectory
import real_coordinator


def switch_controller_request():
    return types.SimpleNamespace(activate_controllers=[], deactivate_controllers=[],
                                 strictness=0, timeout=types.SimpleNamespace(sec=0))


def hardware_state_request():
    return types.SimpleNamespace(name='', target_state=types.SimpleNamespace(id=0))


class RealWorkflowTests(unittest.TestCase):
    def test_official_position_backend_preserves_registered_power_callbacks(self):
        from vr_official import OfficialVRServo
        import os
        with patch.dict(os.environ, {'OPENARM_VR_BACKEND':'official-position'}), \
                patch('vr_official.OfficialVRServo', wraps=OfficialVRServo) as factory:
            self.test_registered_power_services_keep_their_arm_and_direction_after_registration()
            factory.assert_called_once()

    def test_collision_response_wakes_waiter_and_timeout_cannot_accept_late_result(self):
        from concurrent.futures import Future
        import threading
        client = Mock()
        node = types.SimpleNamespace(service_clients={'validity': client})
        future = Future()
        client.call_async.return_value = future
        timer = threading.Timer(.01, lambda: future.set_result('validity reply'))
        timer.start()
        try:
            self.assertEqual(RealCoordinator.call(node, 'validity', None, 1), 'validity reply')
        finally:
            timer.join()
        late = Future()
        client.call_async.return_value = late
        with self.assertRaises(TimeoutError):
            RealCoordinator.call(node, 'validity', None, .001)
        late.set_result('expired')

    def test_registered_power_services_keep_their_arm_and_direction_after_registration(self):
        services = {}
        def register(node, kind, name, callback, **kwargs):
            services[name] = callback
        # Only ROS transports, background workers and the parameter store are replaced.
        # Invoke the actual registered callbacks and request admission, with no worker dispatch.
        with contextlib.ExitStack() as stack:
            base = real_coordinator.Node
            stack.enter_context(patch.object(base, '__init__', lambda self, *args: None))
            for name in ('create_publisher', 'create_subscription', 'create_client', 'create_timer', 'get_logger'):
                stack.enter_context(patch.object(base, name, Mock(), create=True))
            stack.enter_context(patch.object(base, 'declare_parameter',
                                             Mock(return_value=types.SimpleNamespace(value='unused')), create=True))
            stack.enter_context(patch.object(base, 'create_service', register, create=True))
            for name in ('ActionClient', 'ActionServer', 'ServoJog', 'ParkStore'):
                stack.enter_context(patch.object(real_coordinator, name))
            threads = stack.enter_context(patch.object(real_coordinator.threading, 'Thread'))
            node = RealCoordinator(Mock())
            self.assertEqual({c[0][2] for c in real_coordinator.ActionClient.call_args_list}, {
                '/execute_trajectory', '/left_gripper_controller/follow_joint_trajectory',
                '/right_gripper_controller/follow_joint_trajectory'})
            for service, arm, on, target in (
                    ('/openarm_web/left_disable', 'left', False, 'off'),
                    ('/openarm_web/right_disable', 'right', False, 'off'),
                    ('/openarm_web/left_enable', 'left', True, 'on'),
                    ('/openarm_web/right_enable', 'right', True, 'on')):
                node.snapshot.update(ready=True, checked_at=time.monotonic())
                response = types.SimpleNamespace(success=False, message='')
                services[service](None, response)
                self.assertTrue(response.success, service)
                op = json.loads(response.message)
                self.assertEqual((op['arm'], op['target']), (arm, target), service)
                self.assertEqual(threads.call_args[1]['args'], (op, on), service)
                node.gate.release(op['id'])

    def test_status_reports_observation_freshness_separately_from_latched_motion_readiness(self):
        node = self.node(); node.jog = Mock(); node.jog.status.return_value = {}
        node.snapshot.update(ready=False, error='', latched_error='homing timed out',
                             arms={'left': {'state': 'off'}, 'right': {'state': 'on'}})
        state = json.loads(node.status())
        self.assertTrue(state.get('state_fresh'))
        self.assertFalse(state['ready'])
        self.assertEqual(state['arms']['right']['state'], 'on')
        node.snapshot['checked_at'] -= 3
        self.assertFalse(json.loads(node.status())['state_fresh'])
        node.snapshot.update(checked_at=time.monotonic(), error='hardware service unavailable')
        self.assertFalse(json.loads(node.status())['state_fresh'])

    def node(self):
        self.assertIsNotNone(RealCoordinator, 'The real ROS adapter is not implemented')
        node = RealCoordinator.__new__(RealCoordinator)
        node.guard = threading.RLock(); node.gate = OperationGate()
        node.snapshot = {'ready': True, 'checked_at': time.monotonic()}
        node.plans = Mock(); node.downstream = None; node.active_goal = 'current'
        return node

    def test_admission_rejects_stale_faulted_or_parallel_execution(self):
        node = self.power_node()
        self.assertEqual(node.accept_goal(None), 1)
        self.assertEqual(node.accept_goal(None), 0)
        node.gate.release('motion')
        node.snapshot['checked_at'] -= 4
        self.assertEqual(node.accept_goal(None), 0)
        node.snapshot.update(checked_at=time.monotonic(), latched_error='unknown result')
        self.assertEqual(node.accept_goal(None), 0)

    def test_stop_before_goal_ack_is_delivered_to_late_accepted_goal(self):
        node = self.node(); node.stop_requested = False
        node.request_stop()
        handle = Mock(accepted=True)
        future = Future(); future.set_result(handle)
        node.await_future = lambda future, timeout=8: future.result()
        node.attach_goal(future, 'current')
        self.assertIs(node.downstream, handle)
        handle.cancel_goal_async.assert_called_once()

    def test_unresolved_send_keeps_gate_and_blocks_retries(self):
        node = self.node(); node.gate.acquire('motion')
        node.latch('Execution acknowledgement timed out')
        self.assertEqual(node.gate.current(), 'motion')
        self.assertFalse(node.snapshot['ready'])
        self.assertEqual(node.accept_goal(None), 0)

    def test_late_old_ack_cannot_replace_current_goal_handle(self):
        node = self.node(); node.active_goal = 'new'; node.stop_requested = False
        current = Mock(); node.downstream = current
        old = Mock(accepted=True); future = Future(); future.set_result(old)
        node.attach_goal(future, 'old')
        self.assertIs(node.downstream, current)
        old.cancel_goal_async.assert_called_once()

    def execution_case(self, arm='left'):
        node = self.node(); node.gate.acquire('motion'); node.stop_requested = False
        node.snapshot['generation'] = 1
        data = trajectory(arm); node.plans = PlanStore(); node.plans.save(data, time.monotonic())
        names = data['joint_trajectory']['joint_names']
        message = types.SimpleNamespace(data=data, joint_trajectory=types.SimpleNamespace(
            joint_names=names, points=[types.SimpleNamespace(positions=p['positions']) for p in data['joint_trajectory']['points']]))
        pose = {'openarm_%s_joint%d' % (a, i): 0. for a in ('left', 'right') for i in range(1, 8)}
        model = types.SimpleNamespace(limits={n: (-3., 3., 1.) for n in names})
        node.read_state = lambda: (dict(pose), model)
        node.pose = lambda: dict(pose)
        node.call = lambda *args: types.SimpleNamespace(valid=True)
        node.publish_status = Mock(); node.get_logger = lambda: Mock()
        outcome = types.SimpleNamespace(error_code=types.SimpleNamespace(val=1))
        result_future = Future(); result_future.set_result(types.SimpleNamespace(status=4, result=outcome))
        handle = Mock(accepted=True); handle.get_result_async.return_value = result_future
        ack = Future(); ack.set_result(handle)
        node.action_client = Mock(); node.action_client.wait_for_server.return_value = True
        node.action_client.send_goal_async.return_value = ack
        goal = types.SimpleNamespace(request=types.SimpleNamespace(trajectory=message),
                                     is_cancel_requested=False, succeed=Mock(), abort=Mock(), canceled=Mock())
        return node, goal, handle, pose

    def execute(self, node, goal):
        action = types.SimpleNamespace(Result=lambda: types.SimpleNamespace(error_code=types.SimpleNamespace(val=-1)),
                                       Goal=lambda: types.SimpleNamespace(trajectory=None))
        validity = types.SimpleNamespace(Request=lambda: types.SimpleNamespace(robot_state=types.SimpleNamespace(
            joint_state=types.SimpleNamespace(name=[], position=[]), is_diff=False)))
        with patch.object(real_coordinator, 'ExecuteTrajectory', action), patch.object(real_coordinator, 'GetStateValidity', validity):
            return node.execute(goal)

    def test_real_execution_forwards_the_cached_plan_and_releases_gate_on_success(self):
        node, goal, handle, pose = self.execution_case()
        result = self.execute(node, goal)
        self.assertEqual(result.error_code.val, 1)
        goal.succeed.assert_called_once(); goal.abort.assert_not_called()
        self.assertIs(node.action_client.send_goal_async.call_args[0][0].trajectory, goal.request.trajectory)
        self.assertIsNone(node.gate.current())
        self.assertIsNone(node.active_goal)

    def test_uncached_trajectory_never_reaches_moveit_execution(self):
        node, goal, handle, pose = self.execution_case(); node.plans.clear()
        self.execute(node, goal)
        goal.abort.assert_called_once(); node.action_client.send_goal_async.assert_not_called()
        self.assertIsNone(node.gate.current())

    def test_right_execution_forwards_only_right_joints_and_blocks_parallel_motion(self):
        node, goal, handle, pose = self.execution_case('right')
        self.assertEqual(node.accept_goal(None), 0)
        result = self.execute(node, goal)
        self.assertEqual(result.error_code.val, 1)
        goal.succeed.assert_called_once()
        names = node.action_client.send_goal_async.call_args[0][0].trajectory.joint_trajectory.joint_names
        self.assertEqual(names, ['openarm_right_joint%d' % i for i in range(1, 8)])
        self.assertIsNone(node.gate.current())

    def test_left_arm_motion_during_right_scene_check_prevents_dispatch(self):
        node, goal, handle, pose = self.execution_case('right')
        node.call = lambda *args: (pose.update(openarm_left_joint1=.1) or types.SimpleNamespace(valid=True))
        self.execute(node, goal)
        goal.abort.assert_called_once(); node.action_client.send_goal_async.assert_not_called()

    def planning_case(self, returned_arm='right'):
        node, goal, handle, pose = self.execution_case('right'); node.gate.release('motion'); node.plans.clear()
        node.snapshot.update(arms={'left': {'state': 'on'}, 'right': {'state': 'on'}})
        motion = types.SimpleNamespace(group_name='right_arm', max_velocity_scaling_factor=.05,
            max_acceleration_scaling_factor=.05, start_state=types.SimpleNamespace(
                joint_state=types.SimpleNamespace(name=[], position=[], velocity=[], effort=[]), is_diff=False))
        request = types.SimpleNamespace(motion_plan_request=motion)
        response = types.SimpleNamespace(motion_plan_response=types.SimpleNamespace(
            error_code=types.SimpleNamespace(val=1), trajectory=types.SimpleNamespace(data=trajectory(returned_arm))))
        node.call = Mock(return_value=response)
        # The fixture model covers both possible planner responses.
        model = types.SimpleNamespace(limits={n: (-3., 3., 1.) for n in pose})
        node.read_state = lambda: (dict(pose), model)
        return node, request, response

    def test_right_planning_uses_live_pose_and_caches_only_right_trajectory(self):
        node, request, response = self.planning_case()
        result = node.plan(request, response)
        self.assertEqual(result.motion_plan_response.error_code.val, 1)
        forwarded = node.call.call_args[0][1].motion_plan_request
        self.assertEqual(forwarded.group_name, 'right_arm')
        self.assertEqual(len(forwarded.start_state.joint_state.name), 14)
        node.plans.consume(trajectory('right'), time.monotonic())
        self.assertIsNone(node.gate.current())

    def gripper_planning_case(self):
        from test_gripper import grip_path
        node, request, response = self.planning_case()
        request.motion_plan_request.group_name = 'right_gripper'
        pose, model = node.read_state()
        pose['openarm_right_finger_joint1'] = 0.
        model.limits['openarm_right_finger_joint1'] = (0., .044, .02)
        node.read_state = lambda: (dict(pose), model)
        node.pose = lambda: dict(pose)
        node.snapshot['arms']['right']['controllers'] = [dict(name='right_gripper_controller', state='active', type='joint_trajectory_controller/JointTrajectoryController', claimed_interfaces=['openarm_right_finger_joint1/position'])]
        response.motion_plan_response.trajectory.data = grip_path()
        return node, request, response

    def test_gripper_plan_is_cached_without_executing_or_including_wrist_joints(self):
        node, request, response = self.gripper_planning_case()
        self.assertEqual(node.plan(request, response).motion_plan_response.error_code.val, 1)
        node.plans.consume(response.motion_plan_response.trajectory.data, time.monotonic())
        node.action_client.send_goal_async.assert_not_called()

    def test_gripper_missing_inactive_or_wrong_claimed_controller_refuses_planning(self):
        for controllers in ([], [dict(name='right_gripper_controller', state='inactive', claimed_interfaces=[])],
                            [dict(name='right_gripper_controller', state='active', claimed_interfaces=['openarm_left_finger_joint1/position'])]):
            node, request, response = self.gripper_planning_case()
            node.snapshot['arms']['right']['controllers'] = controllers
            self.assertEqual(node.plan(request, response).motion_plan_response.error_code.val, -1)
            node.call.assert_not_called()

    def test_gripper_goal_identifies_its_arm_for_power_admission(self):
        node = self.power_node()
        node.snapshot['arms']['left']['state'] = 'off'
        request = types.SimpleNamespace(trajectory=types.SimpleNamespace(joint_trajectory=types.SimpleNamespace(joint_names=['openarm_left_finger_joint1'])))
        self.assertEqual(node.accept_goal(request), 0)

    def test_powered_gripper_can_be_admitted_while_only_the_other_arm_is_off(self):
        node = self.power_node()
        node.snapshot['arms']['left']['state'] = 'off'
        node.snapshot['arms']['right']['controllers'] = [dict(name='right_gripper_controller', state='active', type='joint_trajectory_controller/JointTrajectoryController', claimed_interfaces=['openarm_right_finger_joint1/position'])]
        request = types.SimpleNamespace(trajectory=types.SimpleNamespace(joint_trajectory=types.SimpleNamespace(joint_names=['openarm_right_finger_joint1'])))
        self.assertEqual(node.accept_goal(request), 1)
        self.assertEqual(node.gate.current(), 'motion')

    def test_gripper_action_controller_executes_through_moveit_and_rejects_uncached_or_changed_start(self):
        from test_gripper import grip_path
        for change in ('none', 'uncached', 'start', 'controller'):
            node, goal, handle, pose = self.execution_case('right')
            data = grip_path(); jt = data['joint_trajectory']
            goal.request.trajectory.data = data
            goal.request.trajectory.joint_trajectory = types.SimpleNamespace(joint_names=jt['joint_names'], points=[types.SimpleNamespace(positions=p['positions']) for p in jt['points']])
            pose['openarm_right_finger_joint1'] = .001 if change == 'start' else 0.
            node.model = types.SimpleNamespace(limits={'openarm_right_finger_joint1': (0., .044, .02)})
            node.read_state = lambda: (dict(pose), node.model)
            node.snapshot['arms'] = {'right': {'state': 'on', 'controllers': [dict(name='right_gripper_controller', state='inactive' if change == 'controller' else 'active', type='position_controllers/GripperActionController', claimed_interfaces=['openarm_right_finger_joint1/position'])]}}
            node.plans = PlanStore()
            if change != 'uncached': node.plans.save(data, time.monotonic())
            completed=handle.get_result_async.return_value.result()
            def measured_result(*args, **kwargs):
                pose['openarm_right_finger_joint1']=.044
                return completed
            handle.get_result_async.return_value.result=measured_result
            result = self.execute(node, goal)
            if change == 'none':
                self.assertEqual(result.error_code.val, 1); goal.succeed.assert_called_once()
                node.action_client.send_goal_async.assert_called_once()
            else:
                goal.abort.assert_called_once(); node.action_client.send_goal_async.assert_not_called()

    def test_right_planning_rejects_a_left_arm_response(self):
        node, request, response = self.planning_case('left')
        result = node.plan(request, response)
        self.assertNotEqual(result.motion_plan_response.error_code.val, 1)
        with self.assertRaises(ValueError): node.plans.consume(trajectory('left'), time.monotonic())

    def test_right_planning_bounds_request_before_moveit_can_reinsert_raw_prefix(self):
        node, request, response = self.planning_case()
        pose, model = node.read_state()
        name = 'openarm_right_joint4'; pose[name] = -.0005722133211261138
        model.limits[name] = (0., 2.443461, 1.)
        node.read_state = lambda: (dict(pose), model)
        node.pose = lambda: dict(pose)
        forwarded = []
        def moveit(key, req, timeout):
            state = req.motion_plan_request.start_state.joint_state
            supplied = dict(zip(state.name, state.position))
            forwarded.append(supplied)
            # Model Humble FixStartStateBounds: preserve an out-of-bounds
            # measured start as the prefix of an otherwise legal trajectory.
            response.motion_plan_response.trajectory.data['joint_trajectory']['points'][0]['positions'][3] = supplied[name]
            return response
        node.call = moveit
        result = node.plan(request, response)
        self.assertEqual(result.motion_plan_response.error_code.val, 1)
        self.assertEqual(forwarded[0][name], 0.)
        self.assertEqual(node.pose()[name], -.0005722133211261138)
        node.plans.consume(response.motion_plan_response.trajectory.data, time.monotonic())

    def test_right_planning_still_rejects_out_of_bounds_intermediate_waypoint(self):
        node, request, response = self.planning_case()
        pose, model = node.read_state(); name = 'openarm_right_joint4'
        pose[name] = -.0005722133211261138; model.limits[name] = (0., 2.443461, 1.)
        node.read_state = lambda: (dict(pose), model); node.pose = lambda: dict(pose)
        response.motion_plan_response.trajectory.data['joint_trajectory']['points'].insert(1, {
            'positions': [0., 0., 0., -.0006, 0., 0., 0.], 'velocities': [0.] * 7,
            'time_from_start': {'sec': 1, 'nanosec': 0}})
        result = node.plan(request, response)
        self.assertEqual(result.motion_plan_response.error_code.val, -1)
        with self.assertRaises(ValueError):
            node.plans.consume(response.motion_plan_response.trajectory.data, time.monotonic())
        node.action_client.send_goal_async.assert_not_called()

    def test_homing_planning_uses_bounded_copy_and_preserves_measured_pose(self):
        node, request, response = self.planning_case()
        pose, model = node.read_state(); name = 'openarm_right_joint4'
        pose[name] = -.0005722133211261138; model.limits[name] = (0., 2.443461, 1.)
        node.model = model; node.pose = lambda: dict(pose)
        node.check_path = Mock(return_value=True)
        data = response.motion_plan_response.trajectory.data
        data['joint_trajectory']['points'][1]['positions'] = [0.] * 7
        supplied = []
        def moveit(key, req, timeout):
            state = req.motion_plan_request.start_state.joint_state
            start = dict(zip(state.name, state.position)); supplied.append(start)
            data['joint_trajectory']['points'][0]['positions'][3] = start[name]
            return response
        node.call = moveit
        with patch.object(real_coordinator, 'GetMotionPlan', types.SimpleNamespace(Request=lambda: request)), \
                patch.object(real_coordinator, 'Constraints', lambda: types.SimpleNamespace(joint_constraints=[])), \
                patch.object(real_coordinator, 'JointConstraint', types.SimpleNamespace):
            prepared = node.plan_to('right', zero_target('right'))
        self.assertEqual(supplied[0][name], 0.)
        self.assertEqual(prepared[2][name], -.0005722133211261138)
        node.check_path.assert_called_once()
        node.action_client.send_goal_async.assert_not_called()

    def test_large_measured_boundary_error_is_rejected_before_planning(self):
        node, request, response = self.planning_case()
        pose, model = node.read_state(); name = 'openarm_right_joint4'
        pose[name] = -.02; model.limits[name] = (0., 2.443461, 1.)
        node.read_state = lambda: (dict(pose), model); node.pose = lambda: dict(pose)
        result = node.plan(request, response)
        self.assertEqual(result.motion_plan_response.error_code.val, -1)
        node.call.assert_not_called()

    def test_right_arm_motion_during_scene_check_prevents_dispatch(self):
        node, goal, handle, pose = self.execution_case()
        node.call = lambda *args: (pose.update(openarm_right_joint1=.1) or types.SimpleNamespace(valid=True))
        self.execute(node, goal)
        goal.abort.assert_called_once(); node.action_client.send_goal_async.assert_not_called()

    def test_cancel_during_server_discovery_prevents_dispatch(self):
        node, goal, handle, pose = self.execution_case()
        def discover(**kwargs):
            node.request_stop(); goal.is_cancel_requested = True
            return True
        node.action_client.wait_for_server.side_effect = discover
        result = self.execute(node, goal)
        self.assertEqual(result.error_code.val, -7)
        goal.canceled.assert_called_once(); node.action_client.send_goal_async.assert_not_called()
        self.assertIsNone(node.gate.current())

    def test_fault_during_server_discovery_prevents_dispatch(self):
        node, goal, handle, pose = self.execution_case()
        def discover(**kwargs):
            node.latch('fault while discovering server')
            return True
        node.action_client.wait_for_server.side_effect = discover
        self.execute(node, goal)
        goal.abort.assert_called_once(); node.action_client.send_goal_async.assert_not_called()

    def test_uncertain_ack_cancels_and_latches_without_releasing_motion_gate(self):
        node, goal, handle, pose = self.execution_case()
        def timeout(*args): raise TimeoutError('late acknowledgement')
        node.await_future = timeout
        self.execute(node, goal)
        handle.cancel_goal_async.assert_called()
        self.assertEqual(node.gate.current(), 'motion')
        self.assertIn('latched_error', node.snapshot)

    def power_node(self):
        """A node whose ROS state is fresh and whose two arms are both powered."""
        node = self.node()
        node.snapshot.update(arms={'left': {'state': 'on'}, 'right': {'state': 'on'}})
        return node

    def goal_request(self, arm=None, joint_names=None):
        # P24.4: rclpy hands `goal_callback` the ExecuteTrajectory.Goal itself, not a handle, so the
        # only readable arm hint lives at trajectory.joint_trajectory.joint_names. The stub
        # `ExecuteTrajectory` in test_coordinator_workflow is an empty class, so the nested message is
        # mirrored with the same attribute path rclpy uses.
        names = list(ARM_JOINTS[arm]) if arm else (list(joint_names) if joint_names else [])
        return types.SimpleNamespace(trajectory=types.SimpleNamespace(
            joint_trajectory=types.SimpleNamespace(joint_names=names)))

    def test_one_powered_off_arm_blocks_only_that_arm(self):
        node = self.power_node()
        self.assertTrue(node.motion_ready())
        self.assertTrue(node.motion_ready('left'))
        node.snapshot['arms']['right']['state'] = 'off'
        self.assertFalse(node.motion_ready())          # 不传 arm：仍是旧语义（任一臂断电即拦）
        self.assertTrue(node.motion_ready('left'))     # D13：在电臂照常
        self.assertFalse(node.motion_ready('right'))   # 断电那一臂仍然拒
        self.assertEqual(node.accept_goal(self.goal_request('left')), 1)
        node.gate.release('motion')
        self.assertEqual(node.accept_goal(self.goal_request('right')), 0)
        self.assertIsNone(node.gate.current())      # A refusal must not occupy the motion gate.

    def test_accept_goal_falls_back_to_every_arm_when_the_trajectory_is_unreadable(self):
        # P24.4: the old double faked `request.motion_plan_request.group_name`, a shape rclpy never
        # delivers, so it pinned a branch nothing could reach. A goal whose trajectory cannot be read
        # must still fail closed: `None` keeps the both-arms rule (here one arm is off, so it refuses).
        node = self.power_node()
        node.snapshot['arms']['right']['state'] = 'off'
        for request in (None, types.SimpleNamespace(), types.SimpleNamespace(trajectory=None),
                        types.SimpleNamespace(trajectory=types.SimpleNamespace(joint_trajectory=None)),
                        types.SimpleNamespace(trajectory=types.SimpleNamespace(
                            joint_trajectory=types.SimpleNamespace(joint_names=None)))):
            with self.subTest(request=request):
                self.assertEqual(node.accept_goal(request), 0)
                self.assertIsNone(node.gate.current())
        # A goal without a readable payload must never be read as "no arm is off".
        self.assertEqual(node.accept_goal(None), 0)
        self.assertEqual(node.accept_goal(types.SimpleNamespace()), 0)

    def test_motion_ready_is_false_without_any_arm_information(self):
        node = self.node()
        self.assertFalse(node.motion_ready())

    def test_planning_refuses_the_arm_that_is_powered_off(self):
        node, request, response = self.planning_case()       # planning_case 规划的正是右臂
        node.snapshot['arms']['right']['state'] = 'off'
        logger = Mock(); node.get_logger = lambda: logger
        result = node.plan(request, response)
        self.assertEqual(result.motion_plan_response.error_code.val, -1)
        self.assertIn('断电', str(logger.error.call_args))
        self.assertIsNone(node.gate.current())

    def test_planning_allows_the_powered_arm_while_the_other_is_off(self):
        node, request, response = self.planning_case()       # 规划右臂、左臂断电：D13 只拦断电那一臂
        node.snapshot['arms']['left']['state'] = 'off'
        logger = Mock(); node.get_logger = lambda: logger
        result = node.plan(request, response)
        self.assertEqual(result.motion_plan_response.error_code.val, 1)
        logger.error.assert_not_called()
        self.assertIsNone(node.gate.current())

    def test_read_state_publishes_the_real_per_arm_record_and_keeps_the_two_tuple(self):
        node = self.node()
        node.parked = Mock(); node.parked.read.return_value = None
        node.signature = None; node.snapshot['generation'] = 0
        node.count_publishers = lambda *args: 1
        components = [types.SimpleNamespace(name='openarm_%s_hardware_interface' % a,
                                            class_type='openarm_hardware/OpenArmHW',
                                            state=types.SimpleNamespace(label='active')) for a in ('left', 'right')]
        entries = [types.SimpleNamespace(name='%s_joint_trajectory_controller' % a, state='active',
                                         claimed_interfaces=['openarm_%s_joint%d/position' % (a, i) for i in range(1, 8)])
                   for a in ('left', 'right')]
        entries += [types.SimpleNamespace(name='%s_gripper_controller' % a, state='active', claimed_interfaces=[])
                    for a in ('left', 'right')]
        responses = {
            'hardware': lambda request: types.SimpleNamespace(component=components),
            'controllers': lambda request: types.SimpleNamespace(controller=entries),
            'description': lambda request: types.SimpleNamespace(values=[types.SimpleNamespace(string_value='urdf')])}
        node.call = lambda key, request, *args: responses[key](request)
        pose = {'openarm_%s_joint%d' % (a, i): .25 for a in ('left', 'right') for i in range(1, 8)}
        node.pose = lambda: dict(pose)
        listing = types.SimpleNamespace(Request=lambda: types.SimpleNamespace(names=[]))
        with patch.object(real_coordinator, 'ListHardwareComponents', listing), patch.object(
                real_coordinator, 'ListControllers', listing), patch.object(
                real_coordinator, 'GetParameters', listing), patch.object(real_coordinator, 'RealModel'):
            returned = node.read_state()
            self.assertEqual(len(returned), 2)                 # plan() unpacks exactly two values
            self.assertEqual(returned[0], pose); self.assertEqual(returned[1], node.model)
            self.assertEqual(node.snapshot['generation'], 1)
            for arm in ('left', 'right'):
                self.assertEqual(set(node.snapshot['arms'][arm]),
                                 {'state', 'hardware', 'controllers', 'parked', 'at_zero'})
                self.assertEqual(node.snapshot['arms'][arm]['state'], 'on')
                self.assertEqual(node.snapshot['arms'][arm]['hardware'], 'active')
                self.assertEqual([c['name'] for c in node.snapshot['arms'][arm]['controllers']],
                                 [arm + '_joint_trajectory_controller', arm + '_gripper_controller'])
                self.assertIsNone(node.snapshot['arms'][arm]['parked'])
                self.assertFalse(node.snapshot['arms'][arm]['at_zero'])   # a loaded arm is not at zero
            self.assertTrue(node.motion_ready())
            record = {'pose': {'openarm_left_joint1': 0.}, 'at': 123.0}
            node.parked.read.return_value = record              # the retained record, published as-is
            node.read_state()
            for arm in ('left', 'right'):
                self.assertEqual(node.snapshot['arms'][arm]['parked'], record)
            node.parked.read.return_value = None
            for key in pose: pose[key] = ZERO_TOLERANCE         # a parked arm reads as at zero ...
            node.read_state()
            for arm in ('left', 'right'):
                self.assertTrue(node.snapshot['arms'][arm]['at_zero'])
            pose['openarm_left_joint1'] = -0.25                 # ... per arm, not one global flag
            node.read_state()
            self.assertFalse(node.snapshot['arms']['left']['at_zero'])
            self.assertTrue(node.snapshot['arms']['right']['at_zero'])
            entries[0].claimed_interfaces = []                  # the seven position interfaces are required
            with self.assertRaises(ValueError): node.read_state()

    def test_switch_and_set_hardware_use_this_node_clients_with_the_agreed_shape(self):
        node = self.power_node()
        switch = types.SimpleNamespace(ok=True)
        state = types.SimpleNamespace(ok=True, state=types.SimpleNamespace(id=3))
        calls = []
        def call(key, request, timeout=8):
            if key == 'state': state.state.id = request.target_state.id   # ROS reports the requested state
            calls.append((key, request, timeout)); return {'switch': switch, 'state': state}[key]
        node.call = call
        right = ['right_joint_trajectory_controller', 'right_gripper_controller']
        left = ['left_joint_trajectory_controller', 'left_gripper_controller']
        controllers = types.SimpleNamespace(Request=switch_controller_request)
        components = types.SimpleNamespace(Request=hardware_state_request)
        with patch.object(real_coordinator, 'SwitchController', controllers), patch.object(
                real_coordinator, 'SetHardwareComponentState', components):
            node.switch('right', True); node.set_hardware('right', True)
            self.assertEqual([key for key, _, _ in calls], ['switch', 'state'])
            self.assertEqual([timeout for _, _, timeout in calls], [5, 5])
            self.assertEqual(calls[0][1].strictness, 2); self.assertEqual(calls[0][1].timeout.sec, 5)
            self.assertEqual(calls[0][1].activate_controllers, right)
            self.assertEqual(calls[0][1].deactivate_controllers, [])
            self.assertEqual(calls[1][1].name, 'openarm_right_hardware_interface')
            self.assertEqual(calls[1][1].target_state.id, 3)        # 3 = active, 2 = inactive
            node.switch('left', False); node.set_hardware('left', False)
            self.assertEqual(calls[2][1].deactivate_controllers, left)
            self.assertEqual(calls[2][1].activate_controllers, [])
            self.assertEqual(calls[3][1].target_state.id, 2)
            self.assertEqual(state.state.id, 2)                     # the fake reports the acknowledged state

            def stuck(key, request, timeout=8):                      # ROS never reaches the requested state
                if key == 'state':
                    calls.append((key, request, timeout))
                    return types.SimpleNamespace(ok=True, state=types.SimpleNamespace(id=2))
                return call(key, request, timeout)
            node.call = stuck
            with self.assertRaises(RuntimeError): node.set_hardware('right', True)
            switch.ok = False
            with self.assertRaises(RuntimeError): node.switch('right', True)

    def settle(self, node, condition=None, seconds=12):
        """Wait for a power thread to finish: its condition met and the switch lock released."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if (condition is None or condition()) and node.gate.current() is None: return True
            time.sleep(.01)
        return (condition is None or condition()) and node.gate.current() is None

    def power_case(self, state='on'):
        node = self.power_node()
        node.stop_requested = False; node.downstream = None; node.publish_status = Mock()
        node.get_logger = lambda: Mock()
        node.snapshot.update(generation=1, checked_at=time.monotonic())
        node.snapshot['arms']['left']['state'] = state
        node.calls = []
        node.deadline = threading.local()
        node.parked = Mock()
        node.live_ops = set()
        node.phase = lambda op, stage, error='': node.calls.append(('stage', stage))
        # The power path waits for `self.gate.current() == op['id']`, and the escape hatch (P24.2)
        # additionally waits for a motion lock handover. The double therefore mirrors OperationGate's
        # owner/pending rules instead of faking "release always frees it": a stateful gate is what
        # makes the handover observable, and it keeps every existing power case instant.
        gate = Mock(); gate.owner = 'op'; gate.pending = None
        def reserve_power(owner, allow_motion=False, gate=gate):
            if gate.pending is not None: return False
            if gate.owner is None: gate.owner = owner; return True
            if allow_motion and gate.owner == 'motion': gate.pending = owner; return True
            return False
        def release(owner=None, gate=gate):
            if gate.owner == owner: gate.owner = gate.pending; gate.pending = None
            elif gate.pending == owner: gate.pending = None
        gate.reserve_power = reserve_power
        gate.release = release
        gate.current = lambda: gate.owner
        node.gate = gate
        return node

    def test_power_off_records_the_pose_before_homing_and_deactivates_after(self):
        node = self.power_case()
        node.joints = Mock(); node.joints.pose.return_value = {n: .3 for n in joint_names('left')}
        node.joints.stationary.return_value = True
        def read_state():
            # ROS reflects the switch-off: once the hardware component went inactive the arm reads
            # back as powered off, which is what the final state check (step 10) confirms.
            if ('hardware', 'left', False) in node.calls: node.snapshot['arms']['left']['state'] = 'off'
            return ({}, types.SimpleNamespace(limits={}))
        node.read_state = read_state
        # The real plan_to returns the five-tuple (message, data, pose, model, duration); element 4
        # is the trajectory's own duration, which budget_motion reads (D23). Returning a bare string
        # here made the double lax in a way nothing noticed until a consumer finally read the value.
        node.plan_to = lambda arm, target, timeout=20: node.calls.append(('home', arm)) or (
            'prepared', None, None, None, 1.)
        node.run_plan = lambda prepared, deadline: node.calls.append(('run', prepared))
        node.switch = lambda arm, on: node.calls.append(('switch', arm, on))
        node.set_hardware = lambda arm, on: node.calls.append(('hardware', arm, on))
        # The zero wait is replaced on purpose: this case pins record-before-home and
        # controllers-before-hardware, not arrival at zero (the pose here is .3, zero is 0).
        node.wait_at = Mock()
        node.power({'id': 'op', 'arm': 'left', 'target': 'off'}, False)
        recorded = node.calls.index(('home', 'left'))
        self.assertEqual(node.calls[recorded - 1][0], 'stage')   # recording comes before homing
        self.assertLess(node.calls.index(('stage', 'recording')), node.calls.index(('home', 'left')))
        self.assertIn(('switch', 'left', False), node.calls)
        self.assertIn(('hardware', 'left', False), node.calls)
        self.assertLess(node.calls.index(('switch', 'left', False)),
                        node.calls.index(('hardware', 'left', False)))
        node.parked.write.assert_called_once()                   # positional: [0] is the arm, [1] the pose
        self.assertEqual(node.parked.write.call_args[0][0], 'left')
        self.assertEqual(node.parked.write.call_args[0][1], {n: .3 for n in ARM_JOINTS['left']})
        self.assertIn(('stage', 'done'), node.calls)             # the ten steps really reach the end

    def test_homing_failure_keeps_the_escape_hatch_available(self):
        node = self.power_case()
        node.joints = Mock(); node.joints.pose.return_value = {n: .3 for n in joint_names('left')}
        node.read_state = lambda: ({}, types.SimpleNamespace(limits={}))
        node.plan_to = Mock(side_effect=RuntimeError('规划失败'))
        node.switch = Mock(); node.set_hardware = Mock()
        node.power({'id': 'op', 'arm': 'left', 'target': 'off'}, False)
        node.switch.assert_not_called(); node.set_hardware.assert_not_called()
        self.assertIn('规划失败', node.snapshot['latched_error'])
        self.assertEqual(node.gate.current(), None)        # a planning failure is not an unknown result

    def test_force_disable_skips_homing_and_powers_the_arm_down(self):
        node = self.power_case()
        node.joints = Mock(); node.joints.stationary.return_value = True
        node.switch = Mock(); node.set_hardware = Mock()
        node.plan_to = Mock(side_effect=AssertionError('force_disable must not plan'))
        response = types.SimpleNamespace(success=False, message='')
        node.force_disable('left', response)
        self.assertTrue(self.settle(node, lambda: node.set_hardware.called))
        self.assertIsNone(node.gate.current(), '逃生通道跑完必须释放切换锁，否则后续上下电永远排队')
        node.plan_to.assert_not_called()
        node.switch.assert_called_once_with('left', False)
        node.set_hardware.assert_called_once_with('left', False)

    def test_force_disable_is_accepted_even_when_not_ready_and_latched(self):
        node = self.power_case()
        node.joints = Mock(); node.joints.stationary.return_value = True
        node.switch = Mock(); node.set_hardware = Mock()
        node.snapshot.update(ready=False, latched_error='上一次运动结果未知')
        response = types.SimpleNamespace(success=False, message='')
        node.force_disable('left', response)
        self.assertTrue(response.success)                       # admission only judges "ever read ROS"
        self.assertTrue(self.settle(node, lambda: node.set_hardware.called))
        node.set_hardware.assert_called_once_with('left', False)

    def test_force_disable_refuses_before_any_ros_state_was_read(self):
        node = self.power_case()
        node.joints = Mock(); node.switch = Mock(); node.set_hardware = Mock()
        node.snapshot.update(checked_at=0)
        response = types.SimpleNamespace(success=False, message='')
        with patch.object(real_coordinator.threading, 'Thread') as thread:
            node.force_disable('left', response)
        thread.assert_not_called()
        self.assertFalse(response.success)
        self.assertEqual(response.message, '尚未与 ROS 建立联系，无法切换')
        node.switch.assert_not_called(); node.set_hardware.assert_not_called()
        self.assertEqual(node.gate.current(), 'op')             # a refusal must not disturb the lock

    def test_force_disable_takes_over_an_orphan_lock(self):
        node = self.power_case()
        node.joints = Mock(); node.joints.stationary.return_value = True
        node.switch = Mock(); node.set_hardware = Mock()
        gate = Mock(); gate.owner = 'orphan-op'
        def reserve(owner, allow_motion=False, gate=gate):
            if gate.owner is not None: return False
            gate.owner = owner; return True
        gate.reserve_power = reserve
        gate.current = lambda: gate.owner
        gate.release = lambda owner=None, gate=gate: setattr(gate, 'owner', None)
        node.gate = gate; node.live_ops = set()                 # nobody alive owns it any more
        response = types.SimpleNamespace(success=False, message='')
        node.force_disable('left', response)
        self.assertTrue(response.success)
        self.assertTrue(self.settle(node, lambda: node.set_hardware.called))
        self.assertIsNone(node.gate.current())
        node.set_hardware.assert_called_once_with('left', False)

    def test_force_disable_never_steals_a_live_lock(self):
        node = self.power_case()
        node.joints = Mock(); node.switch = Mock(); node.set_hardware = Mock()
        gate = Mock(); gate.owner = 'other-op'
        gate.reserve_power = lambda owner, allow_motion=False: False
        gate.current = lambda: gate.owner
        gate.release = lambda owner=None, gate=gate: setattr(gate, 'owner', None)
        node.gate = gate; node.live_ops = {'other-op'}
        response = types.SimpleNamespace(success=False, message='')
        node.force_disable('left', response)
        self.assertFalse(response.success)
        self.assertIn('另一个切换操作', response.message)
        self.assertEqual(node.gate.current(), 'other-op')       # the live lock must survive untouched
        node.switch.assert_not_called(); node.set_hardware.assert_not_called()

    def test_successful_force_disable_clears_the_latch(self):
        node = self.power_case()
        node.joints = Mock(); node.joints.stationary.return_value = True
        node.switch = Mock(); node.set_hardware = Mock()
        node.snapshot.update(latched_error='上一次运动结果未知')
        response = types.SimpleNamespace(success=False, message='')
        node.force_disable('left', response)
        self.assertTrue(self.settle(node, lambda: node.set_hardware.called))
        self.assertIsNone(node.snapshot['latched_error'])       # the only path that clears a latch

    def test_power_off_timeout_keeps_the_gate_latched(self):
        node = self.power_case()
        node.joints = Mock(); node.joints.stationary.return_value = False
        node.plan_to = Mock(side_effect=AssertionError('a stationary timeout must not plan'))
        node.switch = Mock(); node.set_hardware = Mock()
        def read_state(deadline=node.deadline):
            deadline.end = time.monotonic() + .2    # only shortens the wait; the criterion is untouched
            return ({}, types.SimpleNamespace(limits={}))
        node.read_state = read_state
        node.power({'id': 'op', 'arm': 'left', 'target': 'off'}, False)
        self.assertTrue(node.snapshot.get('latched_error'))
        self.assertEqual(node.gate.current(), 'op')             # an unknown result keeps the lock
        node.switch.assert_not_called(); node.set_hardware.assert_not_called()

    def test_homing_target_is_zero_and_stop_flag_is_reset_before_planning(self):
        node = self.power_case()
        node.joints = Mock(); node.joints.pose.return_value = {n: .3 for n in joint_names('left')}
        node.joints.stationary.return_value = True
        node.read_state = lambda: ({}, types.SimpleNamespace(limits={}))
        seen = []
        def plan_to(arm, target, timeout=20):
            seen.append((arm, target, node.stop_requested))
            # Element 4 is the duration budget_motion reads: the homing step faults without it.
            node.calls.append(('home', arm)); return ('prepared', None, None, None, 1.)
        node.plan_to = plan_to
        node.run_plan = lambda prepared, deadline: node.calls.append(('run', prepared))
        node.switch = Mock(); node.set_hardware = Mock()
        node.wait_at = Mock()
        node.power({'id': 'op', 'arm': 'left', 'target': 'off'}, False)
        # Step 2 sets stop_requested; check_path refuses every point while it is still set.
        self.assertEqual(seen, [('left', zero_target('left'), False)])

    def controller_entries(self, state, interfaces):
        entries = [types.SimpleNamespace(name='%s_joint_trajectory_controller' % a, state=state,
                                         claimed_interfaces=['openarm_%s_joint%d/position' % (a, i)
                                                             for i in range(1, interfaces + 1)])
                   for a in ('left', 'right')]
        entries += [types.SimpleNamespace(name='%s_gripper_controller' % a, state='inactive', claimed_interfaces=[])
                    for a in ('left', 'right')]
        return entries

    def read_state_node(self, entries):
        node = self.node()
        node.parked = Mock(); node.parked.read.return_value = None
        node.signature = None; node.snapshot['generation'] = 0
        node.count_publishers = lambda *args: 1
        components = [types.SimpleNamespace(name='openarm_%s_hardware_interface' % a,
                                            class_type='openarm_hardware/OpenArmHW',
                                            state=types.SimpleNamespace(label='inactive')) for a in ('left', 'right')]
        responses = {
            'hardware': lambda request: types.SimpleNamespace(component=components),
            'controllers': lambda request: types.SimpleNamespace(controller=entries),
            'description': lambda request: types.SimpleNamespace(values=[types.SimpleNamespace(string_value='urdf')])}
        node.call = lambda key, request, *args: responses[key](request)
        node.pose = lambda: {'openarm_%s_joint%d' % (a, i): 0. for a in ('left', 'right') for i in range(1, 8)}
        return node

    def read_state_call(self, node):
        listing = types.SimpleNamespace(Request=lambda: types.SimpleNamespace(names=[]))
        with contextlib.ExitStack() as stack:
            for patcher in (patch.object(real_coordinator, 'ListHardwareComponents', listing),
                            patch.object(real_coordinator, 'ListControllers', listing),
                            patch.object(real_coordinator, 'GetParameters', listing),
                            patch.object(real_coordinator, 'RealModel')):
                stack.enter_context(patcher)
            return node.read_state()

    def test_read_state_accepts_inactive_controllers_with_empty_interfaces(self):
        node = self.read_state_node(self.controller_entries('inactive', 0))
        self.read_state_call(node)
        # A deactivated controller has released its interfaces; that is exactly the powered-off shape.
        for arm in ('left', 'right'):
            self.assertEqual(node.snapshot['arms'][arm]['state'], 'off')
            self.assertIn('claimed_interfaces', node.snapshot['arms'][arm]['controllers'][0])
        self.assertTrue(node.snapshot['ready'])                 # powering back on must still be possible

    def test_read_state_still_rejects_an_active_controller_with_incomplete_interfaces(self):
        node = self.read_state_node(self.controller_entries('active', 6))
        with self.assertRaises(ValueError): self.read_state_call(node)

    def test_motion_ready_does_not_raise_on_malformed_arms(self):
        node = self.power_node()
        node.get_logger = lambda: Mock(); node.publish_status = Mock()
        request = types.SimpleNamespace(motion_plan_request=types.SimpleNamespace(group_name='left_arm'))
        for name, malformed in (('none', None), ('list', []), ('text', 'x'),
                                ('null arm', {'left': None}), ('half', {'left': {'state': 'on'}})):
            with self.subTest(arms=name):
                node.snapshot['arms'] = malformed
                self.assertFalse(node.motion_ready())
                self.assertEqual(node.accept_goal(None), 0)
                response = types.SimpleNamespace(motion_plan_response=types.SimpleNamespace(
                    error_code=types.SimpleNamespace(val=0)))
                self.assertEqual(node.plan(request, response).motion_plan_response.error_code.val, -1)
                self.assertIsNone(node.gate.current())
        node.snapshot['arms'] = {'left': {'state': 'on'}, 'right': {'state': 'on'}}
        self.assertTrue(node.motion_ready())

    def test_switch_works_without_a_gripper_controller(self):
        node = self.power_node()
        switch = types.SimpleNamespace(ok=True); calls = []
        node.call = lambda key, request, timeout=8: (calls.append((key, request, timeout)), switch)[1]
        controllers = types.SimpleNamespace(Request=switch_controller_request)
        with patch.object(real_coordinator, 'SwitchController', controllers):
            node.snapshot['arms']['left']['controllers'] = [
                {'name': 'left_joint_trajectory_controller', 'state': 'inactive', 'claimed_interfaces': []}]
            node.switch('left', False)
            self.assertEqual(calls[0][1].deactivate_controllers, ['left_joint_trajectory_controller'])
            self.assertEqual(calls[0][1].activate_controllers, [])
            self.assertEqual(calls[0][1].strictness, 2); self.assertEqual(calls[0][1].timeout.sec, 5)
            node.snapshot['arms']['left']['controllers'] = [
                {'name': 'left_joint_trajectory_controller', 'state': 'inactive', 'claimed_interfaces': []},
                {'name': 'left_gripper_controller', 'state': 'inactive', 'claimed_interfaces': []}]
            node.switch('left', True)
            self.assertEqual(calls[1][1].activate_controllers,
                             ['left_joint_trajectory_controller', 'left_gripper_controller'])

    def test_switch_requires_the_trajectory_controller(self):
        node = self.power_node()
        node.snapshot['arms']['left']['controllers'] = [
            {'name': 'left_gripper_controller', 'state': 'inactive', 'claimed_interfaces': []}]
        node.call = Mock()
        controllers = types.SimpleNamespace(Request=switch_controller_request)
        with patch.object(real_coordinator, 'SwitchController', controllers):
            with self.assertRaises(RuntimeError) as raised: node.switch('left', False)
        self.assertEqual(str(raised.exception), '缺少轨迹控制器')
        node.call.assert_not_called()                            # nothing may reach ROS without the JTC

    # Fix round 1 -- the seven failure-scenario cases the controller ordered (plan AMENDMENT 13-19).
    # Each one is load bearing for a safety branch that a mutation survived before.

    def request_power_case(self, reserve=True):
        """A power node whose switch lock is a controllable double for request_power."""
        node = self.power_case()
        gate = Mock(); gate.owner = None
        gate.reserve_power = Mock(return_value=reserve)
        gate.release = Mock(side_effect=lambda owner=None, gate=gate: setattr(gate, 'owner', None))
        gate.current = lambda: gate.owner
        node.gate = gate
        return node

    def hatch_case(self):
        """A power node whose switch lock accepts the escape hatch immediately."""
        node = self.power_case()
        gate = Mock(); gate.owner = None
        # `reserve_power` always says yes here, so the hatch cases built on this fixture (the two
        # `test_force_disable_...` register/cleanup cases) never reach force_disable's refusal or
        # orphan-takeover branches (real_coordinator.py:290-297); those are covered by
        # `test_force_disable_refuses_before_any_ros_state_was_read`,
        # `test_force_disable_takes_over_an_orphan_lock` and `test_force_disable_never_steals_a_live_lock`.
        # The double has to record the owner like the real gate does: `settle` waits for
        # `gate.current() is None`, so a reserve that never names the holder makes the barrier return
        # while the worker is still inside the body (that is how `test_force_disable_de_energizes_...`
        # read `gate.release.call_args` before the finally had run).
        gate.reserve_power = Mock(side_effect=lambda owner, allow_motion=False, gate=gate: (setattr(gate, 'owner', owner), True)[1])
        gate.release = Mock(side_effect=lambda owner=None, gate=gate: setattr(gate, 'owner', None))
        gate.current = lambda: gate.owner
        node.gate = gate
        return node

    def test_request_power_registers_the_operation_as_live_before_the_thread_runs(self):
        node = self.request_power_case()
        done = threading.Event(); observed = []
        def power(op, on):
            # Sampled inside the thread, judged on the main thread: an exception raised here would only
            # kill the worker and the case would still pass.
            observed.append(op['id'] in node.live_ops); done.set()
        node.power = power
        response = types.SimpleNamespace(success=False, message='')
        node.request_power('left', False, response)
        self.assertTrue(done.wait(5), 'request_power 必须启动上下电线程')
        self.assertEqual(observed, [True],
                         '闸门一旦被本操作持有，它就必须在起线程之前已经登记进 live_ops')
        self.assertTrue(response.success)

    def test_force_disable_registers_the_operation_as_live_before_the_thread_runs(self):
        node = self.hatch_case()
        done = threading.Event(); observed = []
        def disable(op):
            # Sampled inside the thread, judged on the main thread: an exception raised here would only
            # kill the worker and the case would still pass.
            try:
                observed.append(op['id'] in node.live_ops)
                self.assertIn(op['id'], node.live_ops)   # 进入线程体时，本操作必须已经登记
            finally:
                done.set()
        node.disable_hardware_only = disable
        response = types.SimpleNamespace(success=False, message='')
        node.force_disable('left', response)
        self.assertTrue(done.wait(5), 'force_disable 必须启动断电线程')
        self.assertEqual(observed, [True],
                         '逃生通道一旦持有闸门，它就必须在起线程之前已经登记进 live_ops')
        self.assertTrue(response.success)

    def test_force_disable_leaves_no_live_operation_behind_when_the_thread_cannot_start(self):
        # The escape hatch's failure cleanup (real_coordinator.py:309-310: discard, then hand the lock
        # back, then re-raise): a registration whose thread never started would make the hatch refuse
        # itself for good, so both halves of that cleanup are load-bearing.
        node = self.hatch_case()
        node.phase = Mock(side_effect=RuntimeError('boom'))   # 起线程之前就炸
        response = types.SimpleNamespace(success=False, message='')
        with self.assertRaises(RuntimeError):
            node.force_disable('left', response)
        self.assertEqual(node.live_ops, set(), '登记了却没起线程的痕迹必须清掉')
        self.assertTrue(node.gate.release.called, '既然已经拿到闸门，异常路径就必须把它还给闸门')
        self.assertEqual(node.gate.release.call_args[0][0], node.gate.reserve_power.call_args[0][0])
        self.assertFalse(response.success)

    def test_request_power_leaves_no_live_operation_behind_when_it_is_refused(self):
        refused = self.request_power_case(reserve=False)
        response = types.SimpleNamespace(success=False, message='')
        refused.request_power('left', False, response)
        self.assertFalse(response.success)
        self.assertEqual(refused.live_ops, set())        # 闸门没拿到，就不许留下登记
        refused.gate.release.assert_not_called()

        broken = self.request_power_case()
        broken.phase = Mock(side_effect=RuntimeError('boom'))
        with self.assertRaises(RuntimeError):
            broken.request_power('left', False, types.SimpleNamespace(success=False, message=''))
        self.assertEqual(broken.live_ops, set(), '登记了却没起线程的痕迹必须清掉')
        self.assertTrue(broken.gate.release.called, '既然已经拿到闸门，异常路径就必须把它还给闸门')
        self.assertEqual(broken.gate.release.call_args[0][0], broken.gate.reserve_power.call_args[0][0])

    def test_power_off_still_homes_when_the_other_arm_is_powered_off(self):
        node = self.power_case(state='on')
        node.snapshot['arms']['right']['state'] = 'off'   # 左臂仍通电：判的是被控臂自己
        node.phase = lambda op, stage, error='': node.calls.append(('stage', stage, error))
        node.joints = Mock(); node.joints.pose.return_value = {n: .3 for n in joint_names('left')}
        node.joints.stationary.return_value = True
        def read_state():
            if ('hardware', 'left', False) in node.calls: node.snapshot['arms']['left']['state'] = 'off'
            return ({}, types.SimpleNamespace(limits={}))
        node.read_state = read_state
        node.plan_to = Mock(return_value=('prepared', trajectory('left'),
                                          {n: .3 for n in ARM_JOINTS['left']},
                                          types.SimpleNamespace(limits={}), 1.0))
        node.run_plan = Mock()
        node.switch = lambda arm, on: node.calls.append(('switch', arm, on))
        node.set_hardware = lambda arm, on: node.calls.append(('hardware', arm, on))
        node.wait_at = Mock(); node.latch = Mock()
        node.power({'id': 'op', 'arm': 'left', 'target': 'off'}, False)
        node.plan_to.assert_called_once(); node.run_plan.assert_called_once()   # D25 ②：警示之后照常归零
        homing = [c for c in node.calls if c[0] == 'stage' and c[1] == 'homing']
        warned = [c for c in homing if '姿态不可信' in str(c[2])]
        self.assertEqual(len(warned), 1)                              # 警示如实报出，但不跳过运动
        self.assertIn('另一臂处于断电状态', warned[0][2])
        # 警示只有一次 phase 写入：紧跟一次 `phase(op, 'homing')` 会把 error 清成 ''，而前端每阶段
        # 变化只记一行，两次同阶段落在同一发布窗口里 ⇒ 操作记录里永远看不到这条警示（D25 ② 落空）。
        self.assertEqual(len(homing), 1)
        self.assertIn(('switch', 'left', False), node.calls)          # 归零照做，断电也不省
        self.assertIn(('hardware', 'left', False), node.calls)
        self.assertIn(('stage', 'done', ''), node.calls)
        node.latch.assert_not_called()                                # 警示不是故障

    def test_force_disable_de_energizes_when_stationary_cannot_be_confirmed(self):
        node = self.hatch_case()
        ops = []
        def phase(op, stage, error=''):
            ops.append(op['id']); node.calls.append(('stage', stage, error))
        node.phase = phase
        node.wait_still_real = Mock(side_effect=TimeoutError('未取得连续静止且新鲜的关节反馈，结果待核实'))
        node.switch = lambda arm, on: node.calls.append(('switch', arm, on))
        node.set_hardware = Mock(side_effect=lambda arm, on: node.calls.append(('hardware', arm, on)))
        response = types.SimpleNamespace(success=False, message='')
        node.force_disable('left', response)
        self.assertTrue(self.settle(node, lambda: node.set_hardware.called))
        self.assertIn(('hardware', 'left', False), node.calls)        # 确认不了静止也必须能断电
        self.assertIn(('stage', 'done', ''), node.calls)
        self.assertIsNone(node.snapshot.get('latched_error'))         # 成功断电清 latch（唯一路径）
        self.assertEqual(node.gate.release.call_args[0][0], ops[0])   # 逃生通道必须放手切换锁

    def test_force_disable_arms_a_bounded_deadline(self):
        node = self.hatch_case()
        armed = []
        def wait_still_real(arm, op, stage, deadline):
            armed.append(deadline - time.monotonic())                 # 位置参数按实现签名
        node.wait_still_real = wait_still_real
        node.switch = Mock(); node.set_hardware = Mock()
        response = types.SimpleNamespace(success=False, message='')
        node.force_disable('left', response)
        self.assertTrue(self.settle(node, lambda: node.set_hardware.called))
        self.assertTrue(armed, '逃生通道线程必须自己设 deadline，否则 wait_still_real 无从取上限')
        self.assertLessEqual(armed[0], 30.001)

    def test_read_state_rejects_a_missing_trajectory_controller(self):
        entries = [types.SimpleNamespace(name='%s_gripper_controller' % a, state='inactive',
                                         claimed_interfaces=[]) for a in ('left', 'right')]
        node = self.read_state_node(entries)
        # 只有夹爪控制器：没有可切换的轨迹控制器，沉默才是真正的故障（与第 8 条 inactive 正向用例成对）
        with self.assertRaisesRegex(ValueError, '轨迹控制器缺失：left'):
            self.read_state_call(node)

    def test_parked_pose_is_recorded_before_homing_moves_the_arm(self):
        node = self.power_case()
        node.joints = Mock(); node.joints.pose.return_value = {n: .3 for n in joint_names('left')}
        node.joints.stationary.return_value = True
        def read_state():
            if ('hardware', 'left', False) in node.calls: node.snapshot['arms']['left']['state'] = 'off'
            return ({}, types.SimpleNamespace(limits={}))
        node.read_state = read_state
        # Element 4 is the duration budget_motion reads: the homing step faults without it.
        node.plan_to = lambda arm, target, timeout=20: ('prepared', None, None, None, 1.)
        def run_plan(prepared, deadline):
            node.calls.append(('run', prepared))
            # 归零真的动了机械臂：之后适配器读到的就是零位。
            node.joints.pose.return_value = {n: 0. for n in ARM_JOINTS['left']}
        node.run_plan = run_plan
        node.switch = lambda arm, on: node.calls.append(('switch', arm, on))
        node.set_hardware = lambda arm, on: node.calls.append(('hardware', arm, on))
        node.wait_at = Mock()
        node.power({'id': 'op', 'arm': 'left', 'target': 'off'}, False)
        recorded = node.parked.write.call_args[0][1]
        self.assertEqual(set(recorded), set(ARM_JOINTS['left']))
        for name, value in recorded.items():
            self.assertAlmostEqual(value, .3, places=7,
                                   msg='记录的是归零之前的姿态，不是归零之后的 %s' % name)

    def power_on_case(self, record=True):
        """A powered-off left arm that is about to be switched on, plus a live parked record.

        Two fixture laws, both learned the hard way:
        * the record stays in this fixture on purpose: with a record present the power-on flow must
          still perform no restore motion at all (no plan, no run, no clear) -- D32;
        * ``read_state`` follows the commands: before ``set_hardware('left', True)`` is issued it must
          still answer ``'off'`` (step 1 would otherwise return immediately), and the final re-read
          before ``done`` must answer ``'on'`` (otherwise the final state check latches).
        """
        node = self.power_case(state='off')
        node.phase = lambda op, stage, error='': node.calls.append(('stage', stage, error))
        node.joints = Mock(); node.joints.pose.return_value = {n: 0. for n in joint_names('left')}
        node.joints.stationary.return_value = True
        limits = {n: (-1., 1., 1.) for n in ARM_JOINTS['left']}
        def read_state():
            if ('hardware', 'left', True) in node.calls: node.snapshot['arms']['left']['state'] = 'on'
            return ({}, types.SimpleNamespace(limits=limits))
        node.read_state = read_state
        node.set_hardware = lambda arm, on: node.calls.append(('hardware', arm, on))
        node.switch = lambda arm, on: node.calls.append(('switch', arm, on))
        node.wait_at = Mock(return_value=None)   # 只覆盖 waiting_home：回位删掉后上电只等这一次
        node.plan_to = Mock(return_value=('prepared', trajectory('left'),
                                          {n: .3 for n in ARM_JOINTS['left']},  # never node.model: no model here
                                          types.SimpleNamespace(limits=limits), 1.0))
        node.run_plan = Mock()
        node.parked.read.return_value = ({'pose': {n: .3 for n in ARM_JOINTS['left']}, 'at': 1.}
                                         if record else None)
        return node

    @staticmethod
    def stage_text(node):
        """Every phase message this run produced; call records carry non-strings in slot 2."""
        return ''.join(str(c[2]) for c in node.calls if c[0] == 'stage')

    def test_power_on_never_plans_or_executes_a_restore(self):
        # 记录存在也不再被消费：上电只在官方驱动回零后停在零位（D32）
        node = self.power_on_case()
        node.power({'id': 'op', 'arm': 'left', 'target': 'on'}, True)
        node.plan_to.assert_not_called(); node.run_plan.assert_not_called()
        node.parked.clear.assert_not_called()
        self.assertFalse(node.snapshot.get('latched_error'))
        self.assertIn(('stage', 'done', ''), node.calls)
        stages = [c[1] for c in node.calls if c[0] == 'stage']
        for stage in ('restoring', 'verifying_restore', 'verifying_restore_stop',
                      'restore_incomplete'):
            self.assertNotIn(stage, stages, stage)

    def test_power_on_latches_when_the_arm_still_reads_inactive_after_the_switch(self):
        # 与下电分支的 '最终状态核验失败' 同构：done 只有在真的读到该臂已激活时才能发出
        node = self.power_on_case()
        node.read_state = lambda: ({}, types.SimpleNamespace(
            limits={n: (-1., 1., 1.) for n in ARM_JOINTS['left']}))   # 永远读回 'off'
        node.power({'id': 'op', 'arm': 'left', 'target': 'on'}, True)
        self.assertIn(('hardware', 'left', True), node.calls)
        self.assertIn(('switch', 'left', True), node.calls)
        self.assertNotIn(('switch', 'left', False), node.calls)        # 失败也不许停控制器
        self.assertNotIn(('hardware', 'left', False), node.calls)      # 失败也不许断电
        self.assertIn('最终状态核验失败', node.snapshot['latched_error'])
        self.assertEqual([c[1] for c in node.calls if c[0] == 'stage'][-1], 'fault')
        # D12：只有结果未知（TimeoutError）才保留切换锁（见 ros/test_real_workflow.py:598 那条）。
        # 这里的失败是 RuntimeError，结果已知，锁必须放掉，否则操作员被闩锁和锁双重挡住。
        self.assertIsNone(node.gate.current())

    def test_power_on_warns_on_the_first_motion_when_the_other_arm_is_powered_off(self):
        # D25 ②：警示必须挂在第一次运动那一次写上，而且必须当场发布（紧随其后的 done 会顶掉它）
        node = self.power_on_case()
        node.snapshot['arms']['right']['state'] = 'off'
        publishes = []
        node.publish_status = Mock(
            side_effect=lambda: publishes.append(node.snapshot['operation']['error']))
        real_phase = real_coordinator.RealCoordinator.phase
        def phase(op, stage, error=''):
            node.calls.append(('stage', stage, error))
            real_phase(node, op, stage, error)
        node.phase = phase
        node.power({'id': 'op', 'arm': 'left', 'target': 'on'}, True)
        stages = [(c[1], str(c[2])) for c in node.calls if c[0] == 'stage']
        self.assertEqual([s for s, _ in stages].count('activating_hardware'), 1,
                         '同 stage 只许写一次，否则警示会被空 error 覆盖')
        first = [t for s, t in stages if s == 'activating_hardware'][0]
        self.assertIn('另一臂处于断电状态', first)
        self.assertIn('姿态不可信', first)
        self.assertTrue(any('姿态不可信' in str(t) for t in publishes), '警示必须立即发布')
        self.assertFalse(node.snapshot.get('latched_error'))
        self.assertIn(('stage', 'done', ''), node.calls)

    def test_power_on_waits_for_zero_before_enabling_controllers(self):
        node = self.power_case(state='off')
        node.joints = JointWindow()
        names = joint_names('left')
        now = time.monotonic()
        for i in range(151):
            node.joints.update(names, [0.] * len(names), [0.] * len(names), now - (150 - i) * .01)
        # P20.5：这条用例的名字就是「等零」，所以它必须真的钉住那次等零 —— 原来只断言阶段名顺序，
        # 删掉那一调用它仍然全绿。让 Mock 转发给真实实现：既记录调用（第一次调用的目标必须是
        # zero_target('left')），又保留它原本真的会等的行为（真实 JointWindow 已有完整零位静止历史）。
        real_wait_at = node.wait_at
        node.wait_at = Mock(side_effect=lambda *args, **kwargs: real_wait_at(*args, **kwargs))
        def fake_read_state():   # 状态跟着命令走：`set_hardware(left, True)` 发出**之前**必须仍报 'off'
            if ('hardware', 'left', True) in node.calls:
                node.snapshot['arms']['left']['state'] = 'on'
            return ({}, types.SimpleNamespace(limits={}))
        node.read_state = fake_read_state
        node.set_hardware = lambda arm, on: node.calls.append(('hardware', arm, on))
        node.switch = lambda arm, on: node.calls.append(('switch', arm, on))
        node.plan_to = Mock(side_effect=AssertionError('power-on must never plan a motion'))
        node.run_plan = Mock()
        node.parked.read.return_value = None
        # Continue receiving feedback during the final stillness check, as ROS
        # would; a frozen history would go stale and fault after controller activation.
        clock_now = [now + .009]
        def sleep(seconds):
            clock_now[0] += seconds
            node.joints.update(names, [0.] * len(names), [0.] * len(names), clock_now[0])
        clock = types.SimpleNamespace(monotonic=lambda: clock_now[0], sleep=sleep)
        with patch.object(real_coordinator, 'time', clock):
            node.power({'id': 'op', 'arm': 'left', 'target': 'on'}, True)
        self.assertLess(node.calls.index(('hardware', 'left', True)),
                        node.calls.index(('switch', 'left', True)))
        stages = [c[1] for c in node.calls if c[0] == 'stage']
        # The driver homes the arm the instant it is activated, so the controller must not be
        # switched on until that motion has settled -- swapping steps 3 and 4 is a real bug.
        self.assertLess(stages.index('waiting_home'), stages.index('activating_controllers'))
        self.assertLess(stages.index('activating_controllers'), stages.index('verifying_ready'))
        node.plan_to.assert_not_called()          # 无记录 -> 停在零位
        self.assertEqual(node.wait_at.call_count, 1)            # 上电只等一次：等零。回位删掉后没有第二次等待
        self.assertEqual(node.wait_at.call_args_list[0][0][1], zero_target('left'))
        self.assertIn(('stage', 'done'), node.calls)
        self.assertFalse(node.snapshot.get('latched_error'))

    def test_power_on_continues_when_the_driver_homes_a_little_off_zero(self):
        # D26 ①: the official driver homes by position control, so a gravity-loaded joint can settle
        # a few degrees off zero instead of exactly on it. Within 0.3 rad (~17 degrees) the flow has
        # to continue and report the deviation -- latching that left the page unable to power on.
        node = self.power_on_case()
        node.joints.pose.return_value = {n: .1 for n in joint_names('left')}   # 0.1 rad <= 0.3 rad
        node.joints.stationary.return_value = True
        def wait_at(arm, target, tolerance, op, stage, deadline, timeout):
            node.calls.append(('wait', stage))
            if stage == 'waiting_home': raise TimeoutError('超时未确认到达waiting_home目标位置')
        node.wait_at = wait_at
        node.power({'id': 'op', 'arm': 'left', 'target': 'on'}, True)
        self.assertIn(('switch', 'left', True), node.calls)        # 继续了：控制器照常启用
        self.assertFalse(node.snapshot.get('latched_error'))       # 偏差在容差内不是故障
        stages = [(c[1], str(c[2])) for c in node.calls if c[0] == 'stage']
        # I1/I2：偏差文本不能挂在 'waiting_home' 上（那是同一 stage 的第二次写，会被立刻覆盖），
        # 必须挂到之后不会再被同 stage 覆盖的那一次写上。
        self.assertEqual([s for s, _ in stages].count('waiting_home'), 1,
                         '等零阶段只许写一次：第二次写会把偏差文本盖掉')
        deviation = [t for s, t in stages if s == 'activating_controllers']
        self.assertEqual(len(deviation), 1)
        self.assertIn('未在 8 秒内', deviation[0])                 # I2 ③：偏差警示必须写出来
        self.assertIn('已按静止状态继续', deviation[0])
        self.assertIn('+0.100', deviation[0])                      # 偏差如实报出，不许隐藏
        node.plan_to.assert_not_called()                           # D32：继续之后也不再规划任何回位运动
        node.run_plan.assert_not_called()
        node.parked.clear.assert_not_called()                      # 记录只是诊断产物，上电不消费也不清除

    def test_power_on_still_latches_when_the_arm_stops_far_from_zero(self):
        # D26 ③: standing still is not enough -- further than 0.3 rad the result stays unknown.
        node = self.power_on_case()
        node.joints.pose.return_value = {n: .5 for n in joint_names('left')}   # 0.5 rad > 0.3 rad
        node.joints.stationary.return_value = True
        def wait_at(arm, target, tolerance, op, stage, deadline, timeout):
            node.calls.append(('wait', stage))
            if stage == 'waiting_home': raise TimeoutError('超时未确认到达waiting_home目标位置')
        node.wait_at = wait_at
        node.power({'id': 'op', 'arm': 'left', 'target': 'on'}, True)
        self.assertIn('超时未确认到达waiting_home目标位置', node.snapshot.get('latched_error') or '')
        self.assertNotIn(('switch', 'left', True), node.calls)     # 不许启用控制器
        self.assertNotIn(('stage', 'activating_controllers', ''), node.calls)
        self.assertEqual(node.gate.current(), 'op')                # D12：结果未知保留切换锁

    def test_power_on_keeps_the_unknown_verdict_while_the_arm_is_still_moving(self):
        # D26 ②: motion after the timeout is an unknown result whatever the pose says.
        node = self.power_on_case()
        node.joints.pose.return_value = {n: 0. for n in joint_names('left')}
        node.joints.stationary.return_value = False
        def wait_at(arm, target, tolerance, op, stage, deadline, timeout):
            node.calls.append(('wait', stage))
            if stage == 'waiting_home': raise TimeoutError('超时未确认到达waiting_home目标位置')
        node.wait_at = wait_at
        node.power({'id': 'op', 'arm': 'left', 'target': 'on'}, True)
        self.assertIn('超时未确认到达waiting_home目标位置', node.snapshot.get('latched_error') or '')
        self.assertNotIn(('switch', 'left', True), node.calls)
        self.assertNotIn(('stage', 'activating_controllers', ''), node.calls)
        self.assertEqual(node.gate.current(), 'op')

    def test_latched_error_carries_the_way_out(self):
        # D27: a latch greys out both power buttons (canPower needs no latched_error), so the message
        # itself has to name the way out -- otherwise the operator is simply stuck.
        node = self.power_case()
        node.joints = Mock(); node.joints.stationary.return_value = True
        node.wait_still_real = Mock(side_effect=TimeoutError('未取得连续静止且新鲜的关节反馈，结果待核实'))
        node.switch = Mock(); node.set_hardware = Mock()
        node.read_state = lambda: ({}, types.SimpleNamespace(limits={}))
        node.power({'id': 'op', 'arm': 'left', 'target': 'off'}, False)
        text = node.snapshot.get('latched_error') or ''
        self.assertIn('未取得连续静止且新鲜的关节反馈，结果待核实', text)   # 原错误文本一字不改
        self.assertIn('force_disable', text)                            # 出路写在闩锁文案里
        self.assertIn('~/openarm-web-ros/start-real.sh', text)
        self.assertFalse(node.snapshot['ready'])
        self.assertEqual(node.gate.current(), 'op')                     # 闩锁不顺手放锁

    def test_power_off_homing_also_extends_the_switch_deadline(self):
        # D23/D32: with the power-on restore deleted, the power-off homing plan is the ONLY automatic
        # motion left, so this case is the one that pins the budget extension (its former power-on
        # counterpart was deleted together with the restore). Deleting the budget_motion call on this
        # path would leave every other case green, so without this the homing budget could be dropped
        # silently -- and homing from an arbitrary pose is exactly where a long trajectory shows up.
        def arm_reads_off_once_hardware_went_inactive(target):
            # ROS reflects the switch-off: once the hardware component went inactive the arm reads
            # back as powered off, which is what the final state check (step 10) confirms.
            def read_state():
                if ('hardware', 'left', False) in target.calls:
                    target.snapshot['arms']['left']['state'] = 'off'
                return ({}, types.SimpleNamespace(limits={}))
            return read_state
        limits = {n: (-1., 1., 1.) for n in ARM_JOINTS['left']}
        node = self.power_case()
        node.joints = Mock(); node.joints.pose.return_value = {n: .3 for n in joint_names('left')}
        node.joints.stationary.return_value = True
        node.read_state = arm_reads_off_once_hardware_went_inactive(node)
        node.plan_to = Mock(return_value=('m', 'd', {}, types.SimpleNamespace(limits=limits), 60.))
        node.run_plan = Mock()
        node.switch = lambda arm, on: node.calls.append(('switch', arm, on))
        node.set_hardware = lambda arm, on: node.calls.append(('hardware', arm, on))
        node.wait_at = Mock()
        started = time.monotonic()
        node.power({'id': 'op', 'arm': 'left', 'target': 'off'}, False)
        node.run_plan.assert_called_once()
        self.assertGreaterEqual(node.run_plan.call_args[0][1], started + 60 + 15 - 1)  # 不是 now + 30
        self.assertFalse(node.snapshot.get('latched_error'))
        # The 30 s switch budget stays a floor here too: short homing must not shrink it back down.
        short = self.power_case()
        short.joints = Mock(); short.joints.pose.return_value = {n: .3 for n in joint_names('left')}
        short.joints.stationary.return_value = True
        short.read_state = arm_reads_off_once_hardware_went_inactive(short)
        short.plan_to = Mock(return_value=('m', 'd', {}, types.SimpleNamespace(limits=limits), .1))
        short.run_plan = Mock()
        short.switch = lambda arm, on: short.calls.append(('switch', arm, on))
        short.set_hardware = lambda arm, on: short.calls.append(('hardware', arm, on))
        short.wait_at = Mock()
        started_short = time.monotonic()
        short.power({'id': 'op', 'arm': 'left', 'target': 'off'}, False)
        short.run_plan.assert_called_once()
        self.assertGreaterEqual(short.run_plan.call_args[0][1], started_short + 30)

    def test_power_off_clears_the_previous_stop_request_before_planning(self):
        # P20.1（Important I1）：`request_stop()` 把 `stop_requested` 置真，外层 latch 处理也会调它，
        # 而 `check_path` 见到真就对每个轨迹点返回 False ⇒ 规划自动运动之前不复位这个标志，就是「任何
        # 一次闩锁（或按过一次停止）之后的第一次运动静默跳过，日志却写成规划阶段失败」。D32 之后唯一
        # 还会规划自动运动的只剩归零，所以这条用例改钉下电分支。
        node = self.power_case(state='on')
        node.stop_requested = True      # 上一轮被闩锁或按过停止：标志留给下一次下电
        node.phase = lambda op, stage, error='': node.calls.append(('stage', stage, error))
        node.joints = Mock(); node.joints.pose.return_value = {n: .3 for n in joint_names('left')}
        node.joints.stationary.return_value = True
        def read_state():
            if ('hardware', 'left', False) in node.calls: node.snapshot['arms']['left']['state'] = 'off'
            return ({}, types.SimpleNamespace(limits={}))
        node.read_state = read_state
        node.switch = lambda arm, on: node.calls.append(('switch', arm, on))
        node.set_hardware = lambda arm, on: node.calls.append(('hardware', arm, on))
        node.wait_at = Mock(); node.latch = Mock()
        limits = {n: (-1., 1., 1.) for n in ARM_JOINTS['left']}
        seen = []
        def plan_to(arm, target):
            seen.append(('plan_to', node.stop_requested))
            # 替身照 `check_path` 的真实语义走：标志为真时 `plan_to` 真的会抛这条（见
            # ros/real_coordinator.py 的 check_path + '轨迹复核被停止请求中断'）。用裸 Mock 的话，
            # 缺陷下也照样吞得下去，这条用例就不会红。
            if node.stop_requested:
                raise RuntimeError('轨迹复核被停止请求中断')
            return ('prepared', trajectory('left'), {n: .3 for n in ARM_JOINTS['left']},
                    types.SimpleNamespace(limits=limits), 1.0)
        node.plan_to = Mock(side_effect=plan_to)
        def run_plan(prepared, deadline):
            seen.append(('run_plan', node.stop_requested))
        node.run_plan = Mock(side_effect=run_plan)
        node.power({'id': 'op', 'arm': 'left', 'target': 'off'}, False)
        node.plan_to.assert_called_once()
        node.run_plan.assert_called_once()                        # 缺陷下归零会被吞掉 ⇒ 这条红
        self.assertEqual(seen, [('plan_to', False), ('run_plan', False)])   # 规划与执行时标志已复位
        self.assertIs(node.stop_requested, False)
        self.assertFalse(node.snapshot.get('latched_error'))
        self.assertIn(('stage', 'done', ''), node.calls)

    def test_power_on_returns_immediately_when_the_arm_is_already_on(self):
        # P20.2：已上电早退（`ros/real_coordinator.py` 上电分支第 1 步）得有用例守着 —— 删掉它时
        # 这里会对已经通电的臂再发一次 set_hardware(True)，甚至拿保留的记录去回位。
        node = self.power_case(state='on')      # 该臂本来就在 'on'
        node.read_state = lambda: ({}, types.SimpleNamespace(limits={}))
        node.set_hardware = lambda arm, on: node.calls.append(('hardware', arm, on))
        node.switch = lambda arm, on: node.calls.append(('switch', arm, on))
        node.wait_at = Mock()
        node.plan_to = Mock(); node.run_plan = Mock()
        node.power({'id': 'op', 'arm': 'left', 'target': 'on'}, True)
        self.assertIn(('stage', 'done'), node.calls)              # 直接完成，不是走了完整流程（power_case 记二元组）
        self.assertNotIn(('hardware', 'left', True), node.calls)  # 已经通电，不许再发一次激活
        self.assertNotIn(('switch', 'left', True), node.calls)    # 控制器本来就在跑
        node.wait_at.assert_not_called()
        node.plan_to.assert_not_called(); node.run_plan.assert_not_called()
        node.parked.clear.assert_not_called()                     # 记录只是诊断产物：上电不读它、也不清除它
        self.assertFalse(node.snapshot.get('latched_error'))

    def test_power_on_failure_never_stops_controllers_or_de_energizes(self):
        # D22 最后一句：失败（这里是等零超时且该臂仍在动）不许停控制器、不许断电 —— 停控制器与
        # 断电只属于下电流程与逃生通道。把失败分支改成「先停控制器再断电」时这条必须红。
        node = self.power_on_case()
        # D26 的放宽只在「静止且在 0.3 rad 内」生效（ros/real_coordinator.py:431-448）；仍在动时
        # 保持旧的「结果未知」判定，失败才真的落在闩锁上，否则这条用例会走成「带偏差继续」。
        node.joints.stationary.return_value = False
        node.wait_at = Mock(side_effect=TimeoutError('未取得连续静止且新鲜的关节反馈'))
        node.power({'id': 'op', 'arm': 'left', 'target': 'on'}, True)
        self.assertIn(('hardware', 'left', True), node.calls)
        self.assertNotIn(('switch', 'left', True), node.calls)
        self.assertNotIn(('switch', 'left', False), node.calls)
        self.assertNotIn(('hardware', 'left', False), node.calls)
        self.assertIn('未取得连续静止且新鲜的关节反馈', node.snapshot['latched_error'])
        self.assertEqual([c[1] for c in node.calls if c[0] == 'stage'][-1], 'fault')
        self.assertEqual(node.gate.current(), 'op')                # D12：结果未知（TimeoutError）保留切换锁

    def run_plan_case(self, duration=1., status=4, value=1):
        """A node plus a prepared five-tuple that drives the real `run_plan` step by step."""
        node, goal, handle, pose = self.execution_case()
        message = goal.request.trajectory
        data = trajectory('left')
        model = types.SimpleNamespace(limits={n: (-3., 3., 1.) for n in ARM_JOINTS['left']})
        node.model = model
        node.read_state = lambda: (dict(pose), model)
        node.pose = lambda: dict(pose)
        outcome = types.SimpleNamespace(error_code=types.SimpleNamespace(val=value))
        result = Future(); result.set_result(types.SimpleNamespace(status=status, result=outcome))
        handle.get_result_async = lambda: result
        prepared = (message, data, dict(pose), model, duration)
        return node, prepared, handle, result

    def wait_for(self, predicate, seconds=12):
        """Wait for a predicate without `settle`'s extra "the switch lock is free again" condition.

        A handover that never arrives (P24.2 后半) leaves the dead motion op as the gate owner by
        design, so the lock-release barrier can never come true there even though the hatch finished.
        """
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if predicate(): return True
            time.sleep(.01)
        return predicate()

    def drive_run_plan(self, node, prepared, deadline):
        """Drive the real `run_plan` with the rclpy action stub the adapter expects."""
        stub = types.SimpleNamespace(Goal=lambda: types.SimpleNamespace(trajectory=None))
        with patch.object(real_coordinator, 'ExecuteTrajectory', stub):
            return node.run_plan(prepared, deadline)

    def test_run_plan_registers_the_handle_so_a_stop_request_can_cancel_it(self):
        # P24.1 ①: without `attach_goal(pending, identity)` the internal trajectory is invisible to
        # `request_stop()`, so a stop request could not cancel it. Drop that registration and this
        # case goes red (downstream stays None and cancel_goal_async is never called).
        node, prepared, handle, result = self.run_plan_case()
        seen = []
        def done():
            if not seen:
                seen.append(node.downstream)
                node.request_stop()          # 停止请求必须能摸到这个 handle
            return True
        handle.get_result_async = lambda: types.SimpleNamespace(done=done, result=result.result)
        self.drive_run_plan(node, prepared, time.monotonic() + 30)
        self.assertEqual(seen, [handle], '拿到 handle 后必须登记成 downstream，否则 request_stop 取消不到内部轨迹')
        handle.cancel_goal_async.assert_called_once()
        self.assertIsNone(node.downstream, 'P24.1 ④：run_plan 收尾必须把 downstream 还回去')

    def test_run_plan_checks_readiness_while_the_trajectory_runs(self):
        # P24.1 ②③: the wait loop has to re-check the readiness window (and read the pose) every
        # round, cancel the goal and report an unknown result. Delete those guards and this is green
        # by accident -- the trajectory would just run on with a stale state.
        node, prepared, handle, result = self.run_plan_case()
        polls = []
        def done():
            polls.append(node.snapshot['ready'])
            if len(polls) == 1:
                with node.guard: node.snapshot['ready'] = False   # 运动期间实机状态失效
            return False
        handle.get_result_async = lambda: types.SimpleNamespace(done=done, result=result.result)
        with self.assertRaises(TimeoutError) as caught:
            self.drive_run_plan(node, prepared, time.monotonic() + 30)
        self.assertIn('实机状态失效', str(caught.exception))
        handle.cancel_goal_async.assert_called_once()
        self.assertIsNone(node.downstream)

    def test_run_plan_cancels_before_reporting_an_unknown_result(self):
        # P24.1 ③: 停止请求 / 反馈过期 / 超时三条路都必须先 cancel_goal_async 再抛 TimeoutError（D12
        # 让上层保留切换锁并 latch）。去掉取消这一句时，三条子用例各自报红。
        cases = ('stop', 'feedback', 'timeout')
        for case in cases:
            with self.subTest(case=case):
                node, prepared, handle, result = self.run_plan_case()
                def done(_case=case, _node=node):
                    if _case == 'stop': _node.stop_requested = True
                    if _case == 'feedback': _node.pose = Mock(side_effect=ValueError('关节反馈过期'))
                    return False
                handle.get_result_async = lambda _done=done: types.SimpleNamespace(done=_done, result=result.result)
                deadline = time.monotonic() - 1 if case == 'timeout' else time.monotonic() + 30
                with self.assertRaises(TimeoutError) as caught:
                    self.drive_run_plan(node, prepared, deadline)
                self.assertTrue(str(caught.exception), case)
                handle.cancel_goal_async.assert_called_once()
                self.assertIsNone(node.downstream)

    def test_run_plan_cancels_a_stop_that_arrives_before_the_goal_is_accepted(self):
        # P24.1 ①的时机：停止请求可能早于 goal 被接受，`await_future` 还没返回。那一刻的取消必须
        # 已经由 `pending.add_done_callback(...)` 注册的 `attach_goal` 做掉了 —— 等 `await_future`
        # 返回之后才补的取消（`:599` 那次 `attach_goal` 或等待循环里那次）不算数，那时轨迹可能已经
        # 被接受并开始执行。删掉 `add_done_callback` 或 `await_future` 之后那次 `attach_goal`，本用例
        # 都必须变红（两个登记点各自成立，见 `attaches` 断言）。
        node, prepared, handle, result = self.run_plan_case()
        pending = Future()                                   # 注册回调时还没被接受
        node.action_client.send_goal_async.return_value = pending
        handle.get_result_async = lambda: types.SimpleNamespace(done=lambda: False, result=result.result)
        attaches = []
        real_attach = node.attach_goal
        def attach(future, identity):
            attaches.append(future)
            return real_attach(future, identity)
        node.attach_goal = attach
        def await_future(future, timeout=8):
            node.stop_requested = True                       # 停止请求在 goal 被接受之前就到了
            pending.set_result(handle)                       # 完成 pending：done 回调这一刻就跑
            self.assertTrue(handle.cancel_goal_async.called,
                            '取消必须在 done 回调里发生：await_future 返回前就该已经取消')
            return handle
        node.await_future = await_future
        with self.assertRaises(TimeoutError) as caught:
            self.drive_run_plan(node, prepared, time.monotonic() + 30)
        self.assertIn('轨迹被停止请求取消，结果未知', str(caught.exception))
        self.assertEqual(len(attaches), 2, '两个登记点都要走：done 回调 + await 之后那次 attach_goal')
        self.assertIsNone(node.downstream, 'P24.1 ④：run_plan 收尾必须把 downstream 还回去')

    def handover_gate(self, node, polls_before_handover=None):
        """A gate double with OperationGate's owner/pending rules: a motion op still holds the lock."""
        gate = Mock(); gate.owner = 'motion'; gate.pending = None; gate.polls = []; gate.handed = False
        def reserve_power(owner, allow_motion=False, gate=gate):
            if gate.pending is not None: return False
            if gate.owner is None: gate.owner = owner; return True
            if allow_motion and gate.owner == 'motion': gate.pending = owner; return True
            return False
        def release(owner=None, gate=gate):
            if gate.owner == owner: gate.owner = gate.pending; gate.pending = None
            elif gate.pending == owner: gate.pending = None
        def current(gate=gate):
            gate.polls.append(gate.owner)
            # The handover is the motion op's release, once: `settle` also polls this from the main
            # thread, so a transfer that repeated on every poll would hand the lock back to nobody
            # between the hatch's own polls and make the wait time out.
            if (polls_before_handover is not None and not gate.handed
                    and len(gate.polls) > polls_before_handover):
                gate.handed = True
                release(gate.owner)               # 运动操作终于释放切换锁（owner <- pending）
            return gate.owner
        gate.reserve_power = reserve_power
        gate.release = release
        gate.current = current
        node.gate = gate
        return gate

    def test_force_disable_waits_for_the_motion_lock_handover(self):
        # P24.2: while a motion op still owns the switch lock the hatch must wait for the handover
        # (`gate.current() == op['id']`) before switching hardware off. Skip that wait (the mutation
        # the plan names) and `switch` runs while `pending` is still set -- this case goes red.
        node = self.power_case()
        node.joints = Mock(); node.joints.stationary.return_value = True
        node.phase = lambda op, stage, error='': node.calls.append(('stage', stage, error))
        node.set_hardware = lambda arm, on: node.calls.append(('hardware', arm, on))
        pending_at_switch = []
        node.switch = lambda arm, on: (pending_at_switch.append(node.gate.pending),
                                       node.calls.append(('switch', arm, on)))
        gate = self.handover_gate(node, polls_before_handover=2)
        node.live_ops = {'motion'}
        response = types.SimpleNamespace(success=False, message='')
        node.force_disable('left', response)
        self.assertTrue(self.settle(node, lambda: ('hardware', 'left', False) in node.calls))
        self.assertEqual(pending_at_switch, [None], '交接没完成就断电了：pending 还在（P24.2 没等交接）')
        self.assertEqual(node.gate.current(), None)
        self.assertIn(('stage', 'stopping', ''), node.calls, '交接成功后必须先报 stopping')
        self.assertLess(node.calls.index(('switch', 'left', False)),
                        node.calls.index(('hardware', 'left', False)))

    def test_force_disable_de_energizes_when_the_handover_never_arrives(self):
        # P24.2 后半：交接等不到也必须断电，但要说清「未能确认运动停止」。删掉这条警示文案即红。
        node = self.power_case()
        node.joints = Mock(); node.joints.stationary.return_value = True
        node.phase = lambda op, stage, error='': node.calls.append(('stage', stage, error))
        node.switch = lambda arm, on: node.calls.append(('switch', arm, on))
        node.set_hardware = lambda arm, on: node.calls.append(('hardware', arm, on))
        self.handover_gate(node)                    # 永远不交接
        node.live_ops = {'motion'}
        response = types.SimpleNamespace(success=False, message='')
        with patch.object(real_coordinator, 'HANDOVER_WAIT_S', .3, create=True):
            node.force_disable('left', response)
            self.assertTrue(self.wait_for(lambda: ('hardware', 'left', False) in node.calls))
        self.assertIn(('switch', 'left', False), node.calls, '等不到交接也必须断电')
        self.assertIn(('hardware', 'left', False), node.calls)
        self.assertIn(('stage', 'deactivating_controllers', '未能确认运动停止，直接断电'), node.calls)

    def test_force_disable_reports_the_latch_text_it_cleared(self):
        # P24.3: the hatch is the only path that clears a latch, so it must say which text it cleared
        # (read before the update). Remove that message and this case goes red.
        node = self.hatch_case()
        node.joints = Mock(); node.joints.stationary.return_value = True
        node.phase = lambda op, stage, error='': node.calls.append(('stage', stage, error))
        node.switch = Mock(); node.set_hardware = Mock()
        node.snapshot.update(ready=False, latched_error='执行结果未知，请在 ROS 核实')
        node.force_disable('left', types.SimpleNamespace(success=False, message=''))
        self.assertTrue(self.settle(node, lambda: node.set_hardware.called))
        done = [call for call in node.calls if call[0] == 'stage' and call[1] == 'done']
        self.assertEqual(done, [('stage', 'done', '已清除故障锁存：执行结果未知，请在 ROS 核实')])
        self.assertIsNone(node.snapshot['latched_error'])
        # 没有 latch 时保持原文案（只写 stage），否则页面上会多出一句空话。
        clean = self.hatch_case()
        clean.joints = Mock(); clean.joints.stationary.return_value = True
        clean.phase = lambda op, stage, error='': clean.calls.append(('stage', stage, error))
        clean.switch = Mock(); clean.set_hardware = Mock()
        clean.force_disable('left', types.SimpleNamespace(success=False, message=''))
        self.assertTrue(self.settle(clean, lambda: clean.set_hardware.called))
        self.assertEqual([c for c in clean.calls if c[0] == 'stage' and c[1] == 'done'],
                         [('stage', 'done', '')])

    def test_accept_goal_reads_the_arm_from_the_trajectory_joint_names(self):
        # P24.4: `goal_callback` receives the ExecuteTrajectory.Goal, so the arm must come from the
        # trajectory's joint names. The old double faked a nested plan request, which made
        # `group_name` None for every real goal -- the powered arm was refused with the other one off.
        node = self.power_node()
        node.snapshot['arms']['right']['state'] = 'off'
        self.assertEqual(node.accept_goal(self.goal_request('left')), 1)      # 在电臂的执行照常
        node.gate.release('motion')
        # 前缀规则：只含左臂关节名的轨迹就是左臂，不必凑齐七轴。
        self.assertEqual(node.accept_goal(self.goal_request(joint_names=['openarm_left_joint1'])), 1)
        node.gate.release('motion')
        self.assertEqual(node.accept_goal(self.goal_request('right')), 0)     # 断电臂仍然拒
        self.assertIsNone(node.gate.current())
        # 轨迹说的是右臂，就算旧结构里写着 left_arm，也必须按轨迹判（以轨迹为准）。
        misleading = self.goal_request('right')
        misleading.request = types.SimpleNamespace(motion_plan_request=types.SimpleNamespace(group_name='left_arm'))
        self.assertEqual(node.accept_goal(misleading), 0)

    def test_accept_goal_fails_closed_on_an_empty_or_mixed_trajectory(self):
        # P24.4 后半：空/混臂/未知的关节名读不出臂 ⇒ 退回两臂规则（这里是 fail closed，仍然拒）。
        node = self.power_node()
        node.snapshot['arms']['right']['state'] = 'off'
        malformed = ([], list(ARM_JOINTS['left']) + list(ARM_JOINTS['right']), ['openarm_torso_joint1'],
                     ['openarm_left_joint1', ''])
        for names in malformed:
            with self.subTest(names=names):
                self.assertEqual(node.accept_goal(self.goal_request(joint_names=names)), 0)
                self.assertIsNone(node.gate.current())
        # 两臂都在电时，读不出臂就按两臂规则放行（不是无脑拒绝）。
        both_on = self.power_node()
        self.assertEqual(both_on.accept_goal(self.goal_request(joint_names=[])), 1)

    def test_arrival_check_ignores_a_noisy_gripper(self):
        """实机现场：七关节已经到位，夹爪还在抖 —— 沿用 JointWindow.stationary 会 8 s 超时并闩锁。"""
        node = self.power_case()
        target = zero_target('left')

        class LiveNoisyGripperJoints:
            """七关节样本持续更新且纹丝不动；夹爪样本又吵又抖（泊位后 driver 仍在动它）。"""

            def __init__(self, inner):
                self.inner = inner

            @property
            def samples(self):
                now = time.monotonic()
                data = {name: [(now - 1., self.inner[name], .001),
                               (now - .5, self.inner[name], .001),
                               (now, self.inner[name], .001)] for name in ARM_JOINTS['left']}
                data['openarm_left_finger_joint1'] = [(now - 1., .038, .9), (now - .5, .052, -1.2),
                                                      (now, .044, .7)]
                data['openarm_left_finger_joint2'] = [(now - 1., .21, 3.), (now - .5, .02, -3.),
                                                      (now, .11, 2.)]
                return data

            def pose(self, arm, now):
                values = {name: self.inner[name] for name in ARM_JOINTS[arm]}
                values.update({'openarm_left_finger_joint1': .044, 'openarm_left_finger_joint2': .044})
                return values

            def stationary(self, arm, now, window=1., joint_velocity_tolerance=.01):
                # 冻结实现 coordinator_core.py:77-89 的同一口径：夹爪是 0.0001 rad / 0.001 rad/s。
                data = self.samples
                for name in joint_names(arm):
                    history = data.get(name, [])
                    if not history or now - history[-1][0] > .5: return False
                    start = next((i for i, s in enumerate(history) if s[0] >= now - window - .15),
                                 len(history))
                    rows = history[start:]
                    if len(rows) < 3 or rows[-1][0] - rows[0][0] < window - .001: return False
                    if any(b[0] - a[0] > .5 for a, b in zip(rows, rows[1:])): return False
                    grip = 'finger' in name
                    if max(s[1] for s in rows) - min(s[1] for s in rows) > (.0001 if grip else .001):
                        return False
                    if any(s[2] is not None and abs(s[2]) > (.001 if grip else joint_velocity_tolerance)
                           for s in rows):
                        return False
                return True

        node.joints = LiveNoisyGripperJoints(target)
        # 夹具必须复现实机：夹爪抖动下，旧判据（JointWindow.stationary 口径）判否。
        self.assertFalse(node.joints.stationary('left', time.monotonic(),
                                                joint_velocity_tolerance=STATIONARY_VELOCITY),
                         '夹具没有复现实机：夹爪抖动时旧判据应该判否')
        # 旧实现会在这里等满 2 s 然后抛 TimeoutError；新实现（只看七关节）立刻返回。
        node.wait_at('left', target, ZERO_TOLERANCE, {'id': 'op', 'arm': 'left'},
                     'verifying_home', time.monotonic() + 5., 2.)


class ArrivalVerificationTests(unittest.TestCase):
    def setUp(self):
        self.node = RealCoordinator.__new__(RealCoordinator)
        self.node.joints = JointWindow()
        self.target = zero_target('left')
        self.now = 100.009
        self.clock = types.SimpleNamespace(monotonic=lambda: self.now, sleep=self.advance)

    def advance(self, seconds):
        self.now += seconds

    def feedback(self, offset=0., velocity=0., latest=100.):
        names = joint_names('left')
        for i in range(151):
            self.node.joints.update(names, [offset] * len(names), [velocity] * len(names),
                                    latest - (150 - i) * .01)

    def wait(self):
        with patch.object(real_coordinator, 'time', self.clock):
            self.node.wait_at('left', self.target, ZERO_TOLERANCE, {},
                              'verifying_home', 101., .1)

    def test_arrival_uses_real_feedback_between_poll_ticks(self):
        self.feedback()
        self.wait()
        self.assertEqual(self.now, 100.009)

    def test_timeout_reports_largest_joint_error_and_tolerance(self):
        self.feedback(offset=.08)
        with self.assertRaises(TimeoutError) as caught:
            self.wait()
        message = str(caught.exception)
        for expected in ('verifying_home', 'openarm_left_joint1', '0.08000', '0.05000'):
            self.assertIn(expected, message)

    def test_timeout_distinguishes_missing_feedback_from_target_error(self):
        self.feedback(latest=99.)
        with self.assertRaises(TimeoutError) as caught:
            self.wait()
        self.assertIn('Fresh feedback missing: openarm_left_joint1', str(caught.exception))

    def test_timeout_reports_unsettled_arm_despite_position_in_tolerance(self):
        self.feedback(velocity=.08)
        with self.assertRaises(TimeoutError) as caught:
            self.wait()
        self.assertIn('位置已在容差内', str(caught.exception))
        self.assertIn('静止', str(caught.exception))


if __name__ == '__main__': unittest.main()
