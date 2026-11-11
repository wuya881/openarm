"""Real controller protocol mismatch reproduction; no robot or ROS graph."""
import types
import unittest
from concurrent.futures import Future
from unittest.mock import Mock, patch
import test_real_workflow as workflow
from test_gripper import grip_path
from real_core import PlanStore
import real_coordinator
import time

JTC = 'joint_trajectory_controller/JointTrajectoryController'

class GripperTransportTests(unittest.TestCase):
    def case(self, arm='right', status=4, code=0, arrived=True):
        helper = workflow.RealWorkflowTests()
        node, goal, unused, pose = helper.execution_case(arm)
        data = grip_path(arm); jt = data['joint_trajectory']
        goal.request.trajectory.data = data
        goal.request.trajectory.joint_trajectory = types.SimpleNamespace(joint_names=jt['joint_names'], points=[types.SimpleNamespace(positions=p['positions']) for p in jt['points']])
        pose['openarm_%s_finger_joint1' % arm] = 0.
        model = types.SimpleNamespace(limits={'openarm_%s_finger_joint1' % arm: (0., .044, .02)})
        node.read_state = lambda: (dict(pose), model)
        node.snapshot['arms'] = {a: {'state': 'on', 'controllers': [dict(name=a+'_gripper_controller', state='active', type=JTC, claimed_interfaces=['openarm_%s_finger_joint1/position' % a])]} for a in ('left', 'right')}
        node.plans = PlanStore(); node.plans.save(data, time.monotonic())
        response = types.SimpleNamespace(status=status, result=types.SimpleNamespace(error_code=code, error_string='test controller detail'))
        result = Future(); result.set_result(response)
        def read_result(*args, **kwargs):
            if arrived and status == 4 and code == 0: pose['openarm_%s_finger_joint1' % arm] = .044
            return response
        result.result = read_result
        handle = Mock(accepted=True); handle.get_result_async.return_value = result
        ack = Future(); ack.set_result(handle)
        node.gripper_action_clients = {a: Mock() for a in ('left', 'right')}
        client = node.gripper_action_clients[arm]
        client.wait_for_server.return_value = True; client.send_goal_async.return_value = ack
        # Simulate the installed MoveIt GripperCommand mismatch returning -4.
        node.action_client.send_goal_async.return_value.result().get_result_async.return_value.result().result.error_code.val = -4
        logger = Mock(); node.get_logger = lambda: logger
        return helper, node, goal, client, handle, pose, logger

    def run_case(self, helper, node, goal):
        action = types.SimpleNamespace(Goal=lambda: types.SimpleNamespace(trajectory=None))
        with patch.object(real_coordinator, 'FollowJointTrajectory', action, create=True):
            return helper.execute(node, goal)

    def test_both_grippers_use_their_actual_trajectory_controller_despite_moveit_grippercommand_config(self):
        for arm in ('left', 'right'):
            helper, node, goal, client, handle, pose, logger = self.case(arm)
            result = self.run_case(helper, node, goal)
            self.assertEqual(result.error_code.val, 1)
            goal.succeed.assert_called_once(); client.send_goal_async.assert_called_once()
            self.assertIs(client.send_goal_async.call_args[0][0].trajectory, goal.request.trajectory.joint_trajectory)
            node.action_client.send_goal_async.assert_not_called()
            node.gripper_action_clients['left' if arm == 'right' else 'right'].send_goal_async.assert_not_called()
            self.assertIsNone(node.gate.current())

    def test_controller_failure_and_cancellation_map_back_to_moveit_results_without_power_changes(self):
        for status, code, want in ((6, -4, -4), (6, 0, -4), (4, -5, -4), (5, 0, -7)):
            helper, node, goal, client, handle, pose, logger = self.case(status=status, code=code)
            node.switch = Mock(); node.set_hardware = Mock()
            result = self.run_case(helper, node, goal)
            self.assertEqual(result.error_code.val, want)
            goal.succeed.assert_not_called(); node.switch.assert_not_called(); node.set_hardware.assert_not_called()
            if status == 5: goal.canceled.assert_called_once()
            else: goal.abort.assert_called_once(); self.assertIn('test controller detail', str(logger.error.call_args))

    def test_direct_gripper_still_rejects_uncached_collision_and_stale_start_before_dispatch(self):
        for change in ('uncached', 'collision', 'start'):
            helper, node, goal, client, handle, pose, logger = self.case()
            if change == 'uncached': node.plans.clear()
            if change == 'collision': node.call = lambda *args: types.SimpleNamespace(valid=False)
            if change == 'start': pose['openarm_right_finger_joint1'] = .001
            self.run_case(helper, node, goal)
            goal.abort.assert_called_once(); client.send_goal_async.assert_not_called()
            node.action_client.send_goal_async.assert_not_called()

    def test_cancel_during_gripper_discovery_prevents_dispatch(self):
        helper, node, goal, client, handle, pose, logger = self.case()
        def discover(**kwargs):
            goal.is_cancel_requested = True; node.request_stop(); return True
        client.wait_for_server.side_effect = discover
        result = self.run_case(helper, node, goal)
        self.assertEqual(result.error_code.val, -7); client.send_goal_async.assert_not_called()

    def test_missing_gripper_server_does_not_fall_back_to_wrong_moveit_interface(self):
        helper, node, goal, client, handle, pose, logger = self.case()
        client.wait_for_server.return_value = False
        self.run_case(helper, node, goal)
        goal.abort.assert_called_once(); client.send_goal_async.assert_not_called(); node.action_client.send_goal_async.assert_not_called()

    def test_uncertain_ack_cancels_and_keeps_motion_gate_latched(self):
        helper, node, goal, client, handle, pose, logger = self.case()
        node.await_future = Mock(side_effect=TimeoutError('gripper acknowledgement timeout'))
        self.run_case(helper, node, goal)
        handle.cancel_goal_async.assert_called(); self.assertEqual(node.gate.current(), 'motion')
        self.assertIn('latched_error', node.snapshot)

    def test_controller_change_after_discovery_prevents_gripper_dispatch(self):
        helper, node, goal, client, handle, pose, logger = self.case()
        def discover(**kwargs):
            node.snapshot['generation'] += 1; return True
        client.wait_for_server.side_effect = discover
        self.run_case(helper, node, goal)
        goal.abort.assert_called_once(); client.send_goal_async.assert_not_called()

    def test_running_gripper_receives_stop_and_reports_cancellation(self):
        helper, node, goal, client, handle, pose, logger = self.case()
        pending = Future(); handle.get_result_async.return_value = pending
        def tick(_):
            node.request_stop()
            pending.set_result(types.SimpleNamespace(status=5, result=types.SimpleNamespace(error_code=0, error_string='cancelled')))
        with patch.object(real_coordinator.time, 'sleep', tick):
            result = self.run_case(helper, node, goal)
        handle.cancel_goal_async.assert_called(); goal.canceled.assert_called_once()
        self.assertEqual(result.error_code.val, -7); self.assertIsNone(node.gate.current())

    def test_unrecognised_gripper_controller_type_is_not_admitted(self):
        helper, node, goal, client, handle, pose, logger = self.case()
        node.snapshot['arms']['right']['controllers'][0]['type'] = 'unknown/Controller'
        self.run_case(helper, node, goal)
        goal.abort.assert_called_once(); client.send_goal_async.assert_not_called(); node.action_client.send_goal_async.assert_not_called()

    def test_controller_success_without_measured_arrival_is_failure_not_success(self):
        helper, node, goal, client, handle, pose, logger = self.case(arrived=False)
        node.switch=Mock();node.set_hardware=Mock()
        now=[time.monotonic()]
        def tick(delay): now[0]+=delay
        with patch.object(real_coordinator.time,'monotonic',lambda:now[0]),patch.object(real_coordinator.time,'sleep',tick):
            result=self.run_case(helper,node,goal)
        self.assertEqual(result.error_code.val,-4);goal.succeed.assert_not_called();goal.abort.assert_called_once()
        self.assertIn('openarm_right_finger_joint1',str(logger.error.call_args))
        self.assertIn('44.000',str(logger.error.call_args))
        node.switch.assert_not_called();node.set_hardware.assert_not_called()

    def test_arrival_wait_accepts_late_fresh_position_within_one_millimetre(self):
        helper,node,goal,client,handle,pose,logger=self.case(arrived=False)
        now=[time.monotonic()]
        def tick(delay):
            now[0]+=delay;pose['openarm_right_finger_joint1']=.0437
        with patch.object(real_coordinator.time,'monotonic',lambda:now[0]),patch.object(real_coordinator.time,'sleep',tick):
            result=self.run_case(helper,node,goal)
        self.assertEqual(result.error_code.val,1);goal.succeed.assert_called_once()

    def test_cancel_or_generation_change_during_arrival_never_reports_success(self):
        for change in ('cancel','generation'):
            helper,node,goal,client,handle,pose,logger=self.case(arrived=False)
            now=[time.monotonic()]
            def tick(delay):
                now[0]+=delay
                if change=='cancel': node.stop_requested=True
                else: node.snapshot['generation']+=1
            with patch.object(real_coordinator.time,'monotonic',lambda:now[0]),patch.object(real_coordinator.time,'sleep',tick):
                result=self.run_case(helper,node,goal)
            self.assertEqual(result.error_code.val,-7 if change=='cancel' else -4)
            goal.succeed.assert_not_called()

    def test_controller_success_with_missing_post_execution_feedback_is_failure(self):
        helper,node,goal,client,handle,pose,logger=self.case(arrived=False)
        future=handle.get_result_async.return_value;response=future.result()
        def received(*args,**kwargs):
            node.pose=Mock(side_effect=ValueError('Fresh feedback missing'))
            return response
        future.result=received
        now=[time.monotonic()]
        def tick(delay): now[0]+=delay
        with patch.object(real_coordinator.time,'monotonic',lambda:now[0]),patch.object(real_coordinator.time,'sleep',tick):
            result=self.run_case(helper,node,goal)
        self.assertEqual(result.error_code.val,-4);goal.succeed.assert_not_called()
        self.assertIn('Fresh feedback missing',str(logger.error.call_args))

    def test_state_change_or_cancel_inside_confirmation_pose_cannot_commit_success(self):
        for change in ('generation','ready','cancel'):
            helper,node,goal,client,handle,pose,logger=self.case()
            read=node.pose;count=[0]
            def racing_pose():
                count[0]+=1
                if count[0]==2:
                    if change=='generation': node.snapshot['generation']+=1
                    elif change=='ready': node.snapshot['ready']=False
                    else: goal.is_cancel_requested=True;node.request_stop()
                return read()
            node.pose=racing_pose
            result=self.run_case(helper,node,goal)
            self.assertEqual(result.error_code.val,-7 if change=='cancel' else -4,change)
            goal.succeed.assert_not_called()
            if change=='cancel':goal.canceled.assert_called_once()

    def test_real_joint_window_expiry_after_controller_result_cannot_confirm_arrival(self):
        from coordinator_core import JointWindow,joint_names
        helper,node,goal,client,handle,pose,logger=self.case(arrived=False)
        now=[time.monotonic()];names=joint_names('left')+joint_names('right')
        node.joints=JointWindow();node.joints.update(names,[0.]*16,[],now[0])
        node.pose=real_coordinator.RealCoordinator.pose.__get__(node)
        future=handle.get_result_async.return_value;response=future.result()
        def expired(*args,**kwargs):
            now[0]+=.6;node.snapshot['checked_at']=now[0];return response
        future.result=expired
        def tick(delay):now[0]+=delay
        with patch.object(real_coordinator.time,'monotonic',lambda:now[0]),patch.object(real_coordinator.time,'sleep',tick):
            result=self.run_case(helper,node,goal)
        self.assertEqual(result.error_code.val,-4);goal.succeed.assert_not_called()
        self.assertIn('Fresh feedback missing',str(logger.error.call_args))
