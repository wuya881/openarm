"""Exercise coordinator admission with ROS transport stubs, without a robot."""
import sys
import types
import unittest
from unittest.mock import patch
from unittest.mock import Mock

for name in ['rclpy','rclpy.node','rclpy.executors','rclpy.callback_groups','rclpy.action','controller_manager_msgs.srv','rcl_interfaces.srv','sensor_msgs.msg','std_msgs.msg','std_srvs.srv','moveit_msgs.action']:
    sys.modules.setdefault(name,types.ModuleType(name))
for module,names in {'rclpy.node':['Node'],'rclpy.executors':['MultiThreadedExecutor'],'rclpy.callback_groups':['ReentrantCallbackGroup'],'rclpy.action':['ActionClient','ActionServer'],'controller_manager_msgs.srv':['ListHardwareComponents','ListControllers','SwitchController','SetHardwareComponentState'],'rcl_interfaces.srv':['GetParameters'],'sensor_msgs.msg':['JointState'],'std_msgs.msg':['String'],'std_srvs.srv':['Trigger'],'moveit_msgs.action':['ExecuteTrajectory']}.items():
    for name in names:setattr(sys.modules[module],name,type(name,(),{}))
sys.modules['rclpy.action'].GoalResponse=types.SimpleNamespace(ACCEPT=1,REJECT=0)
sys.modules['rclpy.action'].CancelResponse=types.SimpleNamespace(ACCEPT=1)
import coordinator
from coordinator_core import OperationGate
import threading
import time

class AdmissionTests(unittest.TestCase):
    def test_constructor_respects_ros_node_readonly_clients_property(self):
        base=coordinator.Node
        with patch.object(base,'__init__',lambda self,*args:None), patch.object(base,'clients',property(lambda self:iter(())),create=True), patch.object(base,'create_publisher',Mock(),create=True), patch.object(base,'create_subscription',Mock(),create=True), patch.object(base,'create_client',Mock(),create=True), patch.object(base,'create_service',Mock(),create=True), patch.object(base,'create_timer',Mock(),create=True), patch.object(coordinator,'ActionClient'), patch.object(coordinator,'ActionServer'), patch.object(coordinator,'ServoJog'), patch.object(coordinator.threading,'Thread'):
            node=coordinator.Coordinator()
            self.assertIn('hardware',node.service_clients)
            self.assertEqual(list(node.clients),[])
    def node(self):
        node=coordinator.Coordinator.__new__(coordinator.Coordinator)
        node.guard=threading.RLock();node.gate=OperationGate()
        node.snapshot={'ready':True,'checked_at':time.time(),'generation':0}
        node.request_stop=lambda:None
        return node
    def test_disable_accepted_while_motion_owns_gate_and_blocks_new_motion(self):
        node=self.node();node.gate.acquire('motion')
        response=types.SimpleNamespace(success=False,message='')
        with patch.object(coordinator.threading,'Thread'):
            node.request_power('left',False,response)
        self.assertTrue(response.success)
        self.assertTrue(node.gate.motion_should_stop())
        self.assertEqual(node.accept_goal(None),0)
        self.assertEqual(node.snapshot['generation'],1)
    def test_backend_rejects_power_after_latched_fault(self):
        node=self.node();node.snapshot['latched_error']='unknown result'
        response=types.SimpleNamespace(success=False,message='')
        with patch.object(coordinator.threading,'Thread'):
            node.request_power('left',True,response)
        self.assertFalse(response.success)
        self.assertIsNone(node.gate.current())
    def test_non_mock_validation_failure_never_sends_stop(self):
        node=self.node();node.deadline=threading.local();node.joints=Mock()
        node.read_state=Mock(side_effect=ValueError('real hardware refused'))
        node.request_stop=Mock();node.gate.acquire('off-id')
        node.power({'id':'off-id','arm':'left','target':'off'},False)
        node.request_stop.assert_not_called()
        self.assertIn('latched_error',node.snapshot)
    def workflow_node(self,state):
        node=self.node();node.deadline=threading.local();node.joints=Mock();node.joints.pose.return_value={'joint':0}
        node.gate.acquire('power-id');node.request_stop=Mock()
        hardware=[{'name':'openarm_'+a+'_hardware_interface','class_type':'mock_components/GenericSystem','state':state if a=='left' else 'active'} for a in ['left','right']]
        controllers=[{'name':n,'state':state if a=='left' else 'active'} for a in ['left','right'] for n in ['%s_joint_trajectory_controller'%a,'%s_gripper_controller'%a]]
        node.read_state=lambda:(hardware,controllers)
        return node,hardware,controllers
    def test_already_disabled_request_never_stops_other_arm(self):
        node,hw,ct=self.workflow_node('inactive')
        node.power({'id':'power-id','arm':'left','target':'off'},False)
        node.request_stop.assert_not_called()
        self.assertEqual(node.snapshot['operation']['stage'],'done')
        self.assertIsNone(node.gate.current())
    def test_timeout_keeps_gate_and_latches_fault_without_auto_enable(self):
        node,hw,ct=self.workflow_node('active');node.read_state=Mock(side_effect=TimeoutError('late result'))
        node.set_hardware=Mock();node.switch=Mock()
        node.power({'id':'power-id','arm':'left','target':'off'},False)
        self.assertEqual(node.gate.current(),'power-id')
        self.assertEqual(node.snapshot['operation']['stage'],'fault')
        self.assertIn('latched_error',node.snapshot)
        node.switch.assert_not_called();node.set_hardware.assert_not_called()

if __name__=='__main__':unittest.main()
