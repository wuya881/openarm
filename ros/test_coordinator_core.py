import unittest
import coordinator_core as core

class CoreTests(unittest.TestCase):
    def test_release_completed_pending_request_does_not_strand_motion_gate(self):
        gate=core.OperationGate();gate.acquire('motion');gate.reserve_power('no-op',allow_motion=True)
        gate.release('no-op')
        self.assertFalse(gate.motion_should_stop())
        self.assertEqual(gate.current(),'motion')
        gate.release('motion');self.assertIsNone(gate.current())
    def test_disable_reserves_next_gate_without_releasing_running_motion(self):
        gate=core.OperationGate()
        self.assertTrue(gate.acquire("motion"))
        self.assertTrue(gate.reserve_power("disable-left",allow_motion=True))
        self.assertEqual(gate.current(),"motion")
        self.assertTrue(gate.motion_should_stop())
        self.assertFalse(gate.acquire("other-motion"))
        self.assertFalse(gate.reserve_power("disable-right",allow_motion=True))
        gate.release("motion")
        self.assertEqual(gate.current(),"disable-left")
        gate.release("disable-left")
        self.assertTrue(gate.acquire("motion"))
        self.assertFalse(gate.reserve_power("enable",allow_motion=False))
    def test_reactivation_requires_all_joint_samples_after_barrier(self):
        tracker=core.JointWindow()
        tracker.update(core.joint_names("left"),[0]*8,[],1)
        with self.assertRaises(ValueError):tracker.pose("left",1.25,after=1.1)
        tracker.update(core.joint_names("left")[:7],[0]*7,[],1.3)
        with self.assertRaises(ValueError):tracker.pose("left",1.3,after=1.1)
        tracker.update(["openarm_left_finger_joint1"],[0],[],1.4)
        self.assertEqual(len(tracker.pose("left",1.4,after=1.1)),8)
    def test_hold_monitor_remembers_transient_jump_even_after_return(self):
        tracker=core.JointWindow();names=core.joint_names("left")
        tracker.update(names,[0]*8,[],1)
        token=tracker.begin_hold("left",tracker.pose("left",1))
        tracker.update(names,[0.2]+[0]*7,[],1.1)
        for i in range(15):tracker.update(names,[0]*8,[],1.2+i/10)
        self.assertTrue(tracker.stationary("left",2.6))
        with self.assertRaises(ValueError):tracker.check_hold(token)
        tracker.end_hold(token)
    def test_stationary_needs_full_fresh_window(self):
        tracker = core.JointWindow()
        for i in range(12):
            tracker.update(["openarm_left_joint"+str(j) for j in range(1,8)]+["openarm_left_finger_joint1"], [0]*8, [0]*8, i/10)
        self.assertTrue(tracker.stationary("left",1.1))
        self.assertFalse(tracker.stationary("left",1.7))
        tracker.update(["openarm_left_joint1"], [0.1], [0], 1.2)
        self.assertFalse(tracker.stationary("left",1.2))
    def recorded_real_window(self, change=None):
        tracker=core.JointWindow();names=core.joint_names('left')
        for i in range(15):
            positions=[0.]*8;positions[4]=(i%2)*.0003814755474174092
            velocities=[-.010989010989,.010989010989,-.007326007326,.002442002442,-.021978021978,.021978021978,-.021978021978,0.]
            if change=='drift':positions[0]=i*.0003
            elif change=='speed':velocities[0]=.04
            elif change=='finger':velocities[7]=.002
            elif change=='missing':names_now=names[:-1]
            if change!='missing':names_now=names
            tracker.update(names_now,positions,velocities,i/10)
        return tracker
    def test_real_encoder_noise_is_accepted_only_with_explicit_velocity_tolerance(self):
        tracker=self.recorded_real_window()
        self.assertFalse(tracker.stationary('left',1.4))
        self.assertTrue(tracker.stationary('left',1.4,joint_velocity_tolerance=.025))
    def test_real_tolerance_retains_position_gripper_speed_and_freshness_checks(self):
        for change in ('drift','speed','finger','missing'):
            with self.subTest(change=change):
                tracker=self.recorded_real_window(change)
                self.assertFalse(tracker.stationary('left',1.4,joint_velocity_tolerance=.025))
        self.assertFalse(self.recorded_real_window().stationary('left',2.,joint_velocity_tolerance=.025))
    def test_missing_and_nonfinite_feedback_cannot_be_stationary(self):
        tracker=core.JointWindow()
        tracker.update(["openarm_left_joint1"],[float("nan")],[],1)
        self.assertFalse(tracker.stationary("left",1))
    def test_held_position_alone_is_not_fresh_feedback(self):
        tracker=core.JointWindow()
        for i in range(15):
            tracker.update(core.joint_names("left"),[0]*8,[],i/10)
        self.assertTrue(tracker.stationary("left",1.4))
        tracker.update(["openarm_left_joint1"],[0],[],2)
        self.assertFalse(tracker.stationary("left",2))
    def test_motion_gate_is_atomic_and_does_not_unlock_other_operation(self):
        gate=core.OperationGate()
        self.assertTrue(gate.acquire("power-a"))
        self.assertFalse(gate.acquire("motion-b"))
        gate.release("wrong")
        self.assertFalse(gate.acquire("motion-b"))
        gate.release("power-a")
        self.assertTrue(gate.acquire("motion-b"))
    def test_partial_states_are_fault_and_real_hardware_is_rejected(self):
        hw=[{"name":"openarm_"+a+"_hardware_interface","class_type":"mock_components/GenericSystem","state":"active"} for a in ["left","right"]]
        ct=[{"name":n,"state":"active"} for a in ["left","right"] for n in core.controller_names(a)]
        core.require_mock(hw)
        self.assertEqual(core.arm_state("left",hw,ct),"on")
        ct[0]["state"]="inactive"
        self.assertEqual(core.arm_state("left",hw,ct),"fault")
        hw[0]["class_type"]="openarm_hardware/OpenArmHW"
        with self.assertRaises(ValueError): core.require_mock(hw)

if __name__=="__main__": unittest.main()
