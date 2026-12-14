"""Shared OpenArm 1.0 wrist convention for workbench simulation and Dora followers."""
import math

from official_ik import OfficialIK
from official_position import NominalIK
from vr_kinematics import axis_angle, inverse, limited, multiply, norm, rotation_vector


class V1ArmIK(OfficialIK):
    dora_v1_tool_frame = True
    max_joint_speed = 1.5


class V1MotionIK(NominalIK):
    arm_solver = V1ArmIK
    linear_limit, angular_limit, max_joint_speed = .15, 1.2, 1.5


def relative_target(hand_start, hand_now, tool_start):
    """Hands already use robot world axes. TCP poses and quaternions use xyzw."""
    delta = limited([.5*(b-a) for a,b in zip(hand_start[0], hand_now[0])], .3)
    turn = multiply(hand_now[1], inverse(hand_start[1]))
    rv = limited(rotation_vector(turn), math.pi*.75)
    angle = norm(rv)
    orientation = multiply(axis_angle(rv,angle),tool_start[1]) if angle > 1e-10 else list(tool_start[1])
    return ([a+b for a,b in zip(tool_start[0],delta)], orientation)


def simulation_hand(hand):
    x,y,z = hand['position']
    basis = [.5,-.5,-.5,.5]
    return ([-z,-x,y], multiply(basis,hand['quaternion']))
