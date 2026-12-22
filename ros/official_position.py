"""Absolute nominal IK, calculation only; no ROS or actuator transport."""
import math
from official_ik import OfficialIK
from vr_core import ARMS, LINEAR_LIMIT, ANGULAR_LIMIT
from vr_kinematics import FKModel, norm, limited, quaternion, vector, inverse, multiply, rotation_vector, axis_angle


def bounded_pose(current, goal, dt, linear_limit=LINEAR_LIMIT, angular_limit=ANGULAR_LIMIT):
    position, rotation = vector(goal[0], 3), quaternion(goal[1])
    delta = limited([b-a for a,b in zip(current[0], position)], linear_limit*dt)
    turn = limited(rotation_vector(multiply(rotation, inverse(current[1]))), angular_limit*dt)
    angle = norm(turn)
    return ([a+b for a,b in zip(current[0], delta)],
            multiply(axis_angle(turn, angle), current[1]) if angle > 1e-12 else list(current[1]))


class NominalIK:
    arm_solver = OfficialIK
    linear_limit, angular_limit, max_joint_speed = LINEAR_LIMIT, ANGULAR_LIMIT, .3

    def speed_limits(self):
        return self.arm_solver.joint_speed_limits or (self.max_joint_speed,) * 7

    def __init__(self, xml, reference, measured):
        self.model = FKModel(xml)
        self.solvers = {arm:self.arm_solver(xml, arm) for arm in ARMS}
        for solver in self.solvers.values():
            solver.measured(measured)
            solver.begin(reference)

    def step(self, reference, measured, targets, dt):
        if not isinstance(targets, dict) or not set(targets) <= set(ARMS):
            raise ValueError('Invalid official IK target arms')
        if not isinstance(dt, (int,float)) or not math.isfinite(dt) or not 0 < dt <= .02:
            raise ValueError('Invalid official IK step interval')
        goals = {}
        for arm, target in targets.items():
            if not isinstance(target, (list,tuple)) or len(target) != 2:
                raise ValueError('Invalid official IK target pose')
            goals[arm] = bounded_pose(self.model.tcp(arm, reference), target, dt, self.linear_limit, self.angular_limit)
        results = {}
        for arm, goal in goals.items():
            solver = self.solvers[arm]
            seed = solver.measured(reference)
            actual = solver.measured(measured)
            current = self.model.tcp(arm, reference)
            q0 = [float(reference[name]) for name in solver.names]
            # Avoid numerical QP drift at neutral, including float32 FK noise.
            if (norm([b-a for a,b in zip(current[0],goal[0])]) < 1e-9 and
                    norm(rotation_vector(multiply(goal[1],inverse(current[1])))) < 1e-8):
                results[arm] = q0
                continue
            # Rejected/late candidates never become hidden solver state.
            solver.kin.sync(seed)
            solver.kin.update_measured_state(actual)
            for side, offset in (('right',0),('left',8)):
                solver.kin.set_gripper(side, float(seed[offset+7]))
            # Goals use the URDF TCP. Express the same goal at the selected IK site.
            orientation = multiply(goal[1], [1.,0.,0.,0.]) if solver.dora_v1_tool_frame else goal[1]
            pose = goal[0]+[orientation[3]]+orientation[:3]
            solver.kin.set_target(arm, solver.np.asarray(pose))
            result = solver.kin.solve()
            if result is None or result.shape != (16,) or not solver.np.isfinite(result).all():
                raise ValueError('Official position IK returned no finite solution')
            other = 8 if solver.offset == 0 else 0
            if solver.np.max(solver.np.abs(result[other:other+7]-seed[other:other+7])) > 1e-6:
                raise ValueError('Official position IK changed the inactive arm')
            q = [float(v) for v in result[solver.offset:solver.offset+7]]
            if any(abs(a-b) > speed*solver.period+.0001 for a,b,speed in zip(q,q0,self.speed_limits())):
                raise ValueError('Official position IK exceeded its native joint step')
            for name, value in zip(solver.names,q):
                if not solver.limits[name][0] <= value <= solver.limits[name][1]:
                    raise ValueError('Official position IK outside URDF limit: '+name)
            results[arm] = q
        # A single scale preserves coordinated progress across both arms.
        factor = 1.
        for arm, q in results.items():
            for name, value, speed in zip(self.solvers[arm].names,q,self.speed_limits()):
                change = abs(value-reference[name])
                if change:factor = min(factor, speed*dt/change)
        for _ in range(24):
            candidate = dict(reference)
            for arm, q in results.items():
                candidate.update((name, reference[name]+factor*(value-reference[name]))
                                 for name,value in zip(self.solvers[arm].names,q))
            acceptable = True
            for arm in results:
                before, after = self.model.tcp(arm,reference), self.model.tcp(arm,candidate)
                if (norm([a-b for a,b in zip(after[0],before[0])]) > self.linear_limit*dt+1e-10 or
                        norm(rotation_vector(multiply(after[1],inverse(before[1])))) > self.angular_limit*dt+1e-10):
                    acceptable = False
            if acceptable:
                return {arm:[candidate[name] for name in self.solvers[arm].names] for arm in results}
            factor *= .5
        raise ValueError('Official position IK could not bound Cartesian progress')
