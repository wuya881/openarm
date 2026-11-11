"""Numerical tests also run with the installed official dependencies on demand."""
import json
import os
from pathlib import Path
import unittest


@unittest.skipUnless(os.environ.get('OPENARM_IK_TEST_SNAPSHOT'), 'Requires actual URDF snapshot and official IK dependencies')
class OfficialPositionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.snapshot = json.loads(Path(os.environ['OPENARM_IK_TEST_SNAPSHOT']).read_text(encoding='utf8'))

    def solver(self):
        import official_position
        self.assertTrue(hasattr(official_position, 'NominalIK'), 'Missing nominal-position official IK backend')
        return official_position.NominalIK(self.snapshot['xml'], self.snapshot['reference'], self.snapshot['measured'])

    def test_biased_neutral_is_exact_and_repeatable(self):
        solver = self.solver()
        from vr_kinematics import FKModel
        ref, actual = self.snapshot['reference'], self.snapshot['measured']
        targets = {a:FKModel(self.snapshot['xml']).tcp(a, ref) for a in ('left','right')}
        for _ in range(40):
            result = solver.step(ref, actual, targets, .02)
            for arm, values in result.items():
                self.assertEqual(values, [ref[n] for n in solver.solvers[arm].names])

    def test_small_nominal_position_step_respects_cartesian_and_joint_limits(self):
        from vr_kinematics import FKModel, norm, inverse, multiply, rotation_vector
        solver = self.solver()
        ref, actual = dict(self.snapshot['reference']), self.snapshot['measured']
        model = FKModel(self.snapshot['xml'])
        target = model.tcp('left', ref); target[0][0] += .002
        original = dict(ref)
        for _ in range(50):
            before = model.tcp('left', ref)
            result = solver.step(ref, actual, {'left':target}, .02)
            self.assertEqual(set(result), {'left'})
            for n,q in zip(solver.solvers['left'].names,result['left']):
                self.assertLessEqual(abs(q-ref[n]), .00600001)
                ref[n] = q
            after = model.tcp('left', ref)
            self.assertLessEqual(norm([a-b for a,b in zip(after[0],before[0])]), .00010001)
            self.assertLessEqual(norm(rotation_vector(multiply(after[1],inverse(before[1])))), .00100001)
        self.assertGreater(model.tcp('left',ref)[0][0]-model.tcp('left',original)[0][0], .001)
        for n in solver.solvers['right'].names:self.assertEqual(ref[n],original[n])

    def test_rejected_solution_does_not_advance_internal_reference(self):
        from vr_kinematics import FKModel
        solver = self.solver()
        ref, actual = self.snapshot['reference'], self.snapshot['measured']
        target = FKModel(self.snapshot['xml']).tcp('right', ref); target[0][1] += .003
        first = solver.step(ref, actual, {'right':target}, .02)
        second = solver.step(ref, actual, {'right':target}, .02)
        for a,b in zip(first['right'],second['right']):self.assertAlmostEqual(a,b,places=7)

    def test_invalid_inputs_are_not_solved(self):
        solver = self.solver()
        ref, actual = self.snapshot['reference'], self.snapshot['measured']
        for targets, dt in (({'left':([0.]*3,[0.]*4)}, .02), ({'bad':([0.]*3,[0.,0.,0.,1.])}, .02), ({}, float('nan'))):
            with self.assertRaises(ValueError):solver.step(ref, actual, targets, dt)

    def test_real_worker_roundtrip_and_closed_loop_tracking_budget(self):
        from position_process import OfficialPositionProcess
        import position_process
        from vr_reference import ReferenceTracker, names
        from vr_kinematics import FKModel
        from types import SimpleNamespace as NS
        import time
        import sys
        from unittest.mock import patch
        ref, actual = dict(self.snapshot['reference']), dict(self.snapshot['measured'])
        # Test-only dependency directory for Windows CI; the deployed worker
        # uses its own installed Dora venv and intentionally clears ROS paths.
        factory = position_process.JsonProcess
        dependencies = os.environ.get('OPENARM_IK_TEST_DEPS')
        def transport(command, model_hash, env):
            if dependencies:env = dict(env, PYTHONPATH=dependencies)
            return factory(command,model_hash,env)
        with patch.dict(os.environ, {'OPENARM_OFFICIAL_IK_PYTHON':sys.executable}), patch.object(position_process,'JsonProcess',side_effect=transport):
            process = OfficialPositionProcess(self.snapshot['xml'], ref, actual)
        self.addCleanup(process.close)
        self.assertIn(process.info['version'], ('0.4.0','0.5.0'))
        model = FKModel(self.snapshot['xml'])
        target = {arm:model.tcp(arm,ref) for arm in ('left','right')}
        target['left'][0][0] += .01
        target['right'][0][0] += .01
        tracker = ReferenceTracker()
        limits = {n:(*process_limits, .3) for arm, solver in self.solver().solvers.items()
                  for n,process_limits in solver.limits.items()}
        def observe(now):
            for arm in ('left','right'):
                keys = names(arm)
                tracker.observe(arm, NS(joint_names=keys,
                    reference=NS(positions=[ref[n] for n in keys], velocities=[0.]*7),
                    feedback=NS(positions=[actual[n] for n in keys])), now)
                tracker.goals(arm, [], now)
        for now in (9.8,9.9,10.):observe(now)
        tracker.begin(actual,limits,10.)
        initial = dict(ref)
        timings = []
        for step in range(1,121):
            now = 10.+step*.02
            observe(now)
            started = time.monotonic()
            q = process.solve(ref,actual,target,.02)
            timings.append(time.monotonic()-started)
            plans = tracker.prepare_positions(q,actual,limits,now)
            self.assertTrue(tracker.confirm(plans,actual,now))
            for arm,plan in plans.items():
                tracker.commit(arm,plan,now)
                ref.update(zip(names(arm),plan['end']))
            # First half: deliberately stalled hardware. Second: lagged plant
            # retains its original holding bias while catching up to the command.
            if step > 60:
                for arm in ('left','right'):
                    for i,n in enumerate(names(arm)):
                        desired = ref[n]-tracker.baseline[arm][i]
                        actual[n] += .3*(desired-actual[n])
        self.assertTrue(any(abs(ref[n]-initial[n])>.003 for n in names('left')))
        tracker.check(actual,now)
        self.assertLess(max(timings), .08)
