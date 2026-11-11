"""Regression: absolute nominal goals must not integrate physical hold error."""
import unittest
import test_vr_reference as prior
from test_vr_reference import frame
from vr_reference import names


class PositionProposalTests(unittest.TestCase):
    tracker = prior.ReferenceTests.tracker
    def prepare(self, tracker, targets, measured, limits, now):
        self.assertTrue(hasattr(tracker, 'prepare_positions'),
                        'Absolute IK goals need an explicit non-integrating reference path')
        return tracker.prepare_positions(targets, measured, limits, now)

    def test_absolute_neutral_does_not_substitute_actual(self):
        tracker, measured, limits = self.tracker()
        target = list(tracker.targets['left'])
        proposal = self.prepare(tracker, {'left':target}, measured, limits, 10.02)
        self.assertEqual(proposal['left']['end'], target)
        self.assertEqual(proposal['left']['end'][3], 2.)
        self.assertNotIn('right', proposal)

    def test_stalled_hardware_saturates_without_integrating_or_rebasing(self):
        tracker, measured, limits = self.tracker()
        original_bias = dict((a, list(q)) for a,q in tracker.baseline.items())
        target = list(tracker.targets['left']); target[3] += .1
        for step in range(1, 101):
            now = 10.+step*.02
            for arm in ('left','right'):
                ref = dict(zip(names(arm), tracker.targets[arm]))
                tracker.observe(arm, frame(arm, reference=ref), now)
            proposal = self.prepare(tracker, {'left':target}, measured, limits, now)
            tracker.commit('left', proposal['left'], now)
        self.assertLessEqual(tracker.targets['left'][3], 2.01500001)
        self.assertGreater(tracker.targets['left'][3], 2.014)
        self.assertEqual(tracker.baseline, original_bias)
        tracker.check(measured, now)

    def test_position_progress_resumes_after_feedback_catches_up(self):
        tracker, measured, limits = self.tracker()
        target = list(tracker.targets['left']); target[3] += .1
        plan = self.prepare(tracker, {'left':target}, measured, limits, 10.02)['left']
        self.assertLessEqual(plan['end'][3]-2., .00600001)
        tracker.commit('left', plan, 10.02)
        measured[names('left')[3]] += .005
        for arm in ('left','right'):
            tracker.observe(arm, frame(arm, dict(zip(names(arm), tracker.targets[arm])),
                                      {k:measured[k] for k in names(arm)}), 10.04)
        second = self.prepare(tracker, {'left':target}, measured, limits, 10.04)['left']
        self.assertGreater(second['end'][3], plan['end'][3])

    def test_bad_or_out_of_limit_goals_are_not_clipped_into_validity(self):
        for target in ([0.]*6, [float('nan')]*7, [4.]*7):
            tracker, measured, limits = self.tracker()
            with self.assertRaises(ValueError):
                self.prepare(tracker, {'left':target}, measured, limits, 10.02)

    def test_actual_drift_still_triggers_hard_tracking_guard(self):
        tracker, measured, limits = self.tracker()
        measured[names('left')[6]] += .021
        with self.assertRaises(ValueError):
            self.prepare(tracker, {'left':tracker.targets['left']}, measured, limits, 10.02)

    def test_whole_vector_scales_and_rejected_proposal_does_not_advance(self):
        tracker, measured, limits = self.tracker()
        target = list(tracker.targets['left']); target[0] += .1; target[3] += .05
        plan = self.prepare(tracker, {'left':target}, measured, limits, 10.02)['left']
        self.assertAlmostEqual((plan['end'][0]-plan['start'][0]) /
                               (plan['end'][3]-plan['start'][3]), 2.)
        again = self.prepare(tracker, {'left':target}, measured, limits, 10.04)['left']
        for a,b in zip(plan['end'], again['end']):self.assertAlmostEqual(a,b)
        self.assertEqual(tracker.targets['left'][3], 2.)
