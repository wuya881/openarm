import math
import unittest
from types import SimpleNamespace as NS
from vr_reference import ReferenceTracker, names, parse_controller


def frame(arm, reference=None, actual=None):
    keys = names(arm)
    ref = reference or dict(zip(keys, [0., 0., 0., 2., 0., 0., 0.]))
    act = actual or dict(ref, **{keys[3]:1.9232089723048738})
    return NS(joint_names=keys, reference=NS(positions=[ref[k] for k in keys], velocities=[0.]*7),
              feedback=NS(positions=[act[k] for k in keys]))


class ReferenceTests(unittest.TestCase):
    def tracker(self):
        tracker = ReferenceTracker()
        measured, limits = {}, {}
        for arm in ('left', 'right'):
            for at in (9.8, 9.9, 10.): tracker.observe(arm, frame(arm), at)
            tracker.goals(arm, [], 10.)
            ref, actual, velocity = parse_controller(frame(arm), arm)
            measured.update(actual)
            limits.update({key:(-3., 3., .3) for key in names(arm)})
        tracker.begin(measured, limits, 10.)
        return tracker, measured, limits

    def test_observed_zero_input_preserves_hold_reference_not_actual(self):
        tracker, measured, limits = self.tracker()
        proposal = tracker.prepare({'left':[0.]*7}, measured, limits, 10.02)
        self.assertEqual(proposal['left']['start'][3], 2.)
        self.assertEqual(proposal['left']['end'][3], 2.)
        self.assertNotEqual(proposal['left']['end'][3], measured[names('left')[3]])
        self.assertNotIn('right', proposal)

    def test_repeated_zero_frames_do_not_drift_or_rebase_on_measured(self):
        tracker, measured, limits = self.tracker()
        for step in range(1, 12):
            now=10.+step*.02
            for arm in ('left','right'): tracker.observe(arm, frame(arm), now)
            proposal=tracker.prepare({'left':[0.]*7}, measured, limits, now)
            tracker.commit('left',proposal['left'],now)
        self.assertEqual(tracker.targets['left'][3],2.)

    def test_velocity_integrates_into_last_reference_and_is_time_bounded(self):
        tracker, measured, limits = self.tracker()
        proposal=tracker.prepare({'left':[0.,0.,0.,.1,0.,0.,0.]},measured,limits,10.08)
        self.assertAlmostEqual(proposal['left']['end'][3],2.002)
        self.assertEqual(proposal['left']['start'][3],2.)

    def test_subperiod_publication_uses_old_interpolant_and_bounds_slope(self):
        tracker, measured, limits=self.tracker()
        velocities=[0.,0.,0.,.3,0.,0.,0.]
        first=tracker.prepare({'left':velocities},measured,limits,10.02)['left']
        tracker.commit('left',first,10.02)
        next_plan=tracker.prepare({'left':velocities},measured,limits,10.025)['left']
        self.assertAlmostEqual(next_plan['start'][3],2.0015)
        self.assertAlmostEqual(next_plan['end'][3],2.0075)
        self.assertLessEqual(abs(next_plan['end'][3]-next_plan['start'][3])/.02,.30000001)

    def test_missing_nonfinite_or_overspeed_velocity_is_rejected(self):
        for velocity in ([0.]*6,[math.nan]+[0.]*6,[.31]+[0.]*6):
            tracker,measured,limits=self.tracker()
            with self.assertRaises(ValueError):tracker.prepare({'left':velocity},measured,limits,10.02)

    def test_stale_external_goal_and_unknown_action_state_block_handover(self):
        for kind in ('stale','goal','unknown'):
            tracker,measured,limits=self.tracker()
            if kind=='goal':tracker.goals('left',[2],10.01)
            if kind=='unknown':tracker.action_states.clear()
            with self.assertRaises(ValueError):tracker.check(measured,10.4 if kind=='stale' else 10.02)

    def test_tracking_error_is_signed_and_not_rebased(self):
        tracker,measured,limits=self.tracker()
        changed=dict(measured);changed[names('left')[3]]=2.0767910277
        tracker.observe('left',frame('left',actual={k:changed[k] for k in names('left')}),10.02)
        with self.assertRaises(ValueError):tracker.check(changed,10.02)

    def test_external_reference_change_and_nonstationary_start_reject(self):
        tracker,measured,limits=self.tracker()
        ref,_actual,_=parse_controller(frame('left'),'left');ref[names('left')[0]]=.05
        tracker.observe('left',frame('left',reference=ref),10.02)
        with self.assertRaises(ValueError):tracker.check(measured,10.02)
        with self.assertRaises(ValueError):tracker.begin(measured,limits,10.02)

    def test_unknown_or_tight_controller_path_tolerance_is_not_ignored(self):
        tracker,measured,limits=self.tracker()
        for tolerance in (None,[.01]*7):
            with self.assertRaises(ValueError):tracker.begin(measured,limits,10.,{'left':tolerance,'right':[0.]*7})

    def test_excessive_initial_bias_and_transformed_joint_limit_reject(self):
        tracker,measured,limits=self.tracker()
        changed=dict(measured);changed[names('left')[3]]=1.7
        for at in (9.8,9.9,10.):tracker.observe('left',frame('left',actual={k:changed[k] for k in names('left')}),at)
        with self.assertRaises(ValueError):tracker.begin(changed,limits,10.)
        tracker,measured,limits=self.tracker();limits[names('left')[3]]=(-3.,2.001,.3)
        with self.assertRaises(ValueError):tracker.prepare({'left':[0.,0.,0.,.1,0.,0.,0.]},measured,limits,10.02)

    def test_old_reference_and_live_actual_must_be_coherent(self):
        tracker,measured,limits=self.tracker()
        changed=dict(measured);changed[names('left')[1]]+=.02
        with self.assertRaises(ValueError):tracker.check(changed,10.02)

    def test_controller_parser_supports_humble_fields_and_rejects_duplicates(self):
        message=frame('left');message.desired=message.reference;message.actual=message.feedback
        del message.reference;del message.feedback
        self.assertEqual(parse_controller(message,'left')[0][names('left')[3]],2.)
        message.joint_names=[names('left')[0]]*7
        with self.assertRaises(ValueError):parse_controller(message,'left')

    def test_invalid_new_fields_cannot_fall_back_to_older_finite_aliases(self):
        message=frame('left');message.desired=frame('left').reference
        message.reference.positions[3]=math.nan
        with self.assertRaises(ValueError):parse_controller(message,'left')

    def test_old_historic_reference_cannot_authorize_a_new_collapse(self):
        tracker,measured,limits=self.tracker()
        old=dict(start=[0.,0.,0.,1.9,0.,0.,0.],end=[0.,0.,0.,1.9,0.,0.,0.],at=8.)
        tracker.history['left'].appendleft(old)
        ref={k:measured[k] for k in names('left')}
        tracker.observe('left',frame('left',reference=ref,actual=ref),10.02)
        with self.assertRaises(ValueError):tracker.check(measured,10.02)

    def test_frozen_proposal_error_is_rechecked_against_new_feedback(self):
        tracker,measured,limits=self.tracker()
        key=names('left')[3]
        changed=dict(measured);changed[key]-=.0175
        tracker.observe('left',frame('left',actual={k:changed[k] for k in names('left')}),10.02)
        proposal=tracker.prepare({'left':[0.,0.,0.,.1,0.,0.,0.]},changed,limits,10.02)
        newer=dict(changed);newer[key]-=.0009
        tracker.observe('left',frame('left',actual={k:newer[k] for k in names('left')}),10.021)
        with self.assertRaises(ValueError):tracker.confirm(proposal,newer,10.021)


if __name__=='__main__':unittest.main()
