import copy
import unittest
from vr_core import VRLease


def frame(lease, seq=1, held=False, linear=None):
    return dict(token=lease.token, session='s', generation=2, model_hash='model', seq=seq,
                hands={arm: dict(held=held, tracked=True, linear=linear or [0., 0., 0.], angular=[0., 0., 0.])
                       for arm in ('left', 'right')})


class VRLeaseTests(unittest.TestCase):
    def begin(self):
        lease = VRLease()
        token = lease.start('s', 2, 'model', 10.)
        self.assertTrue(isinstance(token, str) and len(token) > 10)
        return lease

    def test_enable_is_stationary_and_requires_release_before_each_hand_can_move(self):
        lease = self.begin()
        lease.command(frame(lease, held=True, linear=[.005, 0, 0]), 10.01)
        self.assertEqual(lease.velocities(10.02)['left'], ([0., 0., 0.], [0., 0., 0.]))
        lease.command(frame(lease, seq=2), 10.03)
        lease.command(frame(lease, seq=3, held=True, linear=[.005, 0, 0]), 10.04)
        self.assertEqual(lease.velocities(10.05)['left'][0], [.005, 0, 0])
        self.assertEqual(lease.velocities(10.05)['right'][0], [.005, 0, 0])

    def test_releasing_one_hand_stops_only_that_hand(self):
        lease = self.begin()
        lease.command(frame(lease), 10.01)
        message = frame(lease, seq=2, held=True, linear=[.005, 0, 0])
        lease.command(message, 10.02)
        message['seq'] = 3
        message['hands']['left']['held'] = False
        lease.command(message, 10.03)
        self.assertEqual(lease.velocities(10.04)['left'][0], [0., 0., 0.])
        self.assertEqual(lease.velocities(10.04)['right'][0], [.005, 0, 0])

    def test_old_identity_replay_and_invalid_values_cannot_renew_heartbeat(self):
        for change in ('token', 'session', 'generation', 'model_hash', 'replay', 'nan', 'overspeed', 'angular'):
            lease = self.begin()
            good = frame(lease)
            self.assertTrue(lease.command(good, 10.01))
            bad = copy.deepcopy(good)
            bad['seq'] = 2
            if change in ('token', 'session', 'model_hash'): bad[change] = 'wrong'
            elif change == 'generation': bad[change] = 3
            elif change == 'replay': bad['seq'] = 1
            elif change == 'nan': bad['hands']['left']['linear'][0] = float('nan')
            elif change == 'overspeed': bad['hands']['left']['linear'] = [.005, .005, 0]
            else: bad['hands']['left']['angular'] = [0, 0, .051]
            self.assertFalse(lease.command(bad, 10.2), change)
            self.assertEqual(lease.velocities(10.27)['left'][0], [0., 0., 0.])
            self.assertEqual(lease.phase, 'stopping', change)

    def test_lost_tracking_while_held_stops_both_arms(self):
        lease = self.begin()
        lease.command(frame(lease), 10.01)
        bad = frame(lease, seq=2, held=True, linear=[.005, 0, 0])
        bad['hands']['right']['tracked'] = False
        self.assertFalse(lease.command(bad, 10.02))
        self.assertEqual(lease.phase, 'stopping')
        self.assertEqual(lease.velocities(10.03)['left'][0], [0., 0., 0.])

    def test_stop_requires_confirmation_before_reuse(self):
        lease = self.begin()
        lease.stop('exit')
        with self.assertRaises(ValueError): lease.start('s', 2, 'model', 11.)
        lease.fault('pause unknown')
        self.assertEqual(lease.phase, 'fault')
        self.assertEqual(lease.velocities(11.)['right'][0], [0., 0., 0.])


if __name__ == '__main__': unittest.main()
