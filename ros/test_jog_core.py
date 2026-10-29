import unittest
from jog_core import JogLease


class JogLeaseTests(unittest.TestCase):
    def start(self):
        jog=JogLease();token=jog.start('left','server-1',3,10.0)
        return jog,token

    def message(self,lease_token,**updates):
        message=dict(token=lease_token,arm='left',session='server-1',generation=3,seq=1,linear=[1,1,0],speed=0.005)
        message.update(updates);return message

    def test_normalizes_diagonal_and_preserves_world_direction(self):
        jog,token=self.start()
        self.assertTrue(jog.command(self.message(token),10.1))
        velocity=jog.velocity(10.11)
        self.assertAlmostEqual(sum(v*v for v in velocity),0.005**2)
        self.assertGreater(velocity[0],0);self.assertGreater(velocity[1],0)

    def test_fast_mock_jog_accepts_50mm_but_rejects_unlisted_speeds(self):
        jog,token=self.start()
        self.assertTrue(jog.command(self.message(token,speed=.05),10.1))
        self.assertAlmostEqual(sum(v*v for v in jog.velocity(10.11)),.05**2)
        self.assertFalse(jog.command(self.message(token,seq=2,speed=.1),10.12))

    def test_old_session_arm_generation_or_sequence_does_not_extend_lease(self):
        for invalid in [dict(token='old'),dict(arm='right'),dict(session='old'),dict(generation=2),dict(seq=0),dict(seq=True),dict(linear=[float('nan'),0,0]),dict(speed=1)]:
            jog,token=self.start()
            self.assertFalse(jog.command(self.message(token,**invalid),10.1))
            self.assertEqual(jog.velocity(10.26),[0,0,0]);self.assertEqual(jog.phase,'stopping')

    def test_duplicate_and_expired_packets_cannot_resume(self):
        jog,token=self.start();message=self.message(token)
        self.assertTrue(jog.command(message,10.1));self.assertFalse(jog.command(message,10.2))
        self.assertEqual(jog.velocity(10.36),[0,0,0])
        self.assertFalse(jog.command(self.message(token,seq=2),10.37))
        self.assertEqual(jog.phase,'stopping')

    def test_stopping_keeps_ownership_until_explicit_confirmation(self):
        jog,token=self.start();jog.stop('released')
        self.assertEqual(jog.velocity(10.1),[0,0,0])
        with self.assertRaises(ValueError):jog.start('right','server-1',3,10.1)
        jog.confirm_stopped()
        self.assertEqual(jog.phase,'stopped')
        self.assertNotEqual(jog.start('right','server-1',3,10.2),token)

    def test_zero_command_stops_and_fault_never_auto_clears(self):
        jog,token=self.start()
        self.assertTrue(jog.command(self.message(token,linear=[0,0,0]),10.1))
        self.assertEqual(jog.phase,'stopping')
        jog.fault('unknown stop')
        self.assertEqual(jog.velocity(11),[0,0,0])
        with self.assertRaises(ValueError):jog.start('right','server-1',3,11)

if __name__=='__main__':unittest.main()
