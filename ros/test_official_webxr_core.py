import copy
import unittest
from official_webxr_core import FrameStream


def frame(seq=1, grip=0., challenge='fresh'):
    pose=dict(x=.1,y=1.,z=-.3,qx=0.,qy=0.,qz=0.,qw=1.)
    return dict(type='frame',sequence=seq,time=float(seq),space_id='room-one',visibility='visible',ros_challenge=challenge,pose_reference=pose,pose_left=pose,pose_right=pose,grip_left=grip,grip_right=0.)


def lease():
    return dict(token='token',session='ros-session',generation=3,model_hash='v1-model',challenge='fresh')


class OfficialFramesTest(unittest.TestCase):
    def test_fresh_released_tracking_is_required_before_ready(self):
        stream=FrameStream();stream.accept(frame(),1.)
        self.assertFalse(stream.ready(1.))
        
        for seq in range(2,18):stream.accept(frame(seq),1.+(seq-1)*.02)
        self.assertTrue(stream.ready(1.32))
        self.assertFalse(stream.ready(1.42))

    def test_first_local_command_is_zero_released_and_never_reuses_a_source_frame(self):
        stream=FrameStream();stream.accept(frame(challenge=None),1.)
        command=stream.command(lease(),1.01,first=True)
        self.assertEqual(command['challenge'],'fresh')
        self.assertTrue(all(not h['held'] for h in command['hands'].values()))
        self.assertIsNone(stream.command(lease(),1.02,first=True))

    def test_later_commands_need_a_fresh_echoed_challenge(self):
        stream=FrameStream();stream.accept(frame(1,.8),1.)
        self.assertIsNone(stream.command(lease(),1.01))
        stream.challenge('fresh',1.01)
        command=stream.command(lease(),1.02)
        self.assertTrue(command['hands']['left']['held'])
        stream.accept(frame(2,.8),1.4)
        self.assertIsNone(stream.command(lease(),1.4))

    def test_held_input_cannot_be_used_for_first_zero_command(self):
        stream=FrameStream();stream.accept(frame(grip=.8),1.)
        self.assertIsNone(stream.command(lease(),1.,first=True))

    def test_reordered_packet_does_not_replace_newer_tracking(self):
        stream=FrameStream();stream.accept(frame(3),1.)
        self.assertFalse(stream.accept(frame(2,.9),1.01))
        self.assertEqual(stream.latest['sequence'],3)

    def test_bad_frames_clear_tracking_and_never_form_commands(self):
        for change in [dict(visibility='hidden'),dict(space_id='another'),dict(grip_left=float('nan')),dict(pose_left=None),dict(sequence=True),dict(time=float('inf'))]:
            stream=FrameStream();stream.accept(frame(),1.)
            bad=frame(2);bad.update(change)
            with self.assertRaises(ValueError):stream.accept(bad,1.01)
            self.assertFalse(stream.fresh(1.01))
            self.assertIsNone(stream.command(lease(),1.01,first=True))

    def test_missing_or_bad_quaternion_never_becomes_tracking(self):
        for change in [dict(qw=0.),dict(qx=float('nan')),dict(x=100.)]:
            stream=FrameStream();bad=frame();bad['pose_left']=copy.copy(bad['pose_left']);bad['pose_left'].update(change)
            with self.assertRaises(ValueError):stream.accept(bad,1.)

    def test_new_session_forgets_old_sequence_space_and_challenges(self):
        stream=FrameStream();stream.accept(frame(50),1.);stream.challenge('old',1.)
        stream.reset();other=frame(1);other['space_id']='second';stream.accept(other,2.)
        self.assertEqual(stream.latest['sequence'],1)
        self.assertIsNone(stream.command(lease(),2.))

