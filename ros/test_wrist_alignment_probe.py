import unittest
from importlib.util import find_spec


@unittest.skipUnless(find_spec('numpy') and find_spec('scipy'), 'requires numpy and scipy')
class WristAlignmentProbeTest(unittest.TestCase):
    def test_alignment_keeps_initial_pose_and_tracks_relative_rotation_in_world_axes(self):
        import numpy as np
        from scipy.spatial.transform import Rotation
        from wrist_alignment_probe import anchored_pose

        def pose(xyz, rotation):
            return np.r_[xyz, rotation.as_quat()[[3, 0, 1, 2]]]

        hand = Rotation.from_euler('z', 30, degrees=True)
        tool = Rotation.from_euler('x', 45, degrees=True)
        anchor = pose([.25, .1, -.2], hand)
        start = pose([.42, .15, .48], tool)
        fixed = anchored_pose(start, anchor, anchor)
        np.testing.assert_allclose(fixed, start, atol=1e-10)
        turn = Rotation.from_euler('y', -10, degrees=True)
        sample = pose([.26, .08, -.17], turn * hand)
        target = anchored_pose(start, anchor, sample)
        np.testing.assert_allclose(target, pose([.43, .13, .51], turn * tool), atol=1e-10)
