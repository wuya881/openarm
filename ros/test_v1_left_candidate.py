import math
import unittest

from v1_left_candidate import create_candidate


class LeftCandidateTest(unittest.TestCase):
    def test_candidate_is_bounded_and_requires_press_to_align(self):
        candidate = create_candidate()
        self.assertAlmostEqual(candidate.target(0), -1.0355153734645608)
        self.assertAlmostEqual(candidate.target(1), -0.019645990691996573)
        self.assertFalse(candidate.align(candidate.target(0)))
        self.assertTrue(candidate.align(candidate.target(1)))
        for step in range(101):
            angle = candidate.target(step / 100)
            self.assertTrue(candidate.low <= angle <= candidate.high)
        self.assertFalse(candidate.align(float('nan')))


if __name__ == '__main__':
    unittest.main()
