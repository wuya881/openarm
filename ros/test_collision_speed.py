import unittest
from collision_speed import collision_speed


class CollisionSpeedTests(unittest.TestCase):
    def test_clearance_keeps_full_speed_and_near_collision_caps_at_half(self):
        for raw, effective, input_scale in [(1., 1., 1.), (.8, .5, .625), (.5, .5, 1.), (.056, .056, 1.), (0., 0., 0.)]:
            with self.subTest(raw=raw):
                result = collision_speed(raw)
                self.assertAlmostEqual(result['effective_scale'], effective)
                self.assertAlmostEqual(result['input_scale'], input_scale)
                self.assertLessEqual(raw * result['input_scale'], raw)

    def test_invalid_collision_feedback_cannot_authorize_motion(self):
        for raw in [None, True, '0.5', -.1, 1.1, float('nan'), float('inf')]:
            with self.subTest(raw=raw):
                with self.assertRaises(ValueError): collision_speed(raw)


if __name__ == '__main__': unittest.main()
