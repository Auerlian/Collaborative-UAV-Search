import unittest

from drone_frontend.keyframe_processor import first_keyframe_can_go


class FirstKeyframeTests(unittest.TestCase):
    def test_first_keyframe_waits_for_the_backend(self):
        # drone3 lost its only startup keyframe this way and never got a map -> odom transform.
        self.assertFalse(first_keyframe_can_go(0, 0))
        self.assertTrue(first_keyframe_can_go(0, 1))

    def test_later_keyframes_are_not_held(self):
        self.assertTrue(first_keyframe_can_go(1, 0))
        self.assertTrue(first_keyframe_can_go(7, 2))


if __name__ == '__main__':
    unittest.main()
