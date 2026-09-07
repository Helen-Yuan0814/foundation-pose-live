import unittest

from pose_source import should_track_camera


class AdaptiveCameraSchedulingTest(unittest.TestCase):
    def test_preferred_runs_every_cycle_while_healthy(self):
        self.assertTrue(should_track_camera(True, True, False))
        self.assertTrue(should_track_camera(True, True, True))

    def test_secondary_is_kept_warm_while_preferred_is_healthy(self):
        self.assertFalse(should_track_camera(False, True, False))
        self.assertTrue(should_track_camera(False, True, True))

    def test_secondary_gets_full_rate_if_preferred_is_unhealthy(self):
        self.assertTrue(should_track_camera(False, False, False))
        self.assertTrue(should_track_camera(False, False, True))

    def test_unhealthy_preferred_keeps_full_rate_for_recovery(self):
        self.assertTrue(should_track_camera(True, False, False))
        self.assertTrue(should_track_camera(True, False, True))


if __name__ == "__main__":
    unittest.main()
