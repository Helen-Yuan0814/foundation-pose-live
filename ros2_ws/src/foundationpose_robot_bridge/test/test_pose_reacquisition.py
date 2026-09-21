"""Recovery from a transported pen without stale output or relaxed live handoffs."""
import unittest
from types import SimpleNamespace
from unittest.mock import patch

from scipy.spatial.transform import Rotation

from test_marker_handoff import marker_receiver
from test_pose_receiver_motion import feed


class PoseReacquisitionTest(unittest.TestCase):
    def setUp(self):
        self.now = 0.
        self.epoch = 1_800_000_000.
        self.clock = patch('foundationpose_robot_bridge.pose_receiver.time.monotonic',
                           side_effect=lambda: self.now)
        self.wall = patch('foundationpose_robot_bridge.pose_receiver.time.time_ns',
                          side_effect=lambda: int((self.epoch + self.now) * 1e9))
        self.clock.start(); self.wall.start()
        self.addCleanup(self.clock.stop); self.addCleanup(self.wall.stop)
        self.r = marker_receiver()
        self.r.max_pose_age_ns = 750_000_000
        self.r.max_future_ns = 100_000_000
        for t in (0., .15, .30, .45):
            self.send('primary', t, .1)
            self.send('table', t, .12)
        self.initial_count = len(self.r.messages)
        self.assertTrue(self.r.valid_state['mug'])

    def send(self, source, t, x, stamp=None, **kw):
        self.now = t
        feed(self.r, source, self.epoch + (t if stamp is None else stamp), x, **kw)

    def lose(self, *sources):
        for source in sources:
            self.r.process_vision_valid(source, 'mug', SimpleNamespace(data=False))

    def regain(self, source):
        self.r.process_vision_valid(source, 'mug', SimpleNamespace(data=True))

    def test_table_reacquires_new_placement_and_axis_after_both_views_lost(self):
        self.lose('primary', 'table')
        self.regain('table')
        rotation = Rotation.from_euler('y', 90, degrees=True).as_matrix()
        for t in (2., 2.15, 2.30, 2.45):
            self.send('table', t, .6, rotation=rotation)
            self.assertFalse(self.r.valid_state['mug'])
            self.assertEqual(len(self.r.messages), self.initial_count)
        self.send('table', 2.60, .6, rotation=rotation)
        self.assertTrue(self.r.valid_state['mug'])
        self.assertEqual(self.r.last_fused_source['mug'], 'table')
        self.assertAlmostEqual(self.r.messages[-1].pose.position.x, .6)
        self.assertEqual(self.r.last_fused_timestamp_ns['mug'], int((self.epoch + 2.60) * 1e9))
        self.assertEqual(len(self.r.fused_motion_history['mug']), 1)
        self.assertTrue(any('Reacquired' in w for w in self.r.warnings))
        self.send('table', 2.75, .601, rotation=rotation)
        self.assertTrue(self.r.valid_state['mug'])
        self.assertEqual(len(self.r.messages), self.initial_count + 2)

    def test_primary_can_recover_without_explicit_lost_callback(self):
        # A callback can return before the stale timer. The old source and
        # fused references must not permanently lock out its new placement.
        for t in (2., 2.15, 2.30, 2.45, 2.60):
            self.send('primary', t, .65)
        self.assertTrue(self.r.valid_state['mug'])
        self.assertEqual(self.r.last_fused_source['mug'], 'primary')
        self.assertAlmostEqual(self.r.messages[-1].pose.position.x, .65)

    def test_recent_primary_keeps_blocking_misaligned_handoff(self):
        for t in (.6, .75, .9, 1.05, 1.2, 1.35):
            self.send('primary', t, .1)
            self.send('table', t, .25)
        self.lose('primary')
        count = len(self.r.messages)
        self.send('table', 1.5, .25)
        self.assertFalse(self.r.valid_state['mug'])
        self.assertEqual(len(self.r.messages), count)
        self.assertTrue(any('Blocked' in w for w in self.r.warnings))

    def test_returning_misaligned_primary_does_not_interrupt_good_table_output(self):
        self.lose('primary')
        self.send('table', .6, .12)
        self.assertEqual(self.r.last_fused_source['mug'], 'table')
        self.regain('primary')
        for t in (.75, .9, 1.05, 1.2, 1.35, 1.5, 1.65):
            self.send('primary', t, .5)
            self.assertTrue(self.r.valid_state['mug'])
            self.send('table', t, .12)
            self.assertTrue(self.r.valid_state['mug'])
            self.assertEqual(self.r.last_fused_source['mug'], 'table')
        self.assertTrue(any('continuing fresh table' in w for w in self.r.warnings))
        # Primary regains preference once it can actually pass the same
        # handoff bound. No lower quality or stale table pose is required.
        self.lose('primary'); self.regain('primary')
        for t in (1.8, 1.95, 2.1):
            self.send('table', t, .12)
            self.send('primary', t + .01, .121)
            self.assertTrue(self.r.valid_state['mug'])
        self.assertEqual(self.r.last_fused_source['mug'], 'primary')

    def test_burst_of_queued_samples_does_not_count_as_stationary_duration(self):
        self.lose('primary', 'table'); self.regain('table')
        for stamp in (1.4, 1.55, 1.7, 1.85, 2.):
            self.send('table', 2., .6, stamp=stamp)
        self.assertFalse(self.r.valid_state['mug'])
        self.assertEqual(len(self.r.messages), self.initial_count)

    def test_moving_candidate_does_not_reacquire_despite_smooth_motion(self):
        self.lose('primary', 'table'); self.regain('table')
        for i in range(12):
            self.send('table', 2. + .15*i, .4 + .02*i)
        self.assertFalse(self.r.valid_state['mug'])
        self.assertEqual(len(self.r.messages), self.initial_count)

    def test_rejection_or_vision_loss_requires_a_new_stable_window(self):
        for failure in ('lost', 'duplicate', 'workspace', 'stale', 'future'):
            with self.subTest(failure=failure):
                # Start each case from the same last valid reference.
                self.r = marker_receiver()
                self.r.max_pose_age_ns = 750_000_000
                self.r.max_future_ns = 100_000_000
                for t in (0., .15, .3, .45):
                    self.send('primary', t, .1)
                self.lose('primary'); self.regain('table')
                for t in (2., 2.15, 2.3, 2.45):
                    self.send('table', t, .6)
                if failure == 'lost':
                    self.lose('table'); self.regain('table')
                elif failure == 'duplicate':
                    self.send('table', 2.46, .6, stamp=2.45)
                elif failure == 'workspace':
                    self.send('table', 2.46, 1.01)
                elif failure == 'stale':
                    self.send('table', 2.46, .6, stamp=1.)
                else:
                    self.send('table', 2.46, .6, stamp=3.)
                count = len(self.r.messages)
                self.send('table', 2.6, .6)
                self.assertFalse(self.r.valid_state['mug'])
                self.assertEqual(len(self.r.messages), count)
                for t in (2.75, 2.9, 3.05, 3.2):
                    self.send('table', t, .6)
                self.assertTrue(self.r.valid_state['mug'])

    def test_no_fresh_frames_after_loss_never_republishes_old_pose(self):
        self.lose('primary', 'table')
        self.now = 10.
        for _ in range(10):
            self.r.check_stale_objects()
            self.r.publish_fused('mug')
        self.assertFalse(self.r.valid_state['mug'])
        self.assertEqual(len(self.r.messages), self.initial_count)

    def test_longitudinal_roll_is_ignored_but_changing_axis_prevents_recovery(self):
        for tilt in (False, True):
            with self.subTest(tilt=tilt):
                self.r = marker_receiver()
                for t in (0., .15, .3, .45):
                    self.send('primary', t, .1)
                self.lose('primary', 'table'); self.regain('table')
                for i in range(5):
                    rotation = Rotation.from_euler('x' if tilt else 'z', 20*i,
                                                   degrees=True).as_matrix()
                    self.send('table', 2. + .15*i, .6, rotation=rotation)
                self.assertEqual(self.r.valid_state['mug'], not tilt)

    def test_recovering_one_pen_does_not_clear_the_other_pen(self):
        from collections import deque
        self.r.objects['other'] = dict(self.r.objects['mug'])
        self.r.base_publishers['other'] = SimpleNamespace(publish=lambda msg: None)
        self.r.source_publishers['other'] = SimpleNamespace(publish=lambda msg: None)
        for source in self.r.camera_sources:
            key = (source, 'other')
            for name in ('source_poses', 'previous_source_poses', 'last_receive_monotonic'):
                getattr(self.r, name)[key] = None
            self.r.last_timestamp_ns[key] = -1
            self.r.consecutive_valid[key] = 0
            self.r.vision_valid[key] = True
            self.r.stability_scores[key] = 0.
            self.r.reacquisition_samples[key] = deque(maxlen=120)
        for t in (.5, .65, .8):
            self.send('primary', t, .3, object_id='other')
        self.lose('primary', 'table'); self.regain('table')
        for t in (2., 2.15, 2.30, 2.45, 2.60):
            self.send('primary', t, .3, object_id='other')
            self.send('table', t, .6)
        self.assertTrue(self.r.valid_state['mug'])
        self.assertTrue(self.r.valid_state['other'])
        self.assertEqual(self.r.last_fused_source['mug'], 'table')
        self.assertEqual(self.r.last_fused_source['other'], 'primary')
        self.assertAlmostEqual(self.r.last_fused_pose['other'][0][0], .3)


if __name__ == '__main__':
    unittest.main()
