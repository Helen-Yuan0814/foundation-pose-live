"""Two identical pens retain separate observations, handoffs and validity."""
from pathlib import Path
import time
from types import SimpleNamespace
import unittest

import yaml

from foundationpose_robot_bridge.pose_relay import PoseRelay
from test_pose_receiver_motion import receiver


PACKAGE = Path(__file__).resolve().parents[1]


class TwoMarkerRoutingTest(unittest.TestCase):
    def test_same_camera_frame_can_update_both_pens_and_loss_is_independent(self):
        objects = yaml.safe_load(
            (PACKAGE / 'config/clarus_marker_objects.yml').read_text())['objects']
        self.assertEqual(set(objects), {'clarus_marker_1', 'clarus_marker_2'})
        r = receiver(objects)
        messages = {oid: [] for oid in objects}
        r.base_publishers = {
            oid: SimpleNamespace(publish=messages[oid].append) for oid in objects}
        keys = [(source, oid) for source in r.camera_sources for oid in objects]
        r.vision_valid = dict.fromkeys(keys, False)
        relay = SimpleNamespace(
            objects=objects,
            frame_to_source={frame: source for source, frame in r.camera_sources.items()},
            max_pose_age_ns=750_000_000, max_future_ns=100_000_000,
            stale_timeout_sec=.8,
            last_frame_number=dict.fromkeys(keys, -1),
            last_receive_monotonic=dict.fromkeys(keys),
            valid_state=dict.fromkeys(keys),
            pose_publishers={
                (source, oid): SimpleNamespace(
                    publish=lambda msg, s=source, o=oid: r.process_pose(s, o, msg))
                for source, oid in keys},
            valid_publishers={
                (source, oid): SimpleNamespace(
                    publish=lambda msg, s=source, o=oid: r.process_vision_valid(s, o, msg))
                for source, oid in keys},
            get_logger=lambda: SimpleNamespace(warning=lambda *a, **kw: None),
        )
        for name in ('publish_valid', 'reject', 'process_record'):
            setattr(relay, name, getattr(PoseRelay, name).__get__(relay))

        def send(source, oid, frame, x, tracking=True, stamp=None):
            relay.process_record(dict(
                object_id=oid, category='marker', camera_name=source,
                camera_frame=r.camera_sources[source],
                timestamp=stamp if stamp is not None else time.time_ns(),
                frame_number=frame,
                tracking_status='TRACKING' if tracking else 'LOST',
                pose=dict(position=[x, 0., .1], quaternion=[0., 0., 0., 1.])
                if tracking else None))

        for frame in range(1, 5):
            # Both objects have exactly the same camera-frame number/stamp.
            # Deduplication must be per camera AND object, never per mesh/frame.
            stamp = time.time_ns()
            for source in r.camera_sources:
                send(source, 'clarus_marker_1', frame, .1, stamp=stamp)
                send(source, 'clarus_marker_2', frame, .4, stamp=stamp)
        for oid, x in (('clarus_marker_1', .1), ('clarus_marker_2', .4)):
            self.assertTrue(r.valid_state[oid])
            self.assertEqual(r.last_fused_source[oid], 'primary')
            self.assertAlmostEqual(messages[oid][-1].pose.position.x, x)

        # Pen 2 switches to table while pen 1 stays on primary.
        send('primary', 'clarus_marker_2', 5, .4, tracking=False)
        send('table', 'clarus_marker_2', 5, .4)
        self.assertTrue(r.valid_state['clarus_marker_2'])
        self.assertEqual(r.last_fused_source['clarus_marker_2'], 'table')
        self.assertEqual(r.last_fused_source['clarus_marker_1'], 'primary')

        # Losing pen 2 in both cameras must not invalidate or overwrite pen 1.
        pen2_count = len(messages['clarus_marker_2'])
        send('table', 'clarus_marker_2', 6, .4, tracking=False)
        self.assertFalse(r.valid_state['clarus_marker_2'])
        send('primary', 'clarus_marker_1', 6, .1)
        self.assertTrue(r.valid_state['clarus_marker_1'])
        self.assertAlmostEqual(messages['clarus_marker_1'][-1].pose.position.x, .1)
        self.assertEqual(len(messages['clarus_marker_2']), pen2_count)


if __name__ == '__main__':
    unittest.main()
