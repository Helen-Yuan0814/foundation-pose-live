"""Fresh UDP observations restore validity without replaying old samples."""
import time
from types import SimpleNamespace
import unittest

from foundationpose_robot_bridge.pose_relay import PoseRelay
from test_pose_receiver_motion import receiver


class RelayValidityTest(unittest.TestCase):
    def test_fresh_packets_restore_invalid_receiver_and_rejected_packets_do_not(self):
        r = receiver()
        key = ('primary', 'mug')
        poses, validity = [], []
        def publish_valid(message):
            validity.append(message.data)
            r.process_vision_valid('primary', 'mug', message)
        relay = SimpleNamespace(
            frame_to_source={'primary_frame': 'primary'},
            objects={'mug': {'category': 'marker'}},
            max_pose_age_ns=750_000_000, max_future_ns=100_000_000,
            last_frame_number={key: -1}, last_receive_monotonic={key: None},
            stale_timeout_sec=.8, valid_state={key: None},
            pose_publishers={key: SimpleNamespace(publish=poses.append)},
            valid_publishers={key: SimpleNamespace(publish=publish_valid)},
            get_logger=lambda: SimpleNamespace(warning=lambda *a, **k: None),
        )
        for name in ('publish_valid', 'reject', 'process_record', 'check_stale_objects'):
            setattr(relay, name, getattr(PoseRelay, name).__get__(relay))
        packet = dict(object_id='mug', category='marker', camera_frame='primary_frame',
                      camera_name='primary', tracking_status='TRACKING',
                      timestamp=time.time_ns(), frame_number=1,
                      pose=dict(position=[0, 0, 1], quaternion=[0, 0, 0, 1]))
        relay.process_record(packet)
        r.process_vision_valid('primary', 'mug', SimpleNamespace(data=False))
        packet.update(timestamp=time.time_ns(), frame_number=2)
        relay.process_record(packet)
        self.assertTrue(r.vision_valid[key])
        self.assertEqual(validity, [True, True])
        self.assertEqual(len(poses), 2)
        relay.process_record(packet)  # Duplicate cannot refresh pose or validity.
        self.assertFalse(validity[-1])
        self.assertEqual(len(poses), 2)
        packet.update(timestamp=time.time_ns(), frame_number=3, tracking_status='LOST',
                      validation_reason='insufficient_depth_support')
        relay.process_record(packet)
        self.assertFalse(validity[-1])
        self.assertEqual(len(poses), 2)
        packet.update(timestamp=time.time_ns()-2_000_000_000, tracking_status='TRACKING')
        relay.process_record(packet)
        self.assertFalse(validity[-1])
        self.assertEqual(len(poses), 2)
        packet.update(timestamp=time.time_ns(), frame_number=4)
        relay.process_record(packet)
        self.assertTrue(validity[-1])
        self.assertEqual(len(poses), 3)
        relay.last_receive_monotonic[key] -= 1
        relay.check_stale_objects()
        self.assertFalse(validity[-1])
        self.assertEqual(len(poses), 3)


if __name__ == '__main__':
    unittest.main()
