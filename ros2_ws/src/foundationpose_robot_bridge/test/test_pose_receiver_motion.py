"""Exercise actual receiver callbacks without creating ROS nodes or publishers."""
import time
import unittest
from types import SimpleNamespace

import numpy as np
from geometry_msgs.msg import PoseStamped
from foundationpose_robot_bridge.pose_receiver import PoseReceiver


def receiver():
    r = SimpleNamespace()
    for name in ("reject_source", "process_vision_valid", "process_pose",
                 "rotation_distance", "eligible_sources", "publish_fused"):
        setattr(r, name, getattr(PoseReceiver, name).__get__(r))
    r.objects = {"mug": {"trusted_source": "primary"}}
    r.camera_sources = {"primary": "primary_frame", "table": "table_frame"}
    r.multi_source = True
    r.base_frame = "base"
    r.required_consecutive_valid = 3
    r.max_pose_age_ns = int(1e12)  # Synthetic timestamps; no clock mocking.
    r.max_future_ns = int(1e12)
    r.stale_timeout_sec = .8
    r.workspace_min = np.array([-1., -1., -.05])
    r.workspace_max = np.array([1., 1., 1.5])
    r.max_translation_jump_m = .2
    r.max_rotation_jump_deg = 75.
    r.stability_translation_scale_m = .01
    r.stability_rotation_scale_deg = 5.
    r.stability_ema_alpha = .25
    r.max_stability_score = 3.
    r.fusion_translation_agreement_m = .02
    r.fusion_rotation_agreement_deg = 10.
    r.fusion_weight_floor = .05
    r.source_switch_translation_m = .03
    r.source_switch_rotation_deg = 20.
    keys = [(s, "mug") for s in r.camera_sources]
    for attr in ("source_poses", "previous_source_poses", "last_receive_monotonic"):
        setattr(r, attr, dict.fromkeys(keys))
    r.last_timestamp_ns = dict.fromkeys(keys, -1)
    r.consecutive_valid = dict.fromkeys(keys, 0)
    r.vision_valid = dict.fromkeys(keys, True)
    r.stability_scores = dict.fromkeys(keys, 0.)
    r.last_fused_pose = {}; r.last_fused_timestamp_ns = {}; r.last_fused_source = {}
    r.fused_motion_history = {}; r.valid_state = {}; r.messages = []; r.warnings = []
    r.publish_valid = lambda oid, value: r.valid_state.update({oid: value})
    r.publish_object_tf = lambda *args: None
    r.get_logger = lambda: SimpleNamespace(warning=lambda text, **kw: r.warnings.append(text))
    r.base_publishers = {"mug": SimpleNamespace(publish=r.messages.append)}
    r.source_publishers = {"mug": SimpleNamespace(publish=lambda msg: None)}
    r.tf_buffer = SimpleNamespace(transform=lambda msg, *a, **kw: msg)
    return r


def feed(r, source, stamp, x, angle=0):
    msg = PoseStamped()
    msg.header.frame_id = source + "_frame"
    ns = int(stamp * 1e9)
    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(ns, 1000000000)
    msg.pose.position.x = float(x)
    msg.pose.position.z = .1
    msg.pose.orientation.z = float(np.sin(angle/2))
    msg.pose.orientation.w = float(np.cos(angle/2))
    r.process_pose(source, "mug", msg)


class ReceiverMotionTest(unittest.TestCase):
    def test_validity_repeats_for_fresh_poses_but_not_duplicate_poses(self):
        r = receiver(); t = time.time() - 5
        validity = []
        r.valid_publishers = {'mug': SimpleNamespace(publish=lambda m: validity.append(m.data))}
        r.publish_valid = PoseReceiver.publish_valid.__get__(r)
        for i in range(6):
            feed(r, 'primary', t + .1*i, .1)
        self.assertEqual(validity, [False, False, True, True, True, True])
        self.assertEqual(len(r.messages), 4)
        # A timer/backup callback with no new selected observation must not
        # advertise another fresh valid observation.
        r.publish_fused('mug')
        self.assertEqual(len(validity), 6)
        r.process_vision_valid('primary', 'mug', SimpleNamespace(data=False))
        self.assertFalse(validity[-1])

    def test_unstable_primary_uses_stable_backup_without_waiting_for_lost(self):
        r = receiver(); t = time.time() - 5
        for i in range(4):
            feed(r, "primary", t + .1*i, .1)
            feed(r, "table", t + .1*i, .12)
        r.stability_scores['primary', 'mug'] = r.max_stability_score + 1
        feed(r, 'table', t + .4, .12)
        self.assertTrue(r.valid_state['mug'])
        self.assertEqual(r.last_fused_source['mug'], 'table')

    def test_stale_primary_uses_fresh_aligned_backup(self):
        r = receiver(); t = time.time() - 5
        for i in range(4):
            feed(r, 'primary', t + .1*i, .1)
            feed(r, 'table', t + .1*i, .12)
        r.last_receive_monotonic['primary', 'mug'] -= 1.
        feed(r, 'table', t + .4, .12)
        self.assertTrue(r.valid_state['mug'])
        self.assertEqual(r.last_fused_source['mug'], 'table')

    def test_slow_lift_and_rotation_keep_publishing(self):
        r = receiver(); t = time.time() - 5
        for i in range(15):
            feed(r, "primary", t + .2*i, .04*i, .05*i)
        self.assertTrue(r.valid_state["mug"])
        self.assertEqual(len(r.messages), 13)
        self.assertLess(r.stability_scores["primary", "mug"], .01)

    def test_fresh_backup_can_follow_motion_after_primary_lost(self):
        r = receiver(); t = time.time() - 5
        for i in range(6):
            feed(r, "primary", t + .2*i, .04*i)
            feed(r, "table", t + .2*i, .04*i)
        r.process_vision_valid("primary", "mug", SimpleNamespace(data=False))
        self.assertFalse(r.valid_state["mug"])  # Backup's old sample is not new.
        feed(r, "table", t + 1.2, .24)
        self.assertTrue(r.valid_state["mug"])
        self.assertEqual(r.last_fused_source["mug"], "table")

    def test_misaligned_backup_remains_blocked(self):
        r = receiver(); t = time.time() - 5
        for i in range(6):
            feed(r, "primary", t + .2*i, .04*i)
            feed(r, "table", t + .2*i, .04*i + .09)
        self.assertTrue(any("backup alignment not ready" in warning for warning in r.warnings))
        r.process_vision_valid("primary", "mug", SimpleNamespace(data=False))
        feed(r, "table", t + 1.2, .33)
        self.assertFalse(r.valid_state["mug"])
        self.assertEqual(r.last_fused_source["mug"], "primary")
        self.assertTrue(any("Blocked" in warning for warning in r.warnings))

    def test_jump_and_workspace_gates_remain(self):
        r = receiver(); t = time.time() - 5
        for i in range(3): feed(r, "primary", t + .1*i, .1)
        feed(r, "primary", t + .3, .5)
        self.assertFalse(r.valid_state["mug"])
        self.assertTrue(any("translation jump" in w for w in r.warnings))
        feed(r, "primary", t + .4, 2.)
        self.assertTrue(any("workspace" in w for w in r.warnings))


if __name__ == "__main__":
    unittest.main()
