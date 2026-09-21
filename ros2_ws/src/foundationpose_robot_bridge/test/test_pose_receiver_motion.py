"""Exercise actual receiver callbacks without creating ROS nodes or publishers."""
import time
import unittest
from collections import deque
from types import SimpleNamespace

import numpy as np
from scipy.spatial.transform import Rotation
from geometry_msgs.msg import PoseStamped
from foundationpose_robot_bridge.pose_receiver import PoseReceiver
from foundationpose_robot_bridge.transforms import quaternion_xyzw_to_matrix


def receiver(objects=None):
    r = SimpleNamespace()
    for name in ("reject_source", "process_vision_valid", "process_pose",
                 "rotation_distance", "eligible_sources", "publish_fused",
                 "can_reacquire", "continuity_rejection", "check_stale_objects"):
        setattr(r, name, getattr(PoseReceiver, name).__get__(r))
    r.objects = dict(objects) if objects is not None else {"mug": {"trusted_source": "primary"}}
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
    r.reacquire_after_sec = 0.
    r.reacquire_min_samples = 5
    r.reacquire_min_span_sec = .5
    r.reacquire_translation_m = .01
    r.reacquire_rotation_deg = 10.
    keys = [(s, oid) for s in r.camera_sources for oid in r.objects]
    for attr in ("source_poses", "previous_source_poses", "last_receive_monotonic"):
        setattr(r, attr, dict.fromkeys(keys))
    r.last_timestamp_ns = dict.fromkeys(keys, -1)
    r.consecutive_valid = dict.fromkeys(keys, 0)
    r.vision_valid = dict.fromkeys(keys, True)
    r.stability_scores = dict.fromkeys(keys, 0.)
    r.reacquisition_samples = {key: deque(maxlen=120) for key in keys}
    r.last_fused_pose = {}; r.last_fused_timestamp_ns = {}; r.last_fused_source = {}
    r.last_fused_receive_monotonic = {}
    r.fused_motion_history = {}; r.valid_state = {}; r.messages = []; r.warnings = []
    r.publish_valid = lambda oid, value: r.valid_state.update({oid: value})
    r.publish_object_tf = lambda *args: None
    r.get_logger = lambda: SimpleNamespace(warning=lambda text, **kw: r.warnings.append(text))
    r.base_publishers = {oid: SimpleNamespace(publish=r.messages.append) for oid in r.objects}
    r.source_publishers = {oid: SimpleNamespace(publish=lambda msg: None) for oid in r.objects}
    r.tf_buffer = SimpleNamespace(transform=lambda msg, *a, **kw: msg)
    return r


def feed(r, source, stamp, x, angle=0, rotation=None, z=.1, y=0., object_id="mug"):
    msg = PoseStamped()
    msg.header.frame_id = source + "_frame"
    ns = int(stamp * 1e9)
    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(ns, 1000000000)
    msg.pose.position.x = float(x)
    msg.pose.position.y = float(y)
    msg.pose.position.z = float(z)
    msg.pose.orientation.z = float(np.sin(angle/2))
    msg.pose.orientation.w = float(np.cos(angle/2))
    if rotation is not None:
        q = Rotation.from_matrix(rotation).as_quat()
        msg.pose.orientation.x, msg.pose.orientation.y = float(q[0]), float(q[1])
        msg.pose.orientation.z, msg.pose.orientation.w = float(q[2]), float(q[3])
    r.process_pose(source, object_id, msg)


class ReceiverMotionTest(unittest.TestCase):
    def test_axial_roll_stays_valid_and_continuous_through_camera_handoff(self):
        r = receiver(); t = time.time() - 5
        r.objects["mug"]["rotation_symmetry"] = "axial_z"
        reference = Rotation.from_euler("xyz", [42, 70, -20], degrees=True).as_matrix()
        angles = (0, 175, -70, 90, -179, 0)
        for i, angle in enumerate(angles):
            for source, offset in (("primary", 0), ("table", 120)):
                rotation = reference @ Rotation.from_euler("z", angle + offset, degrees=True).as_matrix()
                feed(r, source, t + .1*i, .1, rotation=rotation)
            if i >= 2:
                self.assertTrue(r.valid_state["mug"])
        self.assertEqual(len(r.messages), 4)
        self.assertEqual(r.warnings, [])
        for source in ("primary", "table"):
            self.assertLess(r.stability_scores[source, "mug"], 1e-5)
        r.process_vision_valid("primary", "mug", SimpleNamespace(data=False))
        self.assertFalse(r.valid_state["mug"])  # Old table pose cannot count as fresh.
        rotation = reference @ Rotation.from_euler("z", -160, degrees=True).as_matrix()
        feed(r, "table", t + .6, .1, rotation=rotation)
        self.assertTrue(r.valid_state["mug"])
        self.assertEqual(r.last_fused_source["mug"], "table")
        self.assertEqual(len(r.messages), 5)
        for msg in r.messages:
            q = msg.pose.orientation
            actual = quaternion_xyzw_to_matrix([q.x, q.y, q.z, q.w])
            np.testing.assert_allclose(actual, reference, atol=1e-7)
        # A changed nib direction remains an actual rotation jump.
        rotation = reference @ Rotation.from_euler("x", 100, degrees=True).as_matrix()
        feed(r, "table", t + .7, .1, rotation=rotation)
        self.assertFalse(r.valid_state["mug"])
        self.assertTrue(any("rotation jump" in w for w in r.warnings))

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
