import unittest
import numpy as np

from pose_source import PoseValidator
from tracking_quality import depth_support, validated_track


class Tensor:
    def __init__(self, value):
        self.value = value.copy()

    def clone(self):
        return Tensor(self.value)


class Estimator:
    def __init__(self, candidates):
        self.pose_last = Tensor(np.eye(4))
        self.candidates = iter(candidates)
        self.seeds = []
        self.iterations = []

    def track_one(self, iteration):
        self.seeds.append(self.pose_last.value.copy())
        self.iterations.append(iteration)
        pose = next(self.candidates)
        self.pose_last = Tensor(pose)
        return pose


class TrackingQualityTest(unittest.TestCase):
    def test_depth_support(self):
        rendered = np.ones((20, 20))
        self.assertTrue(depth_support(rendered, rendered + .005)[0])
        self.assertEqual(depth_support(rendered, rendered - .1)[1], "object_occluded")
        self.assertEqual(depth_support(rendered, rendered + .1)[1], "depth_model_mismatch")
        self.assertFalse(depth_support(rendered, np.zeros_like(rendered))[0])
        self.assertFalse(depth_support(rendered, rendered * np.nan)[0])

    def test_partial_occlusion_and_depth_holes(self):
        rendered = np.ones((20, 20))
        measured = rendered.copy()
        measured[:8] -= .1
        measured[8:10] = 0
        self.assertTrue(depth_support(rendered, measured)[0])

    def test_offscreen_model_cannot_pass(self):
        self.assertFalse(depth_support(np.zeros((20, 20)), np.ones((20, 20)))[0])

    def validator(self):
        return PoseValidator(min_depth_m=.15, max_depth_m=2,
                             max_translation_jump_m=.15, max_rotation_jump_deg=60,
                             max_rotation_orthogonality_error=.05)

    def test_retry_uses_original_seed_not_failed_refinement(self):
        bad = np.eye(4); bad[2, 3] = 5
        good = np.eye(4); good[2, 3] = 1
        e = Estimator([bad, good]); v = self.validator()
        pose, reason = validated_track(e, v, {}, lambda: (True, None), 2)
        np.testing.assert_array_equal(pose, good)
        np.testing.assert_array_equal(e.seeds[0], e.seeds[1])
        self.assertEqual(e.iterations, [2, 4])
        self.assertIsNone(reason)

    def test_visual_failure_rolls_back_both_states(self):
        good = np.eye(4); good[2, 3] = 1
        e = Estimator([good, good]); v = self.validator(); v.validate(good)
        original = e.pose_last.value.copy()
        pose, reason = validated_track(e, v, {}, lambda: (False, "depth_model_mismatch"), 2)
        self.assertIsNone(pose)
        self.assertEqual(reason, "depth_model_mismatch")
        np.testing.assert_array_equal(e.pose_last.value, original)
        np.testing.assert_array_equal(v.last_accepted_pose, good)

    def test_occlusion_does_not_spend_extra_refinement(self):
        good = np.eye(4); good[2, 3] = 1
        e = Estimator([good]); v = self.validator()
        pose, reason = validated_track(e, v, {}, lambda: (False, "object_occluded"), 2)
        self.assertIsNone(pose)
        self.assertEqual(e.iterations, [2])
        self.assertIsNone(v.last_accepted_pose)

    def test_bowl_yaw_is_not_tracking_loss_but_tilt_is(self):
        from scipy.spatial.transform import Rotation
        v = self.validator(); v.rotation_symmetry = "axial_z"
        pose = np.eye(4); pose[2, 3] = 1
        self.assertTrue(v.validate(pose)[0])
        pose[:3, :3] = Rotation.from_euler("z", 125, degrees=True).as_matrix()
        self.assertTrue(v.validate(pose)[0])
        pose[:3, :3] = Rotation.from_euler("x", 90, degrees=True).as_matrix()
        self.assertEqual(v.validate(pose), (False, "rotation_jump"))


if __name__ == "__main__":
    unittest.main()
