import math
import unittest

import numpy as np

from foundationpose_robot_bridge.pose_fusion import (
    pose_disagreement,
    prioritize_trusted_source,
    select_or_fuse_candidates,
    weighted_quaternion_average,
)
from foundationpose_robot_bridge.transforms import (
    align_axial_z_rotation_to_reference,
    axial_z_rotation_distance_degrees,
)


class PoseFusionTest(unittest.TestCase):
    def test_trusted_source_must_establish_initial_reference(self):
        self.assertEqual(
            prioritize_trusted_source(["table"], "primary", has_reference=False),
            [],
        )
        self.assertEqual(
            prioritize_trusted_source(
                ["table", "primary"], "primary", has_reference=False
            ),
            ["primary"],
        )
        self.assertEqual(
            prioritize_trusted_source(["table"], "primary", has_reference=True),
            ["table"],
        )

    def test_quaternion_average_handles_opposite_signs(self):
        quaternion = np.array([0.0, 0.0, math.sin(0.2), math.cos(0.2)])
        result = weighted_quaternion_average([quaternion, -quaternion], [1.0, 1.0])
        self.assertAlmostEqual(abs(float(np.dot(result, quaternion))), 1.0, places=7)

    def test_agreeing_sources_are_weighted_toward_more_stable_source(self):
        candidates = {
            "stable": {
                "position": [0.0, 0.0, 0.0],
                "quaternion": [0.0, 0.0, 0.0, 1.0],
                "stability_score": 0.1,
            },
            "noisy": {
                "position": [0.02, 0.0, 0.0],
                "quaternion": [0.0, 0.0, 0.0, 1.0],
                "stability_score": 1.0,
            },
        }
        position, _, label, disagreements = select_or_fuse_candidates(
            candidates, 0.03, 10.0
        )
        self.assertEqual(label, "fused:stable+noisy")
        self.assertEqual(disagreements, [])
        self.assertGreater(position[0], 0.0)
        self.assertLess(position[0], 0.01)

    def test_disagreeing_source_is_not_averaged(self):
        candidates = {
            "stable": {
                "position": [0.1, 0.2, 0.3],
                "quaternion": [0.0, 0.0, 0.0, 1.0],
                "stability_score": 0.1,
            },
            "noisy": {
                "position": [0.3, 0.2, 0.3],
                "quaternion": [0.0, 0.0, 0.0, 1.0],
                "stability_score": 1.0,
            },
        }
        position, quaternion, label, disagreements = select_or_fuse_candidates(
            candidates, 0.03, 10.0
        )
        np.testing.assert_allclose(position, candidates["stable"]["position"])
        np.testing.assert_allclose(quaternion, candidates["stable"]["quaternion"])
        self.assertEqual(label, "stable")
        self.assertEqual(len(disagreements), 1)

    def test_pose_disagreement_reports_translation_and_rotation(self):
        half_angle = math.radians(20.0) / 2.0
        translation, rotation = pose_disagreement(
            ([0.0, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0]),
            ([0.01, 0.0, 0.0], [0.0, 0.0, math.sin(half_angle), math.cos(half_angle)]),
        )
        self.assertAlmostEqual(translation, 0.01)
        self.assertAlmostEqual(rotation, 20.0)

    def test_axial_bowl_distance_ignores_local_z_yaw(self):
        angle = math.radians(125.0)
        yaw = np.array(
            [
                [math.cos(angle), -math.sin(angle), 0.0],
                [math.sin(angle), math.cos(angle), 0.0],
                [0.0, 0.0, 1.0],
            ]
        )
        self.assertAlmostEqual(axial_z_rotation_distance_degrees(np.eye(3), yaw), 0.0)
        aligned = align_axial_z_rotation_to_reference(yaw, np.eye(3))
        np.testing.assert_allclose(aligned, np.eye(3), atol=1e-12)


if __name__ == "__main__":
    unittest.main()
