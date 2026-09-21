import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from calibrate_table_from_tracking import (
    closest_axis_rotation, estimate_single_axis, estimate_single_full, pair_records, rigid_fit,
)


class CalibrationTest(unittest.TestCase):
    def test_rigid_fit_direction_and_reflection(self):
        source = np.array([[0, 0, 0], [.2, 0, 0], [0, .3, 0], [.1, .1, .2]])
        expected_r = Rotation.from_euler("xyz", [20, -15, 35], degrees=True).as_matrix()
        expected_t = np.array([.5, -.3, .7])
        r, t = rigid_fit(source, source @ expected_r.T + expected_t)
        np.testing.assert_allclose(r, expected_r, atol=1e-12)
        np.testing.assert_allclose(t, expected_t, atol=1e-12)
        self.assertAlmostEqual(np.linalg.det(r), 1)

    def test_collinear_positions_rejected(self):
        source = np.array([[0, 0, 0], [.2, 0, 0], [.4, 0, 0]])
        with self.assertRaisesRegex(ValueError, "collinear"):
            rigid_fit(source, source + 1)

    def test_single_axis_recovers_observable_transform_despite_random_roll(self):
        rng = np.random.default_rng(4)
        base_primary_r = Rotation.from_euler("xyz", [-30, 20, 5], degrees=True)
        base_primary_t = np.array([-.4, -.7, .6])
        old_r = Rotation.from_euler("xyz", [10, 35, -25], degrees=True).as_matrix()
        table_axis = np.array([.7, .2, .4]); table_axis /= np.linalg.norm(table_axis)
        axis_base_old = old_r @ table_axis
        adjustment_axis = np.cross(axis_base_old, [0, 0, 1])
        adjustment_axis /= np.linalg.norm(adjustment_axis)
        expected_r = Rotation.from_rotvec(adjustment_axis * .15).as_matrix() @ old_r
        expected_t = np.array([.3, -.8, .5])
        table_pos = np.array([.2, -.1, 1.1])
        primary_pos = base_primary_r.inv().apply(expected_r @ table_pos + expected_t - base_primary_t)
        primary_axis = base_primary_r.inv().apply(expected_r @ table_axis)
        table_obj = Rotation.from_matrix(closest_axis_rotation(np.eye(3), np.array([0, 0, 1]), table_axis))
        primary_obj = Rotation.from_matrix(closest_axis_rotation(np.eye(3), np.array([0, 0, 1]), primary_axis))
        pairs = []
        for i in range(450):
            pairs.append({"timestamp_ns": int(i * 1e8), "skew_s": .01,
                          "primary": (primary_pos + rng.normal(0, .0004, 3)).tolist(),
                          "table": (table_pos + rng.normal(0, .0004, 3)).tolist(),
                          "primary_quaternion": (primary_obj * Rotation.from_rotvec([0, 0, rng.uniform(-3, 3)])).as_quat(),
                          "table_quaternion": (table_obj * Rotation.from_rotvec([0, 0, rng.uniform(-3, 3)])).as_quat()})
        reference = {"translation": base_primary_t.tolist(), "quaternion_xyzw": base_primary_r.as_quat().tolist()}
        old = {"translation": [1, 1, 1], "quaternion_xyzw": Rotation.from_matrix(old_r).as_quat().tolist()}
        result, metrics = estimate_single_axis(pairs, reference, old)
        np.testing.assert_allclose(result[:3, :3], expected_r, atol=1e-10)
        np.testing.assert_allclose(result[:3, 3], expected_t, atol=.00015)
        self.assertLess(metrics["after_validation_position_p95_m"], .002)
        self.assertFalse(metrics["multi_position_validation_completed"])
        with self.assertRaisesRegex(ValueError, "rotations are unstable"):
            estimate_single_full(pairs, reference, old)

    def test_full_pose_alignment_recovers_transform_with_nonidentity_reference(self):
        rng = np.random.default_rng(10)
        primary_r = Rotation.from_euler("xyz", [100, -25, 15], degrees=True)
        primary_t = np.array([-.3, -.7, .6])
        table_r = Rotation.from_euler("xyz", [-130, 20, -35], degrees=True)
        table_t = np.array([.6, .8, .5])
        object_r = Rotation.from_euler("xyz", [5, 10, 45], degrees=True)
        object_t = np.array([.4, -.1, .08])
        pairs = []
        for i in range(450):
            pair = {"timestamp_ns": int(i * 1e8), "skew_s": .02}
            for name, r, t in [("primary", primary_r, primary_t), ("table", table_r, table_t)]:
                pair[name] = (r.inv().apply(object_t - t) + rng.normal(0, .0003, 3)).tolist()
                pair[name + "_quaternion"] = (r.inv() * object_r * Rotation.from_rotvec(rng.normal(0, .0003, 3))).as_quat()
            pairs.append(pair)
        reference = {"translation": primary_t.tolist(), "quaternion_xyzw": primary_r.as_quat().tolist()}
        old = {"translation": [1, 1, 1], "quaternion_xyzw": [0, 0, 0, 1]}
        result, metrics = estimate_single_full(pairs, reference, old)
        np.testing.assert_allclose(result[:3, :3], table_r.as_matrix(), atol=.0002)
        np.testing.assert_allclose(result[:3, 3], table_t, atol=.0002)
        self.assertLess(metrics["after_validation_rotation_p95_deg"], .1)
        self.assertLess(metrics["after_validation_position_p95_m"], .002)

    def test_opposite_axis_rejected(self):
        with self.assertRaisesRegex(ValueError, "Opposite"):
            closest_axis_rotation(np.eye(3), np.array([0, 0, 1]), np.array([0, 0, -1]))

    def test_pairing_rejects_lost_wrong_object_and_excessive_skew(self):
        def record(frame, timestamp, status="TRACKING", object_id="marker"):
            return {"camera_frame": frame, "timestamp": timestamp, "tracking_status": status,
                    "object_id": object_id, "pose": {"position": [0, 0, 1], "quaternion": [0, 0, 0, 1]}}
        rows = [record("primary", 0), record("table", 1_000_000),
                record("primary", 1_000_000_000), record("table", 1_001_000_000, "LOST"),
                record("primary", 2_000_000_000), record("table", 2_001_000_000, object_id="other"),
                record("primary", 3_000_000_000), record("table", 3_500_000_000)]
        self.assertEqual(len(pair_records(rows, "primary", "table", "marker")), 1)


if __name__ == "__main__":
    unittest.main()
