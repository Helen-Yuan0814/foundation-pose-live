"""Exercise configured tracker validation without loading CUDA or cameras."""
import ast
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest

import numpy as np
from scipy.spatial.transform import Rotation
import yaml

from pose_source import PoseValidator, load_pose_source_config
from tracking_quality import validated_track
from tracking_recovery import LossPromptState
from test_tracking_quality import Estimator


ROOT = Path(__file__).resolve().parent


def prepare_tracker(config):
    tree = ast.parse((ROOT / "interactive.py").read_text())
    function = next(node for node in tree.body
                    if isinstance(node, ast.FunctionDef) and node.name == "prepare_tracker")
    namespace = {
        "np": np,
        "PoseValidator": PoseValidator,
        "LossPromptState": LossPromptState,
        "FoundationPose": lambda **kwargs: Estimator([]),
        "trimesh": SimpleNamespace(bounds=SimpleNamespace(
            oriented_bounds=lambda mesh: (np.eye(4), np.ones(3)))),
    }
    exec(compile(ast.Module(body=[function], type_ignores=[]), "interactive.py", "exec"), namespace)
    mesh = SimpleNamespace(vertices=np.zeros((3, 3)), vertex_normals=np.ones((3, 3)))
    return namespace["prepare_tracker"](
        config["objects"][0], mesh, None, None, None, config["validation"])


class RotationSymmetryTest(unittest.TestCase):
    def test_marker_roll_remains_trackable_in_both_configs(self):
        for name in ("clarus_marker.yml", "dual_camera_clarus_marker.yml"):
            with self.subTest(config=name):
                config = load_pose_source_config(ROOT / "config" / name)
                tracker = prepare_tracker(config)
                validator = tracker["validator"]
                pose = np.eye(4)
                pose[2, 3] = 1.0
                # A pen tilted in camera coordinates: local roll is not camera yaw.
                reference = Rotation.from_euler("xyz", [42, 70, -20], degrees=True).as_matrix()
                pose[:3, :3] = reference
                self.assertTrue(validator.validate(pose)[0])
                estimator = tracker["estimator"]
                for angle in (175, -70, 90, -179, 0):
                    pose[:3, :3] = reference @ Rotation.from_euler("z", angle, degrees=True).as_matrix()
                    estimator.candidates = iter([pose.copy()])
                    result, reason = validated_track(
                        estimator, validator, {}, lambda: (True, None), 2)
                    self.assertIsNone(reason)
                    np.testing.assert_allclose(result, pose)
                # Retain both tilt and tip/rear discrimination, plus translation.
                for tilt in (90, 180):
                    pose[:3, :3] = reference @ Rotation.from_euler("x", tilt, degrees=True).as_matrix()
                    self.assertEqual(validator.validate(pose), (False, "rotation_jump"))
                pose[:3, :3] = reference
                pose[0, 3] = .3
                self.assertEqual(validator.validate(pose), (False, "translation_jump"))
                pose[0, 3] = 0
                estimator.candidates = iter([pose.copy()])
                result, reason = validated_track(
                    estimator, validator, {}, lambda: (False, "insufficient_depth_support"), 2)
                self.assertIsNone(result)
                self.assertEqual(reason, "insufficient_depth_support")

    def test_marker_registry_matches_tracker_symmetry(self):
        registry = ROOT.parent / "ros2_ws/src/foundationpose_robot_bridge/config/clarus_marker_objects.yml"
        objects = yaml.safe_load(registry.read_text())["objects"]
        config = load_pose_source_config(ROOT / "config/dual_camera_clarus_marker.yml")
        spec = config["objects"][0]
        self.assertEqual(spec.rotation_symmetry, "axial_z")
        self.assertEqual(objects[spec.object_id]["rotation_symmetry"], spec.rotation_symmetry)

    def test_defaults_overrides_and_invalid_symmetry(self):
        mesh = ROOT / "models/clarus_marker/clarus_marker_uncapped.obj"
        with TemporaryDirectory() as directory:
            path = Path(directory) / "config.yml"
            for category, explicit, expected in (
                ("marker", None, "none"), ("bowl", None, "axial_z"),
                ("bowl", "none", "none"), ("marker", "axial_z", "axial_z"),
                ("marker", "axial_x", None),
            ):
                with self.subTest(category=category, symmetry=explicit):
                    item = dict(id="object", category=category, mesh=str(mesh))
                    if explicit is not None:
                        item["rotation_symmetry"] = explicit
                    path.write_text(yaml.safe_dump(dict(objects=[item])))
                    if expected is None:
                        with self.assertRaisesRegex(ValueError, "Unsupported rotation_symmetry"):
                            load_pose_source_config(path)
                    else:
                        config = load_pose_source_config(path)
                        validator = prepare_tracker(config)["validator"]
                        self.assertEqual(validator.rotation_symmetry, expected)
                        if expected == "none":
                            pose = np.eye(4); pose[2, 3] = 1
                            self.assertTrue(validator.validate(pose)[0])
                            pose[:3, :3] = Rotation.from_euler("z", 120, degrees=True).as_matrix()
                            self.assertEqual(validator.validate(pose), (False, "rotation_jump"))


if __name__ == "__main__":
    unittest.main()
