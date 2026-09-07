"""Keep object IDs, assets, legacy config paths and bridge registry consistent."""
from pathlib import Path
import struct
import unittest

import numpy as np
import yaml
from pose_source import load_pose_source_config


ROOT = Path(__file__).resolve().parent


class ObjectConfigTest(unittest.TestCase):
    def test_configs_and_legacy_names_select_can_not_bowl(self):
        for prefix in ("ycb", "dual_camera", "drawer_handle"):
            current = ROOT / "config" / f"{prefix}_mug_meat_can.yml"
            legacy = ROOT / "config" / f"{prefix}_mug_bowl.yml"
            self.assertEqual(yaml.safe_load(current.read_text()), yaml.safe_load(legacy.read_text()))
            config = load_pose_source_config(str(current))
            objects = {obj.object_id: obj for obj in config["objects"]}
            self.assertIn("mug_1", objects)
            self.assertIn("meat_can_1", objects)
            self.assertNotIn("bowl_1", objects)
            self.assertEqual(objects["meat_can_1"].category, "meat_can")
            self.assertTrue(Path(objects["meat_can_1"].mesh_path).is_file())

    def test_bridge_matches_dual_object_list(self):
        path = ROOT.parent / "ros2_ws/src/foundationpose_robot_bridge/config/robot_objects.yml"
        objects = yaml.safe_load(path.read_text())["objects"]
        self.assertEqual(set(objects), {"mug_1", "meat_can_1"})
        self.assertEqual(objects["meat_can_1"]["rotation_symmetry"], "none")
        self.assertEqual(objects["meat_can_1"]["tf_frame"], "tracked_meat_can_1")
        self.assertEqual(objects["meat_can_1"]["mesh_scale"], [1., 1., 1.])

    def test_mesh_material_texture_and_scale(self):
        folder = ROOT / "models/ycb/meat_can"
        text = (folder / "meat_can.obj").read_text()
        self.assertIn("mtllib textured.mtl", text)
        self.assertIn("map_Kd texture_map.png", (folder / "textured.mtl").read_text())
        with (folder / "texture_map.png").open("rb") as stream:
            header = stream.read(24)
        self.assertEqual(header[:8], b"\x89PNG\r\n\x1a\n")
        self.assertEqual(struct.unpack(">II", header[16:24]), (4096, 4096))
        vertices = np.array([[float(x) for x in line.split()[1:4]]
                             for line in text.splitlines() if line.startswith("v ")])
        self.assertTrue(np.isfinite(vertices).all())
        np.testing.assert_allclose(np.ptp(vertices, axis=0), [.102085, .060103, .083543])
        self.assertEqual(sum(line.startswith("f ") for line in text.splitlines()), 16384)


if __name__ == "__main__":
    unittest.main()
