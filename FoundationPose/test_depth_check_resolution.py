"""Thin-object depth checks retain support that coarse sampling can discard."""
import ast
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest

import cv2
import numpy as np
import yaml

from pose_source import load_pose_source_config
from tracking_quality import depth_support


ROOT = Path(__file__).resolve().parent


class RenderedDepth:
    def __init__(self, value): self.value = value
    def __getitem__(self, index): return self
    def detach(self): return self
    def cpu(self): return self
    def numpy(self): return self.value


class DepthCheckResolutionTest(unittest.TestCase):
    def check(self, config_name, observed, max_width=None):
        config = load_pose_source_config(ROOT / 'config' / config_name)
        spec = config['objects'][0]
        if max_width is not None:
            spec = SimpleNamespace(depth_check_max_width=max_width)
        def render(**kw):
            # Analytic projection of a 13-pixel-wide, 96-pixel-long pen.
            w, h = kw['W'], kw['H']
            xx = np.arange(w) * 1280 / w
            yy = np.arange(h) * 720 / h
            silhouette = ((yy[:, None] >= 200) & (yy[:, None] < 296)
                          & (xx[None, :] >= 100) & (xx[None, :] < 113))
            return None, RenderedDepth(silhouette.astype(np.float32)), None
        tree = ast.parse((ROOT / 'interactive.py').read_text())
        function = next(n for n in tree.body
                        if isinstance(n, ast.FunctionDef) and n.name == 'check_tracker_depth')
        namespace = dict(cv2=cv2, depth_support=depth_support, nvdiffrast_render=render)
        exec(compile(ast.Module(body=[function], type_ignores=[]), 'interactive.py', 'exec'), namespace)
        camera = dict(cam_K=np.array([[900., 0, 640], [0, 900, 360], [0, 0, 1]]))
        estimator = SimpleNamespace(pose_last=np.eye(4), glctx=None, mesh_tensors=None)
        return namespace['check_tracker_depth'](
            camera, dict(spec=spec, estimator=estimator), dict(depth=observed))

    def test_native_depth_keeps_support_between_coarse_samples(self):
        depth = np.ones((720, 1280), dtype=np.float32)
        depth[:, ::4] = 0  # Valid measured depth remains between coarse sample columns.
        self.assertEqual(self.check('dual_camera_clarus_marker.yml', depth, 320),
                         (False, 'insufficient_depth_support'))
        for name in ('clarus_marker.yml', 'dual_camera_clarus_marker.yml'):
            self.assertEqual(self.check(name, depth), (True, None))

    def test_native_depth_still_rejects_occlusion_holes_and_mismatch(self):
        for value, reason in ((.8, 'object_occluded'),
                              (0, 'insufficient_depth_support'),
                              (1.2, 'depth_model_mismatch')):
            with self.subTest(value=value):
                depth = np.full((720, 1280), value, dtype=np.float32)
                self.assertEqual(self.check('dual_camera_clarus_marker.yml', depth), (False, reason))

    def test_config_default_and_invalid_width(self):
        mesh = ROOT / 'models/clarus_marker/clarus_marker_uncapped.obj'
        with TemporaryDirectory() as directory:
            path = Path(directory) / 'config.yml'
            for value in (None, 0, -320, True, '1280', 640.5):
                obj = dict(id='test', category='marker', mesh=str(mesh))
                if value is not None: obj['depth_check_max_width'] = value
                path.write_text(yaml.safe_dump(dict(objects=[obj])))
                if value is None:
                    self.assertEqual(load_pose_source_config(path)['objects'][0].depth_check_max_width, 320)
                else:
                    with self.assertRaisesRegex(ValueError, 'depth_check_max_width'):
                        load_pose_source_config(path)


if __name__ == '__main__':
    unittest.main()
