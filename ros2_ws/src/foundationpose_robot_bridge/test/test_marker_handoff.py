"""Verify the launched marker policy and fresh, bounded fallback behavior."""
import importlib.util
from pathlib import Path
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np
from scipy.spatial.transform import Rotation
import yaml

from test_pose_receiver_motion import feed, receiver


PACKAGE = Path(__file__).resolve().parents[1]


def marker_launch_nodes():
    spec = importlib.util.spec_from_file_location(
        'marker_launch', PACKAGE / 'launch/clarus_marker_rgb.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    with patch.object(module, 'get_package_share_directory', return_value=str(PACKAGE)), \
            patch.object(module, 'Node', side_effect=lambda **kw: kw), \
            patch.object(module, 'LaunchDescription', side_effect=lambda nodes: nodes):
        return module.generate_launch_description()


def marker_receiver():
    node = next(n for n in marker_launch_nodes() if n['executable'] == 'pose_receiver')
    parameters = {}
    for entry in node['parameters']:
        if isinstance(entry, str):
            parameters.update(yaml.safe_load(Path(entry).read_text())[node['name']]['ros__parameters'])
        else:
            parameters.update(entry)
    r = receiver()
    for key in ('source_switch_translation_m', 'source_switch_rotation_deg',
                'reacquire_after_sec', 'reacquire_min_samples', 'reacquire_min_span_sec',
                'reacquire_translation_m', 'reacquire_rotation_deg'):
        setattr(r, key, parameters[key])
    for key in ('workspace_min', 'workspace_max'):
        setattr(r, key, np.asarray(parameters[key], dtype=float))
    r.objects['mug'] = yaml.safe_load(Path(parameters['object_registry']).read_text())['objects']['clarus_marker_1']
    return r


class MarkerHandoffTest(unittest.TestCase):
    def test_reported_negative_z_pen_poses_pass_but_workspace_checks_remain(self):
        samples = ((.33774807, .2879784, -.05444361),
                   (.33906498, .289502, -.05482456),
                   (.33726398, .28762549, -.0544955),
                   (.33710905, .28841958, -.05470936))
        r = marker_receiver(); t = time.time() - 5
        for i, (x, y, z) in enumerate(samples):
            feed(r, 'primary', t + .1*i, x, y=y, z=z)
        self.assertTrue(r.valid_state['mug'])
        self.assertEqual(r.last_fused_source['mug'], 'primary')
        self.assertAlmostEqual(r.messages[-1].pose.position.z, samples[-1][2])
        self.assertFalse(r.warnings)
        for x, y, z in ((.338, .288, -.0701), (1.001, .288, -.055),
                        (.338, -1.001, -.055), (.338, .288, 1.501)):
            with self.subTest(x=x, y=y, z=z):
                r = marker_receiver()
                for i in range(3):
                    feed(r, 'primary', t + .1*i, .338, y=.288, z=-.055)
                count = len(r.messages)
                feed(r, 'primary', t + .3, x, y=y, z=z)
                self.assertFalse(r.valid_state['mug'])
                self.assertEqual(len(r.messages), count)
                self.assertTrue(any('outside configured workspace' in w for w in r.warnings))

    def test_noisy_prediction_cannot_veto_in_bound_measured_handoff(self):
        r = marker_receiver(); t = time.time() - 5
        for i, x in enumerate((.1, .1, .1, .085)):
            feed(r, 'primary', t + .1*i, x)
            feed(r, 'table', t + .1*i, .142)
        r.process_vision_valid('primary', 'mug', SimpleNamespace(data=False))
        # The last two primary estimates predict x=.070. The actual latest
        # measurement is .085: disagreement is .057 m, not .072 m.
        feed(r, 'table', t + .4, .142)
        self.assertTrue(r.valid_state['mug'])
        self.assertEqual(r.last_fused_source['mug'], 'table')
        self.assertAlmostEqual(r.messages[-1].pose.position.x, .142)

    def test_marker_launch_keeps_shared_and_relay_settings_separate(self):
        defaults = yaml.safe_load((PACKAGE / 'config/dual_camera_bridge_params.yml').read_text())
        self.assertEqual(defaults['foundationpose_pose_receiver']['ros__parameters']['source_switch_translation_m'], .03)
        self.assertEqual(defaults['foundationpose_pose_receiver']['ros__parameters']['workspace_min'], [-1., -1., -.05])
        relay = next(n for n in marker_launch_nodes() if n['executable'] == 'pose_relay')
        self.assertFalse(any('clarus_marker_bridge_params' in str(p) for p in relay['parameters']))
        self.assertEqual(marker_receiver().source_switch_translation_m, .06)
        np.testing.assert_array_equal(marker_receiver().workspace_min, [-1., -1., -.07])

    def test_observed_handoff_allowed_but_larger_position_or_axis_change_blocked(self):
        for displacement, tilt, allowed in ((.057, 8.6, True), (.061, 8.6, False), (.04, 21, False)):
            with self.subTest(displacement=displacement, tilt=tilt):
                r = marker_receiver(); t = time.time() - 5
                rotation = Rotation.from_euler('xz', [tilt, 170], degrees=True).as_matrix()
                for i in range(4):
                    feed(r, 'primary', t + .1*i, .1)
                    feed(r, 'table', t + .1*i, .1 + displacement, rotation=rotation)
                self.assertTrue(r.valid_state['mug'])
                r.process_vision_valid('primary', 'mug', SimpleNamespace(data=False))
                self.assertFalse(r.valid_state['mug'])  # Table's previous sample is not fresh.
                feed(r, 'table', t + .4, .1 + displacement, rotation=rotation)
                self.assertEqual(r.valid_state['mug'], allowed)
                self.assertEqual(r.last_fused_source['mug'], 'table' if allowed else 'primary')
                if allowed:
                    self.assertAlmostEqual(r.messages[-1].pose.position.x, .157)
                r.process_vision_valid('table', 'mug', SimpleNamespace(data=False))
                self.assertFalse(r.valid_state['mug'])


if __name__ == '__main__':
    unittest.main()
