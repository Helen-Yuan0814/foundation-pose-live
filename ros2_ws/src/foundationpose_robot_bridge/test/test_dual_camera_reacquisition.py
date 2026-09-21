"""Exercise mug/can recovery with the parameters actually used by the launch."""
import importlib.util
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np
import yaml

from test_pose_receiver_motion import feed, receiver


PACKAGE = Path(__file__).resolve().parents[1]


def dual_receiver():
    spec = importlib.util.spec_from_file_location(
        'dual_launch', PACKAGE / 'launch/dual_camera_robot_bridge.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    with patch.object(module, 'get_package_share_directory', return_value=str(PACKAGE)), \
            patch.object(module, 'Node', side_effect=lambda **kw: kw), \
            patch.object(module, 'LaunchDescription', side_effect=lambda nodes: nodes):
        nodes = module.generate_launch_description()
    node = next(n for n in nodes if isinstance(n, dict)
                and n['executable'] == 'pose_receiver')
    parameters = {}
    for entry in node['parameters']:
        if isinstance(entry, str):
            parameters.update(yaml.safe_load(Path(entry).read_text())
                              [node['name']]['ros__parameters'])
        else:
            parameters.update(entry)
    objects = yaml.safe_load(Path(parameters['object_registry']).read_text())['objects']
    r = receiver(objects)
    for key, value in parameters.items():
        if hasattr(r, key):
            setattr(r, key, np.asarray(value) if key.startswith('workspace_') else value)
    r.max_pose_age_ns = int(parameters['max_pose_age_sec'] * 1e9)
    r.max_future_ns = int(parameters['max_future_sec'] * 1e9)
    return r


class DualCameraReacquisitionTest(unittest.TestCase):
    def setUp(self):
        self.now = 0.
        self.epoch = 1_800_000_000.
        for name, clock in (
            ('monotonic', lambda: self.now),
            ('time_ns', lambda: int((self.epoch + self.now) * 1e9)),
        ):
            mock = patch('foundationpose_robot_bridge.pose_receiver.time.' + name,
                         side_effect=clock)
            mock.start()
            self.addCleanup(mock.stop)
        self.r = dual_receiver()

    def send(self, source, t, x=.1, angle=0., object_id='mug_1'):
        self.now = t
        feed(self.r, source, self.epoch + t, x, angle=angle, object_id=object_id)

    def seed(self, object_id='mug_1'):
        for t in (0., .15, .3, .45):
            self.send('primary', t, object_id=object_id)
        self.r.process_vision_valid('primary', object_id, SimpleNamespace(data=False))

    def test_logged_mug_gap_recovers_from_table_for_both_registry_objects(self):
        for object_id in ('mug_1', 'meat_can_1'):
            with self.subTest(object_id=object_id):
                self.r = dual_receiver()
                self.seed(object_id)
                count = len(self.r.messages)
                # Logged failure: table differs by 35 mm and 26 degrees.
                # Recent output still enforces the ordinary 30 mm / 20 deg gate.
                for t in (.6, .75, .9, 1.05, 1.2, 1.35):
                    self.send('table', t, .135, np.deg2rad(26), object_id)
                    self.assertFalse(self.r.valid_state[object_id])
                    self.assertEqual(len(self.r.messages), count)
                self.send('table', 1.5, .135, np.deg2rad(26), object_id)
                self.assertTrue(self.r.valid_state[object_id])
                self.assertEqual(self.r.last_fused_source[object_id], 'table')
                self.assertAlmostEqual(self.r.messages[-1].pose.position.x, .135)
                self.assertTrue(any('Reacquired' in w for w in self.r.warnings))
                # Repeated primary LOST callbacks cannot interrupt fresh table output.
                self.r.process_vision_valid('primary', object_id, SimpleNamespace(data=False))
                self.send('table', 1.65, .135, np.deg2rad(26), object_id)
                self.assertTrue(self.r.valid_state[object_id])

    def test_changing_mug_yaw_cannot_establish_a_stable_recovery(self):
        self.seed()
        count = len(self.r.messages)
        for i in range(30):
            self.send('table', 2. + .15*i, .135, np.deg2rad(26 + 20*i))
        self.assertFalse(self.r.valid_state['mug_1'])
        self.assertEqual(len(self.r.messages), count)

    def test_lost_backup_never_recovers_from_cached_measurements(self):
        self.seed()
        for t in (.6, .75, .9):
            self.send('table', t, .135, np.deg2rad(26))
        self.r.process_vision_valid('table', 'mug_1', SimpleNamespace(data=False))
        count = len(self.r.messages)
        for t in (2., 10., 31.):
            self.now = t
            self.r.check_stale_objects()
            self.r.publish_fused('mug_1')
        self.assertFalse(self.r.valid_state['mug_1'])
        self.assertEqual(len(self.r.messages), count)

    def test_table_alone_does_not_replace_primary_startup_reference(self):
        for i in range(20):
            self.send('table', .15*i)
        self.assertFalse(self.r.valid_state['mug_1'])
        self.assertEqual(self.r.messages, [])


if __name__ == '__main__':
    unittest.main()
