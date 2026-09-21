"""Exercise loss/reselection/publication and GUI refresh without cameras or CUDA."""
import ast
import os
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

import cv2
import numpy as np
import yaml

from pose_source import PoseValidator, load_pose_source_config
from tracking_quality import registration_depth_count, InsufficientRegistrationDepth
from tracking_recovery import LossPromptState, RecoverySignals


ROOT = Path(__file__).resolve().parent


def load_functions(filename, names, namespace):
    tree = ast.parse((ROOT / filename).read_text())
    nodes = [n for n in tree.body if isinstance(n, (ast.FunctionDef, ast.ClassDef)) and n.name in names]
    exec(compile(ast.Module(body=nodes, type_ignores=[]), filename, 'exec'), namespace)
    return namespace


class Tensor:
    def __init__(self, value): self.value = value.copy()
    def clone(self): return Tensor(self.value)


class AutoReselectionTest(unittest.TestCase):
    def setUp(self):
        self.now = 100.
        self.pose = np.eye(4); self.pose[2, 3] = 1
        self.validator = PoseValidator(min_depth_m=.15, max_depth_m=2,
            max_translation_jump_m=.15, max_rotation_jump_deg=60,
            max_rotation_orthogonality_error=.05)
        self.validator.validate(self.pose)
        self.tracker = dict(spec=SimpleNamespace(object_id='pen'), status='TRACKING',
            loss_prompt=LossPromptState(armed=True), recovery_count=3, pose=self.pose.copy(),
            estimator=SimpleNamespace(pose_last=Tensor(self.pose)), validator=self.validator)
        self.camera = dict(spec=SimpleNamespace(name='primary'), trackers=[self.tracker],
            pipeline=None, align=None, depth_scale=.001, cam_K=np.eye(3))
        self.frame = dict(color=np.zeros((10, 10, 3), np.uint8), depth=np.ones((10, 10)))
        self.published = []
        def publish(_, tracker, frame, camera):
            self.published.append((tracker['status'], tracker['pose']))
        self.ns = load_functions('mask.py', ['MaskSelectionCancelled'], {})
        self.ns.update(os=os, time=SimpleNamespace(time_ns=lambda: 123, monotonic=lambda: self.now), print=Mock(),
            LossPromptState=LossPromptState, RecoverySignals=RecoverySignals,
            publish_tracker_pose=publish, capture_aligned_frame=Mock(return_value=self.frame),
            register_selected_object=Mock(), validated_track=Mock())
        load_functions('interactive.py', ['track_camera', 'publish_camera_lost',
            'reselect_trackers', 'maybe_reselect_lost'], self.ns)
        self.config = {'recovery': {'auto_reselect_on_loss': True}}

    def track(self, valid):
        self.ns['validated_track'].return_value = (self.pose.copy(), None) if valid else (None, 'object_occluded')
        self.ns['track_camera'](self.camera, self.frame, 2, publisher=object())

    def maybe(self):
        return self.ns['maybe_reselect_lost'](self.camera, [self.camera], self.config,
                                              '/tmp/masks', 4, object())

    def lose_for_two_seconds(self):
        for _ in range(6):
            self.track(False)
            if self.maybe(): return True
            self.now += .5
        return False

    def test_sustained_loss_opens_dialog_and_registration_never_publishes_a_pose(self):
        new_pose = self.pose.copy(); new_pose[0, 3] = .4
        def register(camera, tracker, frame, path, iterations):
            self.assertTrue(all(status == 'LOST' and pose is None for status, pose in self.published))
            # Reselection can intentionally recover beyond the old jump bound.
            self.assertIsNone(tracker['validator'].last_accepted_pose)
            self.assertTrue(tracker['validator'].validate(new_pose)[0])
            tracker['estimator'].pose_last = Tensor(new_pose)
            return new_pose, frame
        self.ns['register_selected_object'].side_effect = register
        self.assertTrue(self.lose_for_two_seconds())
        self.ns['register_selected_object'].assert_called_once()
        self.assertIsNone(self.tracker['pose'])
        self.assertFalse(self.tracker['loss_prompt'].armed)
        self.pose = new_pose
        for expected in ('RECOVERING', 'RECOVERING', 'TRACKING'):
            self.track(True)
            self.assertEqual(self.tracker['status'], expected)
            if expected != 'TRACKING': self.assertIsNone(self.published[-1][1])
        self.assertFalse(self.tracker['loss_prompt'].armed)

    def test_cancel_restores_seed_and_does_not_reopen_until_recovered(self):
        def cancel(*args):
            self.tracker['estimator'].pose_last = Tensor(np.zeros((4, 4)))
            self.validator.last_accepted_pose = np.zeros((4, 4))
            raise self.ns['MaskSelectionCancelled']('dismissed')
        self.ns['register_selected_object'].side_effect = cancel
        self.assertTrue(self.lose_for_two_seconds())
        np.testing.assert_array_equal(self.tracker['estimator'].pose_last.value, self.pose)
        np.testing.assert_array_equal(self.validator.last_accepted_pose, self.pose)
        self.track(False)
        self.assertFalse(self.maybe())
        self.ns['register_selected_object'].assert_called_once()
        for _ in range(14):
            self.track(True); self.maybe(); self.now += .5
        self.now += 30
        self.assertTrue(self.lose_for_two_seconds())
        self.assertEqual(self.ns['register_selected_object'].call_count, 2)

    def test_healthy_or_disabled_or_unconfirmed_tracker_does_not_open(self):
        self.assertFalse(self.maybe())
        self.track(False)
        self.config['recovery']['auto_reselect_on_loss'] = False
        self.assertFalse(self.maybe())
        self.config['recovery']['auto_reselect_on_loss'] = True
        self.tracker['loss_prompt'].armed = False
        self.assertFalse(self.maybe())
        self.ns['register_selected_object'].assert_not_called()

    def test_capture_failure_stays_lost_and_keeps_previous_seed(self):
        self.ns['capture_aligned_frame'].side_effect = RuntimeError('camera timeout')
        self.assertTrue(self.lose_for_two_seconds())
        self.assertFalse(self.maybe())
        self.assertIsNone(self.tracker['pose'])
        np.testing.assert_array_equal(self.tracker['estimator'].pose_last.value, self.pose)

    def test_brief_occlusion_recovers_without_prompt(self):
        for _ in range(3):
            self.track(False); self.assertFalse(self.maybe()); self.now += .4
        for _ in range(3):
            self.track(True); self.assertFalse(self.maybe()); self.now += .1
        self.ns['register_selected_object'].assert_not_called()

    def test_fresh_peer_does_not_suppress_failed_camera_prompt(self):
        signals = RecoverySignals()
        signals.peer_tracking = Mock(return_value=True)
        self.camera['recovery_signals'] = signals
        self.assertTrue(self.lose_for_two_seconds())
        self.ns['register_selected_object'].assert_called_once()

    def test_healthy_camera_in_combined_process_does_not_suppress_prompt(self):
        other = dict(spec=SimpleNamespace(name='table'), trackers=[dict(
            spec=SimpleNamespace(object_id='pen'), status='TRACKING')])
        prompt = Mock()
        self.ns['reselect_trackers'] = prompt
        for _ in range(5):
            self.track(False)
            opened = self.ns['maybe_reselect_lost'](
                self.camera, [self.camera, other], self.config, '/tmp/masks', 4, object())
            self.now += .5
        self.assertTrue(opened)
        prompt.assert_called_once()
        self.assertEqual(prompt.call_args.kwargs['trackers'], [self.tracker])

    def test_good_frames_between_failures_do_not_cause_repeated_dialogs(self):
        self.assertTrue(self.lose_for_two_seconds())
        self.now += 40  # Even after cooldown, intermittent recovery does not re-arm.
        for _ in range(5):
            for _ in range(4):
                self.track(True); self.assertFalse(self.maybe()); self.now += .25
            self.assertFalse(self.lose_for_two_seconds())
        self.ns['register_selected_object'].assert_called_once()

    def test_configs_enable_marker_only_and_reject_non_boolean(self):
        for name in ('clarus_marker.yml', 'dual_camera_clarus_marker.yml'):
            self.assertTrue(load_pose_source_config(ROOT/'config'/name)['recovery']['auto_reselect_on_loss'])
        self.assertFalse(load_pose_source_config(ROOT/'config/dual_camera_meat_can_calibration.yml')['recovery']['auto_reselect_on_loss'])
        with TemporaryDirectory() as directory:
            path = Path(directory)/'test.yml'
            base = dict(objects=[dict(id='pen', category='marker', mesh=str(ROOT/'models/clarus_marker/clarus_marker_uncapped.obj'))])
            for recovery in (True, None, {'auto_reselect_on_loss':'false'}, {'auto_reselect_on_loss':1},
                             {'lost_seconds':0}, {'rearm_seconds':float('nan')}, {'cooldown_seconds':True}):
                path.write_text(yaml.safe_dump(dict(base, recovery=recovery)))
                with self.assertRaisesRegex(ValueError, 'recovery'): load_pose_source_config(path)


class MaskRefreshTest(unittest.TestCase):
    def gui_namespace(self):
        gui = Mock(wraps=cv2)
        for name in ('namedWindow', 'setMouseCallback', 'imshow', 'destroyWindow'):
            setattr(gui, name, Mock())
        gui.getWindowProperty = Mock(return_value=1)
        gui.error = cv2.error
        gui.EVENT_LBUTTONDOWN = cv2.EVENT_LBUTTONDOWN
        gui.COLOR_RGB2BGR = cv2.COLOR_RGB2BGR
        gui.FONT_HERSHEY_SIMPLEX = cv2.FONT_HERSHEY_SIMPLEX
        gui.LINE_AA = cv2.LINE_AA
        ns = dict(cv2=gui, np=np, os=os, print=Mock())
        load_functions('mask.py', ['MaskSelectionCancelled', 'create_mask_from_image'], ns)
        return ns, gui

    def test_f_refresh_keeps_rgb_and_depth_from_same_new_capture(self):
        ns, gui = self.gui_namespace()
        frames = [dict(color=np.zeros((64,64,3),np.uint8),depth=np.zeros((64,64))),
                  dict(color=np.full((64,64,3),50,np.uint8),depth=np.ones((64,64)))]
        keys = iter(('refresh', 'select'))
        def key(_):
            if next(keys) == 'refresh': return ord('f')
            callback = gui.setMouseCallback.call_args.args[1]
            for x,y in ((10,30),(30,30),(30,50),(10,50)):
                callback(cv2.EVENT_LBUTTONDOWN,x,y,0,None)
            return 13
        gui.waitKey = key
        ns.update(registration_depth_count=registration_depth_count,
                  InsufficientRegistrationDepth=InsufficientRegistrationDepth,
                  capture_aligned_frame=Mock(return_value=frames[1]))
        load_functions('interactive.py', ['register_selected_object'], ns)
        estimator = SimpleNamespace(register=Mock(return_value=np.eye(4)))
        tracker = dict(spec=SimpleNamespace(object_id='pen'),estimator=estimator,
                       validator=SimpleNamespace(validate=Mock(return_value=(True,None))))
        camera = dict(spec=SimpleNamespace(name='primary'),pipeline=None,align=None,depth_scale=.001,cam_K=np.eye(3))
        pose, frame = ns['register_selected_object'](camera,tracker,frames[0],None,4)
        self.assertIs(frame,frames[1])
        self.assertIs(estimator.register.call_args.kwargs['rgb'],frames[1]['color'])
        self.assertIs(estimator.register.call_args.kwargs['depth'],frames[1]['depth'])
        self.assertGreater(np.count_nonzero(estimator.register.call_args.kwargs['ob_mask']),20)

    def test_escape_or_closed_window_is_recoverable_cancellation(self):
        for key,visible in ((27,1),(255,0),(255,cv2.error('closed'))):
            ns,gui = self.gui_namespace()
            gui.waitKey = Mock(return_value=key)
            if isinstance(visible,Exception): gui.getWindowProperty.side_effect=visible
            else: gui.getWindowProperty.return_value=visible
            with self.assertRaises(ns['MaskSelectionCancelled']):
                ns['create_mask_from_image'](np.zeros((64,64,3),np.uint8))
            gui.destroyWindow.assert_called_once()

    def test_refresh_discards_old_polygon_before_confirming_new_mask(self):
        ns,gui = self.gui_namespace()
        calls = []
        def key(_):
            calls.append(True)
            callback = gui.setMouseCallback.call_args.args[1]
            if len(calls) == 1:
                for x,y in ((2,2),(12,2),(12,12),(2,12)):
                    callback(cv2.EVENT_LBUTTONDOWN,x,y,0,None)
                return ord('f')
            if len(calls) == 2:
                return 13  # No new points: this must not accept the old polygon.
            for x,y in ((30,30),(45,30),(45,45),(30,45)):
                callback(cv2.EVENT_LBUTTONDOWN,x,y,0,None)
            return 13
        gui.waitKey = key
        image = np.zeros((64,64,3),np.uint8)
        mask = ns['create_mask_from_image'](image,refresh_image=lambda: image.copy())
        self.assertEqual(len(calls),3)
        self.assertEqual(mask[5,5],0)
        self.assertEqual(mask[35,35],255)


if __name__ == '__main__': unittest.main()
