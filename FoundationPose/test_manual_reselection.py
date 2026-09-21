"""Manual recovery selects the requested pen without stale pose publication."""
import os
from pathlib import Path
from tempfile import TemporaryDirectory
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

import cv2
import numpy as np

from reselection_controls import ReselectionControls
from tracking_recovery import LossPromptState, RecoverySignals
from test_auto_reselection import load_functions, Tensor


PENS = ('clarus_marker_1', 'clarus_marker_2')


class ManualReselectionTest(unittest.TestCase):
    def setUp(self):
        self.controls = ReselectionControls(PENS, keyboard=True)
        pose = np.eye(4)
        pose[2, 3] = 1.
        self.trackers = [dict(
            spec=SimpleNamespace(object_id=oid), status='TRACKING',
            pose=pose.copy(), recovery_count=3,
            loss_prompt=LossPromptState(armed=False, last_prompt=time.monotonic()),
            estimator=SimpleNamespace(pose_last=Tensor(pose)),
            validator=SimpleNamespace(last_accepted_pose=pose.copy()),
        ) for oid in PENS]
        self.camera = dict(spec=SimpleNamespace(name='primary'), trackers=self.trackers,
                           reselection_controls=self.controls, pipeline=None,
                           align=None, depth_scale=.001)
        self.events = []
        def publish(publisher, tracker, frame, camera):
            self.events.append((tracker['spec'].object_id, tracker['status'], tracker['pose']))
        self.ns = load_functions('mask.py', ['MaskSelectionCancelled'], {})
        self.ns.update(os=os, time=time, print=Mock(), LossPromptState=LossPromptState,
                       RecoverySignals=RecoverySignals, publish_tracker_pose=publish,
                       capture_aligned_frame=Mock(return_value={}),
                       register_selected_object=Mock())
        load_functions('interactive.py', ['publish_camera_lost', 'reselect_trackers',
                                        'maybe_reselect_requested'], self.ns)

    def invoke(self):
        return self.ns['maybe_reselect_requested']([self.camera], '/tmp/masks', 4, object())

    def test_click_second_pen_while_tracking_registers_only_that_pen(self):
        rgb = np.full((480, 640, 3), 123, np.uint8)
        drawn = self.controls.draw(rgb)
        np.testing.assert_array_equal(drawn[:480], rgb)
        bounds, targets = self.controls.buttons[1]
        self.assertEqual(targets, (PENS[1],))
        self.controls.on_mouse(cv2.EVENT_LBUTTONDOWN, bounds[0]+5, bounds[1]+5, 0, None)
        first_seed = self.trackers[0]['estimator'].pose_last
        first_accepted = self.trackers[0]['validator'].last_accepted_pose
        self.assertTrue(self.invoke())  # Neither loss nor armed/cooldown is required.
        call = self.ns['register_selected_object'].call_args
        self.assertIs(call.args[1], self.trackers[1])
        self.assertTrue(call.args[3].endswith('/primary/clarus_marker_2.png'))
        self.assertIs(self.trackers[0]['estimator'].pose_last, first_seed)
        self.assertIs(self.trackers[0]['validator'].last_accepted_pose, first_accepted)
        # Inference in this worker pauses: neither pen can publish an old pose.
        self.assertEqual(len(self.events), 4)
        self.assertTrue(all(status == 'LOST' and pose is None for _, status, pose in self.events))
        self.assertFalse(self.controls.pending)
        self.assertFalse(self.invoke())  # A click is consumed exactly once.

    def test_request_waits_for_peer_dialog_but_bypasses_automatic_cooldown(self):
        with TemporaryDirectory() as directory:
            lock = Path(directory)/'reselection.lock'
            peer = RecoverySignals(lock_file=lock)
            self.camera['recovery_signals'] = RecoverySignals(lock_file=lock)
            self.controls.handle_key(ord('s'))
            with peer.prompt_slot(30) as available:
                self.assertTrue(available)
                self.assertFalse(self.invoke())
                self.assertEqual(self.controls.pending, {PENS[1]})
                self.assertEqual(self.events, [])  # Continue tracking while waiting.
            with peer.prompt_slot(30) as available:
                self.assertFalse(available)  # Automatic dialog is still cooling down.
            self.assertTrue(self.invoke())  # Explicit request bypasses that delay.
            self.ns['register_selected_object'].assert_called_once()
            with peer.prompt_slot(30) as available:
                self.assertFalse(available)  # Manual dialog also resets auto cooldown.

    def test_keys_and_buttons_target_only_their_own_camera(self):
        table = ReselectionControls(PENS, keyboard=True)
        self.controls.handle_key(ord('A'))
        self.controls.handle_key(ord('a'))  # Duplicate clicks/keys coalesce.
        table.handle_key(ord('S'))
        self.assertEqual(self.controls.take(), (PENS[0],))
        self.assertEqual(table.take(), (PENS[1],))
        table.handle_key(ord('r'))
        self.assertEqual(table.take(), PENS)
        self.assertFalse(table.handle_key(ord('q')))
        self.assertFalse(ReselectionControls(PENS).handle_key(ord('a')))

    def test_clicking_image_does_not_reselect_and_all_button_selects_both(self):
        self.controls.draw(np.zeros((720, 1280, 3), np.uint8))
        self.controls.on_mouse(cv2.EVENT_LBUTTONDOWN, 25, 25, 0, None)
        self.assertFalse(self.controls.pending)
        bounds, _ = self.controls.buttons[-1]
        self.controls.on_mouse(cv2.EVENT_MOUSEMOVE, bounds[0]+5, bounds[1]+5, 0, None)
        self.assertFalse(self.controls.pending)
        self.controls.on_mouse(cv2.EVENT_LBUTTONDOWN, bounds[0]+5, bounds[1]+5, 0, None)
        self.assertTrue(self.invoke())
        self.assertEqual([c.args[1]['spec'].object_id for c in
                          self.ns['register_selected_object'].call_args_list], list(PENS))

    def test_manual_cancellation_restores_selected_seed_and_clears_request(self):
        seed = self.trackers[1]['estimator'].pose_last.value.copy()
        self.ns['register_selected_object'].side_effect = self.ns['MaskSelectionCancelled']('cancel')
        self.controls.request([PENS[1]])
        self.assertTrue(self.invoke())
        np.testing.assert_array_equal(self.trackers[1]['estimator'].pose_last.value, seed)
        self.assertFalse(self.controls.pending)
        self.assertFalse(self.invoke())


if __name__ == '__main__':
    unittest.main()
