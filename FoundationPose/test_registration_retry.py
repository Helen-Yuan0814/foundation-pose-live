"""Exercise the actual registration guard/retry functions without CUDA imports."""
import ast
import logging
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

import numpy as np
from tracking_quality import InsufficientRegistrationDepth, registration_depth_count


def extract(filename, name, namespace):
    tree = ast.parse(Path(__file__).with_name(filename).read_text())
    function = next(n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == name)
    exec(compile(ast.Module(body=[function], type_ignores=[]), filename, 'exec'), namespace)
    return namespace[name]


class RegistrationRetryTest(unittest.TestCase):
    def test_invalid_depth_count(self):
        depth = np.array([[0, np.nan, np.inf], [.05, .5, 1.]])
        self.assertEqual(registration_depth_count(depth, np.ones_like(depth)), 2)
        self.assertEqual(registration_depth_count(depth, np.zeros_like(depth)), 0)

    def test_register_does_not_fabricate_pose_on_empty_filtered_depth(self):
        function = extract('estimater.py', 'register', dict(
            np=np, logging=logging, set_seed=lambda _: None,
            erode_depth=lambda depth, **_: np.zeros_like(depth),
            bilateral_filter_depth=lambda depth, **_: depth,
            registration_depth_count=registration_depth_count,
            InsufficientRegistrationDepth=InsufficientRegistrationDepth))
        estimator = SimpleNamespace(glctx=object(), debug=0)
        with self.assertRaisesRegex(InsufficientRegistrationDepth, '0 usable depth pixels'):
            function(estimator, np.eye(3), np.zeros((3,3,3)), np.ones((3,3)), np.ones((3,3)))

    def test_retry_uses_new_frame_and_never_registers_empty_depth(self):
        self.retry_case(empty_raw=True)

    def test_filtered_depth_failure_retries_without_weakening_validation(self):
        self.retry_case(filtered_failure=True)

    def test_invalid_pose_retries(self):
        self.retry_case(invalid_pose=True)

    def retry_case(self, empty_raw=False, filtered_failure=False, invalid_pose=False):
        frame1={'color':np.zeros((3,3,3),np.uint8), 'depth':np.zeros((3,3)) if empty_raw else np.ones((3,3))}
        frame2={'color':np.ones((3,3,3),np.uint8), 'depth':np.ones((3,3))}
        choose=Mock(return_value=np.ones((3,3),np.uint8))
        capture=Mock(return_value=frame2)
        register=Mock(side_effect=[InsufficientRegistrationDepth('filtered empty'),np.eye(4)] if filtered_failure else None,return_value=np.eye(4))
        validate=Mock(side_effect=[(False,'depth_out_of_range'),(True,None)] if invalid_pose else None,return_value=(True,None))
        camera={'spec':SimpleNamespace(name='table'),'cam_K':np.eye(3),'pipeline':object(),'align':object(),'depth_scale':.001}
        tracker={'spec':SimpleNamespace(object_id='marker'),'estimator':SimpleNamespace(register=register),'validator':SimpleNamespace(validate=validate)}
        function=extract('interactive.py','register_selected_object',dict(np=np,create_mask_from_image=choose,capture_aligned_frame=capture,registration_depth_count=registration_depth_count,InsufficientRegistrationDepth=InsufficientRegistrationDepth,print=Mock()))
        pose,frame=function(camera,tracker,frame1,'mask.png',2)
        self.assertIs(frame,frame2)
        self.assertIs(choose.call_args_list[0].args[0],frame1['color'])
        self.assertIs(choose.call_args_list[1].args[0],frame2['color'])
        self.assertIs(register.call_args.kwargs['depth'],frame2['depth'])
        self.assertEqual(register.call_count,1 if empty_raw else 2)
        capture.assert_called_once()


if __name__ == '__main__': unittest.main()
