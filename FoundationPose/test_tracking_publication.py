"""Test the real orchestration function without importing GPU dependencies."""
import ast
from pathlib import Path
from types import SimpleNamespace
import unittest


class PublicationTest(unittest.TestCase):
    def test_first_object_is_published_before_second_inference(self):
        source = ast.parse(Path(__file__).with_name('interactive.py').read_text())
        function = next(n for n in source.body if isinstance(n, ast.FunctionDef) and n.name == 'track_camera')
        events = []
        def infer(estimator, *args):
            events.append(('infer', estimator))
            return 'measured_pose', None
        def publish(publisher, tracker, frame, camera):
            events.append(('publish', tracker['estimator']))
        namespace = {'validated_track': infer, 'publish_tracker_pose': publish}
        exec(compile(ast.Module(body=[function], type_ignores=[]), 'interactive.py', 'exec'), namespace)
        trackers = [dict(estimator=name, validator=None, status='TRACKING',
                         recovery_count=3, spec=SimpleNamespace(object_id=name))
                    for name in ('mug', 'can')]
        camera = dict(trackers=trackers, cam_K=None, spec=SimpleNamespace(name='primary'))
        namespace['track_camera'](camera, dict(color=None, depth=None), 2, publisher=object())
        self.assertEqual(events, [('infer', 'mug'), ('publish', 'mug'),
                                  ('infer', 'can'), ('publish', 'can')])


if __name__ == '__main__':
    unittest.main()
