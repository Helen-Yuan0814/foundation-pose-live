import json
import threading
import time
import unittest
import urllib.request
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np
from table_rgb import RGBStream, RGBServer, CameraFramePump, apply_color_controls


class RGBTest(unittest.TestCase):
    def test_switching_from_pen_to_mug_can_restores_automatic_color(self):
        # Use one persistent sensor across experiment switches: starting a new
        # pipeline does not itself guarantee that the old manual mode is reset.
        names = ('enable_auto_exposure', 'exposure', 'gain',
                 'enable_auto_white_balance', 'white_balance')
        values = {'enable_auto_exposure': 1., 'enable_auto_white_balance': 1.}
        sensor = SimpleNamespace(
            get_stream_profiles=lambda: [SimpleNamespace(stream_type=lambda: 'color')],
            supports=lambda option: option in names,
            get_option_range=lambda option: SimpleNamespace(min=0., max=10000.),
            set_option=lambda option, value: values.update({option: value}),
        )
        profile = SimpleNamespace(get_device=lambda: SimpleNamespace(query_sensors=lambda: [sensor]))
        rs = SimpleNamespace(option=SimpleNamespace(**{name: name for name in names}),
                             stream=SimpleNamespace(color='color'))
        fixed = {'exposure': 166., 'gain': 96., 'white_balance': 4600.}
        with patch.dict('sys.modules', {'pyrealsense2': rs}):
            for controls, automatic in ((fixed, 0.), ({}, 1.), (fixed, 0.)):
                apply_color_controls(profile, controls)
                self.assertEqual(values['enable_auto_exposure'], automatic)
                self.assertEqual(values['enable_auto_white_balance'], automatic)
                if controls:
                    for name, expected in fixed.items():
                        self.assertEqual(values[name], expected)

    def test_copy_color_order_new_frames_timeout_shutdown(self):
        stream = RGBStream({'frame_id': 'table'})
        rgb = np.array([[[255, 4, 7]]], np.uint8)
        stream.submit(rgb, 123, 9)
        rgb[:] = 0
        payload, meta = stream.next(0)
        self.assertEqual(payload, bytes([255, 4, 7]))
        self.assertEqual(meta['timestamp_ns'], 123)
        with self.assertRaises(TimeoutError):
            stream.next(meta['sequence'], .02)
        threading.Timer(.02, lambda: stream.submit(rgb, 124, 10)).start()
        self.assertEqual(stream.next(1)[1]['frame_number'], 10)
        stream.close()
        with self.assertRaises(RuntimeError):
            stream.next(0)

    def test_http_frame_and_metadata(self):
        stream = RGBStream({'frame_id': 'table'})
        server = RGBServer(stream, port=0)
        try:
            stream.submit(np.zeros((3, 4, 3), np.uint8), 123, 3)
            with urllib.request.urlopen(f'http://127.0.0.1:{server.http.server_port}/frame?after=0') as result:
                self.assertEqual(len(result.read()), 36)
                self.assertEqual(json.loads(result.headers['X-Frame-Metadata'])['width'], 4)
        finally:
            server.close()

    def test_pump_continues_while_tracking_idle(self):
        class Frames:
            def get_color_frame(self): return self
            def get_data(self): return np.zeros((2, 2, 3), np.uint8)
            def get_frame_number(self): return 7
        class Pipeline:
            stopped = False
            def wait_for_frames(self, _):
                time.sleep(.01)
                return Frames()
            def stop(self): self.stopped = True
        pipeline = Pipeline()
        stream = RGBStream({})
        pump = CameraFramePump(pipeline, stream)
        try:
            pump.wait_for_frames(1000)
            old = stream.sequence
            time.sleep(.08)  # Simulates slow inference/mask selection.
            self.assertGreater(stream.sequence, old+2)
        finally:
            pump.stop()
        self.assertTrue(pipeline.stopped)
        self.assertFalse(pump.thread.is_alive())


if __name__ == '__main__':
    unittest.main()
