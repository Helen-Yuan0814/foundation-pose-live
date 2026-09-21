"""Continuously share raw RGB from the tracker-owned RealSense pipeline."""
import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse, parse_qs

import numpy as np


def apply_color_controls(profile, settings):
    """Use explicit fixed controls, or restore automatic RGB for other tasks.

    RealSense settings can survive a pipeline restart; leaving an unconfigured
    sensor untouched can carry the pen's manual exposure into mug/can tracking.
    """
    import pyrealsense2 as rs
    sensor = next(s for s in profile.get_device().query_sensors()
                  if any(p.stream_type() == rs.stream.color for p in s.get_stream_profiles()))
    if settings:
        options = [(rs.option.enable_auto_exposure, 0),
                   (rs.option.exposure, settings["exposure"]),
                   (rs.option.gain, settings["gain"]),
                   (rs.option.enable_auto_white_balance, 0),
                   (rs.option.white_balance, settings["white_balance"])]
    else:
        options = [(rs.option.enable_auto_exposure, 1),
                   (rs.option.enable_auto_white_balance, 1)]
    # Validate all controls before changing any of them.
    for option, value in options:
        if not sensor.supports(option):
            raise ValueError(f"Color sensor does not support {option}")
        limits = sensor.get_option_range(option)
        if not np.isfinite(value) or not limits.min <= value <= limits.max:
            raise ValueError(f"{option}={value} outside [{limits.min}, {limits.max}]")
    for option, value in options:
        sensor.set_option(option, float(value))
    return sensor


def read_color_controls(sensor):
    import pyrealsense2 as rs
    return {name: float(sensor.get_option(getattr(rs.option, name))) for name in
            ("exposure", "gain", "white_balance", "enable_auto_exposure", "enable_auto_white_balance")}


class RGBStream:
    def __init__(self, metadata):
        self.metadata = metadata
        self.condition = threading.Condition()
        self.latest = None
        self.sequence = 0
        self.closed = False

    def submit(self, rgb, timestamp_ns, frame_number):
        rgb = np.ascontiguousarray(rgb)
        if rgb.dtype != np.uint8 or rgb.ndim != 3 or rgb.shape[2] != 3:
            raise ValueError("Expected uint8 RGB")
        with self.condition:
            self.sequence += 1
            self.latest = (rgb.tobytes(), dict(self.metadata, sequence=self.sequence,
                timestamp_ns=int(timestamp_ns), frame_number=int(frame_number),
                width=rgb.shape[1], height=rgb.shape[0], encoding="rgb8"), time.monotonic())
            self.condition.notify_all()

    def next(self, after, timeout=1.0):
        deadline = time.monotonic() + timeout
        with self.condition:
            while not self.closed:
                if self.latest and self.sequence > after and time.monotonic()-self.latest[2] < 1.0:
                    return self.latest[:2]
                remaining = deadline-time.monotonic()
                if remaining <= 0:
                    raise TimeoutError("No fresh camera frame")
                self.condition.wait(remaining)
            raise RuntimeError("Camera stopped")

    def close(self):
        with self.condition:
            self.closed = True
            self.condition.notify_all()


class RGBServer:
    def __init__(self, stream, host="127.0.0.1", port=8765):
        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *_):
                pass

            def do_GET(self):
                path = urlparse(self.path)
                if path.path != "/frame":
                    self.send_error(404)
                    return
                try:
                    after = int(parse_qs(path.query).get("after", ["0"])[0])
                    payload, metadata = stream.next(after)
                    self.send_response(200)
                    self.send_header("Content-Type", "application/octet-stream")
                    self.send_header("Content-Length", str(len(payload)))
                    self.send_header("X-Frame-Metadata", json.dumps(metadata))
                    self.send_header("Cache-Control", "no-store")
                    self.end_headers()
                    self.wfile.write(payload)
                except ValueError:
                    self.send_error(400)
                except (TimeoutError, RuntimeError):
                    self.send_error(503, "No fresh camera frame")
                except (BrokenPipeError, ConnectionResetError):
                    pass
        self.stream = stream
        self.http = ThreadingHTTPServer((host, int(port)), Handler)
        self.thread = threading.Thread(target=self.http.serve_forever, daemon=True)
        self.thread.start()
        print(f"Continuous RGB source: http://{host}:{self.http.server_port}/frame", flush=True)

    def close(self):
        self.stream.close()
        self.http.shutdown()
        self.http.server_close()
        self.thread.join(timeout=2)


class CameraFramePump:
    """Single SDK reader, independent of inference and interactive mask selection.

    Retains just the newest frameset. The tracking thread uses wait_for_frames
    as before; slow inference cannot build an old-frame queue or block RGB.
    """
    def __init__(self, pipeline, stream):
        self.pipeline, self.stream = pipeline, stream
        self.condition = threading.Condition()
        self.latest = None
        self.sequence = self.consumed = 0
        self.stopped = False
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    def run(self):
        while not self.stopped:
            try:
                frames = self.pipeline.wait_for_frames(500)
                color = frames.get_color_frame()
                if not color:
                    continue
                self.stream.submit(np.asanyarray(color.get_data()), time.time_ns(), color.get_frame_number())
                with self.condition:
                    self.latest = frames
                    self.sequence += 1
                    self.condition.notify_all()
            except RuntimeError:
                # No frame: let consumers time out rather than replay old data.
                continue

    def wait_for_frames(self, timeout_ms=5000):
        deadline = time.monotonic()+timeout_ms/1000
        with self.condition:
            while self.sequence <= self.consumed and not self.stopped:
                remaining = deadline-time.monotonic()
                if remaining <= 0:
                    raise RuntimeError("Table camera frame timeout")
                self.condition.wait(remaining)
            if self.stopped:
                raise RuntimeError("Table camera stopped")
            self.consumed = self.sequence
            return self.latest

    def stop(self):
        self.stopped = True
        with self.condition:
            self.condition.notify_all()
        self.thread.join(timeout=2)
        self.pipeline.stop()
        self.stream.close()
