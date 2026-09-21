"""Publish the tracker's clean table RGB continuously, without opening a camera."""
from array import array
import json
import urllib.error
import urllib.request

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile
from sensor_msgs.msg import CameraInfo, CompressedImage, Image


class TableRGBPublisher(Node):
    def __init__(self):
        super().__init__('table_rgb_publisher')
        self.declare_parameter('source_url', 'http://127.0.0.1:8765/frame')
        self.declare_parameter('publish_rate', 10.0)
        rate = float(self.get_parameter('publish_rate').value)
        if not 0 < rate <= 30:
            raise ValueError('publish_rate must be in (0, 30]')
        image_qos = QoSProfile(depth=1)  # Reliable delivery; keep only the latest image.
        self.raw = self.create_publisher(Image, '/table_camera/color/image_raw', image_qos)
        self.compressed = self.create_publisher(CompressedImage, '/table_camera/color/image_raw/compressed', image_qos)
        self.info = self.create_publisher(CameraInfo, '/table_camera/color/camera_info', image_qos)
        self.opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
        self.sequence = 0
        self.available = None
        self.timer = self.create_timer(1.0/rate, self.publish_frame)
        self.get_logger().info('Publishing clean table RGB + lossless PNG at up to %.1f Hz' % rate)

    def publish_frame(self):
        try:
            url = self.get_parameter('source_url').value + '?after=' + str(self.sequence)
            with self.opener.open(url, timeout=2) as result:
                payload = result.read()
                meta = json.loads(result.headers['X-Frame-Metadata'])
            width, height = int(meta['width']), int(meta['height'])
            if meta['encoding'] != 'rgb8' or len(payload) != width*height*3:
                raise ValueError('Invalid RGB frame')
            msg = Image()
            stamp = int(meta['timestamp_ns'])
            msg.header.stamp.sec = stamp//1_000_000_000
            msg.header.stamp.nanosec = stamp%1_000_000_000
            msg.header.frame_id = meta['frame_id']
            msg.width, msg.height, msg.step = width, height, width*3
            msg.encoding, msg.is_bigendian = 'rgb8', 0
            # Humble's generated setter loops over every byte unless given
            # a uint8 array. Avoid ~0.1 s of Python validation per RGB frame.
            msg.data = array('B', payload)
            info = CameraInfo()
            info.header = msg.header
            info.width, info.height = width, height
            info.k = [float(x) for x in meta['k']]
            # D400 color profiles use Brown-Conrady or no distortion. Do not
            # label an inverse/fisheye model as forward Brown-Conrady.
            model = meta['distortion_model'].split('.')[-1]
            zero_distortion = not any(float(x) for x in meta['d'])
            if not zero_distortion and model not in ('none', 'brown_conrady', 'modified_brown_conrady'):
                raise ValueError('Unsupported color distortion model: '+model)
            info.distortion_model = 'plumb_bob'
            info.d = [0.]*5 if model == 'none' else [float(x) for x in meta['d']]
            info.r = [1., 0., 0., 0., 1., 0., 0., 0., 1.]
            k = info.k
            info.p = [k[0], 0., k[2], 0., 0., k[4], k[5], 0., 0., 0., 1., 0.]
            # PNG preserves faint strokes exactly; encode only for subscribers.
            if self.compressed.get_subscription_count():
                rgb = np.frombuffer(payload, np.uint8).reshape(height, width, 3)
                ok, png = cv2.imencode('.png', cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR), [cv2.IMWRITE_PNG_COMPRESSION, 1])
                if not ok:
                    raise ValueError('PNG encoding failed')
                compressed = CompressedImage()
                compressed.header = msg.header
                compressed.format = 'rgb8; png compressed bgr8'
                compressed.data = array('B', png.tobytes())
                self.compressed.publish(compressed)
            self.raw.publish(msg)
            self.info.publish(info)
            self.sequence = int(meta['sequence'])
            if self.available is not True:
                self.get_logger().info(f"RGB connected: {width}x{height}; frame={meta['frame_id']}")
            self.available = True
        except (OSError, ValueError, KeyError, TypeError) as error:
            self.sequence = 0  # Allows reconnect after the tracker restarts.
            if self.available is not False:
                self.get_logger().warning(f'Waiting for fresh table RGB: {error}')
            self.available = False


def main(args=None):
    rclpy.init(args=args)
    node = TableRGBPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
