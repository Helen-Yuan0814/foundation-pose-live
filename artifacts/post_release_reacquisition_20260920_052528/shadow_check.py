"""Read-only live comparison; no pose/validity/robot publishers are created.

Both receiver implementations start with the same simulated stale pre-transport
reference. Incoming camera poses, validity, and TF are real live subscriptions.
This verifies recovery and message freshness, not physical calibration accuracy.
"""
from collections import Counter
import importlib.util
import json
from pathlib import Path
import time

import numpy as np
import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformListener

from test_marker_handoff import marker_receiver

out = Path(__file__).parent
backup = out / 'ros2_ws__src__foundationpose_robot_bridge__foundationpose_robot_bridge__pose_receiver.py.before'
from importlib.machinery import SourceFileLoader
name = 'foundationpose_robot_bridge.receiver_before_reacquisition'
spec = importlib.util.spec_from_loader(name, SourceFileLoader(name, str(backup)))
old = importlib.util.module_from_spec(spec)
spec.loader.exec_module(old)

rclpy.init()
node = rclpy.create_node('read_only_reacquisition_comparison')
tf_buffer = Buffer(node=node)
tf_listener = TransformListener(tf_buffer, node)
receivers = {name: marker_receiver() for name in ('before', 'patched', 'patched_table_only')}
for method in ('reject_source', 'process_vision_valid', 'process_pose',
               'rotation_distance', 'eligible_sources', 'publish_fused', 'check_stale_objects'):
    setattr(receivers['before'], method, getattr(old.PoseReceiver, method).__get__(receivers['before']))
started = time.monotonic()
for r in receivers.values():
    r.base_frame = 'fr3_link0'
    r.camera_sources = {'primary': 'camera_024122061301_color_optical_frame',
                        'table': 'camera_810512060304_color_optical_frame'}
    r.tf_buffer = tf_buffer
    r.max_pose_age_ns = 750_000_000
    r.max_future_ns = 100_000_000
    r.vision_valid = dict.fromkeys(r.vision_valid, False)
    r.last_fused_pose['mug'] = (np.array([.35, -.38, .06]), np.eye(3))
    r.last_fused_timestamp_ns['mug'] = time.time_ns() - 60_000_000_000
    r.last_fused_receive_monotonic['mug'] = started - 60.
    r.last_fused_source['mug'] = 'primary'
incoming = Counter()
arrivals = {name: [] for name in receivers}
events = []
subscriptions = []

def pose(source, msg):
    incoming[source] += 1
    p = msg.pose.position
    q = msg.pose.orientation
    events.append(dict(event='pose', source=source, elapsed=time.monotonic()-started,
                       timestamp_ns=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec,
                       position=[p.x,p.y,p.z], quaternion=[q.x,q.y,q.z,q.w]))
    for name, r in receivers.items():
        if name == 'patched_table_only' and source == 'primary':
            continue  # Simulate primary loss only inside this in-memory copy.
        count = len(r.messages)
        r.process_pose(source, 'mug', msg)
        if len(r.messages) > count:
            latest = r.messages[-1]
            stamp = latest.header.stamp.sec*10**9+latest.header.stamp.nanosec
            arrivals[name].append(dict(elapsed=time.monotonic()-started,
                                      age_ms=(time.time_ns()-stamp)/1e6,
                                      source=r.last_fused_source['mug']))

def valid(source, msg):
    events.append(dict(event='valid', source=source, value=msg.data,
                       elapsed=time.monotonic()-started))
    for name, r in receivers.items():
        if name == 'patched_table_only' and source == 'primary':
            continue
        r.process_vision_valid(source, 'mug', msg)

for source in ('primary', 'table'):
    prefix = f'/foundationpose/sources/{source}/objects/clarus_marker_1/'
    subscriptions.append(node.create_subscription(PoseStamped, prefix+'pose_camera',
                                                   lambda m,s=source: pose(s,m), 10))
    subscriptions.append(node.create_subscription(Bool, prefix+'valid_vision',
        lambda m,s=source: valid(s,m), QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)))
node.create_timer(.05, lambda: [r.check_stale_objects() for r in receivers.values()])
try:
    while time.monotonic()-started < 15.:
        rclpy.spin_once(node, timeout_sec=.02)
    result = dict(note=__doc__, incoming=dict(incoming), receivers={})
    for name,r in receivers.items():
        a = arrivals[name]
        last = r.messages[-1].pose.position if r.messages else None
        result['receivers'][name] = dict(outputs=len(r.messages), final_valid=r.valid_state.get('mug'),
            source=r.last_fused_source.get('mug'),
            first_output_sec=a[0]['elapsed'] if a else None,
            age_ms_p50_p95=np.percentile([v['age_ms'] for v in a], [50,95]).tolist() if a else None,
            latest_position=[last.x,last.y,last.z] if last else None,
            recent_warnings=r.warnings[-4:])
    (out/'shadow_report.json').write_text(json.dumps(result,indent=2)+'\n')
    (out/'shadow_events.json').write_text(json.dumps(events,indent=2)+'\n')
    print(json.dumps(result,indent=2))
finally:
    node.destroy_node()
    rclpy.shutdown()
