"""Offline callback replay of the recorded mug occlusion; creates no ROS nodes."""
import json
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np
from scipy.spatial.transform import Rotation
import yaml

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path[:0] = [str(ROOT / 'ros2_ws/src/foundationpose_robot_bridge'),
                str(ROOT / 'ros2_ws/src/foundationpose_robot_bridge/test')]
from test_dual_camera_reacquisition import dual_receiver
from test_pose_receiver_motion import feed


rows = [json.loads(line) for line in (HERE / 'observations.jsonl').read_text().splitlines()]
calibrations = {}
for source in ('primary', 'table'):
    c = yaml.safe_load((HERE / f'calibration_dual_{source}.yml').read_text())
    calibrations[source] = (Rotation.from_quat(c['quaternion_xyzw']).as_matrix(),
                            np.array(c['translation']))


def replay(enabled):
    r = dual_receiver()
    if not enabled:
        r.reacquire_after_sec = 0.
    current = rows[0]['timestamp']
    outputs = []
    r.base_publishers['mug_1'].publish = lambda msg: outputs.append({
        'timestamp': current, 'source': r.last_fused_source.get('mug_1'),
        'position': [msg.pose.position.x, msg.pose.position.y, msg.pose.position.z]})
    with patch('foundationpose_robot_bridge.pose_receiver.time.monotonic',
               side_effect=lambda: (current - rows[0]['timestamp']) / 1e9), \
            patch('foundationpose_robot_bridge.pose_receiver.time.time_ns',
                  side_effect=lambda: current):
        for row in rows:
            current = row['timestamp']
            source = row['camera_name']
            valid = row['tracking_status'] == 'TRACKING'
            r.process_vision_valid(source, 'mug_1', SimpleNamespace(data=valid))
            if not valid:
                continue
            pose = row['pose']
            rotation, translation = calibrations[source]
            xyz = rotation @ np.array(pose['position']) + translation
            orientation = rotation @ Rotation.from_quat(pose['quaternion']).as_matrix()
            before = len(outputs)
            feed(r, source, current / 1e9, xyz[0], y=xyz[1], z=xyz[2],
                 rotation=orientation, object_id='mug_1')
            if len(outputs) > before:
                outputs[-1]['source'] = r.last_fused_source['mug_1']
    primary_last = max(row['timestamp'] for row in rows
                       if row['camera_name'] == 'primary' and row['tracking_status'] == 'TRACKING')
    table = [out for out in outputs if out['source'] == 'table'
             and out['timestamp'] > primary_last]
    return {
        'reacquisition_enabled': enabled,
        'output_count': len(outputs),
        'table_outputs_after_primary_loss': len(table),
        'table_recovery_delay_sec': (table[0]['timestamp'] - primary_last) / 1e9 if table else None,
        'final_valid': r.valid_state.get('mug_1'),
        'final_source': r.last_fused_source.get('mug_1'),
        'first_blocked_handoff': next((w for w in r.warnings if 'Blocked' in w), None),
        'reacquisition_messages': [w for w in r.warnings if 'Reacquired' in w],
    }


report = {'note': 'Offline replay using recorded capture times as arrival times and saved transforms; '
                  'does not verify live ROS delivery or physical pose accuracy.',
          'samples': len(rows), 'before': replay(False), 'after': replay(True)}
(HERE / 'replay_report.json').write_text(json.dumps(report, indent=2) + '\n')
print(json.dumps(report, indent=2))
