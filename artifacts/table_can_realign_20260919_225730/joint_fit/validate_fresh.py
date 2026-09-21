"""Validate the frozen candidate on the first 60 seconds after its creation."""
from pathlib import Path
import hashlib
import json
import sys
import time
import numpy as np
from scipy.spatial.transform import Rotation
import yaml

folder = Path(__file__).resolve().parent
repo = next(p for p in folder.parents if (p / "calibrate_table_from_tracking.py").exists())
sys.path.insert(0, str(repo))
from calibrate_table_from_tracking import pair_records, transform_from_yaml

candidate_path = folder / 'candidate.yml'
start = candidate_path.stat().st_mtime_ns
end = start + 60_000_000_000
source = folder.parent / 'poses.jsonl'
primary = yaml.safe_load((folder / 'before_source_calibration_dual_primary.yml').read_text())
candidate = yaml.safe_load(candidate_path.read_text())
old = yaml.safe_load((folder / 'before_source_calibration_dual_table.yml').read_text())
records = []
latest = 0
for line in source.read_text().splitlines():
    try: record = json.loads(line)
    except json.JSONDecodeError: continue
    latest = max(latest, record['timestamp'])
    if start <= record['timestamp'] <= end: records.append(record)
if latest < end:
    raise SystemExit('Fresh capture has not reached the 60-second validation window end')
(folder / 'fresh_observations.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in records))
pairs = pair_records(records, primary['child_frame'], candidate['child_frame'], 'meat_can_1', max_skew_s=.100)
assert len(pairs) >= 200, f'Need 200 fresh pairs; have {len(pairs)}'
assert pairs[-1]['timestamp_ns'] - pairs[0]['timestamp_ns'] >= 20e9
positions = {n: np.array([p[n] for p in pairs]) for n in ('primary', 'table')}
rotations = {n: Rotation.from_quat([p[n+'_quaternion'] for p in pairs]) for n in positions}
base = transform_from_yaml(primary)
target = positions['primary'] @ base[:3,:3].T + base[:3,3]
target_rotation = Rotation.from_matrix(base[:3,:3]) * rotations['primary']
report = {'candidate_sha256': hashlib.sha256(candidate_path.read_bytes()).hexdigest(),
          'window_start_timestamp_ns': start, 'window_end_timestamp_ns': end,
          'pair_count': len(pairs), 'pairing_limit_s': .100, 'stationary_target_required': True, 'max_pair_skew_s': max(p['skew_s'] for p in pairs),
          'position_p95_limit_m': .030, 'rotation_p95_limit_deg': 8.,
          'independent_robot_frame_validation_completed': False,
          'multi_position_validation_completed': False}
for label, calibration in (('before',old),('after',candidate)):
    transform = transform_from_yaml(calibration)
    distance = np.linalg.norm(positions['table'] @ transform[:3,:3].T + transform[:3,3] - target, axis=1)
    angle = np.degrees((target_rotation.inv() * (Rotation.from_matrix(transform[:3,:3]) * rotations['table'])).magnitude())
    report[label+'_position_median_m'] = float(np.median(distance))
    report[label+'_position_p95_m'] = float(np.percentile(distance,95))
    report[label+'_rotation_median_deg'] = float(np.median(angle))
    report[label+'_rotation_p95_deg'] = float(np.percentile(angle,95))
timestamps = np.array([p['timestamp_ns'] for p in pairs], dtype=np.int64)
blocks = (timestamps-timestamps[0]) // 5_000_000_000
for name, xyz in positions.items():
    centers = np.array([np.median(xyz[blocks == b], axis=0) for b in np.unique(blocks) if (blocks == b).sum() >= 25])
    assert len(centers) >= 4
    report[name+'_block_center_max_shift_m'] = float(np.linalg.norm(centers-np.median(centers,axis=0),axis=1).max())
report['stationary_block_center_limit_m'] = .010
report['accepted'] = all(report[n+'_block_center_max_shift_m'] <= .010 for n in positions) and report['after_position_p95_m'] <= .030 and report['after_rotation_p95_deg'] <= 8
(folder/'fresh_validation.json').write_text(json.dumps(report,indent=2)+'\n')
print(json.dumps(report,indent=2))
if not report['accepted']: raise SystemExit('Fresh raw poses exceed alignment validation limits')
