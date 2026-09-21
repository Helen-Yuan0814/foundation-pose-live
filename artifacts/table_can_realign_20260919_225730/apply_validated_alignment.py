"""Apply only this frozen and freshly validated table-camera alignment."""
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import shutil
import yaml

session = Path(__file__).resolve().parent
repo = next(p for p in session.parents if (p / 'calibrate_table_from_tracking.py').exists())
joint = session / 'joint_fit'
state = json.loads((session / 'session.json').read_text())
frozen = json.loads((joint / 'frozen_candidate.json').read_text())
fit = json.loads((joint / 'report.json').read_text())
fresh = json.loads((joint / 'fresh_validation.json').read_text())
digest = lambda p: hashlib.sha256(p.read_bytes()).hexdigest()
assert fit['accepted'] and fresh['accepted'], 'Validation failed'
assert digest(joint / 'candidate.yml') == frozen['candidate_sha256'] == fresh['candidate_sha256']
assert fresh['window_start_timestamp_ns'] >= frozen['candidate_created_ns']
assert fresh['pair_count'] >= 200
assert fresh['after_position_p95_m'] < fresh['before_position_p95_m']
assert fresh['after_rotation_p95_deg'] < fresh['before_rotation_p95_deg']
for path, backup in state['backups'].items():
    assert digest(Path(path)) == backup['sha256'], f'Calibration changed during capture: {path}'

history = repo / 'ros2_ws/src/foundationpose_robot_bridge/config/calibration_history' / session.name
history.mkdir(exist_ok=False)
for name in ('capture.yml', 'session.json', 'brightness_change.json', 'brightness_tracking_check.json',
             'capture_window.jsonl', 'report.json', 'robust_report.json', 'fit_robust.py',
             'fit_two_placements.py', 'apply_validated_alignment.py', 'before_CURRENT_CAMERA_CALIBRATIONS.md'):
    shutil.copy2(session / name, history / name)
for source in session.glob('before_*.yml'):
    shutil.copy2(source, history / source.name)
for subfolder in ('closer_placement', 'joint_fit'):
    (history / subfolder).mkdir()
    for source in (session / subfolder).iterdir():
        if source.is_file() and not source.is_symlink():
            shutil.copy2(source, history / subfolder / source.name)
# A bounded snapshot keeps the archived validation script reproducible.
shutil.copy2(joint / 'fresh_observations.jsonl', history / 'poses.jsonl')

candidate = yaml.safe_load((joint / 'candidate.yml').read_text())
candidate.update(calibration_id='table-primary-can-realignment-20260919-225730',
                 calibration_status='two_placement_alignment_temporally_validated',
                 calibration_report=str((history / 'joint_fit/report.json').relative_to(repo)),
                 fresh_validation_report=str((history / 'joint_fit/fresh_validation.json').relative_to(repo)),
                 alignment_validation_position_p95_m=fresh['after_position_p95_m'],
                 alignment_validation_rotation_p95_deg=fresh['after_rotation_p95_deg'],
                 fresh_alignment_validation_pair_count=fresh['pair_count'],
                 strict_20mm_single_placement_checks_passed=False,
                 live_tf_validation_completed=False)
changes = {}
for path in state['backups']:
    target = Path(path)
    if target.name not in ('calibration_dual_table.yml', 'calibration_result_table_camera.yml'):
        continue
    current = yaml.safe_load(target.read_text())
    updated = dict(candidate, child_frame=current['child_frame'])
    changes[target] = yaml.safe_dump(updated, sort_keys=False)
assert len(changes) == 4
for target, content in changes.items():
    temporary = target.with_name(target.name+'.can-realign.tmp')
    temporary.write_text(content)
    temporary.replace(target)
applied = {str(path): digest(path) for path in changes}
for path, backup in state['backups'].items():
    if Path(path) not in changes:
        assert digest(Path(path)) == backup['sha256'], 'Primary changed unexpectedly'
for path in changes:
    value = yaml.safe_load(path.read_text())
    assert value['translation'] == candidate['translation']
    assert value['quaternion_xyzw'] == candidate['quaternion_xyzw']
result = dict(applied_utc=datetime.now(timezone.utc).isoformat(), primary_unchanged=True,
              ros_bridge_started=False, live_tf_restarted=False,
              original_frozen_candidate_sha256=frozen['candidate_sha256'], applied_sha256=applied,
              history=str(history.relative_to(repo)))
(history / 'application_report.json').write_text(json.dumps(result, indent=2)+'\n')
state.update(status='calibration_applied', calibration_applied=True, application=result)
(session / 'session.json').write_text(json.dumps(state, indent=2)+'\n')
print(json.dumps(result, indent=2))
