# Table alignment capture — 2026-09-19

Reference: saved primary calibration `fr3_primary_recalib_20260919.calib`.
Capture: `capture.yml`, object `meat_can_1`, cameras primary/table, UDP disabled.
The original camera calibrations are backed up beside this file.

1. Select the same physical meat can in each mask window (polygon, Enter).
2. Keep both cameras fixed. Confirm the object overlay follows the can correctly.
3. Record at least six distinct stationary placements, preferably 8–12, distributed
   across the common working area in two directions. Hold each for 5–10 seconds.
4. Fit with `calibrate_table_from_tracking.py --method placements` using this
   directory's `poses.jsonl` and the new primary as reference.
5. Inspect placement coverage, fit errors and leave-one-placement-out validation,
   then check additional object positions before applying the candidate.

The calibration fit produces `fit/candidate.yml` and `fit/report.json`; it does
not itself change the active calibration. The primary remains fixed throughout.

## Primary depth recovery

The original primary stream had severe depth holes at 640x480. Tests and frames
are under `depth_diagnostics/`. The chosen setup uses primary 1280x720@30 FPS,
with `depth_laser_power: 360`; table remains 640x480@30 FPS. Exposure changes
were tested and restored. The camera poses/calibration files were not changed.

On 45 diagnostic frames with both cameras active, primary can depth coverage
was 42.7–68.6% (median 53.3%). A captured-frame FoundationPose registration
passed the existing depth check with 234/354 supported model pixels (66.1%).
This does not yet prove sustained live tracking or calibration accuracy.

The restarted capture writes `poses_depth_fixed.jsonl`, uses `masks_depth_fixed/`,
and marks initial successful tracking with `tracking_depth_fixed.ready`.
Use the new pose file for alignment, not the earlier failed `poses.jsonl`.
