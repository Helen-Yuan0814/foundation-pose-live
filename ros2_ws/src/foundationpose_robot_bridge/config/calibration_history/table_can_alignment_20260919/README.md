# Table alignment to primary — 2026-09-19

Applied at the user's request using the saved primary calibration from
`fr3_primary_recalib_20260919.calib` and paired observations of `meat_can_1`.

- `report.json`: the standard fitter's rejection of raw primary position jitter.
- `fit_robust.py` and `robust_report.json`: alternative stationarity check using
  five-second median centers, robust pose fit, and raw temporal holdout metrics.
- `capture_window.jsonl` / `observations.jsonl`: exact input snapshot.
- `candidate.yml`: frozen transform used for the subsequent validation.
- `validate_fresh.py`, `fresh_observations.jsonl`, `fresh_validation.json`: the
  first 30 seconds after candidate creation, checked without refitting.
- `before_*`: previous source and installed configurations and summary document.
- `application_state.json`: hashes, application status and live-TF verification.

Both primary files and their installed copies were held fixed. Both table files
were updated, preserving each workflow's child frame. Camera comparison is at a
single stationary can pose; robot-frame ground truth and workspace-wide accuracy
remain unvalidated. The production fitter's thresholds were not changed.
