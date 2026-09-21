# Primary calibration applied 2026-09-19

Applied at the user's request from `fr3_primary_recalib_20260919.calib`.
The saved eye-on-base transform is copied directly into both primary YAML
files and their installed ROS package copies, retaining their distinct
single-camera and dual-camera child frames. No manual offsets were added.

This directory preserves:

- The exact saved calibration file.
- Previous source and installed primary/table configurations.
- The previous calibration summary document.
- `session_samples.yml`, read from the running hand-eye server before closing
  its completed launch. This is a session snapshot; the saved `.calib` file
  itself does not include sample count, solver choice, or fit residuals.
- `application_report.json`, containing hashes, transform changes, and
  source/installed/live-TF verification results.

The temporary calibration publisher was stopped and the saved dual-primary
transform was published by `foundationpose_primary_calibration`. Table files
were not changed; table alignment to the new primary remains pending.

File consistency and live publication have been verified. Independent physical
accuracy validation has not been completed.
