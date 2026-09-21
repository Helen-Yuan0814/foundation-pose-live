# Marker handoff update, 2026-09-19

The marker launch now loads a 0.06 m / 20 degree handoff override; other object
launches retain 0.03 m. Longitudinal roll remains ignored. The receiver accepts
measured agreement before using motion prediction, so noisy extrapolation
cannot veto an already in-bound measured pose. The relay refreshes validity
with each newly accepted pose, without replaying old or rejected observations.

The camera transforms were not refitted. Recent paired marker centers differ
by about 21 mm median / 32 mm p95, with about 18 mm primary jitter p95 at this
placement. This does not establish a globally correct calibration adjustment.
A 6 cm handoff tolerance is not a statement of metric accuracy.

All 22 ROS bridge tests passed. The final 40-second live check received 511
unique base poses (~12.8 Hz), including 76 table-source poses, with no duplicate
stamps. The largest arrival gap was 134 ms and p95 message age was 40 ms.
There were four brief false-validity intervals (about 1–10 ms); no continuous
validity or robot-side observation/physical-accuracy guarantee is claimed.

Intermediate reports retain the effect of a second bridge starting during
verification and a subsequent terminal Ctrl+C. The final check used one updated
bridge. Only one combined launch should run. No robot motion was commanded.

Evidence: `before_alignment_analysis.json`, `after_delivery.json`,
`application_report.json`, and `bridge_verified.log`. Previous installed
receiver/relay and launch files are backed up beside this report.
