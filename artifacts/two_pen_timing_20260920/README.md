# Two-pen coherent-snapshot diagnosis

Read-only camera-host ROS capture: 2026-09-20T04:15:02.842545+00:00 through 2026-09-20T04:15:20.838402+00:00.

Both base-pose streams delivered 124 unique observations at 6.90 Hz, selected
primary throughout, and showed only true validity. Pen 1 pose age p95 was
37.8 ms and pen 2 was 60.5 ms. Their stationary position radii p95 were 2.57
and 2.49 mm. Each topic had one publisher. Matching pen observations from
the same camera frame have exactly equal acquisition timestamps.

Since per-object inference publishes separately, the latest values temporarily
mix adjacent camera frames. Sampled latest-pen timestamp span exceeded 150 ms
5.26% of base-pose callbacks; maximum was 161.0 ms. Including the latest
received joint stamp gave a maximum span of 162.4 ms in this capture. The
user's earlier 277 ms snapshot failure was not reproduced here; remote
snapshot selection, callback scheduling, or reception may differ.

Validity-true callbacks followed the corresponding base-pose callback by about
0.15 ms median on this host. If the robot receiver clears observations on every
true validity message, this ordering can erase fresh observations. This is a
hypothesis, not a confirmed defect: current panda01 callback and coherent-
snapshot code were requested from the user. The exact text "FoundationPose is
valid; waiting for a newer pose" originates from the remote application, whose
current source is not available locally.

No tracking configuration, calibration, publisher, process, or robot motion was
changed during this diagnosis. Do not compensate for a synchronization or
buffering failure by changing calibration or bypassing validity checks.

Evidence: live_report.json, raw_pair_timing.json, validity_order_report.json,
and live_events.json in this directory.
