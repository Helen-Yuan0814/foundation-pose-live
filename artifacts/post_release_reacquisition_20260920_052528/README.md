# Post-release bridge recovery, 2026-09-20

The live receiver was running the -0.07 m marker workspace lower bound. Its log
continued rejecting new poses against an indefinitely retained fused reference
after transport/occlusion (including 0.91 m / 93 degree fused jumps and blocked
primary-to-table handoffs). A read-only eight-second delivery check found 32 fresh
table poses and zero base poses. One receiver process was active; another was
stopped, and ROS discovered only one validity publisher.

The marker receiver now permits a new acquisition after 1 second without accepted
output, requiring five distinct measurements over at least 0.5 seconds in both
acquisition time and receipt time. The window must stay within 10 mm translation
and 10 degrees of directed axis orientation; axial roll is ignored. Invalid,
stale, duplicate, outside-workspace, and discontinuous source samples reset the
window. A returning primary must pass the ordinary handoff checks before replacing
a healthy table stream. The initial startup reference still requires primary.

Validation: all 34 bridge tests passed. Source and installed receiver/config
copies match, installed import was checked, and all calibration SHA256 values
match the pre-change snapshot. No production bridge/tracker/robot was restarted.

`shadow_check.py` creates only read-only subscriptions. It feeds live camera
poses, validity, and TF into in-memory receivers with a **simulated** stale
pre-transport reference. `patched_table_only` discards primary input only in its
own memory; it does not stop or affect the real primary camera.

The 15-second comparison received 103 primary and 101 table poses:

- Old receiver: zero outputs, still invalid.
- Patched receiver: 99 primary outputs; first at 0.715 seconds; p95 age 38.8 ms.
- Patched, primary withheld: 95 table outputs; first at 0.701 seconds; p95 age
  37.0 ms. It correctly returned to invalid for the final two table samples.
  Offline replay of the captured table poses found the existing stability EMA
  rose to 3.017 and 3.049, above its unchanged 3.0 limit. This was not the old
  reference lockout. See `shadow_table_stability_replay.json`.

The comparison validates recovery and freshness, not physical calibration,
pen identity, the robot client's post-release checks, or uninterrupted table
tracking. Earlier mat observations differed by about 86 mm between cameras;
ordinary handoff tolerance remains 60 mm. Calibration was not changed.

Restart the existing bridge once to load this change. Robot execution remains
under operator control, including recovery of the already-failed place action.
