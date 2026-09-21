# Camera calibrations currently in use

Height adjustment (2026-09-20): **all object poses from both cameras are now
configured 2 cm higher in total** along robot-base Z (`fr3_link0`): latest additional increment
`[0, 0, +0.01]` m, following the previous +1 cm adjustment. X, Y, orientations, and the relative camera alignment are
unchanged. Primary Z is now **0.6535121916184374 m**; table Z is now
**0.5377206104057827 m**. The primary cumulative correction from the saved
hand-eye result is `[0.055, 0.0302, -0.0158]` m; table adds `[0, 0, 0.02]` m
to its saved can alignment. Source and installed copies for both dual-camera
and single-camera launches match. **Restart the bridge to activate**; no
running process was restarted and live loading has not been verified.
Backups and numerical checks are in
[both_cameras_z_refinement_20260920_124255](ros2_ws/src/foundationpose_robot_bridge/config/calibration_history/both_cameras_z_refinement_20260920_124255/).

Mug/can fallback fix (2026-09-20): the live relay reported primary `mug_1`
`object_occluded`, while the receiver repeatedly blocked fresh table observations
against the last primary reference (about 35 mm and 26 degrees apart). The
mug/can bridge had **reacquisition disabled**, so this could persist indefinitely.
`dual_camera_bridge_params.yml` now enables the existing recovery policy:
after **1.0 s without accepted output**, require **five fresh measurements over
at least 0.5 s**, clustered within **10 mm / 10 degrees**, before replacing the
old reference. Primary remains preferred; table can recover when primary is
ineligible. Mug and can use full orientation checks, including yaw.

Offline replay of 937 recorded mug observations produced no table output with
the previous policy; the updated policy recovered through table after **1.12 s**
and published 288 table observations after primary loss. All **38 bridge tests
pass**. Source and installed configuration copies are updated. **Restart the
bridge with physical execution stopped to activate**; the running bridge was
not restarted. Live delivery after restart remains unverified. Calibration
transforms and the ordinary 30 mm / 20 degree handoff limits are unchanged.
Reacquisition does not establish physical accuracy or uninterrupted tracking.
Evidence and replay are in
[mug_table_reacquisition_20260920](artifacts/mug_table_reacquisition_20260920/).

Mug/can depth update (2026-09-20): the table stream is now configured at
1280x720@30; primary remains 640x480@30. The can check preserves native depth
up to 1280 pixels wide. The previous run rejected every table-can observation
with `insufficient_depth_support`; the selected can was at pixels X=15–64 near
the left edge of the 640-wide table view, while table mug and primary tracking
worked. The new profile widens the view and avoids coarse depth subsampling;
the new profile still needs live verification after restarting and selecting new
masks. After the operator moved the can inward and reselected it in the existing
640x480 stream, a 30-second check found **434/434 table-can observations TRACKING
at 14.45 Hz**, with no depth rejection. Primary can and both mug tracks also
remained TRACKING throughout that window. This verifies recovery at that
placement with the existing profile; the saved wider profile has not yet been
loaded. Automatic RGB controls and all validity thresholds are unchanged.
No camera transform was changed.

RGB lighting policy (2026-09-20): fixed table-camera exposure/gain/white balance
is **pen-only**. Mug/can tracking and can calibration restore automatic exposure
and automatic white balance at tracker startup, including after the pen run.
The pen table settings remain exposure 166, gain 96, white balance 4600 K;
primary uses automatic RGB controls. Restart tracking to load the startup fix.
This changes image controls only; calibration transforms are unchanged.

2026-09-20 post-release recovery fix: the receiver previously compared every
new pose against its last accepted pose indefinitely. After the pen moved while
occluded, this could reject both cameras forever (the live log showed repeated
fused jumps and blocked primary-to-table handoffs). The marker bridge now allows
reacquisition after **1.0 s without accepted output**, requiring **five fresh,
distinct measurements spanning at least 0.5 s**, clustered within **10 mm and
10 degrees of directed pen-axis orientation**. Table can reacquire when primary
is ineligible. A returning, misaligned primary no longer interrupts a healthy
table stream; primary regains preference when the handoff checks pass.

Stale/duplicate packets, failed depth/occlusion checks, workspace limits, and
ordinary handoff bounds still apply. Reacquisition replaces an obsolete spatial
reference; it does not claim uninterrupted tracking or certify pen identity or
physical calibration accuracy. Startup still establishes its first reference
from primary. Both pens have independent recovery state. Source and installed
receiver/config copies are updated; **restart only the bridge to activate**.
No bridge, tracker, or robot motion was started by this change.

The read-only check found one active and one paused receiver process, with one
discovered validity publisher. The active bridge already used Z minimum -0.07 m;
the latest failure was therefore not the previous workspace cutoff. Earlier in
this diagnosis the two views differed by about 86 mm at the mat, above the 60 mm
ordinary handoff limit. This delivery fix does not correct that disagreement or
change calibration transforms. Backups, tests, and the read-only comparison are
in [post_release_reacquisition_20260920_052528](artifacts/post_release_reacquisition_20260920_052528/).

The marker bridge's perception workspace lower bound is now **Z = -0.07 m**
in `clarus_marker_bridge_params.yml` (2026-09-20). Its previous -0.05 m bound
rejected the reported stable pen positions near -0.0545 m. Source and installed
marker settings are updated; the live parameter check confirmed it is loaded. This changes the
acceptance filter only, without changing camera transforms or robot motion
limits. The earlier two-pen snapshot/validity investigation remains separate;
this workspace rejection is a confirmed cause of missing pose output.

Tracking configuration now contains two identical Clarus pens:
`clarus_marker_1` and `clarus_marker_2`. Both use the same camera calibrations
below, with separate ROS pose/validity topics and per-pen source selection.
Select the same physical `_1` and `_2` in both cameras. See
[TABLE_CAMERA_RGB.md](TABLE_CAMERA_RGB.md) for startup and mask selection.
The two-pen configuration change did not modify any calibration values and
requires a tracker and bridge restart; live two-pen performance is not yet
verified.

Historical configuration update, before the 1 cm height adjustment — 2026-09-20 03:27 UTC: primary now includes a total
**+55 mm base X, +30.2 mm base Y, -35.8 mm base Z** translation correction. The latest requested
increment is **+0.2 mm base Y left (0.02 cm), with X and Z unchanged**. Primary orientation
and all table calibration files are unchanged. Source and installed primary
copies agree. This is an operator-requested translation trial, not a new
hand-eye fit or confirmation of physical camera movement. Independent
robot-frame accuracy has not been established.

**Bridge restart is required to load this correction.** No running process or
live TF was changed during this update; the static publishers read YAML only
at startup. Bridge startup remains under the user's control. At the earlier
02:08 UTC read-only check, both live transforms matched the pre-correction
files, and all 127 sampled source selections were primary. Primary remains
the preferred source when both cameras are eligible. Its most recent logged
state at 02:23 UTC was mask recovery after occlusion; table was tracking.

Before the height adjustment above, the table transform remained the 2026-09-19 can alignment. Its earlier
validation figures below used the unshifted primary. The isolated can preview
was stopped at the user's request; its capture is saved in
`artifacts/table_can_realign_20260919_225730/`.

Both cameras use 1280x720@30 in this capture. Table RGB exposure was increased
from 125 to 166 and gain from 64 to 96; white balance remains 4600 K. These
settings were applied live and saved in the marker and can configurations.
Both cameras tracked continuously after settling. Moving the can caused the
primary to lose tracking; reselection restored it. Stationary tracking is
verified, but lifting and occlusion performance at these settings are untested.

## Coordinate convention

Both are fixed, eye-on-base cameras. Translations are in **metres** and
quaternions are ordered **x, y, z, w**. These are parent-from-child transforms:

```text
p_fr3_link0 = R_base_camera * p_camera_optical + t_base_camera
```

Do not invert these values when configuring a `fr3_link0 -> camera_*` static TF.
The two camera optical frames must remain distinct during simultaneous use.
Quaternions `q` and `-q` describe the same rotation.

## Primary camera — 024122061301

Active dual-camera file:
[calibration_dual_primary.yml](ros2_ws/src/foundationpose_robot_bridge/config/calibration_dual_primary.yml)

```yaml
camera_serial: "024122061301"
parent_frame: fr3_link0
child_frame: camera_024122061301_color_optical_frame
translation: [-0.5090661234954553, -0.9368364820288649, 0.6535121916184374]
quaternion_xyzw: [-0.7591335842243334, 0.2931589154810671, -0.26726795820233856, 0.5160832201254315]
```

Base result: `fr3_primary_recalib_20260919.calib`, easy_handeye2 eye-on-base,
robot effector `fr3_hand_tcp`, marker
`marker_0_filtered`, DICT_4X4_50 ID 0, marker size 0.04 m.
The saved hand-eye file itself is unchanged; the active YAML adds the requested
total `[0.055, 0.0302, -0.0158]` m in parent frame `fr3_link0`. Its current
identifier is `primary-manual-z-refinement-20260920-124255`.

The single-camera [calibration_result.yml](ros2_ws/src/foundationpose_robot_bridge/config/calibration_result.yml)
uses the same numerical transform with the generic child
`camera_color_optical_frame`. Only the explicitly recorded cumulative
correction is added to the saved September 19 result; older manual offsets
from before that calibration are not used.

The saved file does not record the solver, sample count, or sample-fit residuals;
the previous calibration's statistics have been removed from the active files.
The quaternion is normalized and the frame names match the calibration launch.
When the September 19 base calibration replaced the September 6 result,
camera translation changed by
104.25 mm and orientation by 9.36 degrees. These checks verify file consistency,
not physical accuracy. The saved result, previous source/installed files, and
an application report are preserved in
[primary_recalib_20260919](ros2_ws/src/foundationpose_robot_bridge/config/calibration_history/primary_recalib_20260919/).

### Previous primary lateral refinement — historical comparison

That request added +0.2 mm (0.02 cm) on robot-base Y (left) to both primary YAML
files and their installed copies. X, Z, orientation, frame names, and table
calibration files are unchanged. Total correction from the original saved
hand-eye result is now `[0.055, 0.0302, -0.0358]` m. Configuration checks verified
the incremental and cumulative values and matching installed copies. The
bridge was not restarted; no fresh physical accuracy validation was performed.

Previous files and this document are backed up in
[primary_y_refinement_20260920_032709](ros2_ws/src/foundationpose_robot_bridge/config/calibration_history/primary_y_refinement_20260920_032709/).
The [application report](ros2_ws/src/foundationpose_robot_bridge/config/calibration_history/primary_y_refinement_20260920_032709/application_report.json)
records the correction and verification hashes.

### Previous X/Z refinement — historical comparison

The user confirmed an additional +15 mm X and +1.5 mm Z, relative to the first
40 mm translation trial. The correction is in robot-base coordinates, changes
primary translation only, and does not change table or the preferred source.
Both primary YAML files and their installed copies have been updated. The
bridge was not restarted, so live loading remains pending.

Replaying the same 622 archived paired observations gives median primary/table
disagreement 22.88 mm and 95th percentile 30.67 mm, compared with 21.16 mm and
30.45 mm for the first trial. The remaining median table-minus-primary vector
is `[-10.84, +19.21, +5.79]` mm. These are historical replay results, not fresh
validation of the new setting or proof of absolute robot-frame accuracy.

Previous source/installed calibrations and this document are backed up in
[primary_translation_refinement_20260920_023735](ros2_ws/src/foundationpose_robot_bridge/config/calibration_history/primary_translation_refinement_20260920_023735/).
The [application report](ros2_ws/src/foundationpose_robot_bridge/config/calibration_history/primary_translation_refinement_20260920_023735/application_report.json)
records the incremental and cumulative offsets, unchanged table hashes, and
verification that all 622 recorded primary observations move by the confirmed
increment. Source and installed copies match; orientation and frame names are
unchanged.

### First primary translation trial — historical comparison

The first correction changed `T_base_primary` translation only. It moved every
primary-based pose +40 mm X and -40 mm Z without changing its orientation or
camera-frame estimate. It does not switch the preferred tracking source.

Replay of 622 paired pen observations from 02:19:50–02:20:50 UTC gives:

| Primary/table disagreement | Before | With requested primary correction |
| --- | ---: | ---: |
| Median position | 58.36 mm | 21.16 mm |
| 95th-percentile position | 63.89 mm | 30.45 mm |

Median remaining table-minus-primary displacement is
`[+4.16, +19.21, +7.29]` mm. Y and orientation were not fitted, so this is not
a complete primary-to-table alignment. The exact user-requested correction
was used rather than adding a second fitted adjustment. These observations
precede the update and provide an offline comparison, not a fresh post-restart
validation or independent evidence of absolute accuracy. In that sample,
the corrected primary pen center is approximately
`[0.36280, -0.44113, -0.02161]` m.

All original source/installed primary and table files, the previous document,
paired observations, and the [application report](ros2_ws/src/foundationpose_robot_bridge/config/calibration_history/primary_translation_trial_20260920_022310/application_report.json)
are preserved in
[primary_translation_trial_20260920_022310](ros2_ws/src/foundationpose_robot_bridge/config/calibration_history/primary_translation_trial_20260920_022310/).
Verification checked that all 622 recorded primary poses shift by the requested
vector, primary rotations and frames are unchanged, installed copies match,
and all table calibration files are byte-for-byte unchanged.

## Table camera — 810512060304

Active dual-camera file:
[calibration_dual_table.yml](ros2_ws/src/foundationpose_robot_bridge/config/calibration_dual_table.yml)

```yaml
camera_serial: "810512060304"
parent_frame: fr3_link0
child_frame: camera_810512060304_color_optical_frame
translation: [0.4206370221262128, 0.9107049463298142, 0.5377206104057827]
quaternion_xyzw: [0.2337802633065319, 0.8637802199352407, -0.4451965435123678, -0.03210230181149208]
```

The current identifier is `table-manual-z-refinement-20260920-124255` and includes
the cumulative +0.02 m base-Z correction. The original fit described below was applied
as `table-primary-can-realignment-20260919-225730`, holding the original
primary `fr3_primary_recalib_20260919.calib` fixed at that time. Its recorded
reference hash refers to that unshifted primary, archived in the translation
trial backups. Both rotation and translation were
aligned using the same physical meat can. The transform convention is:

```text
T_base_table = T_base_primary * T_primary_object * inverse(T_table_object)
```

Two 60-second stationary placements supplied 861 paired observations. Each
placement contributed its first two thirds to fitting (573 pairs total) and
held out its final third (288 pairs). Robust relative rotations and median
translations were combined with equal weight per placement. The fitted
translations from the two placements differed by 8.62 mm. Held-out position
95th percentiles were 21.61 mm and 22.27 mm; orientation values were 3.47 and
2.92 degrees. Pairing permits 100 ms because inference alternates the cameras;
maximum observed skew was 83.7 ms. This method requires a stationary target.

The original 15 mm raw stationarity, 5 mm block stationarity, and 20 mm held-out
position checks did **not** pass: primary raw position spread was about 20 mm,
and five-second median centers varied by 5.83–7.24 mm. These failed reports
remain archived. Given the user's earlier acceptance of 3–6 cm disagreement,
this session used a 30 mm raw held-out position limit, an 8 degree rotation
limit, and a 10 mm block-center limit. Production tracking, relay, and handoff
thresholds were not changed by this calibration.

The frozen candidate was validated on the first 60 seconds of new observations
after its creation: 434 pairs at the closer placement. Metrics use raw poses,
without smoothing or discarding validation outliers:

| Fresh camera disagreement | Before | After |
| --- | ---: | ---: |
| Median position | 191.36 mm | 9.71 mm |
| 95th-percentile position | 202.46 mm | 23.16 mm |
| Median orientation | 9.24 degrees | 1.56 degrees |
| 95th-percentile orientation | 11.33 degrees | 3.00 degrees |

These measurements establish cross-camera consistency for the sampled can
placements. They do not establish robot-frame ground-truth accuracy, accuracy
at unseen positions, or robustness during lifting. Primary pose noise remains.
Relative to the preceding table calibration, camera translation changed by
77.37 mm and orientation by 9.51 degrees. Old offsets must not be added.

[calibration_result_table_camera.yml](ros2_ws/src/foundationpose_robot_bridge/config/calibration_result_table_camera.yml)
contains the same numbers while retaining its generic single-camera child
frame. At the end of the can-alignment session, all four source/installed
primary files were byte-for-byte unchanged from that session's backups. The
subsequent primary translation trial is documented above.

The [fit report](ros2_ws/src/foundationpose_robot_bridge/config/calibration_history/table_can_realign_20260919_225730/joint_fit/report.json),
[fresh validation](ros2_ws/src/foundationpose_robot_bridge/config/calibration_history/table_can_realign_20260919_225730/joint_fit/fresh_validation.json),
failed strict fits, exact observations, scripts, previous source/installed
calibrations, and application hashes are archived in
[table_can_realign_20260919_225730](ros2_ws/src/foundationpose_robot_bridge/config/calibration_history/table_can_realign_20260919_225730/).
The preceding same-day calibration remains in `table_can_alignment_20260919/`.

## Initial-grasp offset diagnosis — 2026-09-20 02:08 UTC

No calibration values were changed during the initial diagnosis described in
this section. At that time, primary still had the exact hash recorded when
the user's September 19 saved calibration was applied; table contained the
subsequent can alignment. The later user-requested primary correction is
documented above. File and TF agreement cannot establish whether either
physical camera has moved.

For 314 recent paired pen observations, median base-frame centers were
primary `[0.32148, -0.44169, 0.01852]` m and table
`[0.36720, -0.42199, -0.01413]` m. Median disagreement was 59.77 mm, with a
63.32 mm 95th percentile. This is worse than the earlier sampled can placements;
neither camera is thereby established as the absolute reference. The sampled
output selected primary, so changing only the table calibration would not
correct that primary-based grasp.

Replaying identical primary camera observations through the previous
September 6 transform instead of the current September 19 transform gives
median base position `[0.33233, -0.29692, 0.03062]` m. The current-minus-previous
position change is approximately `[-0.01083, -0.14478, -0.01209]` m. For this
pen placement, the saved primary calibration change alone does not explain a
60 mm error along base X. This comparison does not justify restoring the old
transform.

The robot configuration pasted earlier in the conversation contained local
grasp offset `[-0.0235, 0, -0.030]` m. With the currently published pen
orientation, that offset projects to approximately
`[-0.03147, 0.00673, 0.02041]` m in the base frame, before other robot-side
adjustments. The current configuration on the robot PC has **not** been
verified, so this is a possible contributor, not a confirmed cause.

The user confirmed the initial grasp worked after the September 19 primary
calibration was applied. Current tracker logs cover 02:01–02:15 UTC and contain
no directed pen-axis reversal; they do not cover the earlier successful grasp
or establish that an axis reversal occurred at restart. Both inspected image
overlays covered the pen, which does not by itself validate 3D accuracy.

A read-only robot TF snapshot at 02:16 UTC reported `fr3_hand_tcp` at
`[0.28231, -0.43934, 0.13025]` m: approximately 39.45 mm lower in base X than
the sampled published pen center. Relative to the grasp composed from the
earlier pasted offset, this TCP lies 91.62 mm along negative tool Z, with a
4.63 mm perpendicular residual. That is consistent with a tool-axis approach
above the earlier configured grasp, but the intended approach and current
robot settings still need confirmation. The captures were not synchronized;
this comparison assumes the apparently stationary pen did not move between
them. It is not an absolute calibration test. Remote config access failed
SSH host-key verification; the user was asked for the current pen object
configuration using a read-only command.

Raw observations, live ROS capture, calibration copies, and numerical
comparisons are saved in `artifacts/grasp_x_diagnosis_20260920_020732/`.
Confirm the current grasp configuration and a physical robot-frame reference
before using another camera alignment to compensate for the reported grasp
error.

## History and robot-PC use

Previous values are preserved under
[calibration_history](ros2_ws/src/foundationpose_robot_bridge/config/calibration_history/):

- `primary_before_20260906.yml`
- `primary_recalib_20260919/` (previous primary files and saved replacement)
- `primary_translation_trial_20260920_022310/` (unshifted backups and first manual correction report)
- `primary_translation_refinement_20260920_023735/` (first-trial backups and +15 mm X / +1.5 mm Z refinement)
- `primary_z_refinement_20260920_024333/` (previous-refinement backups and additional +1.5 mm Z correction)
- `primary_z_refinement_20260920_024655/` (previous-height backups and additional +1 mm Z correction)
- `primary_y_refinement_20260920_025244/` (previous-calibration backups and +30 mm Y correction)
- `primary_z_refinement_20260920_031410/` (previous-calibration backups and +0.2 mm Z correction)
- `primary_y_refinement_20260920_032709/` (previous-calibration backups and current +0.2 mm Y correction)
- `table_can_realign_20260919_225730/` (current two-placement fit and fresh validation)
- `table_can_alignment_20260919/` (preceding same-day fit and previous files)
- `table_before_20260906_translation_trial_calibration_dual_table.yml`
- `table_before_20260906_translation_trial_calibration_result_table_camera.yml`
- `table_can_alignment_20260912/before_calibration_dual_table.yml`
- `table_can_alignment_20260912/before_calibration_result_table_camera.yml`

The bridge transforms observations into `fr3_link0` and publishes
`/foundationpose/objects/mug_1/pose_base` and
`/foundationpose/objects/meat_can_1/pose_base`. The robot must not apply the camera
transform a second time. If its configuration checks an accepted calibration,
use the matching camera-specific frame and intentionally approved record;
do not disable the guard. The remote robot configuration was not modified by
this documentation/push operation.

The default handoff bounds remain 0.03 m and 20 degrees. The marker-specific
`clarus_marker_rgb.launch.py` now overrides the position bound to 0.06 m at the
user's request (2026-09-19); directed-axis rotation stays at 20 degrees and axial
roll is ignored. This permits larger fallback steps, not better calibration
accuracy. A backup must still be fresh and stable. Publishing a primary
observation does not require agreement from the backup. Stop physical execution before changing calibration or
restarting perception; validate overlays, physical positions, and handoff
behavior before relying on the trial for robot motion.

## Read back the active transforms

On the camera PC, while the dual bridge is running:

```bash
source /opt/ros/humble/setup.bash
source ~/dev/foundation-pose-live/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=0
ros2 run tf2_ros tf2_echo fr3_link0 camera_024122061301_color_optical_frame
```

In another terminal with the same environment:

```bash
ros2 run tf2_ros tf2_echo fr3_link0 camera_810512060304_color_optical_frame
```
