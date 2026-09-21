# Camera calibrations currently in use

Updated 2026-09-19. The user's saved primary hand-eye calibration
`fr3_primary_recalib_20260919.calib` is applied to the source YAML and installed
ROS package copies. Its numerical transform is copied directly, without manual
offsets. The table camera has now been aligned to that primary result using
simultaneous FoundationPose observations of `meat_can_1`. Source and installed
table YAML copies agree. This alignment has temporal validation at one can pose;
independent robot-frame accuracy and multi-position validation remain incomplete.

At application, the completed hand-eye launch and its dummy publisher were
stopped after preserving the session samples. A standalone
`foundationpose_primary_calibration` publisher was started with the installed
dual-primary YAML, and its live `fr3_link0 ->
camera_024122061301_color_optical_frame` transform was checked against the saved
result. A standalone `foundationpose_table_calibration` publisher now publishes
the new table transform as well. Both live camera transforms were read back and
compared with their saved files. Stop these standalone publishers before
starting a dual-camera bridge that publishes the same transforms.

## Coordinate convention

Both are fixed, eye-on-base cameras. Translations are in **metres** and
quaternions are ordered **x, y, z, w**. These are parent-from-child transforms:

```text
p_fr3_link0 = R_base_camera * p_camera_optical + t_base_camera
```

Do not invert these values when configuring a `fr3_link0 -> camera_*` static TF.
The two camera optical frames must remain distinct during simultaneous use.
Quaternions `q` and `-q` describe the same rotation; the live table TF returned
the opposite quaternion sign to the previous file, which is equivalent, not a mismatch.

## Primary camera — 024122061301

Active dual-camera file:
[calibration_dual_primary.yml](ros2_ws/src/foundationpose_robot_bridge/config/calibration_dual_primary.yml)

```yaml
camera_serial: "024122061301"
parent_frame: fr3_link0
child_frame: camera_024122061301_color_optical_frame
translation: [-0.5640661234954554, -0.9670364820288649, 0.6693121916184376]
quaternion_xyzw: [-0.7591335842243334, 0.2931589154810671, -0.26726795820233856, 0.5160832201254315]
```

Source: `fr3_primary_recalib_20260919.calib`, easy_handeye2 eye-on-base,
robot effector `fr3_hand_tcp`, marker
`marker_0_filtered`, DICT_4X4_50 ID 0, marker size 0.04 m.

The single-camera [calibration_result.yml](ros2_ws/src/foundationpose_robot_bridge/config/calibration_result.yml)
uses the same numerical transform with the generic child
`camera_color_optical_frame`. Previous manual primary offsets are **not** added
to this new result.

The saved file does not record the solver, sample count, or sample-fit residuals;
the previous calibration's statistics have been removed from the active files.
The quaternion is normalized and the frame names match the calibration launch.
Relative to the previous primary transform, camera translation changes by
104.25 mm and orientation by 9.36 degrees. These checks verify file consistency,
not physical accuracy. The saved result, previous source/installed files, and
an application report are preserved in
[primary_recalib_20260919](ros2_ws/src/foundationpose_robot_bridge/config/calibration_history/primary_recalib_20260919/).

## Table camera — 810512060304

Active dual-camera file:
[calibration_dual_table.yml](ros2_ws/src/foundationpose_robot_bridge/config/calibration_dual_table.yml)

```yaml
camera_serial: "810512060304"
parent_frame: fr3_link0
child_frame: camera_810512060304_color_optical_frame
translation: [0.3872642095232584, 0.8480003798693747, 0.5483870121449355]
quaternion_xyzw: [0.18570889691515052, 0.8945499162689244, -0.4063242791239773, 0.013900831061434799]
```

Applied at the user's request as `table-primary-can-alignment-20260919`, with
primary `fr3_primary_recalib_20260919.calib` fixed. Both rotation and translation
were aligned using the same physical meat can. The transform convention is:

```text
T_base_table = T_base_primary * T_primary_object * inverse(T_table_object)
```

The fit used 605 paired observations over approximately 60 seconds:
403 for fitting and 202 held out in time. Maximum timestamp skew
was 40.0 ms. The standard fitter rejected primary per-frame position jitter
(18.5 mm at the 95th percentile). The archived alternative fit verified
stationarity from five-second median centers (maximum primary shift
2.74 mm, table 0.73 mm), robustly averaged relative rotations, and used
median translation. All held-out validation metrics use **raw, unaveraged poses**.
The production fitter and its thresholds were not changed.

The frozen candidate was then checked on the first 30 seconds of new data after
its creation: 298 additional pairs, maximum timestamp skew
40.3 ms. It passed the existing 20 mm / 8 degree limits for 95th-percentile
position/orientation disagreement:

| Fresh camera disagreement | Before | After |
| --- | ---: | ---: |
| Median position | 234.9 mm | 7.14 mm |
| 95th-percentile position | 243.4 mm | 18.78 mm |
| Median orientation | 20.04 degrees | 1.66 degrees |
| 95th-percentile orientation | 21.93 degrees | 3.25 degrees |

These are cross-camera consistency measurements at **one stationary can pose**,
not robot-frame ground-truth accuracy or validation elsewhere in the workspace.
Primary frame-to-frame depth/pose noise remains present. Compared with the old
table transform, translation changed by 309.9 mm and rotation by
20.12 degrees. Old manual offsets must not be added to these values.

[calibration_result_table_camera.yml](ros2_ws/src/foundationpose_robot_bridge/config/calibration_result_table_camera.yml)
contains the same numerical transform, retaining its separate single-camera
child-frame setting. The primary calibration files were not changed by this fit.

The [fit report](ros2_ws/src/foundationpose_robot_bridge/config/calibration_history/table_can_alignment_20260919/robust_report.json),
[fresh validation](ros2_ws/src/foundationpose_robot_bridge/config/calibration_history/table_can_alignment_20260919/fresh_validation.json),
exact observations, scripts, previous source/installed calibrations and applied
hashes are archived together. The earlier 2026-09-12 alignment is retained under
`calibration_history/table_can_alignment_20260912/`.

Current capture uses primary RGB-D at 1280x720@30 with depth laser power 360,
and table at 640x480@30. The session in
`artifacts/table_alignment_20260919_155032/` writes `poses_depth_fixed.jsonl`.
It records camera-frame poses with UDP disabled; this capture session does not
send object commands to the robot.

## History and robot-PC use

Previous values are preserved under
[calibration_history](ros2_ws/src/foundationpose_robot_bridge/config/calibration_history/):

- `primary_before_20260906.yml`
- `primary_recalib_20260919/` (previous primary files and saved replacement)
- `table_can_alignment_20260919/` (new table fit, validation and previous files)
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
