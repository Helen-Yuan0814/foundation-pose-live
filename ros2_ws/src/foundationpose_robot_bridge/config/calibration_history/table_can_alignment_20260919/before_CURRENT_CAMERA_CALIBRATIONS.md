# Camera calibrations currently in use

Updated 2026-09-19. The user's saved primary hand-eye calibration
`fr3_primary_recalib_20260919.calib` is applied to the source YAML and installed
ROS package copies. Its numerical transform is copied directly, without manual
offsets. The table camera still has its 2026-09-12 alignment to the previous
primary calibration; realignment to the new primary is pending. The saved
primary result has not undergone independent accuracy validation.

At application, the completed hand-eye launch and its dummy publisher were
stopped after preserving the session samples. A standalone
`foundationpose_primary_calibration` publisher was started with the installed
dual-primary YAML, and its live `fr3_link0 ->
camera_024122061301_color_optical_frame` transform was checked against the saved
result. Stop that standalone publisher before starting a dual-camera bridge
that publishes the same transform.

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
translation: [0.6793250448309982, 0.9433326450143638, 0.5076696701435042]
quaternion_xyzw: [-0.24097856909840545, -0.8338055300746892, 0.48160061069562493, 0.12148464524273281]
```

This remains the 2026-09-12 full-pose alignment to the **previous primary
calibration**. Its agreement metrics below do not validate agreement with the
2026-09-19 primary result; table realignment is pending.

This is the user-requested full-pose alignment, ID
`table-primary-can-alignment-20260912`, not a new robot hand-eye calibration.
[calibration_result_table_camera.yml](ros2_ws/src/foundationpose_robot_bridge/config/calibration_result_table_camera.yml)
contains the same final translation and rotation; its child-frame setting is
for its separate single-camera workflow, not a replacement for the unique
dual-camera frame above.

The transform was estimated from 467 paired, valid can observations spanning
30 seconds, with at most 39.2 ms host timestamp skew. The first 311 pairs were
used for fitting and the final 156 were held out for temporal validation:

```text
T_base_table = T_base_primary * T_primary_object * inverse(T_table_object)
```

Relative rotations were robustly averaged and translation was estimated from
the paired centers with the primary calibration fixed. Both rotation and
translation changed. The resulting rotation differs from the previous table
rotation by 8.04 degrees. Historical manual offsets are already superseded by
this final transform; **do not add them again**.

| Held-out camera disagreement | Before | After |
| --- | ---: | ---: |
| Median position | 115.3 mm | 2.64 mm |
| 95th-percentile position | 116.5 mm | 7.45 mm |
| Median orientation | 8.04 degrees | 0.72 degrees |
| 95th-percentile orientation | 9.16 degrees | 1.47 degrees |

These measure cross-camera consistency at **one stationary can pose**, not
robot-frame ground-truth accuracy or accuracy elsewhere in the workspace.
Multi-position and independent robot-frame validation remain incomplete.

The [fit report](ros2_ws/src/foundationpose_robot_bridge/config/calibration_history/table_can_alignment_20260912/report.json),
exact observations, previous source/installed calibrations, and applied-file
hashes are preserved in the same directory. The earlier marker-derived
candidate was never applied; the can supplies more reliable full orientation.
The primary calibration was held fixed during that 2026-09-12 alignment. It has
since been replaced by the 2026-09-19 result described above.

## History and robot-PC use

Previous values are preserved under
[calibration_history](ros2_ws/src/foundationpose_robot_bridge/config/calibration_history/):

- `primary_before_20260906.yml`
- `primary_recalib_20260919/` (previous primary files and saved replacement)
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

The current handoff bounds remain 0.03 m and 20 degrees, and a backup must be
fresh and stable. Publishing a primary observation does not require agreement
from the backup. Stop physical execution before changing calibration or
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
