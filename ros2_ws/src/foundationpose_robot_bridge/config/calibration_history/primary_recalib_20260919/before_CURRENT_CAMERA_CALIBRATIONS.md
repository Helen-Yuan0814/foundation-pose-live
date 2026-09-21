# Camera calibrations currently in use

Updated 2026-09-12. The primary calibration is unchanged. The table camera was
realigned using simultaneous FoundationPose estimates of `meat_can_1` after the
camera moved. Source YAML and installed ROS package copies were checked for
agreement. No local calibration TF publisher was running during this update;
the new transform is loaded when the bridge/calibration publisher next starts.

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
translation: [-0.48814964724000054, -0.99227884183286, 0.6024746611773779]
quaternion_xyzw: [-0.7441839259505636, 0.25745972017819463, -0.22464514412238643, 0.5739680618856804]
```

Source: `fr3_primary_recalib_20260906.calib`, easy_handeye2 eye-on-base,
Tsai-Lenz, 22 samples, robot effector `fr3_hand_tcp`, marker
`marker_0_filtered`, DICT_4X4_50 ID 0, marker size 0.04 m.

The single-camera [calibration_result.yml](ros2_ws/src/foundationpose_robot_bridge/config/calibration_result.yml)
uses the same numerical transform with the generic child
`camera_color_optical_frame`. Previous manual primary offsets are **not** added
to this new result.

Sample-fit residuals: translation RMS 0.012310073211062617 m, maximum
0.01905635928372242 m; rotation RMS 1.8853601383951903 degrees, maximum
5.127431396293487 degrees. These are fitting residuals, **not independent
accuracy validation**.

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
The source and installed primary calibration values remain unchanged.

## History and robot-PC use

Previous values are preserved under
[calibration_history](ros2_ws/src/foundationpose_robot_bridge/config/calibration_history/):

- `primary_before_20260906.yml`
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
