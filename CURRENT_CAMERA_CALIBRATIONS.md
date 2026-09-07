# Camera calibrations currently in use

Recorded 2026-09-06. Both transforms below were checked against the **running
ROS TF tree**, not just the files on disk. They match the configurations selected
by `dual_camera_robot_bridge.launch.py` (up to quaternion sign and floating-point
rounding). No calibration values were changed while preparing this record.

## Coordinate convention

Both are fixed, eye-on-base cameras. Translations are in **metres** and
quaternions are ordered **x, y, z, w**. These are parent-from-child transforms:

```text
p_fr3_link0 = R_base_camera * p_camera_optical + t_base_camera
```

Do not invert these values when configuring a `fr3_link0 -> camera_*` static TF.
The two camera optical frames must remain distinct during simultaneous use.
Quaternions `q` and `-q` describe the same rotation; the live table TF returned
the opposite quaternion sign to the file, which is equivalent, not a mismatch.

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
translation: [0.9236664236633314, 0.8512346199359306, 0.5303024841291679]
quaternion_xyzw: [-0.3012738659167602, -0.8080196348151332, 0.4847464750968875, 0.14614780993888082]
```

This is the **operator-requested translation-alignment trial**, ID
`table-primary-translation-trial-20260906`, not the original raw hand-eye result.
[calibration_result_table_camera.yml](ros2_ws/src/foundationpose_robot_bridge/config/calibration_result_table_camera.yml)
contains the same final translation and rotation; its child-frame setting is
for its separate single-camera workflow, not a replacement for the unique
dual-camera frame above.

The final translation already includes all historical adjustments. The most
recent change added `[-0.037, +0.082, +0.031]` m in **robot-base coordinates** to
`[0.9606664236633314, 0.7692346199359306, 0.4993024841291679]`, leaving rotation
unchanged. **Do not apply this offset again.** Earlier measured values and
cross-camera adjustments are recorded in the YAML metadata.

Mostly stationary replay estimated median camera disagreement of about 6.5 mm
for the can and 23 mm for the mug after this adjustment. Later observations
still exceeded the handoff limit for the mug. These are not accuracy bounds or
a guarantee at other positions/heights. Independent validation is incomplete.

## History and robot-PC use

Previous values are preserved under
[calibration_history](ros2_ws/src/foundationpose_robot_bridge/config/calibration_history/):

- `primary_before_20260906.yml`
- `table_before_20260906_translation_trial_calibration_dual_table.yml`
- `table_before_20260906_translation_trial_calibration_result_table_camera.yml`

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
