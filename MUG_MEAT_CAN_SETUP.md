# Mug + YCB potted meat can

For the exact primary and table transforms checked against the running bridge,
see [Current camera calibrations](CURRENT_CAMERA_CALIBRATIONS.md).

Camera-side tracking and the ROS bridge now use `mug_1` and `meat_can_1`.
Both cameras use automatic RGB exposure and white balance. Tracker startup
explicitly restores automatic mode after a pen experiment. Fixed table-camera
dimming is reserved for the pen configuration; the same startup commands apply.
The dual-camera config uses primary 640x480 and table 1280x720, both at 30 FPS.
The wider table profile addresses the can's edge-of-image placement; the can's
depth validation uses native pixels up to 1280 wide instead of 320-wide
subsampling. Depth-support rejection thresholds remain unchanged. Restart the
tracker and select fresh masks to load the table profile. Changing stream
resolution reads new camera intrinsics without changing the saved camera pose.
The can model is YCB `010_potted_meat_can`, Google 16k, downloaded from the
[official dataset](https://ycb-benchmarks.s3.amazonaws.com/index.html).
The original bowl assets and calibration history have not been deleted.

## Camera PC / container

Assets (keep all three together):

```text
FoundationPose/models/ycb/meat_can/
  meat_can.obj
  textured.mtl
  texture_map.png
```

New configs:

- `FoundationPose/config/ycb_mug_meat_can.yml` (primary camera only)
- `FoundationPose/config/dual_camera_mug_meat_can.yml` (both cameras)
- `FoundationPose/config/drawer_handle_mug_meat_can.yml` (drawer + mug + can;
  the drawer bridge registry is a separate concern from the two-object registry)

The old `*mug_bowl.yml` filenames remain compatible, but their object lists also
now select the meat can, not the bowl. Both dual-camera scripts default to the
new dual-camera config.

Stop physical execution before changing the scene/object registry. Stop old
tracking/bridge instances, then run inside the existing FoundationPose container:

```bash
cd /home/yuanlf/dev/foundation-pose-live
bash run_dual_live_adaptive.sh
```

This compatibility command now starts an independent process for each camera
via `run_dual_live_parallel.sh`, retaining two refinement iterations. Logs are
`FoundationPose/output/poses_primary.jsonl` and `poses_table.jsonl`. The combined
sequential tracker previously delivered about 4.55 Hz; three measurements then
span ~0.44 s and cannot fit the robot config's `window_s: 0.3`. Measure output
after restarting: parallel GPU contention may still limit throughput. Do not
repeat old poses or lower `min_samples` to bypass the gate.

Each process has one camera, so its recovery key is **1** in its own window.

The launcher also limits CPU thread pools to one thread per worker by default
(`FOUNDATIONPOSE_CPU_THREADS=1`) and publishes each object immediately after
validation. The two original parallel workers each had 114 threads and achieved
about 6.7 Hz. A same-model synthetic GPU benchmark with two refinement iterations
measured median per-object tracking time of 67 ms with the original CPU pools
versus 20 ms with limited pools. This is not a measurement of the new live rate;
restart both tracker workers and measure fresh output before robot execution.
Refinement count, pose timestamps, three-sample requirements, and rejection
limits were not weakened for this optimization.

Select mug and meat-can masks in each view. Do not select or reuse a bowl mask.

Camera PC host terminal, outside Docker:

```bash
cd ~/dev/foundation-pose-live
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=0
export FOUNDATIONPOSE_REPO="$PWD"
ros2 launch foundationpose_robot_bridge dual_camera_robot_bridge.launch.py enable_collision_scene:=false
```

## Robot PC code/config migration

The robot repository was not inspected or modified: SSH host-key verification
failed. The following is a migration checklist, not a claim about its exact JSON
field names or supported planner categories.

Start by finding all relevant references on the robot PC:

```bash
cd ~/linfei_ws/src/interactionTAMP
rg -n 'bowl_1|024_bowl|bowl|axial_z' settings/poke_and_move_interaction
```

Create a separate experiment config from
`settings/poke_and_move_interaction/real_robot/real_mug_bowl_experiment_config.json`
so the previous experiment remains available. Update these settings wherever
the robot's schema defines them:

| Setting | New value |
|---|---|
| Perceived object ID | `meat_can_1` (replace `bowl_1`) |
| Tracking category | `meat_can` |
| YCB model identifier | `010_potted_meat_can` (replace `024_bowl`) |
| Pose topic | `/foundationpose/objects/meat_can_1/pose_base` |
| Validity topic | `/foundationpose/objects/meat_can_1/valid` |
| TF child, if consumed | `tracked_meat_can_1` |
| Optional source diagnostic | `/foundationpose/objects/meat_can_1/fusion_source` |
| Pose reference frame | `fr3_link0` (unchanged) |
| Quaternion order | x, y, z, w (unchanged) |

Also update:

1. The required-object list for coherent snapshots/startup. It must wait for the
   mug and can, not a bowl that is no longer published.
2. The planning-scene object, initial `On(...)` support relation, and all goals or
   constraints referencing `bowl_1`. If the can is only an obstacle, keep the mug
   manipulation goal unchanged and replace the obstacle identity/geometry only.
3. The mesh/collision geometry and any pose-to-model transform. Use this exact OBJ
   for the robot model, or explicitly account for any different origin/axes.
   It is already metre-scale: use scale 1, not a millimetre-to-metre conversion.
4. Remove bowl-specific `axial_z`/yaw-invariant settings for the can. Do not reuse
   bowl rim grasps, support offsets, size, mass, or friction assumptions. If the
   planner validates object-type enums or dispatches by category, add/support the
   can using its existing mechanism; changing the name alone is insufficient.
5. If manipulating the can, validate can-specific grasps and collision geometry.
   The scanned OBJ loads with textures but is not watertight; a planner requiring
   a closed collision mesh needs a suitable collision representation in the same
   object frame. Do not silently substitute bowl geometry.

To copy the same assets from the camera PC, run on the robot PC (after verifying
that this new destination does not already contain a different model):

```bash
cd ~/linfei_ws/src/interactionTAMP
mkdir -p models/foundationpose_ycb
scp -r yuanlf@192.168.1.11:/home/yuanlf/dev/foundation-pose-live/FoundationPose/models/ycb/meat_can models/foundationpose_ycb/
```

Then set the robot's mesh path to
`models/foundationpose_ycb/meat_can/meat_can.obj`, resolved as required by its
config loader. Preserve the original vertex coordinates. The mesh axis-aligned
bounds, in metres, are:

```text
minimum: [-0.083827, -0.056604, -0.003188]
maximum: [ 0.018258,  0.003499,  0.080355]
```

The mesh origin is not the bounding-box centre. Do not assume a centred primitive
or reuse the bowl's height correction; doing so shifts collision/grasp poses.

Check subscriptions without executing robot motion:

```bash
source /opt/ros/humble/setup.bash
source ~/linfei_ws/install/setup.bash
export ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=0
ros2 topic echo /foundationpose/objects/meat_can_1/valid --once
ros2 topic echo /foundationpose/objects/meat_can_1/pose_base --once
```

If a running planning scene retains the old `bowl_1` collision object, remove it
through the planner's normal scene-reset/update mechanism before the next task.
The bridge registry change alone does not delete remote persistent scene objects.

Neither camera calibration changed for this object swap. The previously measured
camera disagreement still requires validation. If the robot enforces an accepted
calibration record, it must match the separately approved camera calibration;
do not disable that guard to make the new experiment start.

## Table alignment trial — 2026-09-06

Validity delivery fix: the receiver now repeats `valid=true` with each newly
accepted pose, so ordinary (volatile) robot subscribers joining after startup
receive validity even when it has not changed. Previously only transitions were
sent; a late subscriber could receive poses but no validity. Restart the bridge
to load this change. Pose timestamps, rejection checks, and handoff limits are
unchanged; old poses are not re-published as new observations.

At the user's request, both table calibration configs now add this translation
in `fr3_link0` to the previously active transform:

```text
delta: [-0.037, +0.082, +0.031] metres
new table translation: [0.9236664236633314, 0.8512346199359306, 0.5303024841291679]
```

Table rotation and both primary configs are unchanged. The exact previous table
files are preserved in `ros2_ws/src/foundationpose_robot_bridge/config/calibration_history/`
with names beginning `table_before_20260906_translation_trial_`.
The correction is applied once, not cumulatively at each launch. Historical
sample-fit metadata is marked `previous_validation_*`; the trial is not
independently validated.

Recorded mostly stationary data suggested median remaining position disagreement
of ~6.5 mm for the can and ~23 mm for the mug. Agreement is not robot-base accuracy
and these numbers are not guarantees for other positions/heights.

Stop physical execution and restart the bridge to load the trial; the camera
tracker processes can remain running. Restart robot perception clients afterward
so their sample windows do not mix old and new calibration coordinates. A
robot-side accepted-calibration guard must be updated only to the intended trial
record if it checks the table transform, not disabled.

The bridge already falls back per object when primary reports invalid, exceeds
the stability-score limit, or becomes stale. The backup must itself be fresh,
stable, and within the unchanged 30 mm / 20 degree handoff bounds. With an
explicit LOST and a ready backup this can occur on the next eligible observation;
silent camera failure still requires the configured timeout.

As of 2026-09-20, if that ordinary handoff is blocked and no pose has been
accepted for 1.0 s, the bridge can reacquire from fresh stationary observations:
five distinct measurements spanning at least 0.5 s, clustered within 10 mm and
10 degrees (full orientation for mug/can). This replaces the obsolete reference
after a tracking gap. Primary remains preferred, with table eligible to recover
when primary is unavailable. Both objects recover independently. If neither view
supplies qualifying observations, output remains invalid; old poses are not made
fresh. This policy requires a bridge restart; tracker workers can remain running.

The reported mug timeout was reproduced from recorded observations: primary was
occluded and table was blocked by roughly 35 mm / 26 degrees of difference from
the last accepted reference. Offline replay with the updated policy recovered
via table after 1.12 s. This verifies recovery logic, not physical calibration
accuracy or live ROS delivery. See
[the replay report](artifacts/mug_table_reacquisition_20260920/replay_report.json).

Test with robot execution stopped: ensure both overlays fit, then cover primary's
view of the can. Watch `/foundationpose/objects/meat_can_1/fusion_source` change to
`table`, check `valid`, and inspect the base-frame position for jumps. Repeat with
objects in different positions and at different heights before relying on it.

For proper calibration the two cameras do **not** need simultaneous ArUco
visibility. Calibrate each separately against the same robot base and TCP while
the marker remains rigidly attached to the gripper. Move/orient the arm to expose
the marker to the camera being calibrated. This avoids depending on overlap
between opposing camera views; neither camera nor the marker mounting may move
during its respective calibration session.
