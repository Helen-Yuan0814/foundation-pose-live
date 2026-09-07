# Dual-camera tracking recovery (2026-09-06)

Update: `run_dual_live_adaptive.sh` now delegates to independent camera workers
in `run_dual_live_parallel.sh`. The earlier sequential full-rate loop measured
4.55 Hz, insufficient for three samples within the robot's 0.30 s window. The
new launch path requires live throughput verification after restart. It keeps
two refinement iterations and all validity and camera-switch gates unchanged.
Output files are now `poses_primary.jsonl` and `poses_table.jsonl`. Each worker
has one camera; press **1** in that worker's window to reselect its masks.

The tracking/receiver changes do not modify either camera calibration. The
primary result remains `fr3_primary_recalib_20260906.calib`.

## What changed

- Both views are processed every cycle by `run_dual_live_adaptive.sh`, with two
  refinement iterations (previously one iteration and table every fourth cycle).
- Each image is captured immediately before its camera's inference, reducing
  the age of the second view. Camera FPS is not the output pose rate.
- Tracking checks rendered model depth against measured depth. Large occlusion,
  insufficient valid depth, or model/depth mismatch produces LOST rather than
  treating a numerically plausible pose as evidence of successful tracking.
- Failed refinement restores the last accepted internal seed and validator state.
  A bounded stronger local retry is attempted for non-occlusion failures. Local
  recovery requires three supported frames before publishing TRACKING again.
- Press the numbered camera key printed in the terminal (1=primary, 2=table in
  the combined process) to reselect that camera's masks. This is needed if the
  object has moved outside local tracking's recovery range. All sources in that
  process are invalidated while mask selection blocks processing.
- Bowl yaw symmetry is respected by the source validator; large tilt is still
  rejected. This is the same axial-Z convention as the receiver.
- Receiver jitter scoring uses short-horizon motion prediction residuals instead
  of raw displacement. Camera handoff compares against a short-horizon moving
  reference when available; the 3 cm / 20 degree bounds are unchanged.
- Only actual camera measurements are published; predictions are never published
  or used to fabricate fresh samples. A stale backup cannot keep validity true
  after the primary reports LOST.

Depth support is not an object-identity check. Similar surfaces can pass, and
reflective objects with missing depth can be rejected. This is bounded local
recovery plus explicit mask reinitialization, not global object redetection.

## Restart

First stop physical execution, then stop the existing tracker and bridge with
Ctrl-C in their terminals. Do not run multiple trackers against the same camera
or multiple bridges publishing the same object frames.

Inside the FoundationPose container:

```bash
cd /home/yuanlf/dev/foundation-pose-live
bash run_dual_live_adaptive.sh
```

On the camera PC, outside the container:

```bash
cd ~/dev/foundation-pose-live
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=0
ros2 launch foundationpose_robot_bridge dual_camera_robot_bridge.launch.py enable_collision_scene:=false
```

Keep objects stationary until all masks are selected and fresh tracking starts.
Stop the calibration session/dummy TF publisher before launching the bridge.

## Remaining alignment issue and validation

The stationary paired estimates observed during diagnosis differed by about
90 mm (mug) and 86 mm (bowl), beyond the 30 mm handoff bound. Updating primary
calibration alone has not established cross-camera agreement. Do not loosen
the guard or average these disagreeing poses. Verify both calibrations against
independent measurements before relying on camera handoffs.

Without executing a robot task, check the overlays while slowly moving an object
by hand in a safe area, then partially occlude one view. Confirm depth failures
produce LOST and supported local recovery resumes. Check actual fresh pose rate
on the robot PC as well; extra refinement trades throughput for tracking quality.
The current changes have synthetic CPU and GPU checks, not an end-to-end physical
grasp or occlusion validation.

Regression tests on the camera PC:

```bash
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash
PYTHONPATH=FoundationPose:ros2_ws/src/foundationpose_robot_bridge:$PYTHONPATH python3 -m pytest -q FoundationPose/test_pose_source_scheduling.py FoundationPose/test_tracking_quality.py ros2_ws/src/foundationpose_robot_bridge/test
```
