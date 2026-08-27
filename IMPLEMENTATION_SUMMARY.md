# FoundationPose Live Update Summary

## Completed

- Updated the Docker environment for CUDA 12.8 and the RTX 5090.
- Upgraded to Python 3.10, PyTorch 2.7.1 CUDA 12.8, and pybind11 2.13.6.
- Fixed Ubuntu package, Conda ToS, CUDA architecture, and native-extension build errors.
- Added reliable RealSense selection by camera serial number.
- Replaced the hard-coded camera matrix with intrinsics from the active RealSense profile.
- Changed initialization to use one RealSense pipeline and one shared RGB-D frame.
- Added configuration-driven tracking for a YCB mug and bowl.
- Added one FoundationPose state per object while sharing the GPU models and rasterizer.
- Added separate interactive masks for each object.
- Kept `center_pose` only for visualization and exported the raw `T_camera_object` pose.
- Added JSONL pose output with timestamps, object identity, camera frame, status, position, and quaternion.
- Added `TRACKING` and `LOST` records; lost poses are stored as `null`.
- Added local UDP-to-ROS 2 transport with stale, timestamp, frame, category,
  quaternion, workspace, and jump validation.
- Added multi-object camera-frame and `fr3_link0` pose topics, object TF frames,
  durable validity topics, and three-frame confirmation before robot use.
- Completed and validated eye-on-base calibration using a filtered ArUco pose.
- Added robot-side object registry and optional MoveIt collision-mesh messages.
- Moved the mug and bowl meshes into `FoundationPose/models/ycb/` and updated their configuration.
- Added a neutral-color fallback when model texture images are missing.
- Fixed CUDA float/double crop-transform errors and deprecated PyTorch tensor behavior.
- Updated launch scripts and usage documentation.

## Pose Output

Pose records are written to:

```text
FoundationPose/output/poses.jsonl
```

Each valid record represents:

```text
T_camera_object
```

The quaternion order is:

```text
[x, y, z, w]
```

## Run

Inside the container:

```bash
cd /home/yuanlf/dev/foundation-pose-live
bash run_live.sh --camera_serial 024122061301 --pose_stdout
```

## Still Required for Franka Motion

- Validate the live mug and bowl positions in RViz at known physical locations.
- Tune workspace and jump limits for the real table layout.
- Define grasp/tool offsets and approach/retreat poses for each object.
- Connect the validated pose topics to a MoveIt planning/execution application.
- Keep motion disabled whenever the corresponding `/valid` topic is false.
