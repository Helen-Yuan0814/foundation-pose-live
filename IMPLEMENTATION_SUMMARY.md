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

## Still Required for Franka

- Hand-eye calibration to obtain `T_fr3_link0_camera`.
- Transformation from camera-frame poses to `fr3_link0`.
- Live ROS 2 communication between the vision and robot computers.
- Stronger tracking-confidence, stale-pose, and workspace-safety checks.
- Robot-side collision-object and motion-planning integration.
