# FoundationPose Live: RealSense to Franka FR3

This repository runs live 6-DoF object pose estimation from an Intel
RealSense RGB-D camera and sends calibrated poses to a Franka FR3 computer
over ROS 2.

The current configuration tracks two YCB objects from one camera stream:

- `mug_1`, using `FoundationPose/models/ycb/mug/mug.obj`
- `meat_can_1`, using `FoundationPose/models/ycb/meat_can/meat_can.obj`

The meat can is YCB `010_potted_meat_can`. See
[robot-PC migration instructions](MUG_MEAT_CAN_SETUP.md). Bowl assets are retained
for reference but are no longer selected by the tracking configs or bridge.

FoundationPose reports `T_camera_object`. The ROS 2 bridge applies the saved
eye-to-hand calibration and publishes `T_fr3_link0_object` for robot-side
consumers.

## System Overview

```text
RealSense 024122061301
        |
        v
FoundationPose in Docker
        |
        | UDP 127.0.0.1:5005
        v
ROS 2 pose relay and validation (vision computer)
        |
        | ROS 2 DDS, domain 42
        v
Franka robot computer
```

| Computer | Host | IP |
|---|---|---:|
| Vision | `solstice-sub` | `192.168.1.11` |
| Robot | `panda01` | `192.168.1.10` |

The calibrated output frame is `fr3_link0`. The accepted calibration is in
[`calibration_result.yml`](ros2_ws/src/foundationpose_robot_bridge/config/calibration_result.yml).

## Documentation

- [Start FoundationPose and receive poses on the robot](FOUNDATIONPOSE_ROBOT_TRANSFER.md)
- [Repeat the FR3–RealSense hand-eye calibration](HAND_EYE_CALIBRATION_TUTORIAL.md)
- [Implementation summary](IMPLEMENTATION_SUMMARY.md)

Use the robot-transfer guide for the complete terminal-by-terminal startup
sequence. The sections below are a quick reference.

## Requirements

### Vision computer

- Ubuntu 22.04
- NVIDIA GPU, driver, and NVIDIA Container Toolkit
- Docker
- Intel RealSense connected over USB 3
- ROS 2 Humble
- X11 display access for mask selection and visualization

### Robot computer

- ROS 2 Humble
- Working Franka ROS 2 workspace at `~/linfei_ws`
- Network access to the vision computer

Both computers must use `ROS_DOMAIN_ID=42` and `ROS_LOCALHOST_ONLY=0`.

## Build

### FoundationPose Docker image

On the vision computer:

```bash
cd ~/dev/foundation-pose-live/docker
docker build --network host -t foundationpose .
```

Download the FoundationPose pretrained weights and place them under:

```text
FoundationPose/weights/
```

Build the C++ extension inside the container once:

```bash
cd ~/dev/foundation-pose-live/docker
bash run_container.sh
```

Then, inside the container:

```bash
cd /home/yuanlf/dev/foundation-pose-live
bash build.bash
```

### ROS 2 bridge

On the vision computer:

```bash
cd ~/dev/foundation-pose-live
source /opt/ros/humble/setup.bash
colcon build --base-paths ros2_ws/src
source ros2_ws/install/setup.bash
```

## Quick Start

### Dual-camera tracking (recommended for robot occlusion)

The dual-camera configuration uses RealSense `024122061301` as `primary` and
`810512060304` as `table`. Each camera is transformed with its own calibration.
Both streams use 640x480 at 15 FPS. This profile was verified for continuous
dual-camera capture after both calibrated cameras negotiated USB 3.2.
Stable, agreeing poses are stability-weighted; a stale or unstable camera is
excluded; when stable estimates disagree, the lower-jitter camera wins. The
robot-facing `/pose_base` and `/valid` topics do not change.

On the vision computer, start the dual bridge:

```bash
cd ~/dev/foundation-pose-live
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash

export ROS_DOMAIN_ID=42
export ROS_IP=192.168.1.11
export ROS_LOCALHOST_ONLY=0
export FOUNDATIONPOSE_REPO=$PWD

ros2 launch foundationpose_robot_bridge dual_camera_robot_bridge.launch.py \
  enable_collision_scene:=false
```

Then start the existing Docker container. Inside it, omit `--camera_serial` so
both configured cameras are opened:

```bash
cd /home/yuanlf/dev/foundation-pose-live
bash run_live.sh \
  --config FoundationPose/config/dual_camera_mug_meat_can.yml \
  --enable_udp
```

You will select four initial masks: mug and meat can in the `primary` view, then
mug and meat can in the `table` view. Keep the objects still until all four masks
are registered. Monitor the current decision with:

```bash
ros2 topic echo /foundationpose/objects/mug_1/fusion_source
ros2 topic echo /foundationpose/objects/mug_1/valid
```

The source value is `primary`, `table`, or `fused:primary+table`. Fusion tuning
is in
[`dual_camera_bridge_params.yml`](ros2_ws/src/foundationpose_robot_bridge/config/dual_camera_bridge_params.yml).

### 1. Start the ROS 2 bridge on the vision computer

```bash
cd ~/dev/foundation-pose-live
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash

export ROS_DOMAIN_ID=42
export ROS_IP=192.168.1.11
export ROS_LOCALHOST_ONLY=0
export FOUNDATIONPOSE_REPO=$PWD

ros2 launch foundationpose_robot_bridge robot_bridge.launch.py \
  enable_collision_scene:=false
```

### 2. Start the FoundationPose container

In a second vision-computer terminal:

```bash
cd ~/dev/foundation-pose-live/docker
bash run_container.sh
```

Inside the container:

```bash
cd /home/yuanlf/dev/foundation-pose-live
bash run_live.sh \
  --camera_serial 024122061301 \
  --enable_udp
```

Select the initial polygon mask for each object when prompted. Keep both
objects still during mask selection and initial registration.

Do not run the ROS RealSense calibration launch at the same time;
FoundationPose requires exclusive access to the selected camera.

### 3. Read live poses on the robot computer

```bash
cd ~/linfei_ws
source /opt/ros/humble/setup.bash
source install/setup.bash

export ROS_DOMAIN_ID=42
export ROS_IP=192.168.1.10
export ROS_LOCALHOST_ONLY=0

ros2 topic list | grep foundationpose
```

Read the validity flag before using a pose:

```bash
ros2 topic echo /foundationpose/objects/mug_1/valid
ros2 topic echo /foundationpose/objects/mug_1/pose_base
```

For the meat can, replace `mug_1` with `meat_can_1`.

## Robot-Facing ROS 2 Interface

| Object | Validity topic | Calibrated pose topic | TF child frame |
|---|---|---|---|
| Mug | `/foundationpose/objects/mug_1/valid` | `/foundationpose/objects/mug_1/pose_base` | `tracked_mug_1` |
| Meat can | `/foundationpose/objects/meat_can_1/valid` | `/foundationpose/objects/meat_can_1/pose_base` | `tracked_meat_can_1` |

`pose_base` uses `geometry_msgs/msg/PoseStamped` in frame `fr3_link0`.
Quaternion order is `x, y, z, w`. A robot program must consume a pose only
while the corresponding `valid` topic is `true`.

The validity gate rejects stale, out-of-order, non-finite, out-of-workspace,
or discontinuous poses. It also requires several consecutive valid updates
before publishing. This reduces obvious tracking failures but does not prove
that every estimated pose is geometrically accurate.

## Configuration

- Tracking objects, camera serial, mesh paths, and UDP settings:
  [`ycb_mug_meat_can.yml`](FoundationPose/config/ycb_mug_meat_can.yml)
- Robot object registry and collision mesh mapping:
  [`robot_objects.yml`](ros2_ws/src/foundationpose_robot_bridge/config/robot_objects.yml)
- Pose validation thresholds:
  [`bridge_params.yml`](ros2_ws/src/foundationpose_robot_bridge/config/bridge_params.yml)
- Saved camera calibration:
  [`calibration_result.yml`](ros2_ws/src/foundationpose_robot_bridge/config/calibration_result.yml)

FoundationPose also appends historical JSONL records to
`FoundationPose/output/poses.jsonl`. That file is for logging and debugging;
the robot receives live poses through ROS 2 and does not read the JSONL file.

## Stop

Stop FoundationPose with `Q`, `Esc`, or `Enter` in its tracking window. Stop
the ROS 2 launch processes with `Ctrl+C`.

## Safety

This repository publishes perception results; it does not by itself authorize
or command robot motion. Robot-side software must check pose validity,
workspace limits, collision geometry, robot state, and motion-planning safety
before acting on a tracked pose.

## License

See [LICENSE](LICENSE).
