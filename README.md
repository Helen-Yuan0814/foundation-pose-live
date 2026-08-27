# FoundationPose Live: RealSense to Franka FR3

This repository runs live 6-DoF object pose estimation from an Intel
RealSense RGB-D camera and sends calibrated poses to a Franka FR3 computer
over ROS 2.

The current configuration tracks two YCB objects from one camera stream:

- `mug_1`, using `FoundationPose/models/ycb/mug/mug.obj`
- `bowl_1`, using `FoundationPose/models/ycb/bowl/bowl.obj`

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

For the bowl, replace `mug_1` with `bowl_1`.

## Robot-Facing ROS 2 Interface

| Object | Validity topic | Calibrated pose topic | TF child frame |
|---|---|---|---|
| Mug | `/foundationpose/objects/mug_1/valid` | `/foundationpose/objects/mug_1/pose_base` | `tracked_mug_1` |
| Bowl | `/foundationpose/objects/bowl_1/valid` | `/foundationpose/objects/bowl_1/pose_base` | `tracked_bowl_1` |

`pose_base` uses `geometry_msgs/msg/PoseStamped` in frame `fr3_link0`.
Quaternion order is `x, y, z, w`. A robot program must consume a pose only
while the corresponding `valid` topic is `true`.

The validity gate rejects stale, out-of-order, non-finite, out-of-workspace,
or discontinuous poses. It also requires several consecutive valid updates
before publishing. This reduces obvious tracking failures but does not prove
that every estimated pose is geometrically accurate.

## Configuration

- Tracking objects, camera serial, mesh paths, and UDP settings:
  [`ycb_mug_bowl.yml`](FoundationPose/config/ycb_mug_bowl.yml)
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
