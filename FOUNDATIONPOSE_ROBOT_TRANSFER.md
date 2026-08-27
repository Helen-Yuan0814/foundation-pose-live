# Start FoundationPose and Send Live Poses to the Robot Computer

This is the complete command sequence for:

1. running FoundationPose on the vision computer;
2. exposing mug and bowl poses as ROS 2 topics;
3. receiving those poses on the Franka robot computer.

The robot computer does **not** read `FoundationPose/output/poses.jsonl`.
Live transfer uses ROS 2 DDS over the network.

## Computers and ROS Settings

| Computer | Host | IP | ROS domain |
|---|---|---:|---:|
| Vision computer | `solstice-sub` | `192.168.1.11` | `42` |
| Robot computer | `panda01` | `192.168.1.10` | `42` |

The published robot poses use frame:

```text
fr3_link0
```

## What Sends the Pose

These nodes run on the **vision computer**:

| Node | Purpose |
|---|---|
| `/foundationpose_pose_relay` | Receives FoundationPose UDP packets from Docker and publishes camera-frame ROS poses. |
| `/foundationpose_pose_receiver` | Applies the hand-eye calibration and publishes poses in `fr3_link0`. |
| `/foundationpose_static_calibration` | Publishes the accepted `fr3_link0 -> camera_color_optical_frame` calibration. |

They are started together by:

```bash
ros2 launch foundationpose_robot_bridge robot_bridge.launch.py
```

The data path is:

```text
FoundationPose in Docker
    |
    | UDP to 127.0.0.1:5005 on the vision computer
    v
/foundationpose_pose_relay
    |
    | pose in camera_color_optical_frame
    v
/foundationpose_pose_receiver
    |
    | calibrated pose in fr3_link0
    v
ROS 2 DDS network
    |
    v
Robot computer subscribers
```

## Before Starting

FoundationPose needs exclusive access to RealSense serial `024122061301`.

On the vision computer, stop these calibration programs with `Ctrl+C` if they
are still running:

```text
calibration_camera.launch.py
calibrate_fr3_realsense.launch.py
easy_handeye2 handeye_publisher
```

Do not start the ROS RealSense calibration camera while FoundationPose is
using the camera.

## Step 1: Start the Franka Robot Computer

On `panda01`, open **Robot terminal 1**:

```bash
cd ~/linfei_ws
source /opt/ros/humble/setup.bash
source install/setup.bash

export ROS_DOMAIN_ID=42
export ROS_IP=192.168.1.10
export ROS_LOCALHOST_ONLY=0

ros2 launch franka_bringup example.launch.py \
  controller_name:=gravity_compensation_example_controller
```

Keep this terminal running if you need live Franka state or plan to use the
pose in a robot application. Pose-network testing alone does not command or
move the robot.

## Step 2: Start the Pose Bridge on the Vision Computer

On `solstice-sub`, open **Vision terminal 1**:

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

Keep this terminal running. It should print messages similar to:

```text
Relaying local FoundationPose UDP 127.0.0.1:5005 onto ROS 2
Publishing calibrated fr3_link0 -> camera_color_optical_frame
Validating ROS 2 FoundationPose topics in target frame fr3_link0
```

Check the nodes on the vision computer:

```bash
ros2 node list | grep foundationpose
```

Expected nodes:

```text
/foundationpose_pose_relay
/foundationpose_pose_receiver
/foundationpose_static_calibration
```

## Step 3: Start the FoundationPose Docker Container

On the vision computer, open **Vision terminal 2**:

```bash
cd ~/dev/foundation-pose-live/docker
bash run_container.sh
```

This opens a shell inside the `foundationpose` container. It uses Docker host
networking, so UDP `127.0.0.1:5005` reaches the pose relay running on the
vision computer.

## Step 4: Start FoundationPose Inside the Container

Inside the container created in Step 3:

```bash
cd /home/yuanlf/dev/foundation-pose-live

bash run_live.sh \
  --camera_serial 024122061301 \
  --enable_udp
```

Select the initial mug and bowl masks when requested. After registration,
FoundationPose starts sending both object poses continuously.

Configured object IDs:

```text
mug_1
bowl_1
```

## Step 5: Verify Publishing on the Vision Computer

On the vision computer, open **Vision terminal 3**:

```bash
cd ~/dev/foundation-pose-live
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash

export ROS_DOMAIN_ID=42
export ROS_IP=192.168.1.11
export ROS_LOCALHOST_ONLY=0
```

List the live topics:

```bash
ros2 topic list | grep foundationpose
```

Check the publication rates:

```bash
ros2 topic hz /foundationpose/objects/mug_1/pose_base
ros2 topic hz /foundationpose/objects/bowl_1/pose_base
```

## Step 6: Receive the Pose on the Robot Computer

On `panda01`, open **Robot terminal 2**:

```bash
cd ~/linfei_ws
source /opt/ros/humble/setup.bash
source install/setup.bash

export ROS_DOMAIN_ID=42
export ROS_IP=192.168.1.10
export ROS_LOCALHOST_ONLY=0
```

Confirm that the robot computer discovers the topics:

```bash
ros2 topic list | grep foundationpose
```

### Mug

Check whether the pose is currently safe to consume:

```bash
ros2 topic echo /foundationpose/objects/mug_1/valid
```

In another robot terminal, display the live mug pose:

```bash
ros2 topic echo /foundationpose/objects/mug_1/pose_base
```

Measure its incoming rate:

```bash
ros2 topic hz /foundationpose/objects/mug_1/pose_base
```

### Bowl

Check validity:

```bash
ros2 topic echo /foundationpose/objects/bowl_1/valid
```

Display the live bowl pose:

```bash
ros2 topic echo /foundationpose/objects/bowl_1/pose_base
```

Measure its incoming rate:

```bash
ros2 topic hz /foundationpose/objects/bowl_1/pose_base
```

## ROS Topic Paths Used by a Robot Program

These are ROS topic paths, not filesystem paths.

| Object | Validity topic | Base-frame pose topic |
|---|---|---|
| Mug | `/foundationpose/objects/mug_1/valid` | `/foundationpose/objects/mug_1/pose_base` |
| Bowl | `/foundationpose/objects/bowl_1/valid` | `/foundationpose/objects/bowl_1/pose_base` |

Message types:

```text
/valid      std_msgs/msg/Bool
/pose_base  geometry_msgs/msg/PoseStamped
```

Every `/pose_base` message contains:

```text
header.frame_id: fr3_link0
pose.position: x, y, z in meters
pose.orientation: quaternion x, y, z, w
```

Corresponding TF frames:

```text
tracked_mug_1
tracked_bowl_1
```

Read them on the robot computer with:

```bash
ros2 run tf2_ros tf2_echo fr3_link0 tracked_mug_1
ros2 run tf2_ros tf2_echo fr3_link0 tracked_bowl_1
```

## Does the Robot Computer Need a Special Receiver Node?

No special receiver is required just to receive the data. ROS 2 DDS delivers
the topics from the vision computer to every computer on ROS domain `42`.

For manual inspection, this command starts a ROS subscriber:

```bash
ros2 topic echo /foundationpose/objects/mug_1/pose_base
```

For robot control, the robot application must create two subscriptions:

```python
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Bool

self.create_subscription(
    Bool,
    "/foundationpose/objects/mug_1/valid",
    self.valid_callback,
    10,
)

self.create_subscription(
    PoseStamped,
    "/foundationpose/objects/mug_1/pose_base",
    self.pose_callback,
    10,
)
```

Use the same pattern for `bowl_1`.

The robot application must not use a pose unless:

```text
valid.data == true
pose.header.frame_id == "fr3_link0"
the pose timestamp is recent
```

This repository publishes the validated pose but intentionally does not
command robot motion. The motion node belongs in the robot computer workspace,
for example:

```text
~/linfei_ws/src/<your_robot_application>/
```

## Internal Diagnostic Topics

Normally, the robot application should use `/pose_base`. These camera-frame
topics are for debugging:

```text
/foundationpose/objects/mug_1/pose_camera
/foundationpose/objects/bowl_1/pose_camera
/foundationpose/objects/mug_1/valid_vision
/foundationpose/objects/bowl_1/valid_vision
```

## If the Robot Computer Cannot See the Topics

On both computers:

```bash
echo $ROS_DOMAIN_ID
echo $ROS_LOCALHOST_ONLY
```

Expected:

```text
ROS_DOMAIN_ID=42
ROS_LOCALHOST_ONLY=0
```

Check network connectivity:

```bash
# On the robot computer
ping 192.168.1.11

# On the vision computer
ping 192.168.1.10
```

Check that the vision computer is producing the pose:

```bash
ros2 topic hz /foundationpose/objects/mug_1/pose_base
```

If it works on the vision computer but not the robot computer, check the
firewall, multicast/DDS configuration, and that both computers use compatible
ROS 2 RMW implementations.

## Normal Shutdown

1. Stop `run_live.sh` inside Docker with `Q`, `Esc`, or `Ctrl+C`.
2. Exit the Docker container.
3. Stop `robot_bridge.launch.py` on the vision computer with `Ctrl+C`.
4. Stop the Franka bringup on the robot computer when finished.

When FoundationPose stops or loses an object, the bridge publishes `false` on
the corresponding `/valid` topic. A robot program must treat that as an
immediate prohibition on using the pose.
