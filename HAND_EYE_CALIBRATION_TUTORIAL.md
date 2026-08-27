# FR3–RealSense Hand-Eye Calibration Tutorial

This tutorial computes the fixed eye-on-base transform:

```text
T_fr3_link0_camera_color_optical_frame
```

The camera is stationary beside the robot, and ArUco marker `0` is rigidly attached to the original Franka hand.

## Configuration

| Setting | Value |
|---|---|
| Robot computer | `amp@panda01` (`192.168.1.10`) |
| Vision computer | `yuanlf@solstice-sub` (`192.168.1.11`) |
| Robot FCI address | `172.16.0.2` |
| ROS domain | `42` |
| Robot base frame | `fr3_link0` |
| Robot marker mount frame | `fr3_hand_tcp` |
| Camera frame | `camera_color_optical_frame` |
| Physical ArUco frame | `marker_0` |
| Filtered calibration frame | `marker_0_filtered` |
| ArUco dictionary | `DICT_4X4_50` |
| Marker black-square size | `0.04 m` |
| RealSense serial | `024122061301` |

## Before Starting

- Activate FCI in Franka Desk.
- Release the robot brakes.
- Keep the emergency stop accessible and the workspace clear.
- Confirm that the two computers can ping each other.
- Do not run FoundationPose during calibration because it competes for the RealSense camera.
- Use a separate terminal for every command marked as a separate terminal below.

## 1. Robot Computer: Start the Robot

On `panda01`, open **Robot terminal 1**:

```bash
cd ~/linfei_ws
source /opt/ros/humble/setup.bash
source install/setup.bash

export ROS_DOMAIN_ID=42
export ROS_IP=192.168.1.10

ros2 launch franka_bringup example.launch.py \
  controller_name:=gravity_compensation_example_controller
```

Keep this terminal running. Successful startup includes messages similar to:

```text
Successful initialization of hardware 'FrankaHardwareInterface'
Successful 'activate' of hardware 'FrankaHardwareInterface'
Configured and activated gravity_compensation_example_controller
```

## 2. Robot Computer: Verify Robot TF

On `panda01`, open **Robot terminal 2**:

```bash
cd ~/linfei_ws
source /opt/ros/humble/setup.bash
source install/setup.bash

export ROS_DOMAIN_ID=42
export ROS_IP=192.168.1.10

ros2 run tf2_ros tf2_echo fr3_link0 fr3_hand_tcp
```

The command must continuously print translation and rotation. A single startup warning before the first transform is normal. Stop the check with `Ctrl+C`, but keep Robot terminal 1 running.

## 3. Vision Computer: Start RealSense and ArUco Tracking

On `solstice-sub`, open **Vision terminal 1**:

```bash
cd ~/dev/foundation-pose-live
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash

export ROS_DOMAIN_ID=42
export ROS_IP=192.168.1.11

ros2 launch foundationpose_robot_bridge calibration_camera.launch.py
```

Keep this terminal running. Place the gripper so marker `0` is completely visible and well lit.

## 4. Vision Computer: Verify Both Required Transforms

On `solstice-sub`, open **Vision terminal 2**:

```bash
cd ~/dev/foundation-pose-live
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash

export ROS_DOMAIN_ID=42
export ROS_IP=192.168.1.11
```

First verify that robot TF crosses the network from `panda01`:

```bash
ros2 run tf2_ros tf2_echo fr3_link0 fr3_hand_tcp
```

After transforms appear, stop it with `Ctrl+C`. Then verify marker tracking:

```bash
ros2 run tf2_ros tf2_echo camera_color_optical_frame marker_0_filtered
```

Do not start calibration unless both commands work on the vision computer. The marker transform should remain reasonably stable while the robot is stationary.

## 5. Vision Computer: Discover the Calibration GUI

This one-time command refreshes the RQt plugin cache:

```bash
cd ~/dev/foundation-pose-live
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash

rqt --force-discover
```

Wait for RQt to open, then close it. This prevents the `found no plugin matching easy_handeye2...` error.

## 6. Vision Computer: Start Hand-Eye Calibration

On `solstice-sub`, open **Vision terminal 3**:

```bash
cd ~/dev/foundation-pose-live
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash

export ROS_DOMAIN_ID=42
export ROS_IP=192.168.1.11

ros2 launch foundationpose_robot_bridge \
  calibrate_fr3_realsense.launch.py marker_id:=0
```

The calibration window should open. The launch terminal should confirm both transforms:

```text
Robot transform: fr3_link0 -> fr3_hand_tcp
Tracking transform: camera_color_optical_frame -> marker_0_filtered
```

The camera launch selects the ArUco PnP solution by reprojection error and
averages 15 stable detections into `marker_0_filtered`. The calibration launch
also publishes a temporary dummy `fr3_link0 -> camera_color_optical_frame`
transform. This is expected during calibration; it is not the final result.

## 7. Collect Calibration Samples

For each sample:

1. Move the robot slowly to a new pose using gravity compensation.
2. Keep marker `0` completely visible in the camera.
3. Stop the robot and wait until `marker_0_filtered` is available and stable.
4. Click **Take Sample**.
5. Confirm that the sample count increases.

Collect approximately 10–20 samples. Prioritize varied gripper rotations around multiple axes, in both directions. Use translations as needed to keep the marker visible, but do not collect many nearly identical poses.

Recommended conditions:

- Marker distance from camera: approximately `0.4–1.0 m`.
- Avoid extreme viewing angles where the marker appears very thin.
- Avoid motion blur, reflections, shadows, and partial marker visibility.
- Never move the robot while clicking **Take Sample**.
- Remove obviously unstable or incorrect samples.

After three samples, the GUI starts computing a result automatically. Continue collecting varied samples until the result changes only slightly when additional samples are added.

## 8. Save the Result

Record the displayed translation and quaternion before saving. Quaternion order is:

```text
[x, y, z, w]
```

Click **Save**. The result is written on the vision computer to:

```text
~/.ros2/easy_handeye2/calibrations/fr3_realsense_calib.calib
```

Inspect it with:

```bash
cat ~/.ros2/easy_handeye2/calibrations/fr3_realsense_calib.calib
```

Do not use the calibration for robot motion until its direction, units, and accuracy have been verified.

## 9. Put the Accepted Transform Into the Bridge

After verifying the result, copy its translation and quaternion into:

```text
ros2_ws/src/foundationpose_robot_bridge/config/calibration_result.yml
```

Use this structure:

```yaml
calibrated: true
parent_frame: fr3_link0
child_frame: camera_color_optical_frame
translation: [x, y, z]
quaternion_xyzw: [qx, qy, qz, qw]

method: easy_handeye2_eye_on_base
marker_dictionary: DICT_4X4_50
marker_id: 0
marker_size_m: 0.04
tracking_marker_frame: marker_0_filtered
robot_effector_frame: fr3_hand_tcp
```

Rebuild and source the vision workspace after changing the configuration:

```bash
cd ~/dev/foundation-pose-live/ros2_ws
source /opt/ros/humble/setup.bash

colcon build --packages-select foundationpose_robot_bridge --symlink-install
source install/setup.bash
```

## 10. Verify the Saved Calibration

Stop the calibration launch so its dummy transform is removed. Keep the Franka robot TF running, then start the bridge calibration publisher:

```bash
cd ~/dev/foundation-pose-live
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash

export ROS_DOMAIN_ID=42
export ROS_IP=192.168.1.11

ros2 launch foundationpose_robot_bridge robot_bridge.launch.py
```

In another vision terminal, verify the accepted transform:

```bash
source /opt/ros/humble/setup.bash
source ~/dev/foundation-pose-live/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=42

ros2 run tf2_ros tf2_echo fr3_link0 camera_color_optical_frame
```

The output should match the accepted calibration. Final validation should compare the robot-predicted marker pose with the observed ArUco marker pose at several robot configurations before the transform is used for object manipulation.

## Shutdown Order

1. Stop the calibration or bridge launch on the vision computer with `Ctrl+C`.
2. Stop the camera/ArUco launch with `Ctrl+C`.
3. Stop the Franka launch on the robot computer with `Ctrl+C`.
4. Lock the robot brakes or deactivate FCI in Franka Desk when finished.
