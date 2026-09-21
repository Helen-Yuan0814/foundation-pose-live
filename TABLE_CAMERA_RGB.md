# Table camera RGB while tracking

The original table camera (`810512060304`) supplies both FoundationPose tracking
and continuous clean RGB. One SDK reader owns the camera; image streaming keeps
running during slow inference and table mask selection. No image request is
needed. The experiment should save a received frame before writing and a fresh
frame after writing, using the image timestamps.

Start tracking inside the existing FoundationPose Docker container:

```bash
cd /home/yuanlf/dev/foundation-pose-live
bash run_dual_live_parallel.sh FoundationPose/config/dual_camera_clarus_marker.yml
```

The marker configs now track two identical uncapped Clarus pens, named
`clarus_marker_1` and `clarus_marker_2`. Both use the existing 127 mm mesh.
Mask selection order is primary `_1`, primary `_2`, table `_1`, table `_2`.
Select one physical pen for each ID and use the same assignment in both cameras
and after reselection. Identical meshes do not provide automatic identity
recognition if pens cross or tracking is lost. Keep both pens visible and still
while selecting the four masks.

Once both primary trackers are fresh, the table worker opens its camera and
starts RGB before asking for its masks. The table image stream continues during
table mask selection. Adding the second pen requires restarting tracking and
the bridge; this configuration update did not restart either process or change
camera calibration. Robot applications must also subscribe/configure
`clarus_marker_2` to use its pose; robot-side experiment settings are separate.

Start the marker pose bridge and RGB publisher together on the host in another terminal:

```bash
cd /home/yuanlf/dev/foundation-pose-live
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=0
export FOUNDATIONPOSE_REPO="$PWD"
ros2 launch foundationpose_robot_bridge clarus_marker_rgb.launch.py
```

The robot computer should use the same ROS domain and reliable, volatile QoS with depth 1
(best-effort subscribers are compatible but may lose large image frames):

| Topic | Standard ROS type | Content |
| --- | --- | --- |
| `/table_camera/color/image_raw` | `sensor_msgs/msg/Image` | 1280×720 `rgb8`, no tracking overlays |
| `/table_camera/color/image_raw/compressed` | `sensor_msgs/msg/CompressedImage` | Lossless PNG, encoded when subscribed |
| `/table_camera/color/camera_info` | `sensor_msgs/msg/CameraInfo` | Matching resolution and camera intrinsics |

Images are published at up to 10 Hz by default. Change this with
`ros2 run foundationpose_robot_bridge table_rgb_publisher --ros-args -p publish_rate:=15.0`.
The frame is `camera_810512060304_color_optical_frame`; timestamps are host
acquisition times. The combined launch loads the current camera calibrations and marker registry.
`--enable_udp` sends tracking observations to the local ROS pose relay as well
as retaining the JSONL output. Each pen has independent robot-base output:

| Pen | Base pose | Validity |
| --- | --- | --- |
| `clarus_marker_1` | `/foundationpose/objects/clarus_marker_1/pose_base` | `/foundationpose/objects/clarus_marker_1/valid` |
| `clarus_marker_2` | `/foundationpose/objects/clarus_marker_2/pose_base` | `/foundationpose/objects/clarus_marker_2/valid` |

Use each pen's corresponding `valid` topic before consuming its pose. Raw
camera poses are under
`/foundationpose/sources/{primary,table}/objects/{clarus_marker_1,clarus_marker_2}/pose_camera`.
Source selection is per pen: one may use primary while the other uses table.
For RGB alone, use `ros2 launch foundationpose_robot_bridge table_rgb.launch.py`.
Stop old tracker/bridge/image publisher instances before starting replacements;
do not run the RGB-only launch alongside the combined launch.
Run only one combined bridge: duplicate copies publish conflicting validity
states and duplicate poses. The relay now refreshes vision validity with each
new accepted pose so the receiver can recover from an earlier invalid state.

The marker configs and ROS registry use `rotation_symmetry: axial_z`: a spin
around the marker's longitudinal axis (local +Z toward the nib) does not count
as a rotation jump or ROS instability. The ROS base pose keeps a continuous
roll representative; its X/Y axes no longer measure the logo's orientation.
Raw camera poses can still show roll changes. Position, directed-axis tilt,
depth support, freshness, and camera handoff checks still apply. Restart both
tracking and the ROS bridge after changing this setting; tracking will ask for
both pens' masks in each camera again.

The combined marker launch loads `clarus_marker_bridge_params.yml` after the
shared bridge settings. Its camera handoff limit is 0.06 m and 20 degrees of
directed-axis difference, as requested on 2026-09-19. A switch can therefore
change the reported position by up to 6 cm; this is not a calibration accuracy
claim. Primary remains preferred, and the table must still be fresh, stable,
and supported by measured depth. If neither source qualifies, validity becomes
false instead of replaying an old pose. Other object launches retain 0.03 m.
Handoff accepts agreement with the latest measured output first; a short motion
prediction can also establish agreement when the object has moved. Prediction
does not veto an already in-bound measured handoff and is never published.

The marker launch accepts base-frame pen centers down to **Z = -0.07 m** via
its `workspace_min: [-1.0, -1.0, -0.07]` override. The previous -0.05 m lower
bound rejected otherwise stable pen estimates near -0.055 m after the manual
calibration corrections. This changes only the perception workspace filter;
it does not move poses, recalibrate cameras, or change the robot's collision
and motion limits. X/Y and upper-Z bounds remain as configured in the shared
bridge settings. Restart the bridge to load this override; tracking can stay
running. Observations below -0.07 m are still rejected.

Marker configs use `depth_check_max_width: 1280` to retain the native aligned
depth during visibility validation (capped at the camera resolution). At the
observed ~1.2 m range the barrel spans about 13 image pixels, but only about 3
pixels in the previous 320-wide check. This avoids throwing away useful depth
samples on the thin pen; it does not restore missing depth or see through the
gripper. Depth support and occlusion thresholds are unchanged. Restart the
Docker tracker command to load this setting, then reselect all four masks. Runtime
throughput and tracking through a physical lift still need live verification.

Both marker configs enable `recovery.auto_reselect_on_loss: true`. A recovery
dialog opens after **2 seconds of continuous loss in that camera** (at least five
failed frames), subject to the cooldown below. **The other camera tracking the
pen does not suppress the prompt.** Brief occlusion or successful local recovery
resets that camera's loss timer. In the normal parallel launcher, a shared lock
permits one automatic dialog at a time, and the other worker keeps running.
This prompts for manual reselection; it does not automatically detect the object.

After an automatic dialog closes, both workers observe a **30-second prompt cooldown**. The
worker that prompted also requires **5 seconds of continuous TRACKING** before
another automatic prompt is armed. A few good frames between failures cannot
create a repeated prompt cycle. These durations are `recovery.lost_seconds`,
`recovery.rearm_seconds`, and `recovery.cooldown_seconds` in the marker config.
The delay applies only to the dialog: unsupported poses are invalidated
immediately. Restart the tracking launcher to load these changes; the ROS bridge
does not need to restart.

For a visibly wrong estimate, use the **Reselect clarus_marker_1**,
**Reselect clarus_marker_2**, or **Reselect all** buttons below the affected
camera's preview. These work even when its status says `TRACKING`. In the normal
parallel launcher, **A** selects `_1`, **S** selects `_2`, and **R** selects both
in the focused worker window; the existing **1** shortcut also selects both.
Manual requests bypass loss timers and automatic prompt cooldowns. If the
other worker already has a dialog open, the request stays queued and opens
after that dialog closes; the preview displays the pending request. Repeated
clicks before it opens are coalesced. Buttons are specific to their camera,
including when using a combined process. A/S/R shortcuts are enabled only in
single-camera workers to avoid ambiguous keyboard focus across views.
Restart tracking once to load these controls; the bridge can stay running.

Bring the pen back into that camera's view and keep it still. The dialog uses a
frozen frame: press **F** for a fresh aligned RGB/depth image if the pen moved or
was outside the image when the dialog opened. F also clears old polygon points.
Click a tight polygon around the visible pen, excluding the gripper, and press
**Enter**. **R** resets points on the same image. **Esc** or closing a recovery
dialog dismisses it without stopping the worker; local tracking attempts resume.
It will not reopen until the sustained recovery, cooldown, and sustained loss
conditions above are met. Press **1** in the affected worker's window to reopen
manually at any time.
Cancelling initial startup mask selection still cancels startup.

An automatic recovery dialog requests only the lost pen(s). A per-pen button or
A/S shortcut requests only that pen; **Reselect all**, **R**, and **1** request
both masks in that worker. Match the object ID shown in each dialog and retain
the same physical pen assignment across cameras.
While selecting, this worker publishes no valid pose for either pen because its
inference is paused; the other camera worker continues. After registration,
three valid fresh frames are required before pose output resumes. Registration
frames are never published as fresh tracking. If using the combined `run_live.sh`
process instead of independent workers, mask selection pauses and invalidates
both views in that process; its manual keys are `1=primary`, `2=table`.

Outside this explicit reselection, local tracking still refines from the last
accepted pose and has no global automatic re-detection. Brightness or confidence
settings cannot recover an object hidden from both cameras or outside both views.

The robot needs only standard `sensor_msgs`, not a custom image service. For a
Python subscriber:

```python
from sensor_msgs.msg import Image
from rclpy.qos import QoSProfile
subscription = node.create_subscription(
    Image, '/table_camera/color/image_raw', on_image, QoSProfile(depth=1))
```

Save images as PNG at the experiment's before/after events. Move the tool out of
the paper view and wait for a frame timestamp newer than the completed motion.
This stream does not itself detect whether writing succeeded or save every
frame to disk. To record continuously, use `ros2 bag record
/table_camera/color/image_raw/compressed /table_camera/color/camera_info`.

The table entry in `FoundationPose/config/dual_camera_clarus_marker.yml` fixes
RGB exposure to 166, gain to 96, and white balance to 4600 K; auto exposure and
auto white balance are disabled. Exposure is the SDK color-sensor value, not
microseconds. Keep lighting and camera settings fixed for each before/after
pair. Restart tracking after editing these values. Fixed dimming is now specific
to the pen experiment's table camera. Mug/can tracking and can calibration use
automatic RGB exposure and white balance; startup explicitly restores both so
the pen's manual settings cannot carry over between experiments. Primary also
uses automatic RGB controls. The fixed values were used in the historical
2026-09-19 can alignment session; the can capture config now uses automatic mode.

The localhost bridge (`127.0.0.1:8765`) needs Docker's existing host network.
It does not open another RealSense pipeline. If the camera stops, stale frames
are not repeatedly published, and the ROS publisher reconnects automatically.
Do not run a separate RealSense ROS driver against the same camera.

Earlier single-pen validation: both cameras reported fresh `TRACKING` poses
while a local ROS subscriber received 12 raw images, 12 matching PNG images,
and 12 CameraInfo messages. Observed raw rate was about 6.1 Hz while subscribing
to all three topics. PNG and raw pixels matched exactly. The sample is saved
in `artifacts/table_rgb_check/table_rgb.png`; the verification summary is next
to it. Robot-side reception has not been tested. Live two-pen throughput and
identity retention through occlusion have not yet been validated.

If initialization reports missing depth inside the marker mask, it now offers
a fresh mask selection instead of accepting a zero-position fallback pose or
exiting both cameras. Select the marker itself and hold it still. If repeated
selections have no depth, inspect both infrared/depth camera windows and the
depth image: a clear RGB image alone does not imply usable stereo depth.
Changing the table TF calibration cannot restore missing depth. Esc cancels
initialization. RGB streaming continues during mask retries.

To diagnose a planner's fresh-image timeout, run the independent subscriber on
the robot PC while the planner is active (after sourcing ROS and setting domain
42):

```bash
python3 check_table_rgb_delivery.py --duration 30
```

Run the same command on the camera PC; optionally add
`--source-url http://127.0.0.1:8765/frame` there to measure the camera-owning
process independently. Reports include fresh timestamp counts, arrival gaps,
and image age. Age comparisons across computers require synchronized clocks;
arrival gaps do not. If this independent subscriber continues receiving while
the planner times out, investigate the experiment's subscription/executor and
freshness logic. If camera-local delivery is healthy but this robot-side probe
also stalls, investigate transport/discovery/QoS. A stopped experiment having
zero subscribers is expected.

The publisher uses uint8 arrays for ROS message data to avoid Python validating
millions of individual bytes on every frame. Resolution, RGB pixels, PNG
compression, camera settings, and reliable QoS remain unchanged.

If CameraInfo arrives normally but large RGB messages are intermittent on the
robot PC, reliable QoS alone does not establish that the network can deliver
complete images. Both image launch files now apply
`config/table_rgb_udp.xml` only to the RGB publisher: Fast DDS UDPv4 with a
1400-byte transport message limit, builtin transports disabled, and requested
4 MiB socket buffers (actual sizes remain limited by the OS). Keeping IP
packets below a standard 1500-byte Ethernet MTU avoids IP fragmentation;
reliable DDS handles fragmentation of the full RGB sample instead. This does
not change image resolution, pixel data, topic names, or the pose transport.
Run the launch file to apply this profile; `ros2 run table_rgb_publisher` alone
does not apply the launch environment.

The 2026-09-13 local UDP-only test received 150 images and 150 CameraInfo
messages in 15 seconds; maximum image arrival gap was 0.112 seconds. This is
not a robot-side validation. Repeat `check_table_rgb_delivery.py --duration 15`
on the robot PC before judging the experiment's 3-second freshness deadline.
If necessary, also test `--compressed`: that topic carries lossless PNG, but
still requires the subscriber to use CompressedImage and decode PNG correctly.

Receiver diagnostics to collect before changing system-wide settings:

```bash
sysctl net.core.rmem_max net.core.rmem_default net.ipv4.ipfrag_high_thresh net.ipv4.ipfrag_time
printenv RMW_IMPLEMENTATION
```

References: [ROS 2 DDS tuning](https://docs.ros.org/en/rolling/How-To-Guides/DDS-tuning.html)
and [Fast DDS 2.6 transport configuration](https://fast-dds.docs.eprosima.com/en/v2.6.10/fastdds/xml_configuration/transports.html).

The robot-side standalone test reported Fast DDS, `rmem_max=212992`,
`rmem_default=212992`, `ipfrag_high_thresh=4194304`, and `ipfrag_time=30`.
Raw RGB delivered 2 frames versus 135 CameraInfo messages in 15 seconds;
PNG delivered 11 frames versus 149 CameraInfo messages, then stalled for
at least 13.7 seconds. These tests isolate the failure from the planner, but
were reported before confirming the new sender profile on the robot link.

For the next robot-side test, temporarily enlarge receive/reassembly buffers:

```bash
sudo sysctl -w net.core.rmem_max=33554432
sudo sysctl -w net.core.rmem_default=4194304
sudo sysctl -w net.ipv4.ipfrag_high_thresh=67108864
sudo sysctl -w net.ipv4.ipfrag_time=3
```

Restart the standalone ROS subscriber after applying these values so it opens
new sockets. Keep domain 42 and reliable/volatile/depth-1 QoS. Repeat its
15-second RGB test on the same image and CameraInfo topics; report frame
counts, unique timestamps, and maximum arrival gap. This is a receive-only
test and does not require running a robot experiment or any motion.
These sysctl commands are runtime changes, not a persistent boot configuration.
If reverting, the robot's reported original values are:

```bash
sudo sysctl -w net.core.rmem_max=212992 net.core.rmem_default=212992
sudo sysctl -w net.ipv4.ipfrag_high_thresh=4194304 net.ipv4.ipfrag_time=30
```

The camera-side agent did not change these robot-side settings: SSH stopped at
host-key verification, so execution and robot-side validation are still pending.

For a higher fresh pen-pose rate, the independent-camera launcher accepts the
same marker config (inside Docker):

```bash
bash run_dual_live_parallel.sh FoundationPose/config/dual_camera_clarus_marker.yml
```

This replaces the combined `run_live.sh` process; do not run both against the
same cameras. It requires a tracker restart and new mask selections. The
primary worker initializes first; table initialization follows once the
primary emits fresh tracking. Both workers retain two refinement iterations,
all existing depth/pose validity checks, and the calibrated camera frames.
Only the table worker starts RGB. The same `clarus_marker_rgb.launch.py` ROS
launch receives their UDP observations. Output files are `poses_primary.jsonl`
and `poses_table.jsonl`. In either worker's window, key 1 reselects its mask.

As of 2026-09-19, the marker config uses primary RGB-D at 1280x720@30 and
`depth_laser_power: 360`, carrying over the settings that improved primary
depth support during can alignment. The table retains its 1280x720 RGB settings.
The marker still requires its own mask initialization and tracking check;
the older throughput measurements below predate this primary-resolution change.

Measure actual delivery after switching, on both camera and robot PCs:

```bash
python3 check_pen_pose_delivery.py --duration 30
```

Count unique acquisition timestamps, not repeated publications. The report
includes per-camera and base-pose rates, arrival-age percentiles, and the
fraction of 100-Hz checks with three samples in 350 ms. This diagnostic does
not replace robot validity checks. Cross-host age needs synchronized clocks;
arrival age and the age of a cached latest pose are different measurements.
The target is at least 12 fresh poses/s and/or arrival latency below 100 ms;
parallel-mode performance must be measured, not assumed from camera FPS.

Measured after switching the live marker tracker to independent workers on
2026-09-13 (camera-side ROS subscriber, 30 seconds):

| Output | Fresh poses | Rate | Arrival age median / p95 / max |
| --- | ---: | ---: | --- |
| Primary camera | 803 | 26.77 Hz | 22.4 / 27.3 / 37.7 ms |
| Table camera | 309 | 10.30 Hz | 32.8 / 37.4 / 45.8 ms |
| Robot-base marker pose | 803 | 26.77 Hz | 23.3 / 28.2 / 37.8 ms |

The base output had no duplicate or out-of-order timestamps, a maximum arrival
gap of 53.0 ms, and three unique samples in 350 ms at every 100-Hz diagnostic
check after the first three messages. Table RGB separately delivered 100 fresh
frames in 10 seconds. The robot-base source remains the trusted primary; the
higher-resolution table backup remains about 10 Hz. No refinement counts,
pose/depth validation, source handoff bounds, or robot freshness limits changed.

The earlier combined-process baseline was 8.41 Hz on the base topic and passed
that sampled freshness condition about 72% of the time. Full reports are in
`artifacts/pen_pose_delivery/sequential.json`, `parallel.json`, and
`parallel_rgb.json`. Repeat the pose measurement on panda01 to establish
end-to-end behavior during planning; camera-local latency alone does not
measure robot clock offset, transport, or receiver scheduling.
