# live-pose

Intel RealSense Depth Camera compatible Python package for live 6 DOF pose estimation.
<br>
For Jetson device use [Jetpose](https://github.com/Kaivalya192/Jetpose).
<br>
For Basic Ros2 Intigration [live-pose-ros](https://github.com/Kaivalya192/live-pose-ros).

## Table of Contents

- [Installation](#installation)
- [Preparation](#preparation)
- [Usage](#usage)

## Installation

1. **Clone the repository**:
    ```sh
    git clone https://github.com/Kaivalya192/live-pose.git
    cd live-pose
    ```

## Preparation

### Docker Build

1. **Build the Docker container**:
    ```sh
    cd docker
    docker build --network host -t foundationpose .
    ```

2. **Install Weights**:
   - Download the weights from [this link](https://drive.google.com/drive/folders/1wJayPZzZLZb6sxm6EeOQCJvzOAibJ693?usp=sharing) and place them under `live-pose/FoundationPose/weights`.

## Usage

### Running the Container

1. **Run the container**:
    ```sh
    bash docker/run_container.sh
    ```
    note: To run on windows install `Cygwin` and execute `./docker/run_container_win.sh`
### Building packages

1. **Build**:
    ```sh
    bash build.bash
    ```
### Running the Model

1. **Run the live pose estimation**:
    ```sh
    bash run_live.sh
    ```
    The included configuration tracks YCB `025_mug` and `024_bowl` using one
    RealSense RGB-D stream. Keep both objects still while selecting their
    polygon masks and while their initial poses are registered.

    The tracker gets the color intrinsics from the active RealSense profile
    and writes newline-delimited JSON pose records to:
    ```text
    FoundationPose/output/poses.jsonl
    ```
    Each record contains the raw `T_camera_object` returned by FoundationPose,
    expressed as position plus quaternion in `camera_color_optical_frame`.
    The quaternion order is `[x, y, z, w]`. The centered bounding-box transform
    is used only by the visualization and is never published.

    To see pose records in the terminal as well, add:
    ```sh
    bash run_live.sh --pose_stdout
    ```

    Edit `FoundationPose/config/ycb_mug_bowl.yml` to change object IDs, mesh
    paths, the selected camera serial, or output locations. Relative mesh paths
    are resolved from the configuration file directory. Environment variables
    such as `${YCB_VIDEO_DIR}` are also supported for external model paths.

    Press `Q`, `Esc`, or `Enter` in the tracking window to stop.

    For the calibrated ROS 2 transfer from FoundationPose to the FR3 computer,
    including the mug/bowl topics and safety-validity checks, follow
    [`FOUNDATIONPOSE_ROBOT_TRANSFER.md`](FOUNDATIONPOSE_ROBOT_TRANSFER.md).

    note: To run on windows install `Cygwin` and execute `./run_live.sh`
   
3. **Locate the .obj file**:
    <br> Note: For novel object you can use [Object Recustruction Framework](https://github.com/Kaivalya192/Object_Reconstruction) </br>
    
4. **Masking**:
    <br> here select the Boundry points of object in first frame </br>
