import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    realsense_launch = os.path.join(
        get_package_share_directory("realsense2_camera"), "launch", "rs_launch.py"
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "camera_serial",
                default_value="024122061301",
                description="RealSense serial number used for calibration",
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(realsense_launch),
                launch_arguments={
                    # The leading underscore forces this all-digit serial to be
                    # treated as a string by realsense2_camera.
                    "serial_no": ["_", LaunchConfiguration("camera_serial")],
                    "enable_color": "true",
                    "enable_depth": "false",
                    "rgb_camera.color_profile": "1280,720,30",
                }.items(),
            ),
            Node(
                package="aruco_opencv",
                executable="aruco_tracker_autostart",
                name="fr3_gripper_aruco_tracker",
                output="screen",
                parameters=[
                    {
                        "marker_size": 0.04,
                        "marker_dict": "4X4_50",
                        "publish_tf": True,
                        "pose_selector.strategy": "REPROJECTION_ERROR",
                    }
                ],
                remappings=[
                    ("/camera/camera_info", "/camera/camera/color/camera_info"),
                    ("/camera/image_raw", "/camera/camera/color/image_raw"),
                ],
            ),
            Node(
                package="foundationpose_robot_bridge",
                executable="stable_marker_tf",
                name="stable_marker_tf",
                output="screen",
                parameters=[
                    {
                        "camera_frame": "camera_color_optical_frame",
                        "source_marker_frame": "marker_0",
                        "filtered_marker_frame": "marker_0_filtered",
                        "window_size": 15,
                        "max_translation_std_m": 0.005,
                        "max_rotation_deviation_deg": 2.0,
                    }
                ],
            ),
        ]
    )
