import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    calibration_launch = os.path.join(
        get_package_share_directory("easy_handeye2"),
        "launch",
        "calibrate.launch.py",
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "marker_id",
                default_value="0",
                description="Physically verified DICT_4X4_50 marker ID",
            ),
            DeclareLaunchArgument(
                "calibration_name",
                default_value="fr3_realsense_calib",
                description="Unique easy_handeye2 calibration/result name",
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(calibration_launch),
                launch_arguments={
                    "name": LaunchConfiguration("calibration_name"),
                    "calibration_type": "eye_on_base",
                    "robot_base_frame": "fr3_link0",
                    "robot_effector_frame": "fr3_hand_tcp",
                    "tracking_base_frame": "camera_color_optical_frame",
                    "tracking_marker_frame": [
                        "marker_",
                        LaunchConfiguration("marker_id"),
                        "_filtered",
                    ],
                    "freehand_robot_movement": "true",
                }.items(),
            )
        ]
    )
