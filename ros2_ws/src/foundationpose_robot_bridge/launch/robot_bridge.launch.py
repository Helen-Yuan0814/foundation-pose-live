import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    package_share = get_package_share_directory("foundationpose_robot_bridge")
    default_calibration = os.path.join(
        package_share, "config", "calibration_result.yml"
    )
    registry = os.path.join(package_share, "config", "robot_objects.yml")
    parameters = os.path.join(package_share, "config", "bridge_params.yml")
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "calibration_file", default_value=default_calibration
            ),
            DeclareLaunchArgument("enable_pose_relay", default_value="true"),
            DeclareLaunchArgument("enable_collision_scene", default_value="false"),
            Node(
                package="foundationpose_robot_bridge",
                executable="pose_relay",
                name="foundationpose_pose_relay",
                output="screen",
                condition=IfCondition(LaunchConfiguration("enable_pose_relay")),
                parameters=[parameters, {"object_registry": registry}],
            ),
            Node(
                package="foundationpose_robot_bridge",
                executable="static_calibration_publisher",
                name="foundationpose_static_calibration",
                output="screen",
                parameters=[{"calibration_file": LaunchConfiguration("calibration_file")}],
            ),
            Node(
                package="foundationpose_robot_bridge",
                executable="pose_receiver",
                name="foundationpose_pose_receiver",
                output="screen",
                parameters=[parameters, {"object_registry": registry}],
            ),
            Node(
                package="foundationpose_robot_bridge",
                executable="collision_scene",
                name="foundationpose_collision_scene",
                output="screen",
                condition=IfCondition(LaunchConfiguration("enable_collision_scene")),
                parameters=[{"object_registry": registry}],
            ),
        ]
    )
