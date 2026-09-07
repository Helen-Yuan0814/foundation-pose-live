import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    package_share = get_package_share_directory("foundationpose_robot_bridge")
    registry = os.path.join(package_share, "config", "robot_objects.yml")
    parameters = os.path.join(
        package_share, "config", "dual_camera_bridge_params.yml"
    )
    primary_calibration = os.path.join(
        package_share, "config", "calibration_dual_primary.yml"
    )
    table_calibration = os.path.join(
        package_share, "config", "calibration_dual_table.yml"
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument("enable_collision_scene", default_value="false"),
            Node(
                package="foundationpose_robot_bridge",
                executable="pose_relay",
                name="foundationpose_pose_relay",
                output="screen",
                parameters=[parameters, {"object_registry": registry}],
            ),
            Node(
                package="foundationpose_robot_bridge",
                executable="static_calibration_publisher",
                name="foundationpose_primary_calibration",
                output="screen",
                parameters=[{"calibration_file": primary_calibration}],
            ),
            Node(
                package="foundationpose_robot_bridge",
                executable="static_calibration_publisher",
                name="foundationpose_table_calibration",
                output="screen",
                parameters=[{"calibration_file": table_calibration}],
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
